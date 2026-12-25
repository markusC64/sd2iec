/* sd2iec - SD/MMC to Commodore serial bus interface/controller
   Copyright (C) 2007-2026  Ingo Korb <ingo@akana.de>

   Inspired by MMC2IEC by Lars Pontoppidan et al.

   FAT filesystem access based on code from ChaN and Jim Brain, see ff.c|h.

   This program is free software; you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation; version 2 of the License only.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program; if not, write to the Free Software
   Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA


   doscmd.c: Command channel parser

*/

#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "crc.h"
#include "d64ops.h"
#include "dirent.h"
#include "diskchange.h"
#include "multidrive.h"
#include "diskio.h"
#include "display.h"
#include "eeprom-conf.h"
#include "errormsg.h"
#include "fastloader.h"
#include "fastloader-ll.h"
#include "fatops.h"
#include "ff.h"
#include "fileops.h"
#include "filesystem.h"
#include "flags.h"
#include "iec.h"
#include "bus.h"
#include "led.h"
#include "parser.h"
#include "system.h"
#include "time.h"
#include "rtc.h"
#include "timer.h"
#include "cmdlog.h"
#include "uart.h"
#include "ustring.h"
#include "utils.h"
#include "wrapops.h"
#include "doscmd.h"

#include "display_lcd.h"

#define CURSOR_RIGHT 0x1d

static FIL romfile;

/* ---- Fastloader tables ---- */

enum {
  RXTX_NONE,

  RXTX_GEOS_1MHZ,
  RXTX_GEOS_2MHZ,
  RXTX_GEOS_1581_21,
  RXTX_WHEELS_1MHZ,
  RXTX_WHEELS_2MHZ,
  RXTX_WHEELS44_1541,
  RXTX_WHEELS44_1581,

  RXTX_FC3OF_PAL,
  RXTX_FC3OF_NTSC,

  RXTX_HYPRALOAD_10,
  RXTX_HYPRALOAD_21,

  RXTX_KRILL_58PRE,
  RXTX_KRILL_DATA,
  RXTX_KRILL_CLOCK,
  RXTX_KRILL_RESEND,

  RXTX_BITFIRE_DATA,
  RXTX_BITFIRE_IDATA,
  RXTX_BITFIRE_CLOCK,
  RXTX_BITFIRE_ICLK,
};

typedef uint8_t (*fastloader_rx_t)(void);
typedef uint8_t (*fastloader_tx_t)(uint8_t byte);
typedef bool    (*fastloader_handler_t)(uint8_t param);

struct fastloader_rxtx_s {
  fastloader_rx_t rxfunc;
  fastloader_tx_t txfunc;
};

/* The table is empty, and not allowed to be, if none of its loaders is enabled */
#if defined(CONFIG_HAVE_IEC) && \
    (defined(CONFIG_LOADER_GEOS) || defined(CONFIG_LOADER_FC3) || \
     defined(CONFIG_LOADER_HYPRALOAD) || defined(CONFIG_LOADER_KRILL) || \
     defined(CONFIG_LOADER_BITFIRE))
#  define HAVE_RXTX_TABLE
#endif

#ifdef HAVE_RXTX_TABLE
static const PROGMEM struct fastloader_rxtx_s fl_rxtx_table[] = {
#ifdef CONFIG_LOADER_GEOS
  [RXTX_GEOS_1MHZ]     = { geos_get_byte_1mhz,     geos_send_byte_1mhz     },
  [RXTX_GEOS_2MHZ]     = { geos_get_byte_2mhz,     geos_send_byte_2mhz     },
  [RXTX_GEOS_1581_21]  = { geos_get_byte_2mhz,     geos_send_byte_1581_21  },
# ifdef CONFIG_LOADER_WHEELS
  [RXTX_WHEELS_1MHZ]   = { wheels_get_byte_1mhz,   wheels_send_byte_1mhz   },
  [RXTX_WHEELS_2MHZ]   = { geos_get_byte_2mhz,     geos_send_byte_1581_21  },
  [RXTX_WHEELS44_1541] = { wheels44_get_byte_1mhz, wheels_send_byte_1mhz   },
  [RXTX_WHEELS44_1581] = { wheels44_get_byte_2mhz, wheels44_send_byte_2mhz },
# endif
#endif
#ifdef CONFIG_LOADER_FC3
  [RXTX_FC3OF_PAL]     = { NULL, fc3_oldfreeze_pal_send  },
  [RXTX_FC3OF_NTSC]    = { NULL, fc3_oldfreeze_ntsc_send },
#endif
#ifdef CONFIG_LOADER_HYPRALOAD
  [RXTX_HYPRALOAD_10]  = { NULL, hypraload10_send_byte   },
  [RXTX_HYPRALOAD_21]  = { NULL, hypraload21_send_byte   },
#endif
#ifdef CONFIG_LOADER_KRILL
  [RXTX_KRILL_58PRE]   = { krill_get_byte_clk_data, krill_send_byte_58pre  },
  [RXTX_KRILL_DATA]    = { krill_get_byte_clk_data, krill_send_byte_atn    },
  [RXTX_KRILL_RESEND]  = { krill_get_byte_clk_data, krill_send_byte_resend },
  [RXTX_KRILL_CLOCK]   = { krill_get_byte_data_clk, krill_send_byte_atn    },
#endif
#ifdef CONFIG_LOADER_BITFIRE
  [RXTX_BITFIRE_DATA]  = { bitfire_get_byte_clk_data,     NULL             },
  [RXTX_BITFIRE_IDATA] = { bitfire_get_byte_clk_data_inv, NULL             },
  [RXTX_BITFIRE_CLOCK] = { bitfire_get_byte_data_clk,     NULL             },
  [RXTX_BITFIRE_ICLK]  = { bitfire_get_byte_data_clk_inv, NULL             },
#endif
};
#endif // HAVE_RXTX_TABLE

struct fastloader_crc_s {
  uint16_t crc;
  uint8_t  loadertype;
  uint8_t  rxtx;
};

static const PROGMEM struct fastloader_crc_s fl_crc_table[] = {
#ifdef CONFIG_LOADER_TURBODISK
  { 0x9c9f, FL_TURBODISK,        RXTX_NONE          },
#endif
#ifdef CONFIG_LOADER_FC3
  { 0xdab0, FL_FC3_LOAD,         RXTX_NONE          }, // Final Cartridge III
  { 0x973b, FL_FC3_LOAD,         RXTX_NONE          }, // Final Cartridge III variation
  { 0x7e38, FL_FC3_LOAD,         RXTX_NONE          }, // EXOS v3
  { 0x1b30, FL_FC3_SAVE,         RXTX_NONE          }, // note: really early CRC; lots of C64 code at the end
  { 0x8b0e, FL_FC3_SAVE,         RXTX_NONE          }, // variation
  { 0x9930, FL_FC3_FREEZED,      RXTX_NONE          },
  { 0x0281, FL_FC3_OLDFREEZED,   RXTX_FC3OF_PAL     }, // older freezed-file loader, PAL
  { 0xc196, FL_FC3_OLDFREEZED,   RXTX_FC3OF_NTSC    }, // older freezed-file loader, NTSC
#endif
#ifdef CONFIG_LOADER_DREAMLOAD
  { 0x2e69, FL_DREAMLOAD,        RXTX_NONE          },
#endif
#ifdef CONFIG_LOADER_ULOAD3
  { 0xdd81, FL_ULOAD3,           RXTX_NONE          },
  { 0x18d3, FL_ULOAD3,           RXTX_NONE          }, // 1581 drive code of Ultima 3 Gold
  { 0xa5ae, FL_ULOAD3,           RXTX_NONE          }, // 1571 drive code of Ultima 3 Gold
#endif
#ifdef CONFIG_LOADER_ELOAD1
  { 0x393e, FL_ELOAD1,           RXTX_NONE          },
#endif
#ifdef CONFIG_LOADER_EPYXCART
  { 0x5a01, FL_EPYXCART,         RXTX_NONE          },
#endif
#ifdef CONFIG_LOADER_GEOS
  { 0xb979, FL_GEOS_S1_64,       RXTX_GEOS_1MHZ     }, // GEOS 64 stage 1
  { 0x2469, FL_GEOS_S1_128,      RXTX_GEOS_1MHZ     }, // GEOS 128 stage 1
  { 0x4d79, FL_GEOS_S23_1541,    RXTX_GEOS_1MHZ     }, // GEOS 64 1541 stage 2
  { 0xb2bc, FL_GEOS_S23_1541,    RXTX_GEOS_1MHZ     }, // GEOS 128 1541 stage 2
  { 0xb272, FL_GEOS_S23_1541,    RXTX_GEOS_1MHZ     }, // GEOS 64/128 1541 stage 3 (Configure)
  { 0xdaed, FL_GEOS_S23_1571,    RXTX_GEOS_2MHZ     }, // GEOS 64/128 1571 stage 3 (Configure)
  { 0x3f8d, FL_GEOS_S23_1581,    RXTX_GEOS_2MHZ     }, // GEOS 64/128 1581 Configure 2.0
  { 0xc947, FL_GEOS_S23_1581,    RXTX_GEOS_1581_21  }, // GEOS 64/128 1581 Configure 2.1
# ifdef CONFIG_LOADER_WHEELS
  { 0xf140, FL_WHEELS_S1_64,     RXTX_WHEELS_1MHZ   }, // Wheels 64 stage 1
  { 0x737e, FL_WHEELS_S1_128,    RXTX_WHEELS_1MHZ   }, // Wheels 128 stage 1
  { 0xdee7, FL_WHEELS_S1_64,     RXTX_WHEELS_2MHZ   }, // Wheels 64 4.4 TURBOBOOT 1581 (9 of 10 blocks)
  { 0x755a, FL_WHEELS_S2,        RXTX_WHEELS_1MHZ   }, // Wheels 64 1541 stage 2
  { 0x2920, FL_WHEELS_S2,        RXTX_WHEELS_1MHZ   }, // Wheels 128 1541 stage 2
  { 0x18e9, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 64 1571
  { 0x9804, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 64 1581
  { 0x48f5, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 64 FD native partition
  { 0x1356, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 64 FD emulation partition
  { 0xe885, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 64 HD native partition
  { 0x4eca, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 64 HD emulation partition
  { 0xdbf6, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 128 1571
  { 0xe4ab, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 128 1581
  { 0x6de5, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 128 FD native
  { 0x30ff, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 128 FD emulation
  { 0x46e7, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 128 HD native
  { 0x2253, FL_WHEELS_S2,        RXTX_WHEELS_2MHZ   }, // Wheels 128 HD emulation
  { 0xc26a, FL_WHEELS44_S2,      RXTX_WHEELS44_1541 }, // Wheels 64/128 4.4 1541
  { 0x550c, FL_WHEELS44_S2,      RXTX_WHEELS44_1541 }, // Wheels 64/128 4.4 1571
  { 0x825b, FL_WHEELS44_S2_1581, RXTX_WHEELS44_1581 }, // Wheels 64/128 4.4 1581
  { 0x245b, FL_WHEELS44_S2_1581, RXTX_WHEELS44_1581 }, // Wheels 64/128 4.4 1581
  { 0x7021, FL_WHEELS44_S2_1581, RXTX_WHEELS44_1581 }, // Wheels 64/128 4.4 1581
  { 0xd537, FL_WHEELS44_S2_1581, RXTX_WHEELS44_1581 }, // Wheels 64/128 4.4 1581
  { 0xf635, FL_WHEELS44_S2_1581, RXTX_WHEELS44_1581 }, // Wheels 64/128 4.4 1581
# endif
#endif
#ifdef CONFIG_LOADER_NIPPON
  { 0x43c1, FL_NIPPON,           RXTX_NONE          }, // Nippon
#endif
#ifdef CONFIG_LOADER_AR6
  { 0x4870, FL_AR6_1581_LOAD,    RXTX_NONE          },
  { 0x2925, FL_AR6_1581_SAVE,    RXTX_NONE          },
#endif
#ifdef CONFIG_LOADER_MMZAK
  { 0x12a6, FL_MMZAK,            RXTX_NONE          }, // Maniac Mansion/Zak McKracken
#endif
#ifdef CONFIG_LOADER_GIJOE
  { 0x0c92, FL_GI_JOE,           RXTX_NONE          }, // hacked-up GI Joe loader seen in an Eidolon crack
#endif
#ifdef CONFIG_LOADER_N0SDOS
  { 0x327d, FL_N0SDOS_FILEREAD,  RXTX_NONE          }, // CRC up to 0x65f to avoid junk data
  { 0xa4a1, FL_N0SDOS_FILEREAD,  RXTX_NONE          }, // d81
#endif
#ifdef CONFIG_LOADER_SAMSJOURNEY
  { 0x6af4, FL_SAMSJOURNEY,      RXTX_NONE          }, // CRC of penultimate M-W
#endif
#ifdef CONFIG_LOADER_HYPRALOAD
  { 0xd2f2, FL_HYPRALOAD,        RXTX_HYPRALOAD_10  },
  { 0x5983, FL_HYPRALOAD,        RXTX_HYPRALOAD_21  },
#endif
#ifdef CONFIG_LOADER_KRILL
  /* CRCs of the first respective M-W chunk except where noted */
  { 0x8667, FL_KRILL_R146,       RXTX_NONE          }, // r146 drvchkme
  { 0xe300, FL_KRILL_R186,       RXTX_KRILL_CLOCK   }, // second chunk
  { 0x19a4, FL_KRILL_R184,       RXTX_KRILL_CLOCK   }, // second chunk
  { 0x6264, FL_KRILL_R184,       RXTX_KRILL_CLOCK   },
  { 0x741d, FL_KRILL_R184,       RXTX_KRILL_CLOCK   },
  { 0x74a5, FL_KRILL_R184,       RXTX_KRILL_CLOCK   },
  { 0x928f, FL_KRILL_R184,       RXTX_KRILL_CLOCK   },
  { 0xf7e4, FL_KRILL_R184,       RXTX_KRILL_CLOCK   },
  { 0x1eec, FL_KRILL_R164,       RXTX_KRILL_CLOCK   },
  { 0x4393, FL_KRILL_R164,       RXTX_KRILL_CLOCK   },
  { 0x6c47, FL_KRILL_R164,       RXTX_KRILL_CLOCK   },
  { 0xd9f1, FL_KRILL_R164,       RXTX_KRILL_CLOCK   },
  { 0xa905, FL_KRILL_R159,       RXTX_KRILL_CLOCK   },
  { 0xe7f6, FL_KRILL_R159,       RXTX_KRILL_CLOCK   },
  { 0x2028, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0x2c29, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0x4eb4, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0x5668, FL_KRILL_R146,       RXTX_KRILL_DATA    }, // second chunk
  { 0x6a90, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0x74aa, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0x7c5e, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0x7e28, FL_KRILL_R146,       RXTX_KRILL_DATA    }, // second chunk
  { 0xa1e7, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0xa350, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0xb0e4, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0xb340, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0xc1dc, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0xeb28, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0xf5a8, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0xfc9a, FL_KRILL_R146,       RXTX_KRILL_DATA    },
  { 0x03a5, FL_KRILL_R146,       RXTX_KRILL_RESEND  },
  { 0xba1f, FL_KRILL_R146,       RXTX_KRILL_RESEND  },
  { 0xca68, FL_KRILL_R146,       RXTX_KRILL_RESEND  },
  { 0x2fca, FL_KRILL_R58,        RXTX_KRILL_DATA    },
  { 0xb4ce, FL_KRILL_R58 ,       RXTX_KRILL_DATA    }, // second chunk
  { 0xe530, FL_KRILL_R58,        RXTX_KRILL_DATA    },
  { 0xf7aa, FL_KRILL_R58PRE,     RXTX_KRILL_58PRE   },
  { 0x379d, FL_KRILL_R58PRE,     RXTX_KRILL_58PRE   },
#endif
#ifdef CONFIG_BUS_SILENCE_REQ
  /* Krill's loader revisions without ID-string (< r190) use a different */
  /* method for drive identification when installing an ATN responder.   */
  /* That's why the sd2iec is identified as a 1541 even when a D81 image */
  /* is mounted. So only the 1541 code's CRCs are needed.                */
  { 0x607d, FL_KRILL_SLEEP,      RXTX_NONE          }, // >= r186
  { 0x40c3, FL_KRILL_SLEEP,      RXTX_NONE          }, // r184
  { 0x5088, FL_KRILL_SLEEP,      RXTX_NONE          }, // r164
  { 0x1fdc, FL_SPINDLE_SLEEP,    RXTX_NONE          },
  { 0x955d, FL_BITFIRE_SLEEP,    RXTX_NONE          },
  { 0xb20a, FL_TRANSWARP_SLEEP,  RXTX_NONE          },
#endif
#ifdef CONFIG_LOADER_BOOZE
  { 0x0c48, FL_BOOZE,            RXTX_NONE          },
  { 0x5f66, FL_BOOZE,            RXTX_NONE          },
#endif
#ifdef CONFIG_LOADER_BITFIRE
  { 0x7cd6, FL_BITFIRE_01,       RXTX_BITFIRE_CLOCK },
  { 0xf1ec, FL_BITFIRE_01,       RXTX_BITFIRE_CLOCK },
  { 0x2b10, FL_BITFIRE_03,       RXTX_BITFIRE_CLOCK },
  { 0xb0f4, FL_BITFIRE_04,       RXTX_BITFIRE_CLOCK },
  { 0xaf44, FL_BITFIRE_06,       RXTX_BITFIRE_ICLK  },
  { 0x1f43, FL_BITFIRE_07PRE,    RXTX_BITFIRE_IDATA },
  { 0xb2dd, FL_BITFIRE_07PRE,    RXTX_BITFIRE_IDATA },
  { 0x809f, FL_BITFIRE_07DBG,    RXTX_BITFIRE_IDATA },
  { 0x3046, FL_BITFIRE_07,       RXTX_BITFIRE_IDATA },
  { 0xb8e6, FL_BITFIRE_07,       RXTX_BITFIRE_IDATA },
  { 0xc83a, FL_BITFIRE_10,       RXTX_BITFIRE_ICLK  },
  { 0x0453, FL_BITFIRE_11,       RXTX_BITFIRE_CLOCK },
  { 0x7c59, FL_BITFIRE_11,       RXTX_BITFIRE_CLOCK },
  { 0xa45a, FL_BITFIRE_11,       RXTX_BITFIRE_CLOCK },
  { 0x1c3d, FL_BITFIRE_11,       RXTX_BITFIRE_CLOCK },
  { 0x8d3a, FL_BITFIRE_12PR1,    RXTX_BITFIRE_DATA  },
  { 0x4521, FL_BITFIRE_12PR2,    RXTX_BITFIRE_DATA  },
  { 0xc33e, FL_BITFIRE_12,       RXTX_BITFIRE_DATA  },
  { 0xbfef, FL_BITFIRE_12,       RXTX_BITFIRE_DATA  },
  { 0xb89a, FL_BITFIRE_12,       RXTX_BITFIRE_DATA  },
  { 0x08de, FL_BITFIRE_13,       RXTX_BITFIRE_IDATA },
#endif

#ifdef CONFIG_LOADER_ANOTHERWORLD
  { 0xa018, FL_ANOTHERWORLD,     RXTX_NONE          }, // CRC of Another World M-W ($0500..$053f)
#endif
#ifdef CONFIG_LOADER_WINGSOFFURY
  { 0xc536, FL_WINGSOFFURY,      RXTX_NONE          }, // CRC of WoF M-W ($0300..$069f)
#endif
#ifdef CONFIG_LOADER_N0S_IFFL
  { 0xed6c, FL_N0S_IFFL_SCAN,    RXTX_NONE          }, // CRC of N0S scanner ($0400..$04d9)
  { 0xfbb9, FL_N0S_IFFL_LOAD,    RXTX_NONE          }, // CRC of N0S loader ($03b5..$056c)
#endif
#ifdef CONFIG_LOADER_ULOAD4
  { 0x2a3f, FL_ULOAD4,     RXTX_NONE          }, // CRC of the U4 common drive code ($0300..$048b)
#endif
#ifdef CONFIG_LOADER_GMA
  { 0x8c28, FL_GMA86,      RXTX_NONE          }, // CRC of the GMA86 PAL drive code ($0300..$03df), track and sector as $ff
  { 0x6e22, FL_GMA85,      RXTX_NONE          }, // CRC of the GMA85 NTSC drive code ($0700..$07bf)
#endif
#ifdef CONFIG_LOADER_TCS
  { 0x8f5c, FL_TCS,        RXTX_NONE          }, // CRC of the TCS drive code ($0700..$07ff)
#endif
  { 0, FL_NONE, 0 }, // end marker
};

struct fastloader_handler_s {
  uint16_t             address;
  uint8_t              loadertype;
  fastloader_handler_t handler;
  uint8_t              parameter;
};

static const PROGMEM struct fastloader_handler_s fl_handler_table[] = {
#ifdef CONFIG_LOADER_TURBODISK
  { 0x0303, FL_TURBODISK,        load_turbodisk, 0 },
#endif
#ifdef CONFIG_LOADER_FC3
  { 0x059a, FL_FC3_LOAD,         load_fc3,       0 }, // FC3
  { 0x0400, FL_FC3_LOAD,         load_fc3,       0 }, // EXOS
  { 0x059c, FL_FC3_SAVE,         save_fc3,       0 },
  { 0x059a, FL_FC3_SAVE,         save_fc3,       0 }, // variation
  { 0x0403, FL_FC3_FREEZED,      load_fc3,       1 },
  { 0x057f, FL_FC3_OLDFREEZED,   load_fc3oldfreeze, 0},

#endif
#ifdef CONFIG_LOADER_DREAMLOAD
  { 0x0700, FL_DREAMLOAD,        load_dreamload, 0 },
#endif
#ifdef CONFIG_LOADER_ULOAD3
  { 0x0336, FL_ULOAD3,           load_uload3,    0 },
#endif
#ifdef CONFIG_LOADER_ELOAD1
  { 0x0300, FL_ELOAD1,           load_eload1,    0 },
#endif
#ifdef CONFIG_LOADER_GIJOE
  { 0x0500, FL_GI_JOE,           load_gijoe,     0 },
#endif
#ifdef CONFIG_LOADER_EPYXCART
  { 0x01a9, FL_EPYXCART,         load_epyxcart,  0 },
#endif
#ifdef CONFIG_LOADER_GEOS
  { 0x0457, FL_GEOS_S1_64,       load_geos_s1,   0 },
  { 0x0470, FL_GEOS_S1_128,      load_geos_s1,   1 },
  { 0x03e2, FL_GEOS_S23_1541,    load_geos,      0 },
  { 0x03dc, FL_GEOS_S23_1541,    load_geos,      0 },
  { 0x03ff, FL_GEOS_S23_1571,    load_geos,      0 },
  { 0x040f, FL_GEOS_S23_1581,    load_geos,      0 },
# ifdef CONFIG_LOADER_WHEELS
  { 0x0400, FL_WHEELS_S1_64,     load_wheels_s1, 0 },
  { 0x0400, FL_WHEELS_S1_128,    load_wheels_s1, 1 },
  { 0x0300, FL_WHEELS_S2,        load_wheels_s2, 0 },
  { 0x0400, FL_WHEELS44_S2,      load_wheels_s2, 0 },
  { 0x0300, FL_WHEELS44_S2_1581, load_wheels_s2, 0 },
  { 0x0500, FL_WHEELS44_S2_1581, load_wheels_s2, 0 },
# endif
#endif
#ifdef CONFIG_LOADER_NIPPON
  { 0x0300, FL_NIPPON,           load_nippon,    0 },
#endif
#ifdef CONFIG_LOADER_AR6
  { 0x0500, FL_AR6_1581_LOAD,    load_ar6_1581,  0 },
  { 0x05f4, FL_AR6_1581_SAVE,    save_ar6_1581,  0 },
#endif
#ifdef CONFIG_LOADER_MMZAK
  { 0x0500, FL_MMZAK,            load_mmzak,     0 },
#endif
#ifdef CONFIG_LOADER_N0SDOS
  { 0x041b, FL_N0SDOS_FILEREAD,  load_n0sdos_fileread, 0 },
  { 0x0503, FL_N0SDOS_FILEREAD,  load_n0sdos_fileread, 0 }, // d81
#endif
#ifdef CONFIG_LOADER_SAMSJOURNEY
  { 0x0400, FL_SAMSJOURNEY,      load_samsjourney, 0 },
#endif
#ifdef CONFIG_LOADER_ULTRABOOT
  { 0x0205, FL_NONE,             load_ultraboot,   0 },
  { 0x0417, FL_NONE,             format_ultraboot, 0 },
  { 0x0424, FL_ULTRABOOT,        write_ultraboot,  0 },
#endif
#ifdef CONFIG_LOADER_HYPRALOAD
  { 0x0401, FL_HYPRALOAD,        load_hypraload, 0 },
  { 0x048b, FL_HYPRALOAD,        load_hypraload, 0 },
#endif
#if defined(CONFIG_BUS_SILENCE_REQ)
  { 0x0205, FL_KRILL_SLEEP,      bus_sleep_krill,  0 }, //  < r192 ATN responder
  { 0x020b, FL_NONE,             bus_sleep_krill,  1 }, // >= r192 ATN responder
  { 0x0403, FL_SPINDLE_SLEEP,    bus_sleep,        0 },
  { 0x0205, FL_BITFIRE_SLEEP,    bus_sleep,        0 },
  { 0x030d, FL_TRANSWARP_SLEEP,  bus_sleep,        0 },
#endif
#if defined(CONFIG_LOADER_KRILL) || defined(CONFIG_BUS_SILENCE_REQ)
  { 0x0205, FL_NONE,             drvchkme_krill,   1 }, //  < r192 drvchkme
  { 0x020a, FL_NONE,             drvchkme_krill,   2 }, // >= r192 drvchkme
#endif
#ifdef CONFIG_LOADER_KRILL
  { 0x0300, FL_KRILL_R146,       drvchkme_krill,   0 }, // r146 drvchkme
  { 0x0209, FL_NONE,             load_krill,       0 }, // >= r192 load
  { 0x0770, FL_KRILL_R186,       load_krill,       0 },
  { 0x0758, FL_KRILL_R184,       load_krill,       0 },
  { 0x0770, FL_KRILL_R184,       load_krill,       0 },
  { 0x07a8, FL_KRILL_R184,       load_krill,       0 },
  { 0x07ac, FL_KRILL_R184,       load_krill,       0 },
  { 0x07ae, FL_KRILL_R184,       load_krill,       0 },
  { 0x07ce, FL_KRILL_R184,       load_krill,       0 },
  { 0x07e5, FL_KRILL_R184,       load_krill,       0 },
  { 0x06d8, FL_KRILL_R164,       load_krill,       0 },
  { 0x077e, FL_KRILL_R164,       load_krill,       0 },
  { 0x07aa, FL_KRILL_R164,       load_krill,       0 },
  { 0x07ac, FL_KRILL_R164,       load_krill,       0 },
  { 0x07a5, FL_KRILL_R159,       load_krill,       0 },
  { 0x07b1, FL_KRILL_R159,       load_krill,       0 },
  { 0x056f, FL_KRILL_R146,       load_krill,       0 },
  { 0x0570, FL_KRILL_R146,       load_krill,       0 },
  { 0x0577, FL_KRILL_R146,       load_krill,       0 },
  { 0x05e9, FL_KRILL_R146,       load_krill,       0 },
  { 0x05ea, FL_KRILL_R146,       load_krill,       0 },
  { 0x05ec, FL_KRILL_R146,       load_krill,       0 },
  { 0x05ee, FL_KRILL_R146,       load_krill,       0 },
  { 0x05ef, FL_KRILL_R146,       load_krill,       0 },
  { 0x05fc, FL_KRILL_R146,       load_krill,       0 },
  { 0x05fe, FL_KRILL_R146,       load_krill,       0 },
  { 0x0610, FL_KRILL_R146,       load_krill,       0 },
  { 0x066e, FL_KRILL_R146,       load_krill,       0 },
  { 0x06a4, FL_KRILL_R146,       load_krill,       0 },
  { 0x06b6, FL_KRILL_R146,       load_krill,       0 },
  { 0x05fc, FL_KRILL_R58,        load_krill,       0 },
  { 0x05fe, FL_KRILL_R58,        load_krill,       0 },
  { 0x05ff, FL_KRILL_R58,        load_krill,       0 },
  { 0x0626, FL_KRILL_R58,        load_krill,       0 },
  { 0x0668, FL_KRILL_R58,        load_krill,       0 },
  { 0x05da, FL_KRILL_R58PRE,     load_krill,       0 },
  { 0x05f1, FL_KRILL_R58PRE,     load_krill,       0 },
  { 0x05f4, FL_KRILL_R58PRE,     load_krill,       0 },
  { 0x0600, FL_KRILL_R58PRE,     load_krill,       0 },
#endif
#ifdef CONFIG_LOADER_BOOZE
  { 0x0373, FL_BOOZE,            load_booze,     0 },
  { 0x04b8, FL_BOOZE,            load_booze,     0 },
  { 0x020b, FL_NONE,             load_booze,     0 },
  { 0x020d, FL_NONE,             load_booze,     0 },
  { 0x020f, FL_NONE,             load_booze,     0 },
  { 0x0211, FL_NONE,             load_booze,     0 },
#endif
#ifdef CONFIG_LOADER_SPINDLE
  { 0x0205, FL_NONE,             load_spindle,   0 },
#endif
#ifdef CONFIG_LOADER_BITFIRE
  { 0x0700, FL_BITFIRE_01,       load_bitfire,   0 },
  { 0x0700, FL_BITFIRE_03,       load_bitfire,   1 },
  { 0x0700, FL_BITFIRE_04,       load_bitfire,   2 },
  { 0x0700, FL_BITFIRE_06,       load_bitfire,   3 },
  { 0x0700, FL_BITFIRE_07PRE,    load_bitfire,   3 },
  { 0x0700, FL_BITFIRE_07DBG,    load_bitfire,   4 },
  { 0x0700, FL_BITFIRE_07,       load_bitfire,   5 },
  { 0x0700, FL_BITFIRE_10,       load_bitfire,   6 },
  { 0x0700, FL_BITFIRE_11,       load_bitfire,   6 },
  { 0x0700, FL_BITFIRE_12PR1,    load_bitfire,   6 },
  { 0x0700, FL_BITFIRE_12PR2,    load_bitfire,   6 },
  { 0x0700, FL_BITFIRE_12,       load_bitfire,   6 },
  { 0x0600, FL_BITFIRE_13,       load_bitfire,   6 },
#endif
#ifdef CONFIG_LOADER_SPARKLE
  { 0x0205, FL_NONE,             load_sparkle,   0 },
#endif

#ifdef CONFIG_LOADER_ANOTHERWORLD
  { 0x0500, FL_ANOTHERWORLD,     load_anotherworld, 0 },
#endif
#ifdef CONFIG_LOADER_WINGSOFFURY
  { 0x0300, FL_WINGSOFFURY,      load_wingsoffury, 0 },
#endif
#ifdef CONFIG_LOADER_N0S_IFFL
  { 0x0483, FL_N0S_IFFL_SCAN,    scan_n0s_iffl, 0 },
  { 0x03b5, FL_N0S_IFFL_LOAD,    load_n0s_iffl, 0 },
#endif
#ifdef CONFIG_LOADER_ULOAD4
  { 0x0371, FL_ULOAD4,     load_uload4, 0 },
#endif
#ifdef CONFIG_LOADER_GMA
  { 0x03b2, FL_GMA86,      load_gma, 0 },
  { 0x079c, FL_GMA85,      load_gma, 1 },
#endif
#ifdef CONFIG_LOADER_TCS
  { 0x07b5, FL_TCS,        load_tcs, 0 },
#endif

  { 0, FL_NONE, NULL, 0 }, // end marker
};

struct fastloader_capture_s {
  uint8_t  loadertype;
  uint16_t startaddr;
  uint8_t  length;     // length - 1
  uint8_t  buffer_id;
};

static const PROGMEM struct fastloader_capture_s fl_capture_table[] = {
#ifdef CONFIG_LOADER_GEOS
  { FL_GEOS_S1_64,  0x42a, 255, BUFFER_SYS_CAPTURE1 },
  { FL_GEOS_S1_128, 0x44f, 255, BUFFER_SYS_CAPTURE1 },
#endif
#ifdef CONFIG_LOADER_N0S_IFFL
  { FL_N0S_IFFL_SCAN, 0x590, 207, BUFFER_SYS_CAPTURE1 },
  { FL_N0S_IFFL_SCAN, 0x660, 207, BUFFER_SYS_CAPTURE2 },
  { FL_N0S_IFFL_SCAN, 0x730, 207, BUFFER_SYS_CAPTURE3 },
#endif

  { FL_NONE, 0, 0, 0 }  // end marker
};

/* ---- Minimal drive rom emulation ---- */

/* These are address/value pairs used by some programs to detect a drive. */
/* Currently we remember two bytes per address since that's the longest   */
/* block required. */
static const PROGMEM magic_value_t drive_magics[] = {
  /* used by DreamLoad, ULoad Model 3 and n0sdos 1581 fileloader */
  { 0xfea0, { 0x0d, 0xed }, DRIVE_1541|DRIVE_1571 },
  { 0xfea0, { 0xff, 0xff }, DRIVE_1581            },
  /* used by DreamLoad, ULoad Model 3 and Krill's loader */
  { 0xe5c6, { 0x34, 0xb1 }, DRIVE_1541            },
  /* Disable AR6 fastloader */
  { 0xfffe, { 0x00, 0x00 }, 0xff                  },
  /* used by Krill's loader */
  { 0xeaa3, { 0xff, 0x4c }, DRIVE_1541            },
  { 0xe5c6, { 0x37, 0xb1 }, DRIVE_1571            },
  { 0xa6e9, { 0x38, 0xb1 }, DRIVE_1581            },
#if defined(CONFIG_LOADER_ULOAD3) || defined(CONFIG_LOADER_ULOAD4)
  /* used by ULoad Model 3 and 4 on a 1571: BAM job status, double-sided flag */
  { 0x0003, { 0x01, 0x00 }, DRIVE_1571            },
  { 0x0603, { 0x80, 0x00 }, DRIVE_1571            },
#endif

  /* end mark */
  { 0, { 0, 0 }, 0 }
};

/* Temporary magic value for M-R response, that can be set by a fastloader */
/* handler e.g. in response to a M-E call. Will be reset after the next    */
/* M-R command. */
magic_value_t custom_magic;

/* System partition G-P answer */
static const PROGMEM uint8_t system_partition_info[] = {
  0xff,0xe2,0x00,0x53,0x59,0x53,0x54,0x45,
  0x4d,0xa0,0xa0,0xa0,0xa0,0xa0,0xa0,0xa0,
  0xa0,0xa0,0xa0,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x0d
};

#ifndef globalflags
/* AVR uses GPIOR for this */
uint8_t globalflags;
#endif

#if defined(NEED_GLOBALFLAGS2) && !defined(globalflags2)
uint8_t globalflags2;
#endif

uint8_t command_buffer[CONFIG_COMMAND_BUFFER_SIZE+2];
uint8_t command_length,original_length;

date_t date_match_start;
date_t date_match_end;

uint16_t datacrc = 0xffff;
static fastloaderid_t previous_loader;

/* partial fastloader data capture */
static uint16_t  capture_address, capture_remain;
static uint8_t   capture_offset;
static buffer_t *capture_buffer;

#ifdef CONFIG_STACK_TRACKING
//FIXME: AVR-only code
uint16_t minstack = RAMEND;

void __cyg_profile_func_enter (void *this_fn, void *call_site) __attribute__((no_instrument_function));
void __cyg_profile_func_exit  (void *this_fn, void *call_site) __attribute__((alias("__cyg_profile_func_enter")));

void __cyg_profile_func_enter (void *this_fn, void *call_site) {
  if (SP < minstack) minstack = SP;
}
#endif

#ifdef HAVE_RTC
/* Days of the week as used by the CMD FD */
static const PROGMEM uint8_t downames[] = "SUN.MON.TUESWED.THURFRI.SAT.";

/* Skeleton of the ASCII time format */
static const PROGMEM uint8_t asciitime_skel[] = " xx/xx/xx xx:xx:xx xM\r";
#endif


/* ------------------------------------------------------------------------- */
/*  Drive code exec helpers                                                  */
/* ------------------------------------------------------------------------- */

#ifdef CONFIG_CAPTURE_LOADERS
static uint8_t loader_buffer[CONFIG_CAPTURE_BUFFER_SIZE];
static uint8_t *loader_ptr = loader_buffer;
static uint8_t capture_count = 0;

/* Convert byte to two-character hex string */
static uint8_t *byte_to_hex(uint8_t num, uint8_t *str) {
  uint8_t tmp;

  tmp = (num & 0xf0) >> 4;
  if (tmp < 10)
    *str++ = '0' + tmp;
  else
    *str++ = 'a' + tmp - 10;

  tmp = num & 0x0f;
  if (tmp < 10)
    *str++ = '0' + tmp;
  else
    *str++ = 'a' + tmp - 10;

  return str;
}

/* Copy command to capture buffer */
static void dump_command(void) {
  if (loader_ptr - loader_buffer + command_length + 2+1 < CONFIG_CAPTURE_BUFFER_SIZE) {
    *loader_ptr++ = 'C';
    *loader_ptr++ = command_length;
    memcpy(loader_ptr, command_buffer, command_length);
    loader_ptr += command_length;
  } else {
    *loader_ptr = 'X';
  }
}

/* Dump buffer state */
static void dump_buffer_state(void) {
  if (CONFIG_CAPTURE_BUFFER_SIZE - (loader_ptr - loader_buffer) > sizeof(buffer_t)*CONFIG_BUFFER_COUNT+2) {
    *loader_ptr++ = 'B';
    *loader_ptr++ = sizeof(buffer_t);
    *loader_ptr++ = CONFIG_BUFFER_COUNT;
    memcpy(loader_ptr, buffers, sizeof(buffer_t) * CONFIG_BUFFER_COUNT);
    loader_ptr += sizeof(buffer_t) * CONFIG_BUFFER_COUNT;
  }
}

/* Save capture buffer to disk */
static void save_capbuffer(void) {
  uint8_t *ptr;
  FIL datafile;

  /* Use CRC and counter as file name */
  ptr = byte_to_hex(datacrc >> 8, ops_scratch);
  ptr = byte_to_hex(datacrc & 0xff, ptr);
  *ptr++ = '-';
  ptr = byte_to_hex(capture_count++, ptr);
  *ptr++ = '.';
  *ptr++ = 'd';
  *ptr++ = 'm';
  *ptr++ = 'p';
  *ptr   = 0;

  FRESULT res = f_open(partition[0].fatfs, &datafile, ops_scratch, FA_WRITE | FA_CREATE_ALWAYS);
  if (res == FR_OK) {
    UINT byteswritten;

    /* Skip the error checks here */
    f_write(&datafile, loader_buffer, loader_ptr - loader_buffer, &byteswritten);
    f_close(&datafile);
  }

  /* Reset capture buffer */
  loader_ptr = loader_buffer;

  /* Notify the user */
  set_error(ERROR_DRIVE_NOT_READY);
}
#endif // CONFIG_CAPTURE_LOADERS

static void run_loader(uint16_t address) {
  if (detected_loader == FL_NONE) {
    uart_puts_P(PSTR("Code exec at "));
    uart_puthex(address >> 8);
    uart_puthex(address & 0xff);
    uart_puts_P(PSTR(", CRC "));
    uart_puthex(datacrc >> 8);
    uart_puthex(datacrc & 0xff);
    uart_putcrlf();
  }

  if (detected_loader == FL_NONE)
    detected_loader = previous_loader;

#ifdef CONFIG_CMD_LOG
  cmdlog_loader_start(detected_loader, address, datacrc);
#endif

  /* Try to find a handler for loader */
  const struct fastloader_handler_s *ptr = fl_handler_table;
  uint8_t loader;
  fastloader_handler_t handler;

  while (1) {
    handler = (fastloader_handler_t)pgm_read_word(&ptr->handler);

    if (handler == NULL) { /* end of table */
      if (detected_loader == FL_NONE) {
        set_error_ts(ERROR_UNKNOWN_DRIVECODE, datacrc >> 8, datacrc & 0xff);
        break;
      }

      /* try again with FL_NONE to match possible "catch all" entries */
      detected_loader = FL_NONE;
      ptr = fl_handler_table;
      continue;
    }

    loader = pgm_read_byte(&ptr->loadertype);

    if (detected_loader == loader && address == pgm_read_word(&ptr->address)
#ifdef HAVE_DUAL_INTERFACE
        /* The loaders drive the IEC lines, which are handshake lines of the IEEE-488 bus */
        && active_bus == IEC
#endif
        ) {
      /* Found it: Call and exit loop if handled */
      if (handler(pgm_read_byte(&ptr->parameter))) {
        /* If handled and the handler didn't explicitly set  */
        /* detected_loader, use the one from fl_handler_table. */
        if (detected_loader == FL_NONE && loader != FL_NONE)
          detected_loader = loader;
        break;
      }
    }
    ptr++;
  }

#ifdef CONFIG_CMD_LOG
  cmdlog_loader_end();
#endif

#ifdef CONFIG_CAPTURE_LOADERS
  if (handler == NULL && datacrc != 0xffff) {
    dump_command();
    dump_buffer_state();
    save_capbuffer();
  }
#endif

  datacrc = 0xffff;
  previous_loader = detected_loader;
  detected_loader = FL_NONE;
}


/* ------------------------------------------------------------------------- */
/*  Parsing helpers                                                          */
/* ------------------------------------------------------------------------- */

/* Fill the end of the command buffer with 0x00  */
/* so C string functions can work on file names. */

static void clean_cmdbuffer(void) {
  memset(command_buffer+command_length, 0, sizeof(command_buffer)-command_length);
}


/* Parse parameters of block commands in the command buffer */
/* Returns number of parameters (up to 4) or <0 on error    */
static int8_t parse_blockparam(uint8_t values[]) {
  uint8_t paramcount = 0;
  uint8_t *str;

  str = ustrchr(command_buffer, ':');
  if (!str) {
    if (ustrlen(command_buffer) < 3)
      return -1;
    str = command_buffer + 2;
  }

  str++;

  while (*str && paramcount < 4) {
    /* Skip all spaces, cursor-rights and commas - CC7C */
    while (*str == ' ' || *str == CURSOR_RIGHT || *str == ',') str++;
    if (!*str)
      break;

    values[paramcount++] = parse_number(&str);
  }

  return paramcount;
}

static uint8_t parse_bool(void) {
  switch (command_buffer[2]) {
  case '+':
    return 1;

  case '-':
    return 0;

  default:
    set_error(ERROR_SYNTAX_UNKNOWN);
    return 255;
  }
}

/* ------------------------------------------------------------------------- */
/*  Command handlers                                                         */
/* ------------------------------------------------------------------------- */

/* ------------------- */
/*  CD/MD/RD commands  */
/* ------------------- */

/* --- MD --- */
static void parse_mkdir(void) {
  path_t  path;
  uint8_t *name;

  /* MD requires a colon */
  if (!ustrchr(command_buffer, ':')) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }
  if (parse_path(command_buffer+2, &path, &name, 0))
    return;
  mkdir(&path,name);
}

/* --- CD --- */

/* internal version of CD that is used by CD and diskchange.c */
void do_chdir(uint8_t *parsestr) {
  path_t      path;
  uint8_t    *name;
  cbmdirent_t dent;

  if (parse_path(parsestr, &path, &name, 1))
    return;

  /* clear '*' file */
  previous_file_dirent.name[0] = 0;

  /* CMD drives change to the root directory when the argument is a single slash */
  if ((name[0] == '/' && !name[1]) ||
      (!name[0] && parsestr[0] == '/' && !parsestr[1])) {
    dent.name[0] = 0;
    if (chdir(&path, &dent))
      return;

    update_current_dir(&path);
    return;
  }

  if (*name) {
    /* Path component after the : */
    if (name[0] == '_' && !name[1]) {
      /* Going up a level - signalled by a NULL dirent */
      if (chdir(&path, NULL))
        return;
    } else {
      /* A directory name - try to match it */
      if (first_match(&path, name, FLAG_HIDDEN, &dent))
        return;

      if (chdir(&path, &dent))
        return;
    }
  } else {
    /* reject if there is no / in the string */
    if (!ustrchr(parsestr, '/')) {
      set_error(ERROR_FILE_NOT_FOUND_39);
      return;
    }
  }

  update_current_dir(&path);
}

static void parse_chdir(void) {
  do_chdir(command_buffer + 2);

  if ((globalflags & AUTOSWAP_ACTIVE) && change_own_list())
    set_changelist(NULL, NULLSTRING);
}

/* --- RD --- */
static void parse_rmdir(void) {
  uint8_t *str;
  uint8_t res;
  uint8_t part;
  path_t  path;
  cbmdirent_t dent,chkdent;
  dh_t dh;

  /* No deletion across subdirectories */
  if (ustrchr(command_buffer, '/')) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  /* Parse partition number */
  str = command_buffer+2;
  part = parse_partition(&str);
  if (*str != ':') {
    set_error(ERROR_SYNTAX_NONAME);
  } else {
    path.part = part;
    path.dir  = partition[part].current_dir;

    if (first_match(&path, str+1, TYPE_DIR, &dent) != 0)
      return;

    /* Check if there is anything in that directory */
    if (chdir(&path, &dent))
      return;

    if (opendir(&dh, &path))
      return;

    if (readdir(&dh, &chkdent) != -1) {
      if (current_error == 0)
        set_error(ERROR_FILE_EXISTS);
      return;
    }

    path.dir = partition[part].current_dir;

    res = file_delete(&path, &dent);
    if (res == 0)
      set_error(ERROR_WRITE_PROTECT);
    else if (res != 255)
      set_error_ts(ERROR_SCRATCHED,res,0);
  }
}

/* --- CD/MD/RD subparser --- */
static void parse_dircommand(void) {
  clean_cmdbuffer();

  switch (command_buffer[0]) {
  case 'M':
    parse_mkdir();
    break;

  case 'C':
    parse_chdir();
    break;

  case 'R':
    parse_rmdir();
    break;

  default:
    set_error(ERROR_SYNTAX_UNKNOWN);
    break;
  }
}


/* ------------ */
/*  B commands  */
/* ------------ */
static void parse_block(void) {
  uint8_t  *str;
  buffer_t *buf;
  uint8_t  params[4];
  int8_t   pcount;

  clean_cmdbuffer();

  str = ustrchr(command_buffer, '-');
  if (!str) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }

  memset(params,0,sizeof(params));
  pcount = parse_blockparam(params);
  if (pcount < 0)
    return;

  str++;
  switch (*str) {
  case 'R':
  case 'W':
    /* Block-Read  - CD56 */
    /* Block-Write - CD73 */
    buf = find_buffer(params[0]);
    if (!buf) {
      set_error(ERROR_NO_CHANNEL);
      return;
    }

    if (*str == 'R') {
      read_sector(buf, buf->pvt.buffer.part, params[2], params[3]);
      if (command_buffer[0] == 'B') {
        buf->position = 1;
        buf->lastused = buf->data[0];
      } else {
        buf->position = 0;
        buf->lastused = 255;
      }
    } else {
      if (command_buffer[0] == 'B')
        buf->data[0] = buf->position-1; // FIXME: Untested, verify!
      write_sector(buf, buf->pvt.buffer.part, params[2], params[3]);
    }
    break;

  case 'P':
    /* Buffer-Position - CDBD */
    buf = find_buffer(params[0]);
    if (!buf) {
      set_error(ERROR_NO_CHANNEL);
      return;
    }
    if (buf->pvt.buffer.size != 1) {
      /* Extended position for large buffers */
      uint8_t count = params[2];

      /* Walk the chain, wrap whenever necessary */
      buf->secondary = BUFFER_SEC_CHAIN - params[0];
      buf = buf->pvt.buffer.first;
      while (count--) {
        if (buf->pvt.buffer.next != NULL)
          buf = buf->pvt.buffer.next;
        else
          buf = buf->pvt.buffer.first;
      }
      buf->secondary = params[0];
      buf->mustflush = 0;
    }
    buf->position = params[1];
    break;

  default:
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }
}


/* ---------- */
/*  C - Copy  */
/* ---------- */
static void parse_copy(void) {
  path_t srcpath,dstpath;
  uint8_t *srcname,*dstname,*tmp,*tok,*srcend;
  uint8_t savedtype;
  int8_t res;
  buffer_t *srcbuf,*dstbuf;
  cbmdirent_t dent;
#ifdef CONFIG_CVT
  uint8_t openflags = 0;
  uint8_t srcflags;
  uint8_t nameofs = 1;
#endif
  uint8_t err;
#ifndef CONFIG_NO_FAST_COPY
  uint8_t whole = 0;
#endif

  clean_cmdbuffer();

#ifdef CONFIG_CVT
  /* CCVT:new=old copies as a CVT. A real drive only looks at the first     */
  /* letter of the command and takes it for a normal copy. The letters are  */
  /* skipped, what follows is the path spec (partition, path, colon, name), */
  /* which is not necessarily a colon right away: CCVT1/SUB/:new=old       */
  if (command_buffer[1] == 'C' && command_buffer[2] == 'V' &&
      command_buffer[3] == 'T') {
    openflags = OPENFLAG_CVT;
    nameofs = 4;
  }

  /* A record selected with P on channel 15 is copied as a normal file: */
  /* it goes to the first source only. CCVT copies whole files, there   */
  /* the selection is dropped.                                          */
  srcflags = openflags;
  if (!openflags && record_select != RECSEL_NONE)
    srcflags = OPENFLAG_RECORD | record_select;
  record_select = RECSEL_NONE;
#endif

  /* Find the = */
  srcname = ustrchr(command_buffer,'=');
  if (srcname == NULL) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
  *srcname++ = 0;

#ifdef CONFIG_CVT
  /* The streams of two CVTs can't be joined */
  if (openflags && ustrchr(srcname, ',') != NULL) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }

  /* Parse the destination name */
  if (parse_path(command_buffer+nameofs, &dstpath, &dstname, 0))
    return;
#else
  /* Parse the destination name */
  if (parse_path(command_buffer+1, &dstpath, &dstname, 0))
    return;
#endif

  if (ustrlen(dstname) == 0) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  /* Check for invalid characters in the destination name */
  if (check_invalid_name(dstname)) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }

  /* Check if the destination file exists */
  res = first_match(&dstpath, dstname, FLAG_HIDDEN, &dent);
  if (res == 0) {
    set_error(ERROR_FILE_EXISTS);
    return;
  }

  if (res > 0)
    return;

  set_error(ERROR_OK);

  /* All sources must exist before the destination is created */
  res = 0;
  srcend = srcname + ustrlen(srcname);
  tok = ustr1tok(srcname,',',&tmp);
  while (tok != NULL) {
    if (parse_path(tok, &srcpath, &tok, 0) ||
        first_match(&srcpath, tok, FLAG_HIDDEN, &dent) != 0) {
      res = 1;
      break;
    }
    tok = ustr1tok(NULL,',',&tmp);
  }

  /* ustr1tok replaced the commas */
  for (tok = srcname; tok < srcend; tok++)
    if (*tok == 0)
      *tok = ',';

  if (res)
    return;

  srcbuf = alloc_buffer();
  dstbuf = alloc_buffer();
  if (srcbuf == NULL || dstbuf == NULL)
    return;

  savedtype = 0;
  srcname = ustr1tok(srcname,',',&tmp);
  while (srcname != NULL) {
    /* Parse the source path */
    if (parse_path(srcname, &srcpath, &srcname, 0))
      goto cleanup;

    /* Open the current source file */
    res = first_match(&srcpath, srcname, FLAG_HIDDEN, &dent);
    if (res != 0)
      goto cleanup;

    /* Note: A 1541 can't copy REL files. We try to do better. */
#ifdef CONFIG_CVT
    /* (A CVT stream has the REL file in it, no need for that.) */
    if (!srcflags && (dent.typeflags & TYPE_MASK) == TYPE_REL) {
#else
    if ((dent.typeflags & TYPE_MASK) == TYPE_REL) {
#endif
      if (savedtype != 0 && savedtype != TYPE_REL) {
        set_error(ERROR_FILE_TYPE_MISMATCH);
        goto cleanup;
      }
      open_rel(&srcpath, &dent, srcbuf, 0, 1);
    } else {
      if (savedtype != 0 && savedtype == TYPE_REL) {
        set_error(ERROR_FILE_TYPE_MISMATCH);
        goto cleanup;
      }
#ifdef CONFIG_CVT
      open_read(&srcpath, &dent, srcbuf, srcflags);
#  ifndef CONFIG_NO_FAST_COPY
      whole = !srcflags;         /* not a record or a CVT stream */
#  endif
      srcflags = openflags;      /* a selected record: first source only */
#else
      open_read(&srcpath, &dent, srcbuf, 0);
#  ifndef CONFIG_NO_FAST_COPY
      whole = 1;
#  endif
#endif
    }

    if (current_error != 0)
      goto cleanup;

    /* Open the destination file (first source only) */
    if (savedtype == 0) {
#ifdef CONFIG_CVT
      savedtype = openflags ? TYPE_CVT : dent.typeflags & TYPE_MASK;
#else
      savedtype = dent.typeflags & TYPE_MASK;
#endif
      memset(&dent, 0, sizeof(dent));
      ustrncpy(dent.name, dstname, CBM_NAME_LENGTH);
      if (savedtype == TYPE_REL)
        open_rel(&dstpath, &dent, dstbuf, srcbuf->recordlen, 1);
      else
        open_write(&dstpath, &dent, savedtype, dstbuf, 0);

      if (current_error != 0) {
        goto cleanup;
      }

#ifdef CONFIG_CVT
      /* The first block of a CVT stream is the signature block. With the   */
      /* names inside (XEC-) the copy gets its own name there; with XEC+    */
      /* the names are the ones of the files and the stream stays as it is. */
      if (openflags && !(globalflags2 & CVT_FSNAME)) {
        memset(srcbuf->data + 2 + CVT_NAME_OFFSET, 0xa0, CBM_NAME_LENGTH);
        memcpy(srcbuf->data + 2 + CVT_NAME_OFFSET, dent.name, ustrlen(dent.name));
      }
#endif
    }

#ifndef CONFIG_NO_FAST_COPY
    /* FAT to FAT: the rest in whole sectors, see fat_copy_fast */
    if (!whole || (res = fat_copy_fast(srcbuf, dstbuf)) == 2)
#endif
    while (1) {
      uint8_t tocopy;

      if (savedtype == TYPE_REL)
        tocopy = srcbuf->recordlen;
      else
        tocopy = 256-dstbuf->position;

      if (tocopy > (srcbuf->lastused - srcbuf->position+1))
        tocopy = srcbuf->lastused - srcbuf->position + 1;

      if (tocopy > 256-dstbuf->position)
        tocopy = 256-dstbuf->position;

      memcpy(dstbuf->data + dstbuf->position,
             srcbuf->data + srcbuf->position,
             tocopy);
      mark_buffer_dirty(dstbuf);
      srcbuf->position += tocopy-1;  /* add 1 less, simplifies the test later */
      dstbuf->position += tocopy;
      dstbuf->lastused  = dstbuf->position-1;

      /* End if we just copied the last data block */
      if (srcbuf->sendeoi && srcbuf->position == srcbuf->lastused)
        break;

      /* Refill the buffers if required */
      if (srcbuf->recordlen || srcbuf->position++ == srcbuf->lastused)
        if (srcbuf->refill(srcbuf))
          goto cleanup;

      if (dstbuf->recordlen || dstbuf->position == 0)
        if (dstbuf->refill(dstbuf))
          goto cleanup;
    }
#ifndef CONFIG_NO_FAST_COPY
    if (res == 1)
      goto cleanup;
#endif

    /* Close current source file */
    /* Free and reallocate the buffer. This is required because most of the  */
    /* file_open code assumes that it will get a "pristine" buffer with      */
    /* 0 is most of the fields. Allocation cannot fail at this point because */
    /* there is at least one free buffer.                                    */
    cleanup_and_free_buffer(srcbuf);
    srcbuf = alloc_buffer();

    /* Next file */
    srcname = ustr1tok(NULL,',',&tmp);
  }

  cleanup:
  /* Closing a file reports "OK", which must not hide what went wrong */
  err = current_error;

  /* Close the buffers */
  srcbuf->cleanup(srcbuf);
  cleanup_and_free_buffer(dstbuf);

  if (err != 0 && current_error == 0)
    set_error(err);
}


#ifdef CONFIG_CMD_DUPLICATE
/* --------------- */
/*  D - Duplicate  */
/* --------------- */
/* D<dst>=<src> as on the CBM dual drives, with the drive numbers of */
/* the device: copies the image on drive src onto the one on dst.    */
/* Both must be images of the same type and size.                    */
static void parse_duplicate(void) {
  uint8_t *str = command_buffer + 1;
  uint8_t dst, src;

  clean_cmdbuffer();
  dst = parse_partition(&str);
  if (*str++ != '=') {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
  src = parse_partition(&str);
  if (*str) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
  if (dst >= max_part || src >= max_part) {
    set_error(ERROR_DRIVE_NOT_READY);
    return;
  }
  if (dst == src) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }
  if (partition[dst].fop != &d64ops || partition[src].fop != &d64ops ||
      ((partition[dst].imagetype ^ partition[src].imagetype) & D64_TYPE_MASK) ||
      image_size(dst) != image_size(src)) {
    set_error(ERROR_FILE_TYPE_MISMATCH);
    return;
  }
  if (partition[dst].imagetype & D64_IS_READONLY) {
    set_error(ERROR_WRITE_PROTECT);
    return;
  }

  /* like I: the open files of the device are closed */
  free_multiple_buffers(FMB_DEV_USER_CLEAN);

  set_busy_led(1);
  d64_duplicate(dst, src);
  update_leds();
}
#endif


/* ----------------------- */
/*  CP - Change Partition  */
/* ----------------------- */
static void parse_changepart(void) {
  uint8_t *str;
  uint8_t part;

#ifdef CONFIG_MULTIDRIVE
  /* CBM DOS 2 drives have no partitions to change */
  if (md_active && md_dev[md_cur].dual) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
#endif

  if (command_buffer[1] == 'P') {
    clean_cmdbuffer();
    str  = command_buffer + 2;
    part = parse_partition(&str);
  } else {
    /* Shift-P - binary version */
    part = md_number_part(command_buffer[2]);
  }

  if(part>=max_part) {
    set_error_ts(ERROR_PARTITION_ILLEGAL,part+1,0);
    return;
  }

  current_part = part;
  if ((globalflags & AUTOSWAP_ACTIVE) && change_own_list())
    set_changelist(NULL, NULLSTRING);

  display_current_part(current_part);

  set_error_ts(ERROR_PARTITION_SELECTED, md_part_number(part), 0);
}


/* ------------ */
/*  D commands  */
/* ------------ */
static void parse_direct(void) {
  buffer_t *buf;
  uint8_t drive;
  uint32_t sector;
  DRESULT res;

  /* This also guards against attempts to use the old Duplicate command. */
  /* Its syntax is D1=0, so buffer[2] would never have a value that is   */
  /* a valid secondary address.                                          */
  buf = find_buffer(command_buffer[2]);
  if (!buf) {
    set_error(ERROR_NO_CHANNEL);
    return;
  }

  if (buf->pvt.buffer.size > 1) {
    uint8_t oldsec = buf->secondary;
    buf->secondary = BUFFER_SEC_CHAIN - oldsec;
    buf = buf->pvt.buffer.first;
    buf->secondary = oldsec;
  }

  buf->position = 0;
  buf->lastused = 255;

  drive = command_buffer[3];
  sector = *((uint32_t *)(command_buffer+4));

  switch (command_buffer[1]) {
  case 'I':
    /* Get information */
    memset(buf->data,0,256);
    if (disk_getinfo(drive, command_buffer[4], buf->data) != RES_OK) {
      set_error(ERROR_DRIVE_NOT_READY);
      return;
    }
    break;

  case 'R':
    /* Read sector */
    if (buf->pvt.buffer.size < 2) { // FIXME: Assumes 512-byte sectors
      set_error(ERROR_BUFFER_TOO_SMALL);
      return;
    }
    res = disk_read(drive, buf->data, sector, 1);
    switch (res) {
    case RES_OK:
      return;

    case RES_ERROR:
      set_error(ERROR_READ_NOHEADER); // Any random READ ERROR
      return;

    case RES_PARERR:
    case RES_NOTRDY:
    default:
      set_error_ts(ERROR_DRIVE_NOT_READY,res,0);
      return;
    }

  case 'W':
    /* Write sector */
    if (buf->pvt.buffer.size < 2) { // FIXME: Assumes 512-byte sectors
      set_error(ERROR_BUFFER_TOO_SMALL);
      return;
    }
    res = disk_write(drive, buf->data, sector, 1);
    switch(res) {
    case RES_OK:
      return;

    case RES_WRPRT:
      set_error(ERROR_WRITE_PROTECT);
      return;

    case RES_ERROR:
      set_error(ERROR_WRITE_VERIFY);
      return;

    case RES_NOTRDY:
    case RES_PARERR:
    default:
      set_error_ts(ERROR_DRIVE_NOT_READY,res,0);
      return;
    }

  default:
    set_error(ERROR_SYNTAX_UNABLE);
    break;
  }
}


/* -------------------------- */
/*  G-P - Get Partition info  */
/* -------------------------- */
static void parse_getpartition(void) {
  uint8_t *ptr;
  uint8_t part;

  if (command_length < 3) /* FIXME: should this set an error? */
    return;

  if (command_buffer[1] != '-' || command_buffer[2] != 'P') {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }

  if (command_length == 3 || command_buffer[3] == 0xff)
    part = md_part_number(current_part);
  else
    part = command_buffer[3];

  buffers[ERRORBUFFER_IDX].position = 0;
  buffers[ERRORBUFFER_IDX].lastused = 30;

  memset(error_buffer,0,30);
  error_buffer[30] = 13;
  ptr = error_buffer;

  if (part == 0) {
    /* System partition - return static info */
    memcpy_P(ptr, system_partition_info, sizeof(system_partition_info));
    return;
  }

  part = md_number_part(part);
  if (part >= max_part) {
    /* Nonexisting partition - return empty answer */
    ptr[30] = 13;
    return;
  }

  /* Create partition info */
  if (partition[part].fop == &d64ops) {
    /* Use type of mounted image as partition type */
    *ptr++ = partition[part].imagetype & D64_TYPE_MASK;
  } else {
    /* Use native for anything else */
    *ptr++ = 1;
  }
  *ptr++ = 0xe2; // 1.6MB disk - "reserved" for HD

  *ptr++ = md_part_number(part);

  /* Read partition label */
  memset(ptr, 0xa0, 16);
  if (disk_label(part, ops_scratch)) {
    return;
  }

  uint8_t *inptr  = ops_scratch;
  uint8_t *outptr = ptr;
  while (*inptr)
    *outptr++ = *inptr++;

  ptr += 16;
  *ptr++ = (partition[part].fatfs->fatbase >> 16) & 0xff;
  *ptr++ = (partition[part].fatfs->fatbase >>  8) & 0xff;
  *ptr++ = (partition[part].fatfs->fatbase      ) & 0xff;
  ptr += 5; // reserved bytes

  uint32_t size;

  if (partition[part].fop == &d64ops) {
    /* return the size of the disk image, rounded up */
    size = (image_size(part) + 511) / 512;

  } else {
    /* return the size of the FAT partition */
    size = (partition[part].fatfs->n_fatent - 1) * partition[part].fatfs->csize;
  }

  if (size > 0xffffff)
    size = 0xffffff;

  *ptr++ = (size >> 16) & 0xff;
  *ptr++ = (size >>  8) & 0xff;
  *ptr   = size & 0xff;
}


/* ---------------- */
/*  I - Initialize  */
/* ---------------- */
static void parse_initialize(void) {
  if (disk_state != DISK_OK)
    set_error_ts(ERROR_READ_NOSYNC,18,0);
  else
    free_multiple_buffers(FMB_DEV_USER_CLEAN);
}


/* ------------ */
/*  M commands  */
/* ------------ */

/* --- M-E --- */
static void handle_memexec(void) {
  uint16_t address;

  if (command_length < 5)
    return;

  address = command_buffer[3] + (command_buffer[4]<<8);
  run_loader(address);
}

#ifdef CONFIG_MD_IDENT
/* ------------------------------------------------------------------ */
/*  Drive identity (CONFIG_MD_IDENT)                                  */
/* ------------------------------------------------------------------ */
/* Which drive sd2iec claims to be when it is detected with M-R: a    */
/* key (1541, 1571, 1581, FD4K, VFAT) and whether the sd2iec          */
/* detection ("00," for an address that isn't emulated) is visible.   */
/*                                                                    */
/* Automatic, from the image of the current partition: D64/D71/D81    */
/* are 1541/1571/1581 with the rom file of their key, everything else */
/* (FAT, DNP, D80/D82, ...) is VFAT, which is the behaviour without   */
/* CONFIG_MD_IDENT. With CONFIG_MULTIDRIVE, an image that is the      */
/* locked root of its drive or a partition of a container (it can't   */
/* be changed, the device is that drive) is the drive itself, without */
/* sd2iec detection: D64/D71/D81 -> 1541/1571/1581, DNP or a device   */
/* with more than one drive -> FD4K.                                  */
/* XR=<key>[!] forces an identity ("!": no sd2iec detection, FD4K     */
/* never has one), XR=AUTO goes back to automatic. With               */
/* CONFIG_MULTIDRIVE this is per device, also as "<address>:XR = key" */
/* in DRIVES.CFG.                                                     */
/*                                                                    */
/* Without detection, addresses that aren't emulated return zeros.    */
/* Every key but VFAT also returns the fixed bytes of its drive       */
/* (version string, "CMD FD"), ahead of a rom file.                   */

#define ROM_KEYMASK 0x07
#define ROM_FORCED  0x40   /* set by XR=                         */
#define ROM_HIDDEN  0x80   /* sd2iec detection is not visible    */

static const PROGMEM uint8_t rom_keys[ROM_KEYS][4] = {
  { '1','5','4','1' }, { '1','5','7','1' }, { '1','5','8','1' },
  { 'F','D','4','K' }, { 'V','F','A','T' }
};

/* Fixed identity bytes: where the drive's ROM has them */
typedef struct {
  uint8_t  key;
  uint16_t address;
  uint8_t  len;
  uint8_t  data[6];
} ident_bytes_t;

static const PROGMEM ident_bytes_t ident_bytes[] = {
  /* "CBM DOS V2.6 1541", MegaPatch searches $E580-$E67F for "15xx" */
  { ROM_1541, 0xe5c4, 4, { '1','5','4',0xb1 } },
  { ROM_1571, 0xe5c4, 4, { '1','5','7',0xb1 } },
  /* "CBM DOS V10 1581", MegaPatch searches $A6C0-$A7BF for "15xx"  */
  { ROM_1581, 0xa6e7, 4, { '1','5','8',0xb1 } },
  /* MegaPatch: "CMD" at $FEA0, the type at $FEA4                   */
  { ROM_FD4K, 0xfea0, 6, { 'C','M','D',' ','F','D' } },
  /* TopDesk: the model at $FEF0, it picks the drive icon by it      */
  { ROM_FD4K, 0xfef0, 4, { '4','0','0','0' } },
};

static uint8_t romsel_single;  /* XR= while no DRIVES.CFG is active, 0 = automatic */

static uint8_t *romsel_ptr(void) {
#ifdef CONFIG_MULTIDRIVE
  return md_active ? &md_dev[md_cur].romsel : &romsel_single;
#else
  return &romsel_single;
#endif
}

static uint8_t *rom_name(uint8_t key) {
  return key == ROM_VFAT ? rom_filename : rom_names[key];
}

/* Key of the 4 characters at str, ROM_KEYS if there is none */
static uint8_t rom_key(const uint8_t *str) {
  uint8_t key;

  for (key = 0; key < ROM_KEYS; key++)
    if (!memcmp_P(str, rom_keys[key], 4))
      break;
  return key;
}

/**
 * ident_parse - parse an identity as written after XR=
 * @str: the identity, "1541", "1581!", "FD4K", "VFAT!", "AUTO", ...
 * @len: its length
 *
 * Returns the value for romsel (0 for AUTO), 0xff if it is no valid
 * identity. Also used for the XR lines of DRIVES.CFG.
 */
uint8_t ident_parse(const uint8_t *str, uint8_t len) {
  uint8_t key, sel;

  if (len == 4 && !memcmp_P(str, PSTR("AUTO"), 4))
    return 0;
  if (len < 4 || len > 5 || (key = rom_key(str)) >= ROM_KEYS)
    return 0xff;
  sel = ROM_FORCED | key;
  if (len == 5) {
    if (str[4] != '!')
      return 0xff;
    sel |= ROM_HIDDEN;
  }
  if (key == ROM_FD4K)
    sel |= ROM_HIDDEN;
  return sel;
}

#ifdef CONFIG_MULTIDRIVE
/* Non-zero if the current device has more than one drive */
static uint8_t ident_choice(void) {
  uint8_t i, n = 0;

  if (!md_active)
    return 0;
  for (i = 0; i < md_slots; i++)
    if (md_slot_dev[i] == md_cur)
      n++;
  return n > 1;
}
#endif

/* Identity of the current partition: key, ROM_FORCED, ROM_HIDDEN */
static uint8_t ident_current(void) {
  uint8_t sel = *romsel_ptr();
  uint8_t key;

  if (sel)
    return sel;

  if (partition[current_part].fop != &d64ops)
    return ROM_VFAT;

  switch (partition[current_part].imagetype & D64_TYPE_MASK) {
  case D64_TYPE_D41: key = ROM_1541; break;
  case D64_TYPE_D71: key = ROM_1571; break;
  case D64_TYPE_D81: key = ROM_1581; break;
  case D64_TYPE_DNP: key = ROM_FD4K; break;
  default:           return ROM_VFAT;
  }

  /* XRW+: by the image type only, however the image is mounted. What */
  /* the CMD drivers of Wheels handle (native, 1581) and a choice of  */
  /* partitions is a CMD FD, a D64/D71 the drive of the same name     */
  /* with SD2IEC detection, as Wheels can't use them on a CMD drive.  */
  if (globalflags2 & IDENT_WHEELS) {
    if (key == ROM_1581 || key == ROM_FD4K
#ifdef CONFIG_MULTIDRIVE
        || ident_choice()
#endif
       )
      return ROM_FD4K | ROM_HIDDEN;
    return key;
  }

#ifdef CONFIG_MULTIDRIVE
  /* the image is the drive: no sd2iec detection */
  if (md_root_locked(current_part) || md_ctr_drive(current_part)) {
    if (ident_choice())
      key = ROM_FD4K;
    return key | ROM_HIDDEN;
  }
#endif

  /* An image entered with CD, a DNP: the sd2iec native drivers of */
  /* GEOS are meant for it                                         */
  if (key == ROM_FD4K)
    return ROM_VFAT;

  return key;
}

/* XR: list the rom files that are set as "key:name", separated by */
/* spaces. An entry that does not fit completely is left out.       */
static void list_xr(void) {
  uint8_t *msg = error_buffer + 3;
  uint8_t *end = error_buffer + sizeof(error_buffer) - 7; /* ",00,00" CR */
  uint8_t key, len, *name;

  set_error(ERROR_OK);
  error_buffer[0] = '0';
  error_buffer[1] = '0' + ERROR_STATUS;
  error_buffer[2] = ',';

  for (key = 0; key < ROM_KEYS; key++) {
    name = rom_name(key);
    if (!name[0])
      continue;

    len = 5 + ustrlen(name) + (msg != error_buffer + 3);
    if (msg + len > end)
      continue;

    if (msg != error_buffer + 3)
      *msg++ = ' ';
    memcpy_P(msg, rom_keys[key], 4);
    msg[4] = ':';
    ustrcpy(msg + 5, name);
    msg += 5 + ustrlen(name);
  }

  memcpy_P(msg, PSTR(",00,00\r"), 7);
  buffers[ERRORBUFFER_IDX].lastused = msg + 6 - error_buffer;
  current_error = ERROR_STATUS;
}

/* XR (list), XR<key>:name, XR<key>: (clear), XRALL: (clear all), */
/* XR=<key>[!], XR=AUTO, XRW+/XRW- (automatic choice for Wheels)    */
static void parse_xr(void) {
  uint8_t key, sel;

  if (command_length == 4 && command_buffer[2] == 'W' &&
      (command_buffer[3] == '+' || command_buffer[3] == '-')) {
    if (command_buffer[3] == '+')
      globalflags2 |= IDENT_WHEELS;
    else
      globalflags2 &= (uint8_t)~IDENT_WHEELS;
    return;
  }

  if (command_length == 2) {
    list_xr();
    return;
  }

  if (command_length == 6 && !memcmp_P(command_buffer + 2, PSTR("ALL:"), 4)) {
    for (key = 0; key < ROM_KEYS; key++)
      rom_name(key)[0] = 0;
    return;
  }

  if (command_buffer[2] == '=') {
    sel = ident_parse(command_buffer + 3, command_length - 3);
    if (sel == 0xff)
      goto syntax;
    *romsel_ptr() = sel;
    return;
  }

  if (command_length >= 7 && command_buffer[6] == ':' &&
      (key = rom_key(command_buffer + 2)) < ROM_KEYS) {
    if (command_length > ROM_NAME_LENGTH + 7) {
      set_error(ERROR_SYNTAX_TOOLONG);
      return;
    }
    ustrcpy(rom_name(key), command_buffer + 7);
    return;
  }

 syntax:
  /* also XR:name, MegaPatch sends XR:DOS1581.BIN and ignores the error */
  set_error(ERROR_SYNTAX_UNKNOWN);
}

/* X status: R, "W" with XRW+, "=" if forced, the key, "!" if hidden */
/* (the names: XR)                                                    */
uint8_t *ident_status(uint8_t *msg) {
  uint8_t id  = ident_current();
  uint8_t key = id & ROM_KEYMASK;

  *msg++ = 'R';
  if (globalflags2 & IDENT_WHEELS)
    *msg++ = 'W';
  if (id & ROM_FORCED)
    *msg++ = '=';
  memcpy_P(msg, rom_keys[key], 4);
  msg += 4;
  if (id & ROM_HIDDEN)
    *msg++ = '!';
  return msg;
}

/* Read bytes of the rom file of a key into error_buffer, searched as */
/* without CONFIG_MD_IDENT: in the current directory, the root of the */
/* current partition, the root of the first partition. With           */
/* CONFIG_MULTIDRIVE only in the root of the first FAT volume: a      */
/* device can be an image, a locked directory or a container, the     */
/* rom files are one set for all of them. Returns non-zero if         */
/* successful.                                                        */
static uint8_t rom_read(uint8_t key, uint16_t address, uint8_t bytes) {
  uint8_t *name = rom_name(key);
  FRESULT  res;
  UINT     bytesread;

  if (!name[0])
    return 0;

#ifdef CONFIG_MULTIDRIVE
  {
    DWORD dir = fatvol[0].cdir;

    fatvol[0].cdir = 0;
    res = f_open(&fatvol[0], &romfile, name, FA_READ | FA_OPEN_EXISTING);
    fatvol[0].cdir = dir;
    if (res != FR_OK)
      return 0;
  }
#else
  partition[current_part].fatfs->cdir = partition[current_part].current_dir.fat;
  res = f_open(partition[current_part].fatfs, &romfile, name, FA_READ | FA_OPEN_EXISTING);
  if (res != FR_OK) {
    partition[current_part].fatfs->cdir = 0;
    res = f_open(partition[current_part].fatfs, &romfile, name, FA_READ | FA_OPEN_EXISTING);
    if (res != FR_OK) {
      partition[0].fatfs->cdir = 0;
      res = f_open(partition[0].fatfs, &romfile, name, FA_READ | FA_OPEN_EXISTING);
      if (res != FR_OK)
        return 0;
    }
  }
#endif

  address -= 0x8000;
  if (f_size(&romfile) < 32*1024U)
    /* Allow 16K 1541 roms */
    address &= 0x3fff;

  if ((f_size(&romfile) & 0x3fff) != 0)
    /* Skip header bytes */
    address += f_size(&romfile) & 0x3fff;

  if (f_lseek(&romfile, address) != FR_OK)
    return 0;

  /* Note: f_close isn't neccessary in FatFs for read-only files */
  return f_read(&romfile, error_buffer, bytes, &bytesread) == FR_OK &&
         bytesread == bytes;
}

/* --- M-R --- */
static void handle_memread(void) {
  uint16_t address, check;
  uint8_t  bytes, i, id, key, drive_type, magic_type;
  magic_value_t *p;

  if (command_length < 5)
    return;

  /* Read 1 Byte if no explicit length was provided */
  if (command_length == 5)
    command_buffer[5] = 1;

  /* Clamp maximum read length to buffer size - 1 */
  bytes = command_buffer[5];
  if (bytes >= sizeof(error_buffer))
    bytes = sizeof(error_buffer) - 1;

  address = command_buffer[3] + (command_buffer[4]<<8);

  id  = ident_current();
  key = id & ROM_KEYMASK;

  /* drive type of the image as before, for the fastloader magics */
  magic_type = DRIVE_1541;
  if (partition[current_part].fop == &d64ops) {
    switch ((partition[current_part].imagetype & D64_TYPE_MASK)) {
      case D64_TYPE_D71:
        magic_type = DRIVE_1571;
        break;
      case D64_TYPE_D81:
        magic_type = DRIVE_1581;
        break;
    }
  }

  if (address == 0x2a00 && command_buffer[5] <= 32) {
    /* CMD FD: partition types of partitions 0-31, the CMD codes */
    /* are the D64_TYPE_* 1-4, 0 for none or FAT                 */
    for (i = 0; i < bytes; i++) {
      uint8_t part = md_number_part(i);
      uint8_t type = 0;

      if (i && part < max_part && partition[part].fop == &d64ops) {
        type = partition[part].imagetype & D64_TYPE_MASK;
        if (type > D64_TYPE_D81)
          type = 0;
      }
      error_buffer[i] = type;
    }

  } else if (address == 0x2c68 && command_buffer[5] == 1) {
    /* CMD FD: number of the current partition */
    error_buffer[0] = md_part_number(current_part);

  } else {
    if (address < 0x8000 || !rom_read(key, address, bytes)) {
      /* no rom file */
      if (id & ROM_HIDDEN)
        memset(error_buffer, 0, bytes);

      /* Check some special addresses used for drive detection */
      switch (key) {
      case ROM_1541: drive_type = DRIVE_1541; break;
      case ROM_1571: drive_type = DRIVE_1571; break;
      case ROM_1581: drive_type = DRIVE_1581; break;
      case ROM_VFAT: drive_type = (id & ROM_HIDDEN) ? 0 : magic_type; break;
      default:       drive_type = 0; break;
      }

      p = (magic_value_t*) drive_magics;
      while ( (check = pgm_read_word(&p->address)) ) {
        if (check == address && (pgm_read_word(&p->drives) & drive_type) != 0) {
          error_buffer[0] = pgm_read_byte(p->val);
          error_buffer[1] = pgm_read_byte(p->val + 1);
          break;
        }
        p++;
      }
    }

    /* The fixed identity bytes of every key but VFAT, ahead of the */
    /* rom file: a D81 entered with CD is a 1581 for GEOS and Wheels */
    /* with or without a rom file                                    */
    if (key != ROM_VFAT) {
      const ident_bytes_t *ib = ident_bytes;

      for (i = 0; i < sizeof(ident_bytes)/sizeof(ident_bytes[0]); i++, ib++) {
        if (pgm_read_byte(&ib->key) != key)
          continue;

        uint16_t start = pgm_read_word(&ib->address);
        uint8_t  len   = pgm_read_byte(&ib->len);
        uint8_t  j;

        for (j = 0; j < len; j++) {
          uint16_t offset = (uint16_t)(start + j - address);
          if (offset < bytes)
            error_buffer[offset] = pgm_read_byte(&ib->data[j]);
        }
      }
    }
  }

  if (custom_magic.drives & magic_type && custom_magic.address == address) {
    /* A custom magic value has been set by a fastloader handler */
    error_buffer[0] = custom_magic.val[0];
    error_buffer[1] = custom_magic.val[1];
  }

  /* This might not work for all scenarios, but for now better be strict */
  custom_magic.drives = 0;

  buffers[ERRORBUFFER_IDX].data     = error_buffer;
  buffers[ERRORBUFFER_IDX].position = 0;
  buffers[ERRORBUFFER_IDX].lastused = bytes;
  error_buffer[bytes] = 13;
}
#else
/* --- M-R --- */
static void handle_memread(void) {
  FRESULT res;
  uint16_t address, check;
  uint8_t drive_type, bytes;
  magic_value_t *p;

  if (command_length < 5)
    return;

  /* Read 1 Byte if no explicit length was provided */
  if (command_length == 5)
    command_buffer[5] = 1;

  /* Clamp maximum read length to buffer size - 1 */
  bytes = command_buffer[5];
  if (bytes >= sizeof(error_buffer))
    bytes = sizeof(error_buffer) - 1;

  address = command_buffer[3] + (command_buffer[4]<<8);

  if (address >= 0x8000 && rom_filename[0] != 0) {
    /* Try to use the rom file as data source - look in the current dir first */
    partition[current_part].fatfs->cdir = partition[current_part].current_dir.fat;
    res = f_open(partition[current_part].fatfs, &romfile, rom_filename, FA_READ | FA_OPEN_EXISTING);

    if (res != FR_OK) {
      /* Not successful, try root dir */
      partition[current_part].fatfs->cdir = 0;
      res = f_open(partition[current_part].fatfs, &romfile, rom_filename, FA_READ | FA_OPEN_EXISTING);

      if (res != FR_OK) {
        /* Not successful, try root of drive 0 */
        partition[0].fatfs->cdir = 0;
        res = f_open(partition[0].fatfs, &romfile, rom_filename, FA_READ | FA_OPEN_EXISTING);

        if (res != FR_OK)
          /* No file available - use internal table */
          goto use_internal;
      }
    }

    /* One of the f_open calls was successful */
    address -= 0x8000;
    if (f_size(&romfile) < 32*1024U)
      /* Allow 16K 1541 roms */
      address &= 0x3fff;

    if ((f_size(&romfile) & 0x3fff) != 0)
      /* Skip header bytes */
      address += f_size(&romfile) & 0x3fff;

    res = f_lseek(&romfile, address);
    if (res != FR_OK)
      goto use_internal;

    UINT bytesread;
    res = f_read(&romfile, error_buffer, bytes, &bytesread);
    if (res != FR_OK || bytesread != bytes)
      goto use_internal;

    /* Note: f_close isn't neccessary in FatFs for read-only files */

  } else {
  use_internal:
    /* simulate drive depending on type of D64 image mounted, if any */
    drive_type = DRIVE_1541; /* default is 1541 */

    if (partition[current_part].fop == &d64ops) {
      switch ((partition[current_part].imagetype & D64_TYPE_MASK)) {
        case D64_TYPE_D71:
          drive_type = DRIVE_1571;
          break;
        case D64_TYPE_D81:
          drive_type = DRIVE_1581;
          break;
      }
    }

    if (custom_magic.drives & drive_type && custom_magic.address == address) {
      /* A custom magic value has been set by a fastloader handler */
      error_buffer[0] = custom_magic.val[0];
      error_buffer[1] = custom_magic.val[1];
    } else {
      /* Check some special addresses used for drive detection. */
      p = (magic_value_t*) drive_magics;
      while ( (check = pgm_read_word(&p->address)) ) {
        if (check == address && (pgm_read_word(&p->drives) & drive_type) != 0) {
          error_buffer[0] = pgm_read_byte(p->val);
          error_buffer[1] = pgm_read_byte(p->val + 1);
          break;
        }
        p++;
      }
    }

    /* This might not work for all scenarios, but for now better be strict */
    custom_magic.drives = 0;
  }

  buffers[ERRORBUFFER_IDX].data     = error_buffer;
  buffers[ERRORBUFFER_IDX].position = 0;
  buffers[ERRORBUFFER_IDX].lastused = bytes;
  error_buffer[bytes] = 13;
}
#endif

/* --- M-W --- */
/* helper function for copying to capture buffer, needed twice */
static void capture_fl_data(uint16_t address, uint8_t length) {
  uint8_t dataofs = capture_address - address;
  uint8_t bytes   = min(capture_remain, (uint16_t)length - dataofs);

  memcpy(capture_buffer->data + capture_offset,
         command_buffer + 6 + dataofs,
         bytes);

  capture_offset  += bytes;
  capture_address += bytes;
  capture_remain  -= bytes;

  /* everything done, clear pointer to disable */
  if (capture_remain == 0)
    capture_buffer = NULL;
}


#if defined(CONFIG_MD_IDENT) && defined(CONFIG_LOADER_GEOS)
/* Look up datacrc in the CRC table, on a match mark the loader as */
/* detected and set its RX/TX functions. Returns the loader type.   */
static uint8_t detect_loader(void) {
  const struct fastloader_crc_s *crcptr = fl_crc_table;
  uint8_t loader;

  while ( (loader = pgm_read_byte(&crcptr->loadertype)) != FL_NONE ) {
    if (datacrc == pgm_read_word(&crcptr->crc))
      break;

    crcptr++;
  }

  /* Set RX/TX function pointers */
  if (loader != FL_NONE) {
    detected_loader = loader;

#ifdef HAVE_RXTX_TABLE
    uint8_t index;

    index = pgm_read_word(&crcptr->rxtx);

    if (index != RXTX_NONE) {
      fast_get_byte  = (fastloader_rx_t)pgm_read_word(&(fl_rxtx_table[index].rxfunc));
      fast_send_byte = (fastloader_tx_t)pgm_read_word(&(fl_rxtx_table[index].txfunc));
    }
#endif
  }
  return loader;
}
#endif

static void handle_memwrite(void) {
  uint16_t address;
  uint8_t  i, length;

  if (command_length < 6)
    return;

  address = command_buffer[3] + (command_buffer[4]<<8);
  length  = command_buffer[5];

  if (address == 119) {
    /* Change device address, 1541 style */
#ifdef CONFIG_MULTIDRIVE
    if (md_active) {
      /* only the addressed device, until the next restart */
      if (md_set_address(command_buffer[6] & 0x1f))
        set_error(ERROR_SYNTAX_UNKNOWN);
      else
        display_address(command_buffer[6] & 0x1f);
      return;
    }
#endif
    device_address = command_buffer[6] & 0x1f;
    display_address(device_address);
    return;
  }

  if (address == 0x1c06 || address == 0x1c07 || address == 0x1802) {
    /* Ignored addresses:                                          */
    /* - VIA 2 timer (1c06, 1c07), determines IRQ frequency        */
    /* - VIA 1 DDRB, written by N0SD0S to fix Action Replay issues */
    return;
  }

  previous_loader = FL_NONE;

#ifdef CONFIG_LOADER_GMA
  /* The GMA86 loader patches track and sector of the file into its drive */
  /* code ($03b6, $03ba), so keep them and hide them from the CRC. The    */
  /* CRC of the five blocks before ($0300..$039f) tells it from others.   */
  if (address == 0x03a0 && length == 0x20 && command_length >= 6 + 0x20 &&
      datacrc == 0xfb02) {
    gma_track  = command_buffer[6 + 0x16];
    gma_sector = command_buffer[6 + 0x1a];
    command_buffer[6 + 0x16] = 0xff;
    command_buffer[6 + 0x1a] = 0xff;
  }
#endif

  for (i=0;i<command_buffer[5];i++) {
    datacrc = crc16_update(datacrc, command_buffer[i+6]);

#ifdef CONFIG_LOADER_GIJOE
    /* Identical code, but lots of different upload variations */
    if (datacrc == 0x38a2 && command_buffer[i+6] == 0x60)
      detected_loader = FL_GI_JOE;
#endif
  }

  /* Figure out the fastloader based on the current CRC */
#if defined(CONFIG_MD_IDENT) && defined(CONFIG_LOADER_GEOS)
  uint8_t loader = detect_loader();
#else
  const struct fastloader_crc_s *crcptr = fl_crc_table;
  uint8_t loader;

  while ( (loader = pgm_read_byte(&crcptr->loadertype)) != FL_NONE ) {
    if (datacrc == pgm_read_word(&crcptr->crc))
      break;

    crcptr++;
  }

  /* Set RX/TX function pointers */
  if (loader != FL_NONE) {
    detected_loader = loader;

#ifdef HAVE_RXTX_TABLE
    uint8_t index;

    index = pgm_read_word(&crcptr->rxtx);

    if (index != RXTX_NONE) {
      fast_get_byte  = (fastloader_rx_t)pgm_read_word(&(fl_rxtx_table[index].rxfunc));
      fast_send_byte = (fastloader_tx_t)pgm_read_word(&(fl_rxtx_table[index].txfunc));
    }
#endif
  }
#endif

  /* partially capture uploaded data */
  if (capture_buffer != NULL)
    capture_fl_data(address, length);

  /* check for partial capture start in this block */
  if (loader != FL_NONE && capture_buffer == NULL) {
    const struct fastloader_capture_s *capptr = fl_capture_table;
    uint8_t ltype;

    do {
      ltype = pgm_read_byte(&capptr->loadertype);
      if (ltype == loader) {
        capture_address = pgm_read_word(&capptr->startaddr);
        capture_remain  = pgm_read_byte(&capptr->length) + 1;
        capture_offset  = 0;

        capture_buffer  = alloc_system_buffer();
        if (!capture_buffer)
          break;

        stick_buffer(capture_buffer);
        capture_buffer->secondary = pgm_read_byte(&capptr->buffer_id);

        break;
      }
      capptr++;
    } while (ltype != FL_NONE);

    /* capture data from this block */
    if (ltype != FL_NONE)
      capture_fl_data(address, length);
  }

#ifdef CONFIG_CAPTURE_LOADERS
  dump_command();
#endif

  if (detected_loader == FL_NONE) {
    uart_puts_P(PSTR("M-W CRC result: "));
    uart_puthex(datacrc >> 8);
    uart_puthex(datacrc & 0xff);
    uart_putcrlf();
  }
}

/* --- M subparser --- */
static void parse_memory(void) {
  if (command_buffer[2] == 'W')
    handle_memwrite();
  else if (command_buffer[2] == 'E')
    handle_memexec();
  else if (command_buffer[2] == 'R')
    handle_memread();
  else
    set_error(ERROR_SYNTAX_UNKNOWN);
}

/* --------- */
/*  N - New  */
/* --------- */
static void parse_new(void) {
  uint8_t *name, *id;
  path_t  path;

  clean_cmdbuffer();

  if (!ustrchr(command_buffer, ':')) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }
  if (parse_path(command_buffer+1, &path, &name, 0))
    return;

  id = ustrchr(name, ',');
  if (id != NULL) {
    *id = 0;
    id++;
  }

  if (name[0] == '\0') {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  if (check_invalid_name(name)) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }

  format(&path, name, id);
}


#ifdef CONFIG_D64_VALIDATE
/* -------------- */
/*  V - Validate  */
/* -------------- */
/* V[drive][O][B][G-]: O keeps open files, B corrects the block counts, */
/* G- ignores GEOS (like S-JiffyDOS). On FAT there is nothing to do.    */
static void parse_validate(void) {
  uint8_t *str = command_buffer + 1;
  uint8_t part, flags = VALIDATE_GEOS;

  clean_cmdbuffer();
  part = parse_partition(&str);
  if (part >= max_part) {
    set_error(ERROR_DRIVE_NOT_READY);
    return;
  }

  for (; *str; str++) {
    switch (*str) {
    case 'O':
      flags |= VALIDATE_OPEN;
      break;
    case 'B':
      flags |= VALIDATE_BLOCKS;
      break;
    case 'G':
      if (str[1] != '-')
        goto syntax;
      str++;
      flags &= (uint8_t)~VALIDATE_GEOS;
      break;
    case ':':
    case ' ':
    case 13:
      break;
    default:
    syntax:
      set_error(ERROR_SYNTAX_UNKNOWN);
      return;
    }
  }

  if (partition[part].fop == &d64ops) {
    set_busy_led(1);
    d64_validate(part, flags);
    update_leds();
  }
}
#endif

/* -------------- */
/*  P - Position  */
/* -------------- */
static void parse_position(void) {
  buffer_t *buf;

#ifdef CONFIG_CVT
  /* The parameters are binary. The CR at the end is no parameter (the     */
  /* command is sent with CR, as on CMD drives), so missing parameters are */
  /* 0 after the cleanup. Unless the command would have no record/offset  */
  /* without it: then it was a parameter ("P" ch 13 sent with ;).        */
  if (command_length < 3)
    command_length = original_length;
#else
  command_length = original_length;
#endif
  clean_cmdbuffer();

#ifdef CONFIG_CVT
  /* P on the command channel: select a VLIR record for the next open     */
  /* (or copy). The command channel itself has nothing to position in.    */
  if (command_length >= 2 && (command_buffer[1] & 0x0f) == 15) {
    record_select = command_buffer[2];
    if (record_select >= 128 ||
        command_buffer[3] || command_buffer[4] || command_buffer[5]) {
      record_select = RECSEL_NONE;
      set_error(ERROR_SYNTAX_UNABLE);
    }
    return;
  }
#endif

  if(command_length < 2 || (buf = find_buffer(command_buffer[1] & 0x0f)) == NULL) {
    set_error(ERROR_NO_CHANNEL);
    return;
  }

  if (buf->seek == NULL) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }

  if (buf->recordlen) {
    /* REL file */
    uint16_t record;
    uint8_t  pos;
    record = 1;
    pos = 1;

    if (command_length > 1)
      record = command_buffer[2];
    if (command_length > 2)
      record |= command_buffer[3] << 8;
    if (command_length > 3)
      pos = command_buffer[4];

    if (pos > buf->recordlen) {
      set_error(ERROR_RECORD_OVERFLOW);
      return;
    }

    if (record)
      record--;

    if (pos)
      pos--;

    buf->seek(buf, record * (uint32_t)buf->recordlen, pos);
  } else {
    /* Non-REL seek uses a straight little-endian offset */
    union {
      uint32_t l;
      uint8_t  c[4];
    } offset;

    // smaller than memcpy
    /* WARNING: Endian-dependant */
    offset.c[0] = command_buffer[2];
    offset.c[1] = command_buffer[3];
    offset.c[2] = command_buffer[4];
    offset.c[3] = command_buffer[5];

    if (!buf->seek(buf, offset.l, 0))
      buf->random = 1; // set random flag if seek was successful
  }
}


/* ------------ */
/*  R - Rename  */
/* ------------ */
static void parse_rename(void) {
  path_t oldpath,newpath;
  uint8_t *oldname,*newname;
  cbmdirent_t dent;
  int8_t res;

  clean_cmdbuffer();

  /* Find the boundary between the names */
  oldname = ustrchr(command_buffer,'=');
  if (oldname == NULL) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
  *oldname++ = 0;

  /* Parse both names */
  if (parse_path(command_buffer+1, &newpath, &newname, 0))
    return;

  if (parse_path(oldname, &oldpath, &oldname, 0))
    return;

  /* Rename can't move files across directories */
  if (memcmp(&oldpath.dir, &newpath.dir, sizeof(newpath.dir))) {
    set_error(ERROR_FILE_NOT_FOUND);
    return;
  }

  /* Check for invalid characters in the new name */
  if (check_invalid_name(newname)) {
    /* This isn't correct for all cases, but for most. */
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }

  /* Don't allow an empty new name */
  /* The 1541 renames the file to "=" in this case, but I consider that a bug. */
  if (ustrlen(newname) == 0) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  /* Check if the new name already exists, FAT finds the old file if only the case changes */
  if (partition[newpath.part].fop != &fatops ||
#ifdef CONFIG_XE5
      file_extension_mode == 5 ||
#endif
      !names_differ_in_case(oldname, newname)) {
    res = first_match(&newpath, newname, FLAG_HIDDEN, &dent);
    if (res == 0) {
      set_error(ERROR_FILE_EXISTS);
      return;
    }

    if (res > 0)
      /* first_match generated an error other than File Not Found, abort */
      return;
  }

  /* Clear the FNF */
  set_error(ERROR_OK);

  /* Check if the old name exists */
  if (first_match(&oldpath, oldname, FLAG_HIDDEN, &dent))
    return;

  rename(&oldpath, &dent, newname);
}


/* ------------------------------------ */
/*  A, L, EH, EL, EU - File attributes  */
/* ------------------------------------ */

/* Change attribute flags of the first file matching the name in "in".  */
/* The flags in mask are set to attr, or inverted if toggle is nonzero. */
static void change_attrib(uint8_t *in, uint8_t mask, uint8_t attr, uint8_t toggle) {
  path_t path;
  uint8_t *name;
  cbmdirent_t dent;

  if (parse_path(in, &path, &name, 0))
    return;

  if (first_match(&path, name, FLAG_HIDDEN, &dent))
    return;

  if (toggle)
    attr = dent.typeflags ^ mask;

  set_attrib(&path, &dent, mask, attr);
}

/* Set (FLAG_RO) or clear (0) the read-only flag of all files in a comma */
/* separated list of patterns, a "$" locks resp. unlocks the image.      */
static void change_lock(uint8_t attr) {
  cbmdirent_t dent;
  int8_t  res;
  uint8_t *filename,*tmp,*name;
  path_t  path;

  clean_cmdbuffer();

  filename = ustr1tok(command_buffer+2,',',&tmp);

  set_dirty_led(1);
  /* Loop over all file names */
  while (filename != NULL) {
    if (parse_path(filename, &path, &name, 0))
      return;

    if (name[0] == '$' && name[1] == 0) {
      set_attrib(&path, NULL, FLAG_RO, attr);
    } else {
      if (opendir(&matchdh, &path))
        return;

      while (1) {
        res = next_match(&matchdh, name, NULL, NULL, FLAG_HIDDEN, &dent);
        if (res < 0)
          break;
        if (res > 0)
          return;

        /* Skip directories */
        if ((dent.typeflags & TYPE_MASK) == TYPE_DIR)
          continue;

        set_attrib(&path, &dent, FLAG_RO, attr);
        if (current_error != ERROR_OK)
          return;
      }
    }

    if (current_error != ERROR_OK)
      return;

    filename = ustr1tok(NULL,',',&tmp);
  }
}

static void parse_attr(void) {
  uint8_t *name, *p;
  uint8_t attr = 0;

  clean_cmdbuffer();

  /* Find the boundary between the attributes and the name */
  name = ustrchr(command_buffer, '=');
  if (command_buffer[1] != ':' || name == NULL) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
  *name++ = 0;

  for (p = command_buffer+2; *p; p++) {
    if (*p == 'H')
      attr |= FLAG_HIDDEN;
    else if (*p == 'R')
      attr |= FLAG_RO;
    else {
      set_error(ERROR_SYNTAX_UNKNOWN);
      return;
    }
  }

  change_attrib(name, FLAG_HIDDEN | FLAG_RO, attr, 0);
}

/* Change the header name and id of a disk, "in" points at the path or colon */
static void parse_set_header(uint8_t *in) {
  path_t path;
  uint8_t *name, *id;

  clean_cmdbuffer();

  if (!ustrchr(in, ':')) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  if (parse_path(in, &path, &name, 0))
    return;

  id = ustrchr(name, ',');
  if (id != NULL) {
    *id = 0;
    id++;
  }

  if (name[0] == '\0') {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  if (ustrlen(name) > CBM_NAME_LENGTH) {
    set_error(ERROR_SYNTAX_TOOLONG);
    return;
  }

  if (id != NULL && ustrlen(id) != 2) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }

  set_headername(&path, name, id);
}

/* ------------ */
/*  E commands  */
/* ------------ */
static void parse_changetype(void);
static void parse_convert(void);

#ifdef CONFIG_EINFO
/* --------------------------------------------- */
/*  E? - what a file is (FAT: its physical form) */
/* --------------------------------------------- */
static void parse_einfo(void) {
  path_t      path;
  uint8_t    *name, err;
  cbmdirent_t dent;
  buffer_t   *buf;

  if (parse_path(command_buffer+2, &path, &name, 0))
    return;

  if (ustrlen(name) == 0) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  if (first_match(&path, name, FLAG_HIDDEN, &dent))
    return;
  set_error(ERROR_OK);

  buf = alloc_system_buffer();
  if (buf == NULL)
    return;

  if (partition[path.part].fop == &fatops)
    err = fat_describe(&path, &dent, name, buf->data);
  else if (partition[path.part].fop == &d64ops)
    err = d64_describe(&path, &dent, buf->data);
  else {
    set_error(ERROR_SYNTAX_UNABLE);
    err = 1;
  }

  if (!err)
    set_error_text(81, buf->data);
  free_buffer(buf);
}
#endif

static void parse_ecommand(void) {
  uint8_t *str;

  clean_cmdbuffer();

  switch (command_buffer[1]) {
#ifdef CONFIG_EINFO
  case '?':
    parse_einfo();
    break;

#endif
  case 'T':
    parse_changetype();
    break;

  case 'C':
    parse_convert();
    break;

  case 'H':
    /* Header change with a colon right after the partition, hide otherwise */
    str = command_buffer+2;
    parse_partition(&str);
    if (*str == ':')
      parse_set_header(command_buffer+2);
    else
      change_attrib(command_buffer+2, FLAG_HIDDEN, 0, 1);
    break;

  case 'L':
    change_lock(FLAG_RO);
    break;

  case 'U':
    change_lock(0);
    break;

  default:
    set_error(ERROR_SYNTAX_UNKNOWN);
    break;
  }
}


/* ------------- */
/*  S - Scratch  */
/* ------------- */
static void parse_scratch(void) {
  cbmdirent_t dent;
  int8_t  res;
  uint8_t count,cnt;
  uint8_t *filename,*tmp,*name;
  path_t  path;

  clean_cmdbuffer();

  filename = ustr1tok(command_buffer+1,',',&tmp);

  set_dirty_led(1);
  count = 0;
  /* Loop over all file names */
  while (filename != NULL) {
    if (parse_path(filename, &path, &name, 0))
      return;

    if (opendir(&matchdh, &path))
      return;

    while (1) {
      res = next_match(&matchdh, name, NULL, NULL, FLAG_HIDDEN, &dent);
      if (res < 0)
        break;
      if (res > 0)
        return;

      /* Skip directories */
      if ((dent.typeflags & TYPE_MASK) == TYPE_DIR)
        continue;
      cnt = file_delete(&path, &dent);
      if (cnt != 255)
        count += cnt;
      else
        return;
    }

    filename = ustr1tok(NULL,',',&tmp);
  }

  set_error_ts(ERROR_SCRATCHED,count,0);
}


#ifdef HAVE_RTC
/* ------------------ */
/*  T - Time commands */
/* ------------------ */

/* --- T-R --- */
static void parse_timeread(void) {
  struct tm time;
  uint8_t *ptr = error_buffer;
  uint8_t hour;

  if (rtc_state != RTC_OK) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }

  read_rtc(&time);
  hour = time.tm_hour % 12;
  if (hour == 0) hour = 12;

  switch (command_buffer[3]) {
  case 'A': /* ASCII format */
    buffers[ERRORBUFFER_IDX].lastused = 25;
    memcpy_P(error_buffer+4, asciitime_skel, sizeof(asciitime_skel));
    memcpy_P(error_buffer, downames + 4*time.tm_wday, 4);
    appendnumber(error_buffer+5, time.tm_mon+1);
    appendnumber(error_buffer+8, time.tm_mday);
    appendnumber(error_buffer+11, time.tm_year % 100);
    appendnumber(error_buffer+14, hour);
    appendnumber(error_buffer+17, time.tm_min);
    appendnumber(error_buffer+20, time.tm_sec);
    if (time.tm_hour < 12)
      error_buffer[23] = 'A';
    else
      error_buffer[23] = 'P';
    break;

  case 'B': /* BCD format */
    buffers[ERRORBUFFER_IDX].lastused = 8;
    *ptr++ = time.tm_wday;
    *ptr++ = int2bcd(time.tm_year % 100);
    *ptr++ = int2bcd(time.tm_mon+1);
    *ptr++ = int2bcd(time.tm_mday);
    *ptr++ = int2bcd(hour);
    *ptr++ = int2bcd(time.tm_min);
    *ptr++ = int2bcd(time.tm_sec);
    *ptr++ = (time.tm_hour >= 12);
    *ptr   = 13;
    break;

  case 'D': /* Decimal format */
    buffers[ERRORBUFFER_IDX].lastused = 8;
    *ptr++ = time.tm_wday;
    *ptr++ = time.tm_year;
    *ptr++ = time.tm_mon+1;
    *ptr++ = time.tm_mday;
    *ptr++ = hour;
    *ptr++ = time.tm_min;
    *ptr++ = time.tm_sec;
    *ptr++ = (time.tm_hour >= 12);
    *ptr   = 13;
    break;

  case 'I': /* ISO 8601 format plus DOW */
    buffers[ERRORBUFFER_IDX].lastused = 23;
    ptr = appendnumber(ptr, 19 + (time.tm_year / 100));
    ptr = appendnumber(ptr, time.tm_year % 100);
    *ptr++ = '-';
    ptr = appendnumber(ptr, time.tm_mon + 1);
    *ptr++ = '-';
    ptr = appendnumber(ptr, time.tm_mday);
    *ptr++ = 'T';
    ptr = appendnumber(ptr, time.tm_hour);
    *ptr++ = ':';
    ptr = appendnumber(ptr, time.tm_min);
    *ptr++ = ':';
    ptr = appendnumber(ptr, time.tm_sec);
    *ptr   = ' ';
    memcpy_P(error_buffer + 20, downames + 4*time.tm_wday, 3);
    error_buffer[23] = 13;
    break;

  default: /* Unknown format */
    set_error(ERROR_SYNTAX_UNKNOWN);
    break;
  }
}

/* --- T-W --- */
static void parse_timewrite(void) {

  /* day of week calculation by M. Keith and T. Craver via */
  /* https://en.wikipedia.org/wiki/Determination_of_the_day_of_the_week */
  uint8_t day_of_week(uint16_t y, uint16_t m, uint16_t d) {
    y += 1900;
    return (d+=m<3?y--:y-2,23*m/9+d+4+y/4-y/100+y/400)%7;
  }

  struct tm time;
  uint8_t i, *ptr;

  switch (command_buffer[3]) {
  case 'A': /* ASCII format */
    if (command_length < 27) { // Allow dropping the AM/PM marker for 24h format
      set_error(ERROR_SYNTAX_UNABLE);
      return;
    }
    for (i=0;i<7;i++) {
      if (memcmp_P(command_buffer+4, downames + 4*i, 2) == 0) // only need to compare 2
        break;
    }
    if (i == 7) {
      set_error(ERROR_SYNTAX_UNABLE);
      return;
    }
    time.tm_wday = i;
    ptr = command_buffer + 9;
    time.tm_mon  = parse_number(&ptr);
    ptr++;
    time.tm_mday = parse_number(&ptr);
    ptr++;
    time.tm_year = parse_number(&ptr);
    ptr++;
    time.tm_hour = parse_number(&ptr);
    ptr++;
    time.tm_min  = parse_number(&ptr);
    ptr++;
    time.tm_sec  = parse_number(&ptr);
    if (command_buffer[28] == 'M') {
      /* Adjust for AM/PM only if AM/PM is actually supplied */
      if (time.tm_hour == 12)
        time.tm_hour = 0;
      if (command_buffer[27] == 'P')
        time.tm_hour += 12;
    }
    break;

  case 'B': /* BCD format */
    if (command_length < 12) {
      set_error(ERROR_SYNTAX_UNABLE);
      return;
    }
    time.tm_wday = command_buffer[4];
    time.tm_year = bcd2int(command_buffer[5]);
    time.tm_mon  = bcd2int(command_buffer[6]);
    time.tm_mday = bcd2int(command_buffer[7]);
    time.tm_hour = bcd2int(command_buffer[8]);
    /* Hour range is 1-12, change 12:xx to 0:xx for easier conversion */
    if (time.tm_hour == 12)
      time.tm_hour = 0;
    time.tm_min  = bcd2int(command_buffer[9]);
    time.tm_sec  = bcd2int(command_buffer[10]);
    if (command_buffer[11])
      time.tm_hour += 12;
    break;

  case 'D': /* Decimal format */
    if (command_length < 12) {
      set_error(ERROR_SYNTAX_UNABLE);
      return;
    }
    time.tm_wday = command_buffer[4];
    time.tm_year = command_buffer[5];
    time.tm_mon  = command_buffer[6];
    time.tm_mday = command_buffer[7];
    time.tm_hour = command_buffer[8];
    /* Hour range is 1-12, change 12:xx to 0:xx for easier conversion */
    if (time.tm_hour == 12)
      time.tm_hour = 0;
    time.tm_min  = command_buffer[9];
    time.tm_sec  = command_buffer[10];
    if (command_buffer[11])
      time.tm_hour += 12;
    break;

  case 'I': /* ISO 8601 format, calculated day of week */
    if (command_length < 23) {
      set_error(ERROR_SYNTAX_UNABLE);
      return;
    }

    ptr = command_buffer + 4;
    time.tm_year = parse_number(&ptr) - 1900;
    ptr++;
    time.tm_mon  = parse_number(&ptr);
    ptr++;
    time.tm_mday = parse_number(&ptr);
    ptr++;
    time.tm_hour = parse_number(&ptr);
    ptr++;
    time.tm_min  = parse_number(&ptr);
    ptr++;
    time.tm_sec  = parse_number(&ptr);
    time.tm_wday = day_of_week(time.tm_year, time.tm_mon, time.tm_mday);
    break;

  default: /* Unknown format */
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }

  /* final adjustment of month to 0-11 range */
  time.tm_mon--;

  /* Y2K fix for legacy apps */
  if (time.tm_year < 80)
    time.tm_year += 100;

  /* The CMD drives don't check for validity, we do - partially */
  if (time.tm_mday ==  0 || time.tm_mday >  31 ||
      time.tm_mon  >  11 ||
      time.tm_wday >   6 ||
      time.tm_hour >  23 ||
      time.tm_min  >  59 ||
      time.tm_sec  >  59) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }

  set_rtc(&time);
}

/* --- T subparser --- */
static void parse_time(void) {
  if (rtc_state == RTC_NOT_FOUND)
    set_error(ERROR_SYNTAX_UNKNOWN);
  else {
    if (command_buffer[2] == 'R') {
      parse_timeread();
    } else if (command_buffer[2] == 'W') {
      parse_timewrite();
    } else
      set_error(ERROR_SYNTAX_UNKNOWN);
  }
}
#endif /* HAVE_RTC */


/* ------------ */
/*  U commands  */
/* ------------ */
static void parse_user(void) {
  switch (command_buffer[1]) {
  case 'A':
  case '1':
    /* Tiny little hack: Rewrite as (B)-R and call that                */
    /* This will always work because there is either a : in the string */
    /* or the drive will start parsing at buf[3].                      */
    command_buffer[0] = '-';
    command_buffer[1] = 'R';
    parse_block();
    break;

  case 'B':
  case '2':
    /* Tiny little hack: see above case for rationale */
    command_buffer[0] = '-';
    command_buffer[1] = 'W';
    parse_block();
    break;

  case 'C': case 'D': case 'E': case 'F': case 'G': case 'H':
  case '3': case '4': case '5': case '6': case '7': case '8':
    /* start program in buffer */
    run_loader(0x500 + 3 * ((command_buffer[1]&0xf) - 3));
    break;

  case 'I':
  case '9':
    if (command_length == 2) {
      /* Soft-reset - just return the dos version */
      set_error(ERROR_DOSVERSION);
      return;
    }
    switch (command_buffer[2]) {
    case '+':
      globalflags &= (uint8_t)~VC20MODE;
      break;

    case '-':
      globalflags |= VC20MODE;
      break;

    default:
      /* Soft-reset - just return the dos version */
      set_error(ERROR_DOSVERSION);
      break;
    }
    break;

  case 'J':
  case ':':
    /* Reset - technically hard-reset */
    /* Faked because Ultima 5 sends UJ. */
#ifdef CONFIG_ONBOARD_DISPLAY
    free_multiple_buffers(FMB_DEV_USER);
    set_error(ERROR_DOSVERSION);
#else
    set_key(KEY_RESET); // handled in mainloop / BUS_IDLE
#endif
    break;

  case 202: /* Shift-J */
    /* The real hard reset command */
    system_reset();
    break;

  case '0':
    /* U0 - only device address changes and burst fastload are supported */
    if ((command_buffer[2] & 0x1f) == 0x1e &&
        command_buffer[3] >= 4 &&
        command_buffer[3] <= 30) {
#ifdef CONFIG_MULTIDRIVE
      if (md_active) {
        /* only the addressed device, until the next restart */
        if (md_set_address(command_buffer[3]))
          set_error(ERROR_SYNTAX_UNKNOWN);
        else
          display_address(command_buffer[3]);
        break;
      }
#endif
      device_address = command_buffer[3];
      display_address(device_address);
      break;
#ifdef CONFIG_FAST_SERIAL
    } else if ((command_buffer[2] & 0x1f) == 0x1f) {
      datacrc = 0xffff; // reset datacrc to be consistent with standard load
      burst_fastload();
      break;
#endif
    }
    /* Fall through */

  default:
    set_error(ERROR_SYNTAX_UNKNOWN);
    break;
  }
}


/* ------------ */
/*  X commands  */
/* ------------ */
static void parse_xcommand(void) {
  uint8_t num;
  uint8_t *str;
  path_t path;

  clean_cmdbuffer();

  switch (command_buffer[1]) {

#ifdef CONFIG_LCD_DISPLAY
  case 'T': case 'A': case 'G': case 'X': case 'C':
#ifdef CONFIG_LCD_WS0010
  case 'O':
#endif
    if (lcd_xcommand(command_buffer))
      set_error(ERROR_SYNTAX_UNABLE);
    break;
#endif

  case 'E':
    /* Change file extension mode */
    str = command_buffer+2;
    if (*str == 'L') {
      file_extension_lock = 1;
    } else if (*str == 'U') {
      file_extension_lock = 0;
    } else if (*str == 'T') {
      if (str[1] == '+')
        globalflags |= CHECK_TYPE;
      else if (str[1] == '-')
        globalflags &= (uint8_t)~CHECK_TYPE;
    } else if (*str == 'B') {
#ifdef CONFIG_XEB
      /* XEB+/XEB-: read rule, XEB0/XEB1: write rule (not locked by XEL) */
      str++;
      if (*str == '+') {
        brace_mode |= XEB_READ;
      } else if (*str == '-') {
        brace_mode &= (uint8_t)~XEB_READ;
      } else {
        num = parse_number(&str);
        if (num > 1) {
          set_error(ERROR_SYNTAX_UNKNOWN);
          break;
        }
        brace_mode = (brace_mode & (uint8_t)~XEB_WRITE_MASK) | (num << XEB_WRITE_SHIFT);
        if (num)
          brace_mode |= XEB_READ;
      }
#else
      set_error(ERROR_SYNTAX_UNKNOWN);
#endif
#ifdef CONFIG_CVT
    } else if (*str == 'C') {
      /* XEC+: CVT files are listed with their file name, XEC-: with the name inside */
      if (str[1] == '+')
        globalflags2 |= CVT_FSNAME;
      else if (str[1] == '-')
        globalflags2 &= (uint8_t)~CVT_FSNAME;
#endif
    } else if (file_extension_lock) {
      /* Extension settings are locked, ignore */
    } else if (*str == '+') {
      globalflags |= EXTENSION_HIDING;
    } else if (*str == '-') {
      globalflags &= (uint8_t)~EXTENSION_HIDING;
    } else {
      num = parse_number(&str);
#ifdef CONFIG_XE5
      if (num > 5) {
#else
      if (num > 4) {
#endif
        set_error(ERROR_SYNTAX_UNKNOWN);
      } else {
        file_extension_mode = num;
        if (num >= 3)
          globalflags |= EXTENSION_HIDING;
      }
    }
    set_error_ts(ERROR_STATUS,MD_CUR_ADDRESS,0);
    break;

  case 'D':
    /* drive config */
#ifdef NEED_DISKMUX
    str = command_buffer+2;
    if(*str == '?') {
      set_error_ts(ERROR_STATUS,MD_CUR_ADDRESS,1);
      break;
    }
    num = parse_number(&str);
    if(num < 8) {
      while(*str == ' ')
        str++;
      if(*str == '=') {
        uint8_t val, i;
        str++;
        val = parse_number(&str);
        if(val <= 0x0f) {
          for(i = 0;(val != 0x0f) && i < 8; i++) {
            if(i != num && map_drive(num) == val) {
              /* Trying to set the same drive mapping in two places. */
              set_error(ERROR_SYNTAX_UNKNOWN);
              break;
            }
          }
          switch(val >> DRIVE_BITS) {
          case DISK_TYPE_NONE:
# ifdef HAVE_SD
          case DISK_TYPE_SD:
# endif
# ifdef HAVE_ATA
          case DISK_TYPE_ATA:
# endif
            if(map_drive(num) != val) {
              set_map_drive(num,val);
              /* sanity check.  If the user has truly turned off all drives, turn the
               * defaults back on
               */
              if(drive_config == 0xffffffff)
                set_drive_config(get_default_driveconfig());
              filesystem_init(0);
            }
            break;
          default:
            set_error(ERROR_SYNTAX_UNKNOWN);
            break;
          }
          break;
        }
      }
    } else
      set_error(ERROR_SYNTAX_UNKNOWN);
#else
    // return error for units without MUX support
    set_error(ERROR_SYNTAX_UNKNOWN);
#endif
    break;

  case 'I':
    /* image-as-directory mode */
#ifdef CONFIG_MD_CONTAINERS
    /* locked by XEL like the extension mode: software that sends XI0 */
    /* at startup (C64 OS) would undo XI3/XI4                          */
    if (file_extension_lock)
      break;
#endif
    str = command_buffer + 2;
    num = parse_number(&str);
    if (num <= IMAGE_DIR_MAX) {
      image_as_dir = num;
    } else {
      set_error(ERROR_SYNTAX_UNKNOWN);
    }
    break;

  case 'N':
    /* Change fast format mode */
    str = command_buffer+2;
    if (*str == '+') {
      globalflags |= FASTFORMAT;
    } else if (*str == '-') {
      globalflags &= (uint8_t)~FASTFORMAT;
    } else {
      set_error(ERROR_SYNTAX_UNKNOWN);
    }
    break;

  case 'H':
    /* Change hidden flag mode or set the header */
    str = command_buffer+2;
    if (*str == '+') {
      globalflags |= D64_WITH_HIDDEN;
    } else if (*str == '-') {
      globalflags &= (uint8_t)~D64_WITH_HIDDEN;
    } else {
      parse_set_header(str);
    }
    break;

  case 'L':
    change_lock(FLAG_RO);
    break;

  case 'U':
    change_lock(0);
    break;

  case 'W':
    /* Write configuration */
    write_configuration();
    set_error_ts(ERROR_STATUS,MD_CUR_ADDRESS,0);
#ifdef CONFIG_MULTIDRIVE
    /* address changes of the addressed device go to DRIVES.CFG */
    md_store_address();
#endif
    break;

#ifdef CONFIG_MULTIDRIVE
  case 'V':
    /* Multi-drive: drives by command, DRIVES.CFG on/off */
    md_xcommand();
    break;
#endif

  case 'R':
#ifdef CONFIG_MD_IDENT
    /* XR, XR<key>:name, XRALL:, XR=<key>[!], XR=AUTO */
    parse_xr();
#else
    /* Set Rom-file */
    if (command_buffer[2] == ':') {
      if (command_length > ROM_NAME_LENGTH+3) {
        set_error(ERROR_SYNTAX_TOOLONG);
      } else {
        ustrcpy(rom_filename, command_buffer+3);
      }
    } else {
      /* Clear rom name */
      rom_filename[0] = 0;
    }
#endif
    break;

  case 'S':
    /* Swaplist */
    if (parse_path(command_buffer+2, &path, &str, 0))
      return;

    set_changelist(&path, str);
    break;

#ifdef CONFIG_CMD_LOG
  case 'K':
    /* XK+/XK-: log bus commands to CMDLOG.TXT */
    num = parse_bool();
    if (num != 255) {
      if (!num) {
        globalflags2 &= (uint8_t)~CMD_LOG_ON;
      } else if (!(globalflags2 & CMD_LOG_ON)) {
        globalflags2 |= CMD_LOG_ON;
        /* XK+ itself marks where the log starts */
        cmdlog(CMDLOG_COMMAND, 15, command_buffer, command_length);
      }
      set_error_ts(ERROR_STATUS,MD_CUR_ADDRESS,0);
    }
    break;
#endif

  case '*':
    /* Post-* matching */
    num = parse_bool();
    if (num != 255) {
      if (num)
        globalflags |= POSTMATCH;
      else
        globalflags &= (uint8_t)~POSTMATCH;

      set_error_ts(ERROR_STATUS,MD_CUR_ADDRESS,0);
    }
    break;

#ifdef CONFIG_STACK_TRACKING
  case '?':
    /* Output the largest stack size seen */
    //FIXME: AVR-only code
    set_error_ts(ERROR_LONGVERSION,(RAMEND-minstack)>>8,(RAMEND-minstack)&0xff);
    break;
#else
  case '?':
    /* Output the long version string */
    set_error(ERROR_LONGVERSION);
    break;
#endif

#ifdef CONFIG_PARALLEL_DOLPHIN
  case 'Q': // fast load
    load_dolphin();
    break;

  case 'Z': // fast save
    save_dolphin();
    break;
#endif

  default:
    if (command_length != 1)
      /* unknown command */
      set_error(ERROR_SYNTAX_UNKNOWN);
    else
      /* plain X by itself, show the extended status */
      set_error_ts(ERROR_STATUS, MD_CUR_ADDRESS, 0);

    break;
  }
}

/* ------------------------------- */
/*  ET - change file type          */
/* ------------------------------- */
static void parse_changetype(void) {
  path_t   path;
  uint8_t *name, *typechar;
  cbmdirent_t dent;
  uint8_t  newtype;
#ifdef CONFIG_CVT
  uint8_t  inner;
#endif

  clean_cmdbuffer();

  /* ET:name,t */
  typechar = ustrrchr(command_buffer, ',');
  if (typechar == NULL) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
  *typechar++ = 0;

#ifdef CONFIG_CVT
  /* A shifted letter (PETSCII $c1-$da, P is $d0) means the type inside the */
  /* file, if it has one. The same letter unshifted is the type outside.    */
  inner = *typechar & CHTYPE_INNER;
  *typechar &= (uint8_t)~CHTYPE_INNER;
#endif

  switch (*typechar) {
  case 'P': newtype = TYPE_PRG; break;
  case 'S': newtype = TYPE_SEQ; break;
  case 'U': newtype = TYPE_USR; break;
#ifdef CONFIG_CVT
  case 'V': newtype = TYPE_CVT; break;
#endif
  default:
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }

#ifdef CONFIG_CVT
  newtype |= inner;
#endif

  if (parse_path(command_buffer+2, &path, &name, 0))
    return;

  if (ustrlen(name) == 0) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  if (first_match(&path, name, FLAG_HIDDEN, &dent))
    return;

  set_error(ERROR_OK);
  change_type(&path, &dent, newtype);
}

/* ----------------------------------------- */
/*  EC - convert file to/from temporary name */
/* ----------------------------------------- */
static void parse_convert(void) {
  path_t   path;
 uint8_t *name, *srcname;
  cbmdirent_t dent;
#ifdef CONFIG_CVT
  uint8_t  geosconv = 0;
  uint8_t *conv;
#endif

  clean_cmdbuffer();

  /* EC:foo        -> convert to TMP<n> */
  /* EC:foo=TMP123 -> convert TMP123 back to foo */
  srcname = ustrchr(command_buffer, '=');

#ifdef CONFIG_CVT
  /* EC:foo,C -> convert the GEOS file foo into a CVT  */
  /* EC:foo,G -> convert the CVT foo into the GEOS file */
  /* That is done by the file system, as change_type.   */
  conv = ustrrchr(command_buffer, ',');
  if (conv != NULL) {
    *conv++ = 0;
    if (srcname != NULL || conv[1]) {
      set_error(ERROR_SYNTAX_UNKNOWN);
      return;
    }
    switch (*conv) {
    case 'C': geosconv = CHTYPE_CONVERT | TYPE_CVT; break;
    case 'G': geosconv = CHTYPE_CONVERT | TYPE_DEL; break;
    default:
      set_error(ERROR_SYNTAX_UNKNOWN);
      return;
    }
  }
#endif
  if (srcname == NULL) {
    /* Convert away: look up the file itself */
    if (parse_path(command_buffer+2, &path, &name, 0))
      return;

    if (ustrlen(name) == 0) {
      set_error(ERROR_SYNTAX_NONAME);
      return;
    }

    if (first_match(&path, name, FLAG_HIDDEN, &dent))
      return;

    set_error(ERROR_OK);
#ifdef CONFIG_CVT
    if (geosconv) {
      change_type(&path, &dent, geosconv);
      return;
    }
#endif
    convert_file(&path, &dent, NULL);
  } else {
    uint8_t *dstname;
    path_t   dstpath;

    *srcname++ = 0;

    /* Destination name (left of the =) */
    if (parse_path(command_buffer+2, &dstpath, &dstname, 0))
      return;

    if (ustrlen(dstname) == 0 || check_invalid_name(dstname)) {
      set_error(ERROR_SYNTAX_NONAME);
      return;
    }

    /* Source (temporary) name */
    if (parse_path(srcname, &path, &name, 0))
      return;

    if (first_match(&path, name, FLAG_HIDDEN, &dent))
      return;

    /* Refuse to overwrite an existing file */
    {
      cbmdirent_t dummy;
      if (first_match(&dstpath, dstname, FLAG_HIDDEN, &dummy) == 0) {
        set_error(ERROR_FILE_EXISTS);
        return;
      }
    }

    set_error(ERROR_OK);
    convert_file(&path, &dent, dstname);
  }
}

/* ------------------------------------------------------------------------- */
/*  Main command parser function                                             */
/* ------------------------------------------------------------------------- */

void parse_doscommand(void) {
  /* Set default message: Everything ok */
  set_error(ERROR_OK);

  /* Abort if the command is too long */
  if (command_length == CONFIG_COMMAND_BUFFER_SIZE) {
    set_error(ERROR_SYNTAX_TOOLONG);
    return;
  }

#ifdef CONFIG_CMD_LOG
  cmdlog(CMDLOG_COMMAND, 15, command_buffer, command_length);
#endif

#ifdef CONFIG_COMMAND_CHANNEL_DUMP
  /* Debugging aid: Dump the whole command via serial */
  if (detected_loader == FL_NONE) {
    /* Dump only if no loader was detected because it may ruin the timing */
    uart_trace(command_buffer,0,command_length);
  }
#endif

  /* Remove one CR at end of command */
  original_length = command_length;
  if (command_length > 0 && command_buffer[command_length-1] == 0x0d)
    command_length--;

  /* Abort if there is no command */
  if (command_length == 0) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }

#ifdef CONFIG_CVT
  /* A record selected with P on channel 15 is for the next open or copy, */
  /* any other command drops it (CP and CD too, a copy C uses it).       */
  if (!(command_buffer[0] == 'P' && (command_buffer[1] & 0x0f) == 15) &&
      !(command_buffer[0] == 'C' && command_buffer[1] != 'P' &&
        command_buffer[1] != 0xd0 && command_buffer[1] != 'D'))
    record_select = RECSEL_NONE;
#endif

  /* Send command to display */
  display_doscommand(command_length, command_buffer);

  /* MD/CD/RD clash with other commands, so they're checked first */
  if (command_buffer[1] == 'D'&& command_length > 1 && command_buffer[0] != 'X') {
    parse_dircommand();
    return;
  }

  switch (command_buffer[0]) {
  case 'A':
    /* Set attributes */
    parse_attr();
    break;

  case 'B':
    /* Block-Something */
    parse_block();
    break;

  case 'C':
    /* Copy or Change Partition */
    if (command_buffer[1] == 'P' || command_buffer[1] == 0xd0)
      parse_changepart();
    else
      /* Copy a file */
      parse_copy();
    break;

  case 'D':
    if (command_buffer[1] == ':') {
      /* Change header */
      parse_set_header(command_buffer+1);
      break;
    }
    /* Direct sector access (was duplicate in CBM drives) */
#ifdef CONFIG_CMD_DUPLICATE
    if (isdigit(command_buffer[1])) {
      parse_duplicate();
      break;
    }
#endif
    parse_direct();
    break;

  case 'E':
    parse_ecommand();
    break;

  case 'G':
#ifdef CONFIG_MD_IDENT
#  ifdef CONFIG_LOADER_GEOS
    /* CMD FD/HD: "GEOS" copies the GEOS turbo from the drive ROM to */
    /* its RAM, the computer then starts it with M-E $040F without   */
    /* uploading anything. Its layout is the one of the 1581 turbo   */
    /* (the MegaPatch FD drivers use its symbols): act as if the     */
    /* 1581 turbo of Configure 2.1 (CRC class 0xC947) was uploaded.  */
    if (command_length >= 4 && !memcmp_P(command_buffer, PSTR("GEOS"), 4)) {
      previous_loader = FL_NONE;
      datacrc = 0xc947;
      detect_loader();
      break;
    }
#  endif
    /* CMD FD: G-D returns one byte, non-zero if the disk was changed */
    if (command_length == 3 && command_buffer[1] == '-' && command_buffer[2] == 'D') {
      error_buffer[0] = 0;
      buffers[ERRORBUFFER_IDX].position = 0;
      buffers[ERRORBUFFER_IDX].lastused = 0;
      break;
    }
#endif
    /* Get-Partition */
    parse_getpartition();
    break;

  case 'I':
    /* Initialize */
    parse_initialize();
    break;

  case 'L':
    /* Toggle the read-only flag of a file */
    change_attrib(command_buffer+1, FLAG_RO, 0, 1);
    break;

  case 'M':
    /* Memory-something */
    parse_memory();
    break;

  case 'N':
    /* New */
    parse_new();
    break;

  case 'P':
    /* Position */
    parse_position();
    break;

  case 'R':
    if (command_length > 2 && command_buffer[1] == '-' && command_buffer[2] == 'H') {
      /* Rename header */
      parse_set_header(command_buffer+3);
      break;
    }
    /* Rename */
    parse_rename();
    break;

  case 'S':
    if(command_length == 3 && command_buffer[1] == '-') {
      /* Swap drive number */
      set_error(ERROR_SYNTAX_UNABLE);
      break;
    }
    /* Scratch */
    parse_scratch();
    break;

#ifdef HAVE_RTC
  case 'T':
    parse_time();
    break;
#endif

  case 'U':
    parse_user();
    break;

#ifdef CONFIG_D64_VALIDATE
  case 'V':
    parse_validate();
    break;

#endif
  case 'X':
    parse_xcommand();
    break;

  default:
    set_error(ERROR_SYNTAX_UNKNOWN);
    break;
  }
}
