/* sd2iec - SD/MMC to Commodore serial bus interface/controller
   Copyright (C) 2007-2023  Ingo Korb <ingo@akana.de>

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
#include "led.h"
#include "parser.h"
#include "system.h"
#include "time.h"
#include "rtc.h"
#include "uart.h"
#include "ustring.h"
#include "utils.h"
#include "wrapops.h"
#include "doscmd.h"
#include "multidrive.h"
#include "cmdlog.h"

#ifdef CONFIG_LCD_DISPLAY
#include "buffers.h"
#include "display_lcd.h"
#endif

#define CURSOR_RIGHT 0x1d

#ifdef HAVE_ROMFILE
static FIL romfile;
#endif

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

#ifdef CONFIG_HAVE_IEC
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
#endif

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
#endif
#ifdef CONFIG_LOADER_SAMSJOURNEY
  { 0x6af4, FL_SAMSJOURNEY,      RXTX_NONE          }, // CRC of penultimate M-W
#endif
#ifdef CONFIG_LOADER_HYPRALOAD
  { 0xd2f2, FL_HYPRALOAD,        RXTX_NONE          },
#endif
#ifdef CONFIG_LOADER_KRILL
  /* CRCs of the first respective M-W chunk except where noted */
  { 0x8667, FL_KRILL_R146,       RXTX_NONE          }, // r146 drvchkme
  { 0xe300, FL_KRILL_R186,       RXTX_KRILL_CLOCK   }, // second chunk
  { 0x19a4, FL_KRILL_R184,       RXTX_KRILL_CLOCK   }, // second chunk
  { 0x741d, FL_KRILL_R184,       RXTX_KRILL_CLOCK   },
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
  { 0x8d3a, FL_BITFIRE_12,       RXTX_BITFIRE_DATA  },
#endif

#ifdef CONFIG_LOADER_ANOTHERWORLD
  { 0xa018, FL_ANOTHERWORLD,     RXTX_NONE          }, // CRC of Another World M-W ($0500..$053f)
#endif
#ifdef CONFIG_LOADER_WINGSOFFURY
  { 0xc536, FL_WINGSOFFURY,      RXTX_NONE          }, // CRC of WoF M-W ($0300..$69f)
#endif
#ifdef CONFIG_LOADER_N0S_IFFL
  { 0xed6c, FL_N0S_IFFL_SCAN,    RXTX_NONE          }, // CRC of N0S scanner ($0400..$04D9)
  { 0xfbb9, FL_N0S_IFFL_LOAD,    RXTX_NONE          }, // CRC of N0S loader ($03b5..$056c)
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
  { 0x048b, FL_HYPRALOAD,        load_hypraload, 0 },
#endif
#if defined(CONFIG_BUS_SILENCE_REQ)
  { 0x0205, FL_KRILL_SLEEP,      bus_sleep_krill,  0 }, //  < r192 ATN responder
  { 0x020b, FL_NONE,             bus_sleep_krill,  1 }, // >= r192 ATN responder
  { 0x0403, FL_SPINDLE_SLEEP,    bus_sleep,        0 },
  { 0x0205, FL_BITFIRE_SLEEP,    bus_sleep,        0 },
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
  { 0x0700, FL_BITFIRE_12,       load_bitfire,   6 },
#endif
#ifdef CONFIG_LOADER_SPARKLE
  { 0x0205, FL_NONE,             load_sparkle,   0 },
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
  /* used by DreamLoad and ULoad Model 3 */
  { 0xfea0, { 0x0d, 0xed }, DRIVE_1541|DRIVE_1571 },
  /* used by DreamLoad, ULoad Model 3 and Krill's loader */
  { 0xe5c6, { 0x34, 0xb1 }, DRIVE_1541            },
  /* Disable AR6 fastloader */
  { 0xfffe, { 0x00, 0x00 }, 0xff                  },
  /* used by Krill's loader */
  { 0xeaa3, { 0xff, 0x4c }, DRIVE_1541            },
  { 0xe5c6, { 0x37, 0xb1 }, DRIVE_1571            },
  { 0xa6e9, { 0x38, 0xb1 }, DRIVE_1581            },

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
uint8_t globalflagsInt;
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

  FRESULT res = f_open(part_fatfs(0), &datafile, ops_scratch, FA_WRITE | FA_CREATE_ALWAYS);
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

  cmdlog_loader_start(detected_loader, address, datacrc);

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

    if (detected_loader == loader && address == pgm_read_word(&ptr->address)) {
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

  cmdlog_loader_end();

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
  if (*name == 160)
  {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }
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

  if ((globalflagsInt & AUTOSWAP_ACTIVE) && change_own_list())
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
  if (part >= max_part) {
    set_error(ERROR_DRIVE_NOT_READY);
  } else if (*str != ':') {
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

#ifdef CONFIG_LCD_DISPLAY
    ///DS_DEL((char *)&dent);
#endif
    res = file_delete(&path, &dent);
    if (res != 255)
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
  uint8_t *srcname,*dstname,*tmp;
  uint8_t savedtype;
  int8_t res;
  buffer_t *srcbuf,*dstbuf;
  cbmdirent_t dent;
  uint8_t openflags = 0;
  uint8_t srcflags;
  uint8_t nameofs = 1;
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
#else
  srcflags = 0;
#endif

  /* Find the = */
  srcname = ustrchr(command_buffer,'=');
  if (srcname == NULL) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
  *srcname++ = 0;

  /* The streams of two CVTs can't be joined */
  if (openflags && ustrchr(srcname, ',') != NULL) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }

  /* Parse the destination name */
  if (parse_path(command_buffer+nameofs, &dstpath, &dstname, 0))
    return;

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
    /* (A CVT stream has the REL file in it, no need for that.) */
    if (!srcflags && (dent.typeflags & TYPE_MASK) == TYPE_REL) {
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
      open_read(&srcpath, &dent, srcbuf, srcflags);
#ifndef CONFIG_NO_FAST_COPY
      whole = !srcflags;         /* not a record or a CVT stream */
#endif
      srcflags = openflags;      /* a selected record: first source only */
    }

    if (current_error != 0)
      goto cleanup;

    /* Open the destination file (first source only) */
    if (savedtype == 0) {
      savedtype = openflags ? TYPE_CVT : dent.typeflags & TYPE_MASK;
      memset(&dent, 0, sizeof(dent));
      ustrncpy(dent.name, dstname, CBM_NAME_LENGTH);
      if (savedtype == TYPE_REL)
        open_rel(&dstpath, &dent, dstbuf, srcbuf->recordlen, 0);
      else
        open_write(&dstpath, &dent, savedtype, dstbuf, 0);

      /* No destination, nothing to copy to. The loop below could not end: */
      /* the buffer has position 0, so tocopy (256 - position) is 0.       */
      if (current_error != 0)
        goto cleanup;

#ifdef CONFIG_CVT
      /* The first block of a CVT stream is the signature block. With the   */
      /* names inside (XEC-) the copy gets its own name there; with XEC+    */
      /* the names are the ones of the files and the stream stays as it is. */
      if (openflags && !(globalflags & CVT_FSNAME)) {
        memset(srcbuf->data + 2 + CVT_NAME_OFFSET, 0xa0, CBM_NAME_LENGTH);
        memcpy(srcbuf->data + 2 + CVT_NAME_OFFSET, dent.name, ustrlen(dent.name));
      }
#endif
    }

    if (savedtype == TYPE_REL) {
      /* Copy record by record until the source has no more records; */
      /* several sources must have the same record length            */
      if (srcbuf->recordlen != dstbuf->recordlen) {
        set_error(ERROR_FILE_TYPE_MISMATCH);
        goto cleanup;
      }
      while (1) {
        uint8_t n = srcbuf->lastused - 1;   // without the trailing zeros

        memcpy(dstbuf->data + 2, srcbuf->data + 2, n);
        dstbuf->position = 2 + n;
        dstbuf->lastused = 1 + n;
        mark_buffer_dirty(dstbuf);
        if (dstbuf->refill(dstbuf))
          goto cleanup;

        set_error(ERROR_OK);
        if (srcbuf->refill(srcbuf))
          goto cleanup;
        if (current_error == ERROR_RECORD_MISSING) {
          set_error(ERROR_OK);
          break;
        }
      }
    } else
#ifndef CONFIG_NO_FAST_COPY
    if (!whole || (res = fat_copy_fast(srcbuf, dstbuf)) == 2)
#endif
    while (1) {
      uint8_t tocopy = 256-dstbuf->position;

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
      if (srcbuf->position++ == srcbuf->lastused)
        if (srcbuf->refill(srcbuf))
          goto cleanup;

      if (dstbuf->position == 0)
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
  if ((globalflagsInt & AUTOSWAP_ACTIVE) && change_own_list())
    set_changelist(NULL, NULLSTRING);

  display_current_part(current_part);

  set_error_ts(ERROR_PARTITION_SELECTED, md_part_number(part), 0);

// by Poldi
// Display partiom number if partiton is changed
#ifdef CONFIG_LCD_DISPLAY
     char Buffer4part[3];
    DS_TITLE;
    DS_SHOWP(1,"Partion: ");
    utoa(md_part_number(part),Buffer4part,10);
    DS_PUTS((char *) Buffer4part);
#endif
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
  if (partition[dst].imagetype & D64_IS_READLNLY) {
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
  *ptr++ = (part_fatfs(part)->fatbase >> 16) & 0xff;
  *ptr++ = (part_fatfs(part)->fatbase >>  8) & 0xff;
  *ptr++ = (part_fatfs(part)->fatbase      ) & 0xff;
  ptr += 5; // reserved bytes

  uint32_t size;

  if (partition[part].fop == &d64ops) {
    /* return the size of the disk image, rounded up */
    size = (image_size(part) + 511) / 512;

  } else {
    /* return the size of the FAT partition */
    size = (part_fatfs(part)->max_clust - 1) * part_fatfs(part)->csize;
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
/* Which drive the SD2IEC claims to be when it is detected via M-R:   */
/* a key (1541, 1571, 1581, FD4K, VFAT) and whether the SD2IEC        */
/* detection ("00," for a non-emulated address) is visible.           */
/*                                                                    */
/* Automatic, from the image of the current partition:               */
/*  - the image is the locked root of its slot or a partition of a    */
/*    container (it can't be changed): DNP or a choice of partitions  */
/*    -> FD4K, D64/D71/D81 -> 1541/1571/1581, all without detection   */
/*  - otherwise D64/D71/D81 -> 1541/1571/1581, DNP -> FD4K if a file  */
/*    is set for it, anything else -> VFAT, all as before: only a     */
/*    rom file changes what M-R returns                               */
/* XR=<key>[!] forces an identity for the current device ("!": no     */
/* detection, FD4K never has one), XR=AUTO goes back to automatic.    */
/*                                                                    */
/* Without detection, non-emulated addresses return zeros. A forced   */
/* or hidden 1541/1571/1581 and FD4K also return their fixed bytes    */
/* (version string, "CMD FD"), ahead of a rom file.                  */

#define ROM_KEYMASK 0x07
#define ROM_FORCED  0x40   /* set by XR=                         */
#define ROM_HIDDEN  0x80   /* SD2IEC detection is not visible    */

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

static uint8_t romsel_single; /* XR= while no DRIVES.CFG is active */

/* XRW+: the automatic choice as Wheels needs it, saved by XW */
uint8_t ident_wheels;

static uint8_t *romsel_ptr(void) {
#ifdef CONFIG_MULTIDRIVE
  return md_active ? &md_dev[md_cur].romsel : &romsel_single;
#else
  return &romsel_single;
#endif
}

#ifdef HAVE_ROMFILE
static uint8_t *rom_name(uint8_t key) {
  return key == ROM_VFAT ? rom_filename : rom_names[key];
}
#endif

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
 * Returns the value for md_device_t.romsel (0 for AUTO), 0xff if it
 * is no valid identity. Also used for the XR lines of DRIVES.CFG.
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

/* Non-zero if the current device has more than one partition */
static uint8_t ident_choice(void) {
#ifdef CONFIG_MULTIDRIVE
  uint8_t i, n = 0;

  if (!md_active)
    return 0;
  for (i = 0; i < md_slots; i++)
    if (md_slot_dev[i] == md_cur)
      n++;
  return n > 1;
#else
  return 0;
#endif
}

/* Identity of the current partition: key, ROM_FORCED, ROM_HIDDEN */
static uint8_t ident_current(void) {
  uint8_t sel = *romsel_ptr();
  uint8_t part = current_part;
  uint8_t type = D64_TYPE_NONE;
  uint8_t key;

  if (sel)
    return sel;

  if (partition[part].fop == &d64ops)
    type = partition[part].imagetype & D64_TYPE_MASK;

  switch (type) {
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
  if (ident_wheels) {
    if (key == ROM_1581 || key == ROM_FD4K || ident_choice())
      return ROM_FD4K | ROM_HIDDEN;
    return key;
  }

  if (md_root_locked(part) || md_ctr_drive(part)) {
    if (ident_choice())
      key = ROM_FD4K;
    return key | ROM_HIDDEN;
  }

  /* An image entered with CD: the rom file of its type, as if it had */
  /* been chosen with XR, with SD2IEC detection. A DNP has none.      */
  if (key == ROM_FD4K)
    return ROM_VFAT;

  return key;
}

#ifdef HAVE_ROMFILE
/* XR: list the rom files that are set as "key:name", separated by */
/* spaces. An entry that does not fit completely is left out.       */
static void list_xr(void) {
  uint8_t *msg = error_buffer + 3;
  uint8_t *end = error_buffer + CONFIG_ERROR_BUFFER_SIZE - 7; /* ",00,00" CR */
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

#endif

/* XR (list), XR<key>:name, XR<key>: (clear), XRALL: (clear all), */
/* XR=<key>[!], XR=AUTO, XRW+/XRW- (automatic choice for Wheels)    */
static void parse_xr(void) {
  uint8_t *str = command_buffer + 3;

  if (command_length == 4 && command_buffer[2] == 'W' &&
      (command_buffer[3] == '+' || command_buffer[3] == '-')) {
    ident_wheels = (command_buffer[3] == '+');
    return;
  }
#ifndef HAVE_ROMFILE
  uint8_t sel;

  /* No rom files: XR, XR<key>:name, XRALL: etc. are accepted and */
  /* ignored, only XR=<key>[!] and XR=AUTO do something            */
  if (command_buffer[2] == '=' && command_length > 2) {
    sel = ident_parse(str, command_length - 3);
    if (sel == 0xff) {
      set_error(ERROR_SYNTAX_UNKNOWN);
      return;
    }
    *romsel_ptr() = sel;
  } else if (command_length != 2 && !ustrchr(command_buffer + 2, ':')) {
    set_error(ERROR_SYNTAX_UNKNOWN);
  }
}
#else
  uint8_t key, sel;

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
    sel = ident_parse(str, command_length - 3);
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
  set_error(ERROR_SYNTAX_UNKNOWN);
}
#endif

/* X status: R, "W" with XRW+, "=" if forced, the key, "!" if hidden */
/* (the names: XR)                                                    */
uint8_t *ident_status(uint8_t *msg) {
  uint8_t id  = ident_current();
  uint8_t key = id & ROM_KEYMASK;

  *msg++ = 'R';
  if (ident_wheels)
    *msg++ = 'W';
  if (id & ROM_FORCED)
    *msg++ = '=';
  memcpy_P(msg, rom_keys[key], 4);
  msg += 4;
  if (id & ROM_HIDDEN)
    *msg++ = '!';
  return msg;
}

#ifdef HAVE_ROMFILE
/* Read bytes of the rom file of a key from the root of the first */
/* FAT volume into error_buffer. Returns non-zero if successful.  */
static uint8_t rom_read(uint8_t key, uint16_t address, uint8_t bytes) {
  FATFS  *fs = &fatvol[0];
  DWORD   dir;
  FRESULT res;
  UINT    bytesread;

  if (!rom_name(key)[0])
    return 0;

  /* FatFs resolves even "/name" relative to curr_dir (_USE_CHDIR 0) */
  dir = fs->curr_dir;
  fs->curr_dir = 0;
  res = f_open(fs, &romfile, rom_name(key), FA_READ | FA_OPEN_EXISTING);
  fs->curr_dir = dir;
  if (res != FR_OK)
    return 0;

  address -= 0x8000;
  if (romfile.fsize < 32*1024U)
    /* Allow 16K 1541 roms */
    address &= 0x3fff;

  if ((romfile.fsize & 0x3fff) != 0)
    /* Skip header bytes */
    address += romfile.fsize & 0x3fff;

  if (f_lseek(&romfile, address) != FR_OK)
    return 0;

  /* Note: f_close isn't neccessary in FatFs for read-only files */
  return f_read(&romfile, error_buffer, bytes, &bytesread) == FR_OK &&
         bytesread == bytes;
}
#endif
#endif

/* --- M-R --- */
#ifdef CONFIG_MD_IDENT
static void handle_memread(void) {
  uint16_t address, check;
  uint8_t  bytes, i, id, key, drive_type, magic_type;
  magic_value_t *p;

  if (command_length < 5)
    return;

  /* Read 1 Byte if no explicit length was provided */
  if (command_length == 5)
    command_buffer[5] = 1;

  address = command_buffer[3] + (command_buffer[4]<<8);

  /* Clamp to the buffer size, the host may read more: nonsense then */
  bytes = command_buffer[5];
  if (bytes > sizeof(error_buffer))
    bytes = sizeof(error_buffer);

  id  = ident_current();
  key = id & ROM_KEYMASK;

  /* drive type of the image as before, for fastloader magics */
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
    /* CMD FD: partition type table, CMD codes are the D64_TYPE_* 1-4 */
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
#ifdef HAVE_ROMFILE
    if (address < 0x8000 || !rom_read(key, address, bytes)) {
#else
    {
#endif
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

    /* Fixed identity bytes of every identity but VFAT, ahead of the */
    /* rom file: also with SD2IEC detection, e.g. an D81 entered with */
    /* CD is a 1581 for GEOS and Wheels, whether a rom file is set or */
    /* not (their SD2IEC native drivers are for a DNP)                */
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

  /* possibly the host wants to read more bytes than error_buffer size */
  /* we ignore this knowing that we return nonsense in this case       */
  buffers[ERRORBUFFER_IDX].data     = error_buffer;
  buffers[ERRORBUFFER_IDX].position = 0;
  buffers[ERRORBUFFER_IDX].lastused = command_buffer[5]-1;
}
#else
static void handle_memread(void) {
  FRESULT res;
  uint16_t address, check;
  uint8_t drive_type;
  magic_value_t *p;

  if (command_length < 5)
    return;

  /* Read 1 Byte if no explicit length was provided */
  if (command_length == 5)
    command_buffer[5] = 1;

  address = command_buffer[3] + (command_buffer[4]<<8);

  if (address >= 0x8000 && rom_filename[0] != 0) {
    /* Try to use the rom file as data source - look in the current dir first */
    part_fatfs(current_part)->curr_dir = partition[current_part].current_dir.fat;
    res = f_open(part_fatfs(current_part), &romfile, rom_filename, FA_READ | FA_OPEN_EXISTING);

    if (res != FR_OK) {
      /* Not successful, try root dir */
      part_fatfs(current_part)->curr_dir = 0;
      res = f_open(part_fatfs(current_part), &romfile, rom_filename, FA_READ | FA_OPEN_EXISTING);

      if (res != FR_OK) {
        /* Not successful, try root of drive 0 */
        part_fatfs(0)->curr_dir = 0;
        res = f_open(part_fatfs(0), &romfile, rom_filename, FA_READ | FA_OPEN_EXISTING);

        if (res != FR_OK)
          /* No file available - use internal table */
          goto use_internal;
      }
    }

    /* One of the f_open calls was successful */
    address -= 0x8000;
    if (romfile.fsize < 32*1024U)
      /* Allow 16K 1541 roms */
      address &= 0x3fff;

    if ((romfile.fsize & 0x3fff) != 0)
      /* Skip header bytes */
      address += romfile.fsize & 0x3fff;

    res = f_lseek(&romfile, address);
    if (res != FR_OK)
      goto use_internal;

    /* Clamp maximum read length to buffer size */
    uint8_t bytes = command_buffer[5];
    if (bytes > sizeof(error_buffer))
      bytes = sizeof(error_buffer);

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

  /* possibly the host wants to read more bytes than error_buffer size */
  /* we ignore this knowing that we return nonsense in this case       */
  buffers[ERRORBUFFER_IDX].data     = error_buffer;
  buffers[ERRORBUFFER_IDX].position = 0;
  buffers[ERRORBUFFER_IDX].lastused = command_buffer[5]-1;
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

#ifdef CONFIG_HAVE_IEC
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

  for (i=0;i<command_buffer[5];i++) {
    datacrc = crc16_update(datacrc, command_buffer[i+6]);

#ifdef CONFIG_LOADER_GIJOE
    /* Identical code, but lots of different upload variations */
    if (datacrc == 0x38a2 && command_buffer[i+6] == 0x60)
      detected_loader = FL_GI_JOE;
#endif
  }

  /* Figure out the fastloader based on the current CRC */
  uint8_t loader = detect_loader();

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

  /* The parameters are binary. The CR at the end is no parameter (the     */
  /* command is sent with CR, as on CMD drives), so missing parameters are */
  /* 0 after the cleanup. Unless the command would have no record/offset  */
  /* without it: then it was a parameter ("P" ch 13 sent with ;).        */
  if (command_length < 3)
    command_length = original_length;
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

    buf->seek(buf, offset.l, 0);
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

  /* A new name has 16 characters at most, like on a real drive. Check the */
  /* length first: Behind a short name there is the old name.              */
  if (ustrlen(newname) > CBM_NAME_LENGTH)
    newname[CBM_NAME_LENGTH] = 0;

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

    int match = 1;

   {
      unsigned char *a = (unsigned char *) oldname;
      unsigned char *b = (unsigned char *) newname;

      while (match)
      {
         unsigned char aa = *a;
         unsigned char bb = *b;
         if (bb >= ('A'+128) && bb <= ('Z'+128))          /* Convert to upper case */
            bb -= 0x80;
         if (aa >= ('A'+128) && aa <= ('Z'+128))          /* Convert to upper case */
            aa -= 0x20;
         if(aa!= bb)
            match=0;
         if (!aa) break;
         if (!bb) break;
         a++; b++;
      }
   }

  /* Don't allow an empty new name */
  /* The 1541 renames the file to "=" in this case, but I consider that a bug. */
  if (ustrlen(newname) == 0) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }
  if (*newname == 160) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  /* Check if the new name already exists */
  if (!match) {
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

static void parse_lock(void) {
  path_t path;
  uint8_t *name;
  cbmdirent_t dent;
  uint8_t attr;

  clean_cmdbuffer();

  if (parse_path(command_buffer+1, &path, &name, 0))
    return;

  /* Clear the FNF */
  set_error(ERROR_OK);

  /* Check if the old name exists */
  if (first_match(&path, name, FLAG_HIDDEN, &dent))
    return;

  attr = dent.typeflags ^ FLAG_RO;

  set_attrib(&path, &dent, attr);
}

static void parse_set_header(int off) {
  path_t path;
  uint8_t *name, *id;

  clean_cmdbuffer();

  if (parse_path(command_buffer+off, &path, &name, 0))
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

  if (ustrlen(name) > 16) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  if (id) if (ustrlen(id) > 5) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  /* Clear the FNF */
  set_error(ERROR_OK);

  set_headername(&path, name, id);
}

static void parse_ehide(void) {
  path_t path;
  uint8_t *name;
  cbmdirent_t dent;
  uint8_t attr;

  clean_cmdbuffer();

  if (parse_path(command_buffer+2, &path, &name, 0))
    return;

  /* Clear the FNF */
  set_error(ERROR_OK);

  /* Check if the old name exists */
  if (first_match(&path, name, FLAG_HIDDEN, &dent))
    return;

  attr = dent.typeflags ^ FLAG_HIDDEN;;

  set_attrib(&path, &dent, attr);
}

static void parse_elock(void) {
  cbmdirent_t dent;
  int8_t  res;
  uint8_t *filename,*tmp,*name;
  path_t  path;
  uint8_t attr;

  clean_cmdbuffer();

  filename = ustr1tok(command_buffer+2,',',&tmp);

  set_dirty_led(1);
  
  /* Loop over all file names */
  set_error(ERROR_OK);
  while (filename != NULL) {
    parse_path(filename, &path, &name, 0);
    
    if (name[0] == '$')
    {
         set_attrib(&path, NULL, 1);
    }
    else
    {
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
         attr = dent.typeflags | FLAG_RO;
         set_attrib(&path, &dent, attr);
       }
    }

    filename = ustr1tok(NULL,',',&tmp);
  }
}

static void parse_eunlock(void) {
  cbmdirent_t dent;
  int8_t  res;
  uint8_t *filename,*tmp,*name;
  path_t  path;
  uint8_t attr;

  clean_cmdbuffer();

  filename = ustr1tok(command_buffer+2,',',&tmp);

  set_dirty_led(1);
  
  /* Loop over all file names */
  set_error(ERROR_OK);
  while (filename != NULL) {
    parse_path(filename, &path, &name, 0);
    
    if (name[0] == '$')
    {
         set_attrib(&path, NULL, 0);
    }
    else
    {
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
         attr = dent.typeflags & ~FLAG_RO;
         set_attrib(&path, &dent, attr);
       }
    }

    filename = ustr1tok(NULL,',',&tmp);
  }
}


static void parse_attr(void) {
  path_t path;
  uint8_t *name;
  cbmdirent_t dent;
  uint8_t attr;
  unsigned char *p;

  clean_cmdbuffer();

  /* Find the boundary between the names */
  name = ustrchr(command_buffer,'=');
  if (name == NULL) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }
  *name++ = 0;
  attr = 0;
  
  p=command_buffer+2;
  while (*p)
  {
     if (*p == 'H') attr |= FLAG_HIDDEN;
     if (*p == 'R') attr |= FLAG_RO;
     if (*p == 'A') attr |= 0x10;
     ++p;
  }

  if (parse_path(name, &path, &name, 0))
    return;

  /* Clear the FNF */
  set_error(ERROR_OK);

  /* Check if the old name exists */
  if (first_match(&path, name, FLAG_HIDDEN, &dent))
    return;

  set_attrib(&path, &dent, attr);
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

//------- by Poldi -----------------------------------
#ifdef CONFIG_LCD_DISPLAY
  case 'L': /* ISO 8601 format send to LCD */

//     DS_CLR;
     lcd_gotoxy(0,0);
     char Buffer4RTC[4];
     register uint8_t i;
    for (i=0;i<10;i++) {
    //Print RTC: yyyy-mm-dd
    lcd_gotoxy(0,0);
    DS_PUTSP("RTC: ");
    utoa((time.tm_year+1900),Buffer4RTC,10);
    DS_PUTS((char *) Buffer4RTC);
    DS_PUTSP("-");
    utoa((time.tm_mon+1),Buffer4RTC,10);
    if (time.tm_mon < 9) DS_PUTSP("0");
    DS_PUTS((char *) Buffer4RTC);
    DS_PUTSP("-");
    utoa(time.tm_mday,Buffer4RTC,10);
    if (time.tm_mday < 10) DS_PUTSP("0"); 
    DS_PUTS((char *) Buffer4RTC);
    DS_PUTSP("     ");
// New line DOW. hh:mm:ss
    lcd_gotoxy(0,1);
    memcpy_P(Buffer4RTC, downames + 4*time.tm_wday, 3);
    DS_PUTS((char *) Buffer4RTC);
    lcd_gotoxy(3,1);
    DS_PUTSP(". ");
    utoa(time.tm_hour,Buffer4RTC,10);
    DS_PUTS((char *) Buffer4RTC);
    DS_PUTSP(":");
    utoa(time.tm_min,Buffer4RTC,10);
    if (time.tm_min < 10) DS_PUTSP("0");
    DS_PUTS((char *) Buffer4RTC);
    DS_PUTSP(":");
    utoa(time.tm_sec,Buffer4RTC,10);
    if (time.tm_sec < 10) DS_PUTSP("0");
    DS_PUTS((char *) Buffer4RTC);
    DS_PUTSP("     ");
  read_rtc(&time);
  }
 if (ustrlen(restore_display_data) == 0) {
    DS_TITLE;
    }
    else {
    DS_CD((char *)restore_display_data);
    }
    DS_READY(device_address);
  break;
#endif
//---------------------------------------------------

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
    if (command_length < 26) { // Allow dropping the AM/PM marker for 24h format - 27 changed to 26 by Poldi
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
      globalflagsInt &= (uint8_t)~VC20MODE;
      break;

    case '-':
      globalflagsInt |= VC20MODE;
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
    free_multiple_buffers(FMB_DEV_USER);
    set_error(ERROR_DOSVERSION);
    break;

  case 202: /* Shift-J */
    /* The real hard reset command */
    system_reset();
    break;

  case '0':
    /* U0 - only device address changes for now */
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
    }
    /* Fall through */

  default:
    set_error(ERROR_SYNTAX_UNKNOWN);
    break;
  }
}

int8_t lockXE = 0;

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
  case 'T':
    /* Text */
    str = command_buffer+3;
    if (command_buffer[2]=='1')
    {
      DS_SHOW(0,(char *)str);
    }
    if (command_buffer[2]=='2')
    {
      DS_SHOW(1,(char *)str);
    }
    if (command_buffer[2]=='C')
    {
      DS_CTRL((char *)str);
    }
// Restore directory or image name on the LCD screen, Poldi 11.1.2022
    if (command_buffer[2]=='R')
    {
           DS_CD((char *)restore_display_data);
           DS_READY(device_address);
    }
// LCD type ?, Poldi 13.1.2023
    if (command_buffer[2]=='L')
    {
    if (lcd_controller_type()==0) {
    set_error(ERROR_NO_LCD);
    break;
    }
    if (lcd_controller_type()==4) {
    set_error(ERROR_HD44780);
    DS_TITLE;
    DS_SHOWP(1,"with HD44780");
    break;
    }
    else {
    set_error(ERROR_ST7036);
    DS_TITLE;
    DS_SHOWP(1,"with ST7036");

    break;
    }

    }


    break;

  case 'A':
    /* About */
    DS_TITLE;
    DS_SHOWP(1,"2009 by S. Bader");
    break;

  case 'G':
    /* Greetings / Credits */
    DS_SHOWP(0,"Credits 2 Unseen");
    DS_SHOWP(1," and Shadowolf!");
    break;

  case 'X':
    /* eee */
    DS_EEE;
    break;

  case 'B':
    /* Show the Boot Logo, by Poldi */
    DS_Logo;
    break;

  case 'C':
    /* andi6510: LCD contrast */
    str = command_buffer + 2;
    num = parse_number(&str);
    if (num < 64)
    {
      char buf[3];
      buf[0]='0'+num/10;
      buf[1]='0'+num%10;
      buf[2]=0;
      DS_SHOWP(1,"Contrast: ");
      DS_PUTS(buf);
      DS_CONTRAST(num);
    } else {
      set_error(ERROR_SYNTAX_UNABLE);
    }
    break;
#endif


  case 'E':
    /* Change file extension mode */
    str = command_buffer+2;
    if (*str == 'L') {
      lockXE = 1;
    } else if (*str == 'U') {
      lockXE = 0;
    } else if (*str == 'T') {
      str++;
      if (*str == '+') {
        globalflags |= CHECK_TYPE;
      } else if (*str == '-') {
        globalflags &= (uint8_t)~CHECK_TYPE;
      }
#ifdef CONFIG_CVT
    } else if (*str == 'C') {
      /* XEC+: CVT files are listed with their file name, XEC-: with the name inside */
      str++;
      if (*str == '+') {
        globalflags |= CVT_FSNAME;
      } else if (*str == '-') {
        globalflags &= (uint8_t)~CVT_FSNAME;
      }
#endif
#ifdef CONFIG_XEB
    } else if (*str == 'B') {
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
#endif
    } else if (!lockXE) {
      if (*str == '+') {
        globalflags |= EXTENSION_HIDING;
      } else if (*str == '-') {
        globalflags &= (uint8_t)~EXTENSION_HIDING;
      } else {
        num = parse_number(&str);
        if (num > 5) {
          set_error(ERROR_SYNTAX_UNKNOWN);
        } else {
          file_extension_mode = num;
          if (num >= 3)
            globalflags |= EXTENSION_HIDING;
        }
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
    /* image-as-directory mode, locked by XEL like the extension mode */
    /* (software that sends XI0 at startup would undo XI3/XI4)       */
    if (lockXE)
      break;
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
    /* Set Rom-file: XR<anything>:name, so that the commands of */
    /* CONFIG_MD_IDENT (XR1581:name, XRALL:) work with the one file */
    str = ustrchr(command_buffer + 2, ':');
    if (str) {
      if (ustrlen(str + 1) > ROM_NAME_LENGTH) {
        set_error(ERROR_SYNTAX_TOOLONG);
      } else {
        ustrcpy(rom_filename, str + 1);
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

  case 'P':
    /* XP+/-: compare file names by PETSCII equivalence classes */
    num = parse_bool();
    if (num != 255) {
      if (num)
        globalflags |= PETSCII_CLASSES;
      else
        globalflags &= (uint8_t)~PETSCII_CLASSES;

      set_error_ts(ERROR_STATUS,MD_CUR_ADDRESS,0);
    }
    break;

#ifdef CONFIG_CMD_LOG
  case 'K':
    /* XK+/XK-: log bus commands to CMDLOG.TXT */
    num = parse_bool();
    if (num != 255) {
      if (!num) {
        globalflagsInt &= (uint8_t)~CMD_LOG_ON;
      } else if (!(globalflagsInt & CMD_LOG_ON)) {
        globalflagsInt |= CMD_LOG_ON;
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

  case 'L':
    parse_elock();
    break;

  case 'U':
    parse_eunlock();
    break;

  case 'H':
    if (!command_buffer[3])
    {
       str = command_buffer+2;
       if (*str == '+')  globalflags |= D64_WITH_HIDDEN;
       else if (*str == '-')  globalflags &= (uint8_t)~D64_WITH_HIDDEN;
       else set_error(ERROR_SYNTAX_UNKNOWN);
    }
    else
       parse_set_header(2);
    break;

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

#ifndef CONFIG_DISABLE_EC_AND_ET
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

    /* A new name has 16 characters at most, like on a real drive */
    if (ustrlen(dstname) > CBM_NAME_LENGTH)
      dstname[CBM_NAME_LENGTH] = 0;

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
#endif

#ifdef CONFIG_EINFO
/* -------------------------------------------- */
/*  E? - what a file is (FAT: its physical form) */
/* -------------------------------------------- */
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
  clean_cmdbuffer();

  switch (command_buffer[1]) {
#ifdef CONFIG_EINFO
  case '?':
    parse_einfo();
    break;
#endif

#ifndef CONFIG_DISABLE_EC_AND_ET
  case 'T':
    parse_changetype();
    break;

  case 'C':
    parse_convert();
    break;
#endif

  case 'H':
    {
       uint8_t *tmp = command_buffer+2;
       parse_partition(&tmp); 
       if  (*tmp == ':')
          parse_set_header(2);
       else
          parse_ehide();
       break;
    }

  case 'L':
    parse_elock();
    break;

  case 'U':
    parse_eunlock();
    break;

  default:
    set_error(ERROR_SYNTAX_UNKNOWN);
    break;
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

  cmdlog(CMDLOG_COMMAND, 15, command_buffer, command_length);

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
    /* set attribute */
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
    /* Direct sector access (was duplicate in CBM drives) */
    if (command_buffer[1] == ':')
       parse_set_header(1);
#ifdef CONFIG_CMD_DUPLICATE
    else if (isdigit(command_buffer[1]))
       parse_duplicate();
#endif
    else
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
    /* set attribute */
      parse_lock();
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
    if(command_length > 2 && command_buffer[1] == '-') {
      /* Rename Header */
      parse_set_header(3);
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

  case 'T':
#ifdef HAVE_RTC
     if (command_length > 1 && command_buffer[1] == '-')
         parse_time();
      else
#endif
         parse_lock();
    break;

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
