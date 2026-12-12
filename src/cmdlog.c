/* sd2iec - SD/MMC to Commodore serial bus interface/controller

   This program is free software; you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation; version 2 of the License only.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program; if not, write to the Free Software
   Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA


   cmdlog.c: Debug log of bus commands to a file on the card

   With CONFIG_CMD_LOG=y and the log switched on with XK+ every command
   on secondary address 15, every OPEN with its file name and every
   CLOSE is appended to CMDLOG.TXT in the root directory of the first
   FAT volume of the card, one line per entry:

     08/15 K 4D 2D 52 C5 E5 02  M-R...
     08/02 O 24  $
     08/02 C

   device address / secondary address, kind (K command, O open,
   C close), the bytes in hex and as text (non-printable as '.').

   The log pauses while a fastloader is active, it would ruin its
   timing: from the M-W that lets the firmware recognize the drive code
   until the fastloader hands the bus back after its M-E. Everything
   before and after is logged, also commands sent between two runs of
   the same fastloader (e.g. M-R by GEOS outside its turbo).

   The log is off at power-on. XK+ switches it on and is logged itself,
   XK- is the last line before it is off again, so both mark where a
   run starts and ends.

   The bus waits while the drive works on a command, so writing to the
   card costs only time, the protocol does not notice it. Delete the
   file from time to time, it is never truncated.

   This is a debugging aid and not meant for normal firmware builds.

*/

#include <stdint.h>
#include "config.h"
#ifdef CONFIG_HAVE_IEC
#  include "fastloader.h"
#endif
#include "ff.h"
#include "multidrive.h"
#include "parser.h"
#include "cmdlog.h"
#include "flags.h"

static FIL     logfile;
static uint8_t line[24];
static uint8_t pos;

static void flush(void) {
  UINT written;

  if (pos)
    f_write(&logfile, line, pos, &written);
  pos = 0;
}

static void put(uint8_t c) {
  line[pos++] = c;
  if (pos == sizeof(line))
    flush();
}

static void put_hex(uint8_t v) {
  uint8_t d = v >> 4;
  put(d < 10 ? '0' + d : 'A' - 10 + d);
  d = v & 15;
  put(d < 10 ? '0' + d : 'A' - 10 + d);
}

static void put_dec2(uint8_t v) {
  put('0' + v / 10);
  put('0' + v % 10);
}

void cmdlog(uint8_t kind, uint8_t secondary, const uint8_t *data, uint8_t len) {
  uint8_t i;
  DWORD   dir;
  FRESULT res;

  if (!(globalflagsInt & CMD_LOG_ON))
    return;

#ifdef CONFIG_HAVE_IEC
  if (detected_loader != FL_NONE)
    return;
#endif

  /* FatFs strips a leading '/' (_USE_CHDIR is 0) and then resolves the */
  /* name relative to curr_dir: point it to the root for the open only. */
  dir = fatvol[0].curr_dir;
  fatvol[0].curr_dir = 0;
  res = f_open(&fatvol[0], &logfile, (const UCHAR *)"CMDLOG.TXT",
               FA_WRITE | FA_OPEN_ALWAYS);
  fatvol[0].curr_dir = dir;
  if (res != FR_OK)
    return;

  f_lseek(&logfile, logfile.fsize);

  pos = 0;
  put_dec2(MD_CUR_ADDRESS);
  put('/');
  put_dec2(secondary);
  put(' ');
  put(kind);
  for (i = 0; i < len; i++) {
    put(' ');
    put_hex(data[i]);
  }
  if (len) {
    put(' ');
    put(' ');
    for (i = 0; i < len; i++)
      put(data[i] >= 0x20 && data[i] < 0x7f ? data[i] : '.');
  }
  put('\r');
  put('\n');
  flush();

  f_close(&logfile);
}
