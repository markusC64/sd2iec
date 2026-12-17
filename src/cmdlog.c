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
     08/15 A 30 30  00
     08/02 O 24  $
     08/02 A 30 30 2C 20 4F 4B 2C 30 30 2C 30 30 0D  00, OK,00,00.
     08/02 C

   device address / secondary address, kind (K command, O open,
   A answer, C close, L fastloader), the bytes in hex and as text
   (non-printable as '.'). The answer follows every logged command and
   OPEN: it is what the error channel holds once the command is done,
   the status message or, after M-R, the bytes read.

   Everything sent on the command channel is logged, also the M-W
   blocks of a fastloader and its M-E. What a fastloader does once it
   runs is not: writing to the card would ruin its timing. In its place
   an L line follows the command that started it (M-E, U3-U8, UC-UH):

     08/15 K 4D 2D 45 00 03 0D  M-E...
     08/15 L 11 03 00 98 04
     08/15 A 30 30 2C 20 4F 4B 2C 30 30 2C 30 30 0D  00, OK,00,00.

   with the loader number of the firmware (enum fastloaderid_t), the
   start address and the CRC of the uploaded code, the same CRC an
   unknown drive code reports as track and sector. A command that may
   start a fastloader is kept in RAM and written together with its L
   and A lines once it is done, so the card is never written between
   the command and the start of the fastloader. A fastloader that never
   returns (until a reset) leaves no K, L and A line.

   The log is off at power-on. XK+ switches it on and is logged itself,
   XK- is the last line before it is off again, so both mark where a
   run starts and ends.

   The bus waits while the drive works on a command, so writing to the
   card costs only time, the protocol does not notice it. Delete the
   file from time to time, it is never truncated.

   This is a debugging aid and not meant for normal firmware builds.

*/

#include <stdint.h>
#include <string.h>
#include "config.h"
#include "buffers.h"
#include "errormsg.h"
#include "ff.h"
#include "multidrive.h"
#include "parser.h"
#include "cmdlog.h"
#include "flags.h"

static FIL     logfile;
static uint8_t line[24];
static uint8_t pos;
static uint8_t answer_sa = 0xff; /* secondary of an entry waiting for its answer */

/* A command that may start a fastloader, written after it is done */
#define PEND_SIZE 16
static uint8_t pend[PEND_SIZE];
static uint8_t pend_len;          /* 0: nothing pending */

/* The fastloader started by that command */
static uint8_t  loader_busy;      /* non-zero while it runs   */
static uint8_t  loader_id;        /* 0 (FL_NONE): none started */
static uint16_t loader_addr;
static uint16_t loader_crc;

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

/* Non-zero if nothing may be logged now */
static uint8_t log_off(void) {
  return !(globalflagsInt & CMD_LOG_ON) || loader_busy;
}

/* Non-zero for a command that may start a fastloader */
static uint8_t starts_loader(const uint8_t *data, uint8_t len) {
  if (len >= 3 && data[0] == 'M' && data[1] == '-' && data[2] == 'E')
    return 1;
  if (len >= 2 && data[0] == 'U' &&
      ((data[1] >= '3' && data[1] <= '8') || (data[1] >= 'C' && data[1] <= 'H')))
    return 1;
  return 0;
}

static void write_entry(uint8_t kind, uint8_t secondary, const uint8_t *data, uint8_t len) {
  uint8_t i;
  DWORD   dir;
  FRESULT res;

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
  if (len && kind != CMDLOG_LOADER) {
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

void cmdlog(uint8_t kind, uint8_t secondary, const uint8_t *data, uint8_t len) {
  if (log_off())
    return;

  if (kind != CMDLOG_CLOSE)
    answer_sa = secondary;

  if (kind == CMDLOG_COMMAND && starts_loader(data, len)) {
    /* keep it, the card may not be written before a fastloader starts */
    if (len > PEND_SIZE)
      len = PEND_SIZE;
    memcpy(pend, data, len);
    pend_len = len;
    loader_id = 0;
    return;
  }

  write_entry(kind, secondary, data, len);
}

/* Called before a fastloader handler is searched and run */
void cmdlog_loader_start(uint8_t loader, uint16_t address, uint16_t crc) {
  loader_id   = loader;
  loader_addr = address;
  loader_crc  = crc;
  loader_busy = 1;
}

void cmdlog_loader_end(void) {
  loader_busy = 0;
}

/* Called after a command or OPEN has been carried out: log what the */
/* error channel holds now, which is what the host reads next. For  */
/* M-R these are the bytes read, clamped to the size of the buffer. */
void cmdlog_answer(void) {
  uint8_t  sa = answer_sa;
  uint16_t len;

  /* a fastloader may open files: not its answers, keep the pending ones */
  if (loader_busy)
    return;

  answer_sa = 0xff;
  if (log_off()) {
    pend_len = 0;
    return;
  }

  if (pend_len) {
    write_entry(CMDLOG_COMMAND, 15, pend, pend_len);
    pend_len = 0;
    if (loader_id) {
      uint8_t data[5];

      data[0] = loader_id;
      data[1] = loader_addr >> 8;
      data[2] = loader_addr & 0xff;
      data[3] = loader_crc >> 8;
      data[4] = loader_crc & 0xff;
      write_entry(CMDLOG_LOADER, 15, data, sizeof(data));
      loader_id = 0;
    }
  }

  if (sa == 0xff)
    return;

  len = buffers[ERRORBUFFER_IDX].lastused + 1;
  if (len > sizeof(error_buffer))
    len = sizeof(error_buffer);
  write_entry(CMDLOG_ANSWER, sa, buffers[ERRORBUFFER_IDX].data, len);
}
