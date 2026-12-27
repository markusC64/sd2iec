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


   lp.c: LP devices - everything sent to an address recorded in a file

   An LP device ("XV+4:LP=//PRINT/LOG,S") is a bus address that only
   listens, like a printer or a plotter. Everything sent to it is
   appended to one file, with the events of the bus around it (see
   lp.h): what a printer would have made of it is decided later, on a
   computer, by a program that knows that printer. The file is never
   changed automatically: a new file needs a new XV.

   The file is a normal file of the slot of the device, opened and
   written like an OPEN ...,A from the bus, so it follows the XE mode
   (x00 header or type extension) like every other file. It stays open
   in a sticky system buffer; two seconds after the last byte its data
   is written to the card, so switching off loses nothing older.

   A write error (card full, write protected) is shown with the error
   LED, the data of that bus phase is lost. The next phase tries again.
*/

#include <stdint.h>
#include <string.h>
#include "config.h"
#include "buffers.h"
#include "dirent.h"
#include "errormsg.h"
#include "fatops.h"
#include "ff.h"
#include "led.h"
#include "multidrive.h"
#include "parser.h"
#include "rtc.h"
#include "timer.h"
#include "ustring.h"
#include "wrapops.h"
#include "lp.h"

#define BUFFER_SYS_LP   (BUFFER_SEC_SYSTEM + 5)
#define LP_SYNC_DELAY   2          /* seconds without data before the sync */

typedef struct {
  buffer_t *buf;                   /* open file, NULL: not open          */
  tick_t   last;                   /* start of the second being counted  */
  uint16_t idle;                   /* whole seconds without an event     */
  uint8_t  type;                   /* TYPE_SEQ, TYPE_PRG or TYPE_USR      */
  uint8_t  mode;                   /* event code of the following bytes   */
                                   /*   in the file, 0: none yet          */
  uint8_t  phase;                  /* event code of the current bus phase */
  uint8_t  fresh;                  /* a bus phase began: its code is      */
                                   /*   written even if it is the same    */
  uint8_t  broken;                 /* writing failed in this bus phase    */
  uint8_t  name[CBM_NAME_LENGTH + 1];
} lp_t;

static lp_t lp[MD_MAX_DEVICES];

/* the buffer may have been freed under us (card change, write error) */
static uint8_t is_open(uint8_t dev) {
  buffer_t *buf = lp[dev].buf;

  if (buf && buf->allocated && buf->secondary == BUFFER_SYS_LP &&
      buf->device == dev)
    return 1;
  lp[dev].buf = NULL;
  return 0;
}

/* count the whole seconds since the last event */
static void count_idle(lp_t *st) {
  tick_t now = getticks();

  while ((tick_t)(now - st->last) >= HZ) {
    st->last += HZ;
    if (st->idle != 0xffff)
      st->idle++;
  }
}

/* a write error: the error LED, the file is closed (refill freed it), */
/* the rest of the bus phase is dropped                               */
static void failed(uint8_t dev) {
  if (is_open(dev))
    free_buffer(lp[dev].buf);  // after a failed refill it is free already
  lp[dev].buf    = NULL;
  lp[dev].broken = 1;
  set_error_led(1);
}

static void put(uint8_t dev, uint8_t c) {
  buffer_t *buf = lp[dev].buf;

  if (buf == NULL)
    return;

  buf->data[buf->position] = c;
  mark_buffer_dirty(buf);
  if (buf->lastused < buf->position)
    buf->lastused = buf->position;
  buf->position++;

  /* position wrapped: the buffer is full */
  if (buf->position == 0) {
    buf->mustflush = 1;
    if (buf->refill(buf))
      failed(dev);
  }
}

static void put_event(uint8_t dev, uint8_t code) {
  put(dev, LP_ESC);
  put(dev, code);
}

/* date and time, if there is a clock */
static void put_time(uint8_t dev) {
#ifdef HAVE_RTC
  struct tm t;

  if (rtc_state != RTC_OK)
    return;
  read_rtc(&t);
  put_event(dev, LP_E_TIME);
  put(dev, t.tm_year);
  put(dev, t.tm_mon + 1);
  put(dev, t.tm_mday);
  put(dev, t.tm_hour);
  put(dev, t.tm_min);
  put(dev, t.tm_sec);
#else
  (void)dev;
#endif
}

/* Open the file like OPEN ...,A: append if it exists, else create it. */
/* A new file starts with the format marker, else the recording is     */
/* marked as continued. Returns 0 on failure (error LED).              */
static uint8_t open_file(uint8_t dev) {
  lp_t        *st = &lp[dev];
  path_t      path;
  cbmdirent_t dent;
  buffer_t    *buf;
  int8_t      res;
  uint8_t     slot = md_dev[dev].cur_part;

  if (slot == MD_NO_SLOT || partition[slot].fop != &fatops)
    goto fail;

  buf = alloc_system_buffer();
  if (buf == NULL)
    goto fail;
  buf->secondary = BUFFER_SYS_LP;
  buf->device    = dev;

  path.part = slot;
  path.dir  = partition[slot].current_dir;

  /* the same search as file_open, without directories and the like */
  res = first_match(&path, st->name, FLAG_HIDDEN, &dent);
  while (res == 0 &&
         ((dent.typeflags & TYPE_MASK) == TYPE_DEL ||
          (dent.typeflags & TYPE_MASK) == TYPE_INV ||
          (dent.typeflags & TYPE_MASK) == TYPE_DIR))
    res = next_match(&matchdh, st->name, NULL, NULL, FLAG_HIDDEN, &dent);

  if (res > 0) {
    free_buffer(buf);          // the directory cannot be read
    goto fail;
  }
  set_error(ERROR_OK);         // first_match: FILE NOT FOUND
  if (res == 0) {
    if ((dent.typeflags & TYPE_MASK) != st->type) {
      free_buffer(buf);
      goto fail;               // like 64,FILE TYPE MISMATCH
    }
    open_write(&path, &dent, st->type, buf, 1);
  } else {
    memset(&dent, 0, sizeof(dent));
    ustrcpy(dent.name, st->name);
    open_write(&path, &dent, st->type, buf, 0);
  }
  if (current_error != ERROR_OK) {
    free_buffer(buf);
    goto fail;
  }

  /* data starts at offset 2 like with every other file */
  buf->position = 2;
  buf->lastused = 2;
  st->buf  = buf;
  st->mode = 0;

  if (res == 0) {
    put_event(dev, LP_E_REOPEN);
  } else {
    put_event(dev, LP_E_MAGIC);
    put(dev, 'C');
    put(dev, 'P');
    put(dev, 'R');
    put(dev, 'T');
    put(dev, LP_VERSION);
  }
  put_time(dev);
  return st->buf != NULL;

 fail:
  failed(dev);
  return 0;
}

/**
 * event - prepare the file for an event or the next data byte
 * @dev : LP device
 * @code: event code the following bytes belong to
 *
 * Opens the file if required, writes a pause that happened before and
 * the code if it differs from the one before or a new bus phase begins
 * with it. Returns 0 if the file cannot be written. The error channel of the device is used, it has
 * none of its own on the bus.
 */
static uint8_t event(uint8_t dev, uint8_t code) {
  lp_t *st = &lp[dev];

  if (st->broken)
    return 0;
  count_idle(st);
  if (!is_open(dev)) {
    if (!open_file(dev))
      return 0;
  } else if (st->idle) {
    put_event(dev, LP_E_PAUSE);
    put(dev, st->idle >> 8);
    put(dev, st->idle & 0xff);
    put_time(dev);
  }
  st->idle = 0;
  st->last = getticks();

  if (code != st->mode || st->fresh) {
    put_event(dev, code);
    st->mode  = code;
    st->fresh = 0;
  }
  return st->buf != NULL;
}

void lp_configure(uint8_t dev, const uint8_t *name, uint8_t type) {
  lp_t *st = &lp[dev];

  lp_close(dev);
  memset(st, 0, sizeof(*st));
  ustrncpy(st->name, name, CBM_NAME_LENGTH);
  st->type = type;
}

void lp_close(uint8_t dev) {
  uint8_t err   = current_error;
  uint8_t track = current_error_track;
  uint8_t sect  = current_error_sector;
  uint8_t res;

  if (!is_open(dev))
    return;

  res = lp[dev].buf->cleanup(lp[dev].buf);
  free_buffer(lp[dev].buf);
  lp[dev].buf = NULL;
  set_error_ts(err, track, sect);
  if (res)
    set_error_led(1);
}

void lp_close_all(void) {
  uint8_t i;

  for (i = 0; i < MD_MAX_DEVICES; i++)
    if (md_dev[i].address && md_dev[i].lp)
      lp_close(i);
}

void lp_forget(void) {
  uint8_t i;

  for (i = 0; i < MD_MAX_DEVICES; i++)
    if (is_open(i))
      free_buffer(lp[i].buf);
  memset(lp, 0, sizeof(lp));
}

void lp_listen(uint8_t dev, uint8_t code) {
  lp[dev].phase  = code;
  lp[dev].broken = 0;          // try again
  lp[dev].fresh  = 1;          // recorded also if no data follows
  event(dev, code);
}

void lp_byte(uint8_t dev, uint8_t c) {
  if (!event(dev, lp[dev].phase))
    return;
  put(dev, c);
  if (c == LP_ESC)
    put(dev, LP_E_ZERO);
}

void lp_closecmd(uint8_t dev, uint8_t sa) {
  lp[dev].broken = 0;
  lp[dev].fresh  = 1;
  event(dev, LP_E_CLOSE + (sa & 0x0f));
}

void lp_tick(void) {
  uint8_t i;

  for (i = 0; i < MD_MAX_DEVICES; i++) {
    if (!md_dev[i].address || !md_dev[i].lp || !is_open(i))
      continue;

    count_idle(&lp[i]);
    if (lp[i].buf->dirty && lp[i].idle >= LP_SYNC_DELAY) {
      /* the error channel belongs to the addressed device */
      uint8_t err   = current_error;
      uint8_t track = current_error_track;
      uint8_t sect  = current_error_sector;

      if (lp[i].buf->refill(lp[i].buf) ||
          f_sync(&lp[i].buf->pvt.fat.fh) != FR_OK) {
        set_error_ts(err, track, sect);
        failed(i);
      }
    }
  }
}
