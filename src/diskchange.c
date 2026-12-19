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


   diskchange.c: Disk image changer

*/

#include <stdbool.h>
#include <string.h>
#include "config.h"
#include "buffers.h"
#include "display.h"
#include "display_lcd.h"
#include "multidrive.h"
#include "doscmd.h"
#include "errormsg.h"
#include "fatops.h"
#include "flags.h"
#include "ff.h"
#include "gcccompat.h"
#include "led.h"
#include "parser.h"
#include "progmem.h"
#include "timer.h"
#include "utils.h"
#include "ustring.h"
#include "diskchange.h"

_Static_assert(CONFIG_COMMAND_BUFFER_SIZE < 256, "command buffer too large");

#define MAX_LINE_LEN (CONFIG_COMMAND_BUFFER_SIZE - 1)

static const char PROGMEM autoswap_lst_name[] = "AUTOSWAP.LST";
static const char PROGMEM autoswap_gen_name[] = "AUTOSWAP.GEN"; // FIXME: must be 15 chars or less
static const char PROGMEM NONSTRING petscii_marker[8]   = "#PETSCII";

static FIL     swaplist;
static path_t  swappath;
static uint8_t linenum;

#define BLINK_BACKWARD 1
#define BLINK_FORWARD  2
#define BLINK_HOME     3

static void confirm_blink(uint8_t type) {
  uint8_t i;

  for (i=0;i<2;i++) {
    tick_t targettime;

#ifdef SINGLE_LED
    (void)type;
    set_dirty_led(1);
#else
    if (!i || type & 1)
      set_dirty_led(1);
    if (!i || type & 2)
      set_busy_led(1);
#endif
    targettime = getticks() + MS_TO_TICKS(100);
    while (time_before(getticks(),targettime)) ;

    set_dirty_led(0);
    set_busy_led(0);
    targettime = getticks() + MS_TO_TICKS(100);
    while (time_before(getticks(),targettime)) ;
  }
}

static bool mount_line_here(void) {
  FRESULT res;
  UINT bytesread;
  uint8_t *buffer_start;
  uint16_t curpos; /* offset of current line in swaplist */
  bool got_colon = false;
  bool seen_nonwhite = false;
  bool is_comment = false;
  uint8_t olderror;

  /* a partition of a container image cannot be swapped */
  if (md_in_container(swappath.part))
    return false;

  /* allocate work area */
  buffer_t* readbuf = alloc_buffer();

  if (!readbuf) {
    return false;
  }

  curpos = 0;
  buffer_start = readbuf->data;
  globalflagsInt |= SWAPLIST_ASCII;
  buffer_start[MAX_LINE_LEN] = 0;

  uint8_t effective_line = 0;
  while (effective_line <= linenum) {
    uint8_t* strend = NULL;
    uint8_t* str = buffer_start;

    res = f_lseek(&swaplist, curpos);
    if (res != FR_OK) {
      parse_error(res, 1);
      return false;
    }

    res = f_read(&swaplist, str, MAX_LINE_LEN, &bytesread);
    if (res != FR_OK) {
      parse_error(res, 1);
      return false;
    }

    /* Terminate string in buffer */
    if (bytesread < MAX_LINE_LEN)
      str[bytesread] = 0;

    if (bytesread == 0) {
      if (linenum == 255) {
        /* Last entry requested, found it */
        linenum = effective_line - 1;
      } else {
        /* End of file - restart loop to read the first entry */
        linenum = 0;
      }
      effective_line = 0;
      curpos = 0;
      continue;
    }

    /* parse line */
    is_comment = false;
    got_colon = false;
    seen_nonwhite = false;

    while (*str && *str != '\r' && *str != '\n') {
      if (*str == ':')
        got_colon = true;

      if (*str == ';' && !seen_nonwhite) {
        is_comment = true;
      }

      if (*str != ' ' && *str != '\t') {
        seen_nonwhite = true;
      }

      str++;
    }

    strend = str;

    /* Skip line terminator */
    while (*str == '\r' || *str == '\n') str++;

    /* check for PETSCII marker */
    if (curpos == 0) {
      if (!memcmp_P(buffer_start, petscii_marker, sizeof(petscii_marker))) {
        /* swaplist is in PETSCII, ignore this line */
        globalflagsInt &= ~SWAPLIST_ASCII;
        is_comment = true;
      }
    }

    curpos += str - buffer_start;

    if (!is_comment) {
      /* an actual entry, copy it in case it is the last one in the file */
      effective_line += 1;
      *strend = 0;
      memcpy(command_buffer + 1, buffer_start, strend - buffer_start + 1);
    }
  }

  olderror = current_error;
  current_error = ERROR_OK;

  DS_HOLD(1);
  if (partition[swappath.part].fop != &fatops)
    image_unmount(swappath.part);

  if (current_error != ERROR_OK) {
    DS_HOLD(0);
    return false;
  }

  /* Start in the partition+directory of the swap list */
  current_part = swappath.part;
  display_current_part(current_part);
  partition[current_part].current_dir = swappath.dir;

  /* add a colon if neccessary */
  buffer_start = command_buffer + 1;
  if (!got_colon && *buffer_start != '/') {
    command_buffer[0] = ':';
    buffer_start--;
  }

  /* recode entry if neccessary */
  if (globalflagsInt & SWAPLIST_ASCII) {
#ifdef CONFIG_XE5
    if (file_extension_mode == 5)
      fat_to_petscii(buffer_start);
    else
#endif
      asc2pet(buffer_start);
  }

  /* parse and change */
  do_chdir(buffer_start);
  DS_HOLD(0);

  bool success = current_error == ERROR_OK;
#ifdef CONFIG_LCD_DISPLAY
  if (!success) {
    path_t dirpath;

    dirpath.part    = current_part;
    dirpath.dir.fat = partition[current_part].current_dir.fat;
    DS_CDIR(&dirpath);
  }
#endif
  set_error(olderror);

  return success;
}

/**
 * mount_line - mount the image of the current line of the swap list
 *
 * The buttons work from the idle loop, where the current device is the
 * one addressed last. With multiple devices the swap list belongs to
 * the device of its drive, so that one is selected for the change: its
 * current partition becomes the drive of the list, it gets the error
 * message, and only its channels are closed.
 */
static bool mount_line(void) {
#ifdef CONFIG_MULTIDRIVE
  uint8_t prev = md_cur;
  bool    ok;

  if (md_active && swappath.part < MD_MAX_SLOTS &&
      md_slot_dev[swappath.part] != MD_NO_DEVICE)
    md_select(md_slot_dev[swappath.part]);
  ok = mount_line_here();
  md_select(prev);
  return ok;
#else
  return mount_line_here();
#endif
}

#ifdef CONFIG_XE5
/* Write an 8.3 name to a swap list of extension mode 5, the directory lists a tilde as code 255 */
static FRESULT write_short_name(FIL *fh, uint8_t *name, UINT *written) {
  FRESULT res = FR_OK;
  uint8_t *end;

  while (*name && res == FR_OK) {
    if (*name == '~') {
      res = f_write(fh, "{FF}", 4, written);
      end = name + 1;
    } else {
      for (end = name; *end && *end != '~'; end++) ;
      res = f_write(fh, name, end - name, written);
    }

    if (res == FR_OK && *written == 0)
      res = FR_DENIED;

    name = end;
  }

  return res;
}
#endif

/**
 * create_changelist - create a swap list in a directory
 * @path    : path where the swap list should be created
 * @filename: name of the swap list file
 *
 * This function creates a swap list in @path by scanning that
 * directory and writing the names of all disk images it finds
 * into @filename. Returns nonzero if at least one image was found.
 */
static uint8_t create_changelist(path_t *path, uint8_t *filename) {
  FRESULT res;
  FILINFO finfo;
  DIRC dh;
  FIL fh;
  UINT byteswritten;
  uint8_t *name;
  uint8_t found = 0;

  /* open directory */
  res = l_opendir(partition[path->part].fatfs, path->dir.fat, &dh);
  if (res != FR_OK)
    return 0;

  /* scan directory */
  set_busy_led(1);
  finfo.lfn = ops_scratch;

  while (1) {
    res = f_readdir(&dh, &finfo);
    if (res != FR_OK)
      break;

    if (finfo.fname[0] == 0)
      break;

    if (!(finfo.fattrib & AM_DIR)) {
      if (check_imageext(finfo.fname) & IMG_IS_DISK) {
        if (found == 0) {
          /* this is the first image found, create swap list file */
          res = f_open(partition[path->part].fatfs, &fh, filename, FA_WRITE | FA_CREATE_ALWAYS);
          if (res != FR_OK)
            return 0;

          found = 1;
        }

        /* write the name of disk image to file, as the directory lists it */
        if (ops_scratch[0] != 0 &&
#ifdef CONFIG_XE5
            (file_extension_mode == 5 ? fat_petscii_length(ops_scratch)
                                      : ustrlen(ops_scratch)) <= CBM_NAME_LENGTH)
#else
            ustrlen(ops_scratch) <= CBM_NAME_LENGTH)
#endif
          name = ops_scratch;
        else
          name = finfo.fname;

#ifdef CONFIG_XE5
        if (file_extension_mode == 5 && name == finfo.fname)
          res = write_short_name(&fh, name, &byteswritten);
        else
#endif
          res = f_write(&fh, name, ustrlen(name), &byteswritten);

        if (res != FR_OK || byteswritten == 0)
          break;

        /* add line terminator */
        finfo.fname[0] = 0x0d;
        finfo.fname[1] = 0x0a;
        res = f_write(&fh, finfo.fname, 2, &byteswritten);
        if (res != FR_OK || byteswritten == 0)
          break;
      }
    }
  }

  if (found) /* if no image was found, the file was never opened */
    f_close(&fh);

  set_busy_led(0);

  return found;
}

static void set_changelist_internal(path_t *path, uint8_t *filename, uint8_t at_end) {
  FRESULT res;

  /* Assume this isn't the auto-swap list */
  globalflagsInt &= (uint8_t)~AUTOSWAP_ACTIVE;

  /* Remove the old swaplist */
  if (swaplist.obj.fs != NULL) {
    f_close(&swaplist);
    memset(&swaplist,0,sizeof(swaplist));
  }

  if (ustrlen(filename) == 0)
    return;

  /* Open a new swaplist */
  partition[path->part].fatfs->cdir = path->dir.fat;
  res = f_open(partition[path->part].fatfs, &swaplist, filename, FA_READ | FA_OPEN_EXISTING);
  if (res != FR_OK) {
    parse_error(res,1);
    return;
  }
  if (f_size(&swaplist) == 0) {
    f_close(&swaplist);
    memset(&swaplist,0,sizeof(swaplist));
    return;
  }

  /* Remember its directory so relative paths work */
  swappath = *path;

  if (at_end)
    linenum = 255;
  else
    linenum = 0;

  if (mount_line())
    confirm_blink(BLINK_HOME);
}

void set_changelist(path_t *path, uint8_t *filename) {
  set_changelist_internal(path, filename, 0);
}

#ifdef CONFIG_MULTIDRIVE
/**
 * change_own_list - check if the swap list belongs to the current device
 *
 * CD and CP end an automatic swap list, but only on the device whose
 * drive it is for: another device has nothing to do with it.
 */
uint8_t change_own_list(void) {
  return !md_active || swappath.part >= MD_MAX_SLOTS ||
         md_slot_dev[swappath.part] == md_cur;
}
#endif

void change_disk(void) {
  path_t path;

  if (swaplist.obj.fs == NULL) {
    DS_HOLD(1);
    /* No swaplist active, try using AUTOSWAP.LST */
    /* change_disk is called from the IEC idle loop, so ops_scratch is free */
    ustrcpy_P(ops_scratch, autoswap_lst_name);
    path.dir  = partition[current_part].current_dir;
    path.part = current_part;
    if (key_pressed(KEY_PREV))
      set_changelist_internal(&path, ops_scratch, 1);
    else
      set_changelist_internal(&path, ops_scratch, 0);

    if (swaplist.obj.fs == NULL) {
      /* No swap list found, create one if key was "home" */
      if (key_pressed(KEY_HOME)) {
        uint8_t swapname[16]; // FIXME: magic constant

        ustrcpy_P(swapname, autoswap_gen_name);

        if (create_changelist(&path, swapname)) {
          set_changelist_internal(&path, swapname, 0);
          globalflagsInt |= AUTOSWAP_ACTIVE;
        }
      }

      /* reset error and exit */
      set_error(ERROR_OK);
      DS_HOLD(0);
      reset_key(0xff); // <- lazy
      return;
    } else {
      /* Autoswaplist found, mark it as active                */
      /* and exit because the first image is already mounted. */
      globalflagsInt |= AUTOSWAP_ACTIVE;
      DS_HOLD(0);
      reset_key(0xff); // <- lazy
      return;
    }
  }

  /* Mount the next image in the list */
  if (key_pressed(KEY_NEXT)) {
    linenum++;
    reset_key(KEY_NEXT);
    if (mount_line())
      confirm_blink(BLINK_FORWARD);
  } else if (key_pressed(KEY_PREV)) {
    linenum--;
    reset_key(KEY_PREV);
    if (mount_line())
      confirm_blink(BLINK_BACKWARD);
  } else if (key_pressed(KEY_HOME)) {
    linenum = 0;
    reset_key(KEY_HOME);
    if (mount_line())
      confirm_blink(BLINK_HOME);
  }
}

void change_init(void) {
  memset(&swaplist,0,sizeof(swaplist));
  globalflagsInt &= (uint8_t)~AUTOSWAP_ACTIVE;
}

#ifdef CONFIG_MULTIDRIVE
/**
 * change_forget - drop the swap list of a drive
 * @part: partition of the drive, MD_NO_SLOT for every drive
 *
 * Called when a slot of the pool is freed or the drives are set up
 * anew: the slot may belong to another device later, and the buttons
 * would then change its images.
 */
void change_forget(uint8_t part) {
  if (swaplist.obj.fs != NULL && (part == MD_NO_SLOT || part == swappath.part)) {
    f_close(&swaplist);
    change_init();
  }
}
#endif
