/* NODISKEMU - SD/MMC to IEEE-488 interface/controller

   NODISKEMU is a fork of sd2iec by Ingo Korb (et al.), http://sd2iec.de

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


   multidrive.c: Multi-drive support

   The configuration file DRIVES.CFG in the root directory of the card
   assigns a directory or disk image to each drive, one per line:

     # comment
     8:0 = //
     8:1 = //GAMES/ARCHON.D64
     9:1 = //WORK/
     9:2 = 2//BACKUP/
     0:1 = //GAMES/

   Address 0 is the device address of the SD2IEC itself (EEPROM, U0>,
   XW): a single device with several drives keeps its address. Lines
   with that address written as number belong to the same device then.

   The path uses the syntax of the CD command, as typed on the computer
   (names as the computer shows them, written in ASCII), and starts at
   the root directory of a partition of the card. A partition number in
   front of it selects the partition, the first one is the default.

   A device with drive 0 has CBM DOS 2 semantics: single drive or dual
   drive with drive 0 and 1. A device without drive 0 has CMD semantics:
   its drives are partitions 1..9, partition 0 is the current one and
   CP selects it.

   The drives of all devices come from a pool of MD_MAX_SLOTS slots in
   partition[], each pointing to the FAT volume of its partition.
   Without a configuration file nothing changes and the legacy single
   drive behaviour is kept.

   With CONFIG_MD_CONTAINERS a line with drive "*" makes a device of all
   partitions of a container image (D1M, D2M, D4M, RL) at once:

     10:* = //GAMES/COLLECTION.D4M

   The drive numbers are the partition numbers of its table. Such a
   device takes no other drives, the container is mounted completely
   or not at all.

   With CONFIG_MD_IDENT a line "<address>:XR = <identity>" sets the
   identity of a device like XR=<identity> sent to it (see doscmd.c):

     10:XR = VFAT

   The XV commands set up drives without the file (XV+, XV-), read it
   on request (XVL, or another file with XVL:name until the next card
   change) and switch reading it at power-on and card change on or off
   (XVA+/-, saved by XW). A card change always discards the drives set
   up by command.

*/

#include <ctype.h>
#include <stdint.h>
#include <string.h>
#include "config.h"
#include "buffers.h"
#include "bus.h"
#include "d64ops.h"
#include "dirent.h"
#include "diskchange.h"
#include "fileops.h"
#include "doscmd.h"
#include "errormsg.h"
#include "eefs-ops.h"
#include "fatops.h"
#include "ff.h"
#include "filesystem.h"
#include "flags.h"
#include "parser.h"
#include "ustring.h"
#include "utils.h"
#include "lp.h"
#include "multidrive.h"

uint8_t     md_active;
md_device_t md_dev[MD_MAX_DEVICES];
uint8_t     md_slot_dev[MD_MAX_SLOTS];
uint8_t     md_slot_drv[MD_MAX_SLOTS];
uint32_t    md_slot_root[MD_MAX_SLOTS];
uint16_t    md_slot_imgroot;
#ifdef CONFIG_MD_CONTAINERS
uint8_t     md_slot_owner[CONFIG_MAX_PARTITIONS] =
              { [0 ... CONFIG_MAX_PARTITIONS - 1] = MD_NO_SLOT };
md_base_t   md_slot_base[MD_MAX_SLOTS];
uint16_t    md_slot_size[MD_MAX_SLOTS];
uint16_t    md_ctr_mask;
static uint16_t ctr_table[MD_MAX_SLOTS];  /* entered container: its table */
static uint16_t ctr_unit1;                /* bit mask: units of 256 bytes  */
#endif
uint8_t     md_slots;
uint8_t     md_volumes;
uint8_t     md_device_lost;
uint8_t     md_layout_changed;
uint8_t     md_cur;
uint8_t     md_drive_given;
static uint8_t md_merge_own;    /* lines with device_address go to device 0 */
static uint8_t md_implicit;     /* device made from the single drive by XV+ */
static uint8_t load_req;        /* md_load: MD_LOAD_*                       */
static uint8_t *load_name;      /* md_load: XVL:name instead of DRIVES.CFG  */
static uint8_t md_other_cfg;    /* the drives come from such a file         */

static uint8_t first_drive(uint8_t dev);

#if MD_MAX_SLOTS < 2
#  error CONFIG_MAX_PARTITIONS is too small for multi-drive support
#endif

/**
 * md_slot_drive - return the drive number of a partition slot
 * @part: partition index
 *
 * Returns the drive number from the configuration file, 0 for a
 * partition that is not a drive slot.
 */
uint8_t md_slot_drive(uint8_t part) {
  if (part >= md_slots)
    return 0;
  return md_slot_drv[part];
}

/* slot of a drive of a device or MD_NO_SLOT */
static uint8_t find_slot(uint8_t dev, uint8_t drive) {
  uint8_t i;

  for (i = 0; i < md_slots; i++)
    if (md_slot_dev[i] == dev && md_slot_drv[i] == drive)
      return i;
  return MD_NO_SLOT;
}

/**
 * md_drive_slot - return the partition index of a drive number
 * @drive: drive number of the current device
 *
 * With CMD semantics drive 0 is the current partition. Returns
 * MD_NO_SLOT if the current device has no such drive.
 */
uint8_t md_drive_slot(uint8_t drive) {
  if (drive == 0 && !md_dev[md_cur].dual)
    return current_part;
  return find_slot(md_cur, drive);
}

/**
 * md_is_dual - check for a CBM DOS 2 dual drive
 *
 * Returns non-zero if the current device has drive 0 and drive 1.
 */
uint8_t md_is_dual(void) {
  return md_active && md_dev[md_cur].dual &&
         find_slot(md_cur, 1) != MD_NO_SLOT;
}

/**
 * md_find - find the device with a bus address
 * @addr: bus address
 *
 * Returns the index of the device in md_dev or MD_NO_DEVICE.
 * Without a configuration only device_address is used.
 */
uint8_t md_find(uint8_t addr) {
  uint8_t i;

  if (!md_active)
    return addr == device_address ? 0 : MD_NO_DEVICE;

  for (i = 0; i < MD_MAX_DEVICES; i++)
    if (md_dev[i].address && md_dev_address(i) == addr)
      return i;

  return MD_NO_DEVICE;
}

/**
 * md_select - make a device the current one
 * @idx: index in md_dev
 *
 * Saves the current partition and the error channel state of the
 * previous device and restores the ones of the new device, so all code
 * using current_part works on it.
 */
void md_select(uint8_t idx) {
  md_device_t *dev;

  if (idx == md_cur || idx >= MD_MAX_DEVICES)
    return;

#ifndef CONFIG_MD_LAST_FILE_PER_DEVICE
  /* the last file for LOAD"*" is shared and belongs to this device */
  clear_previous_file();
#endif

  dev = &md_dev[md_cur];
  dev->cur_part   = current_part;
  dev->err_code   = current_error;
  dev->err_track  = current_error_track;
  dev->err_sector = current_error_sector;

  md_cur       = idx;
  dev          = &md_dev[idx];
  current_part = dev->cur_part;
  set_error_ts(dev->err_code, dev->err_track, dev->err_sector);
}

/**
 * md_set_address - change the bus address of the current device
 * @addr: new address
 *
 * The change lasts until the next restart or card change. A device with
 * address 0 in the file changes the address of the SD2IEC itself, so XW
 * stores it in the EEPROM. Returns 0 if successful, 1 if the address is
 * out of range or already used by another device.
 */
uint8_t md_set_address(uint8_t addr) {
  if (addr < 4 || addr > 30)
    return 1;

  if (md_find(addr) != MD_NO_DEVICE && md_find(addr) != md_cur)
    return 1;

  if (!md_dev[md_cur].file_address)
    device_address = addr;
  md_dev[md_cur].address = addr;
  return 0;
}

/* the device of an address in the file (0 = own address) */
static uint8_t file_key(uint8_t address) {
  return (md_merge_own && address == device_address) ? 0 : address;
}

/* index of the device with an address in the file or MD_NO_DEVICE */
static uint8_t find_device(uint8_t file_address) {
  uint8_t i;

  for (i = 0; i < MD_MAX_DEVICES; i++)
    if (md_dev[i].address && md_dev[i].file_address == file_address)
      return i;
  return MD_NO_DEVICE;
}

/* find the device with an address in the file, create it if required */
static uint8_t get_device(uint8_t file_address) {
  uint8_t i = find_device(file_address);

  if (i != MD_NO_DEVICE)
    return i;

  for (i = 0; i < MD_MAX_DEVICES; i++) {
    if (!md_dev[i].address) {
      md_dev[i].address      = file_address ? file_address : device_address;
      md_dev[i].file_address = file_address;
      return i;
    }
  }
  return MD_NO_DEVICE;
}



/* Start of a drive line: "<address> : <drive> = <path>" */
typedef struct {
  uint8_t  address;
  uint8_t  drive;
#ifdef CONFIG_MD_CONTAINERS
  uint8_t  force;        /* "!" in front: as many partitions as fit */
#endif
  uint8_t  addr_len;     /* number of address digits */
  uint8_t  addr_start;   /* offset of the address    */
  uint8_t  path_start;   /* offset of the path       */
} md_head_t;

/* Read the address at line[i] into h, valid are 0 and 4..30. Returns */
/* the position after it or 0 if it is invalid.                       */
static uint8_t head_address(const uint8_t *line, uint8_t i, md_head_t *h) {
  uint16_t a = 0;

  h->addr_start = i;
  while (isdigit(line[i]) && i - h->addr_start < 3)
    a = a * 10 + (line[i++] - '0');
  h->addr_len = i - h->addr_start;
  if (h->addr_len == 0 || (a != 0 && (a < 4 || a > 30)))
    return 0;
  h->address = a;
  return i;
}

/**
 * parse_head - parse the start of a configuration file line
 * @line: line, 0-terminated, at most 255 characters; a line end in it
 *        ends the line as well
 * @h   : receives the parsed values
 *
 * Returns 1 for a drive line with an address of 4..30 or 0 (the own
 * address) and a drive number of 0..9 (or "*", MD_CONTAINER, which may
 * have a "!" in front of the address), 0 for comments, blank lines and
 * everything else. The end of the line (0, CR or LF) fails every check
 * of the head, so no length is needed.
 */
static uint8_t parse_head(uint8_t *line, md_head_t *h) {
  uint8_t i = 0;

#define BLANKS() while (line[i] == ' ' || line[i] == '\t') i++

  BLANKS();
#ifdef CONFIG_MD_CONTAINERS
  h->force = 0;
  if (line[i] == '!') {
    h->force = 1;
    i++;
    BLANKS();
  }
#endif
  i = head_address(line, i, h);
  if (!i)
    return 0;

  BLANKS();
  if (line[i++] != ':')
    return 0;
  BLANKS();
#ifdef CONFIG_MD_CONTAINERS
  if (line[i] == '*') {
    h->drive = MD_CONTAINER;
    i++;
  } else
#endif
  {
    if (!isdigit(line[i]))
      return 0;
#ifdef CONFIG_MD_CONTAINERS
    if (h->force)
      return 0;               // "!" only for a container
#endif
    h->drive = line[i++] - '0';
  }

  BLANKS();
  if (line[i++] != '=')
    return 0;
  BLANKS();
  h->path_start = i;
  return 1;

#undef BLANKS
}

/* cut trailing blanks of a 0-terminated string */
static void strip_trailing(uint8_t *str) {
  uint8_t *end = str + ustrlen(str);

  while (end > str && (end[-1] == ' ' || end[-1] == '\t'))
    end--;
  *end = 0;
}

/**
 * mount_slot - set up a partition slot for a path
 * @path : path, 0-terminated, at least three bytes after the start of
 *         the buffer it is in, which is modified in place
 * @slot : partition slot
 * @start: partition whose current directory relative paths start in,
 *         MD_NO_SLOT for DRIVES.CFG: the root, and the path is ASCII
 *
 * The path uses the CMD syntax of the CD command: "//" starts at the
 * root, everything else ("/DIR/", "NAME", ":NAME", nothing) is relative.
 * A partition number in front selects a FAT partition of the card,
 * relative paths start at its root then. Without one XV+ uses the
 * partition of @start, DRIVES.CFG the first one.
 *
 * Returns 1 if successful, otherwise 0 with the error channel set.
 * md_active must be 0, so the legacy partition syntax of do_chdir
 * reaches every slot.
 */
static uint8_t mount_slot(uint8_t *path, uint8_t slot, uint8_t start) {
  uint8_t *p, vol = 0;

  strip_trailing(path);

  /* optional partition number in front, like in the CD command */
  for (p = path; isdigit(*p) && p - path < 2; p++)
    vol = vol * 10 + (*p - '0');
  if (p != path && (*p == 0 || *p == ':' || *p == '/')) {
    path = p;
    if (vol) {
      /* a partition of the card: no current directory there */
      vol--;
      start = MD_NO_SLOT;
      if (vol >= md_volumes) {
        set_error(ERROR_PARTITION_ILLEGAL);
        return 0;
      }
    }
  } else {
    vol = 0;                    // digits of a name, not a partition
  }

  /* start in the root or in the current directory of @start */
  partition[slot].fop             = &fatops;
  partition[slot].fatfs           = &fatvol[vol];
  partition[slot].current_dir.fat = 0;
  md_slot_imgroot &= (uint16_t)~(1U << slot);
  if (start != MD_NO_SLOT) {
    partition[slot].fatfs = partition[start].fatfs;
    if (!(path[0] == '/' && path[1] == '/')) {
      if (partition[start].fop != &fatops) {
        /* a relative path inside an image */
        set_error(ERROR_SYNTAX_UNKNOWN);
        return 0;
      }
      partition[slot].current_dir = partition[start].current_dir;
    }
  }

  /* Build a legacy CD string for the slot: "<slot+1>" and the path,  */
  /* one or two digits. At least three characters precede the path     */
  /* ("8:0=" in the file, "XV+" in the command). Nothing means the     */
  /* start directory itself.                                           */
  if (*path) {
    uint32_t before = partition[slot].current_dir.fat;
    uint8_t  last, num = slot + 1;

    if (path[0] != '/' && path[0] != ':') {
      /* "DIR/NAME" or "NAME", the others are "//DIR/", "/DIR/NAME", ":NAME" */
      path--;
      path[0] = ustrchr(path + 1, '/') ? '/' : ':';
    }
    do {
      *--path = '0' + num % 10;
      num /= 10;
    } while (num);
    if (start == MD_NO_SLOT)
      asc2pet(path);            // digits, '/' and ':' stay as they are
    last = path[ustrlen(path) - 1];

    set_error(ERROR_OK);
    do_chdir(path);
    if (current_error != ERROR_OK) {
      if (partition[slot].fop != &fatops)
        image_unmount(slot);
      partition[slot].fop = &fatops;
      return 0;
    }

    /* CD into a file that is neither a directory nor a disk image  */
    /* succeeds without changing anything. A drive must not end up  */
    /* in the start directory instead, e.g. for an unknown format.  */
    if (partition[slot].fop == &fatops &&
        partition[slot].current_dir.fat == before &&
        last != '/' && last != ':' && last != '_') {
      set_error(ERROR_FILE_TYPE_MISMATCH);
      return 0;
    }
  }
  set_error(ERROR_OK);

  /* The slot is confined to this directory or image. For an image */
  /* the FAT directory it is in becomes the root, in case the image */
  /* is unmounted in some other way (e.g. by the disk swap list).   */
  md_slot_root[slot] = partition[slot].current_dir.fat;
  if (partition[slot].fop != &fatops)
    md_slot_imgroot |= 1U << slot;
  return 1;
}

#ifdef CONFIG_MD_LP
/* ------------------------------------------------------------------------- */
/*  LP devices: "<address> : LP = <path>", see lp.c                          */
/* ------------------------------------------------------------------------- */

/**
 * lp_head - parse the start of an LP line or XV+ command
 * @line: 0-terminated line, ASCII or PETSCII
 * @addr: receives the address, 4..30
 *
 * Returns the offset of the path, 0 if it is no LP line.
 */
static uint8_t lp_head(uint8_t *line, uint8_t *addr) {
  uint16_t a = 0;
  uint8_t  i = 0, n = 0;

#define BLANKS() while (line[i] == ' ' || line[i] == '\t') i++

  BLANKS();
  while (isdigit(line[i]) && n < 3) {
    a = a * 10 + (line[i++] - '0');
    n++;
  }
  if (n == 0 || a < 4 || a > 30)
    return 0;
  BLANKS();
  if (line[i++] != ':')
    return 0;
  BLANKS();
  if ((line[i] & 0xdf) != 'L' || (line[i + 1] & 0xdf) != 'P')
    return 0;
  i += 2;
  BLANKS();
  if (line[i++] != '=')
    return 0;
  BLANKS();
  *addr = a;
  return i;

#undef BLANKS
}

/**
 * lp_split - split the path of an LP line into directory and file name
 * @spec: path, 0-terminated; cut behind the directory part
 * @name: receives the file name, CBM_NAME_LENGTH+1 bytes
 * @type: receives the file type, SEQ if none is given
 *
 * "//PRINT/LOG,S", "1:LOG", "LOG": the name is what follows the last
 * '/' or ':', with ",S", ",P" or ",U" for the type. Returns 0 for a
 * syntax error.
 */
static uint8_t lp_split(uint8_t *spec, uint8_t *name, uint8_t *type) {
  uint8_t *p, *sep = NULL, len;

  strip_trailing(spec);
  for (p = spec; *p; p++)
    if (*p == '/' || *p == ':')
      sep = p;
  p = sep ? sep + 1 : spec;

  for (len = 0; p[len] && p[len] != ','; len++) {
    if (len == CBM_NAME_LENGTH || p[len] == '*' || p[len] == '?' ||
        p[len] == '=' || p[len] == '"')
      return 0;
    name[len] = p[len];
  }
  if (len == 0)
    return 0;
  name[len] = 0;

  *type = TYPE_SEQ;
  if (p[len] == ',') {
    switch (p[len + 1] & 0xdf) {
    case 'S': *type = TYPE_SEQ; break;
    case 'P': *type = TYPE_PRG; break;
    case 'U': *type = TYPE_USR; break;
    default:  return 0;
    }
    if (p[len + 2])
      return 0;
  }

  /* the directory: up to and including a '/', without a ':' */
  if (sep == NULL)
    *spec = 0;
  else if (*sep == '/')
    sep[1] = 0;
  else
    *sep = 0;
  return 1;
}

/**
 * lp_mount - set up the slot of an LP device
 * @spec : path of the LP line, at least three bytes after the start of
 *         its buffer like for mount_slot
 * @slot : partition slot
 * @start: see mount_slot, MD_NO_SLOT for DRIVES.CFG (ASCII)
 * @dev  : the LP device
 *
 * The directory must be a FAT directory. Returns 1 if successful,
 * otherwise 0 with the error channel set.
 */
static uint8_t lp_mount(uint8_t *spec, uint8_t slot, uint8_t start, uint8_t dev) {
  uint8_t name[CBM_NAME_LENGTH + 1], type;

  if (!lp_split(spec, name, &type)) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return 0;
  }
  if (start == MD_NO_SLOT) {
    strlwr((char *)name);       // LOG and log are the same, unshifted letters
    asc2pet(name);
  }

  if (!mount_slot(spec, slot, start))
    return 0;
  if (partition[slot].fop != &fatops) {
    /* an image: the file must be on FAT */
    image_unmount(slot);
    partition[slot].fop = &fatops;
    md_slot_imgroot &= (uint16_t)~(1U << slot);
    set_error(ERROR_FILE_TYPE_MISMATCH);
    return 0;
  }

  md_slot_dev[slot] = dev;
  md_slot_drv[slot] = 1;
  lp_configure(dev, name, type);
  return 1;
}

/* An LP line of DRIVES.CFG, the device was made in the first pass */
static uint8_t lp_apply(uint8_t *line, uint8_t slot) {
  uint8_t addr, ofs, dev;

  ofs = lp_head(line, &addr);
  if (!ofs)
    return 0;
  dev = find_device(addr);
  if (dev == MD_NO_DEVICE || !md_dev[dev].lp ||
      find_slot(dev, 1) != MD_NO_SLOT)
    return 0;
  return lp_mount(line + ofs, slot, MD_NO_SLOT, dev);
}
#endif

#ifdef CONFIG_MD_CONTAINERS
/* ------------------------------------------------------------------------- */
/*  Container images: D1M, D2M, D4M (CMD FD), RL (CMD RAMLink), DHD (CMD HD) */
/* ------------------------------------------------------------------------- */

/* A container holds the partitions of a CMD drive and a partition table   */
/* of 32 byte entries, 8 in each 256 byte block: partition 0 is the system  */
/* partition (type 255), the type is at offset 2, the name at 5, the start  */
/* at 0x15 (3 bytes) and the size at 0x1e (2 bytes, both high byte first).  */
#define CE_TYPE          2
#define CE_NAME          5
#define CE_START         0x15
#define CE_SIZE          0x1e
#define CT_SYSTEM        255
#define CT_NATIVE        1     /* 2: 1541, 3: 1571, 4: 1581 */
#define CT_MAX_BLOCKS    32    /* table blocks searched at most */

#ifdef CONFIG_MD_DHD
/* CMD HD: the system area starts on a 64 KB boundary (0x30000 as far as */
/* known), its parameter block at 0x500 has this at 0xf0 and at 0xe6/e7  */
/* the offset of the partition table from the system area, in 256 byte   */
/* blocks, high byte first.                                              */
static const PROGMEM uint8_t dhd_sig[] = {
  'C', 'M', 'D', ' ', 'H', 'D', ' ', ' ',
  0x8d, 0x03, 0x88, 0x8e, 0x02, 0x88, 0xea, 0x60
};
#define DHD_OFS_TABLE    0x5e6
#define DHD_OFS_SIG      0x5f0
#endif

/**
 * container_table - find the partition table of a container file
 * @fil  : the open file
 * @name : name of the file
 * @unit : receives the unit of the table entries in 256 byte blocks
 * @data : 256 byte work area
 *
 * The FD images have their system partition behind 800 KB per density
 * step, the table 2 KB into it, with 512 byte units. A RAMLink image has
 * it 2 KB before its end, with 256 byte units. A CMD HD image (DHD) has
 * a system area found by its signature, 512 byte units. Returns the
 * offset of the table in 256 byte blocks, 0 if the name has no container
 * extension or the file cannot hold the table.
 */
uint8_t md_container_ext(uint8_t *name) {
  uint8_t *ext = ustrrchr(name, '.');

  if (ext == NULL)
    return 0;
  if (toupper(ext[1]) == 'D' && toupper(ext[3]) == 'M' && ext[4] == 0 &&
      (ext[2] == '1' || ext[2] == '2' || ext[2] == '4'))
    return ext[2];              // '1', '2', '4': D1M, D2M, D4M
  if (toupper(ext[1]) == 'R' && toupper(ext[2]) == 'L' && ext[3] == 0)
    return 'R';
#ifdef CONFIG_MD_DHD
  if (toupper(ext[1]) == 'D' && toupper(ext[2]) == 'H' &&
      toupper(ext[3]) == 'D' && ext[4] == 0)
    return 'H';
#endif
  return 0;
}

static uint16_t container_table(FIL *fil, uint8_t *name, uint8_t *unit,
                                uint8_t *data) {
  uint8_t  kind = md_container_ext(name);
  uint32_t table, fsize = fil->fsize;

#ifndef CONFIG_MD_DHD
  (void)data;
#endif

  *unit = 2;
  if (kind >= '1' && kind <= '4') {
    table = (kind - '0') * 0xc8000UL + 0x800;
  } else if (kind == 'R' && fsize >= 0x4000 && !(fsize & 0xff)) {
    *unit = 1;
    table = fsize - 0x800;
#ifdef CONFIG_MD_DHD
  } else if (kind == 'H') {
    /* search the system area in the first 16 MB */
    UINT n;

    for (table = 0; ; table += 0x10000) {
      if (table >= 0x1000000UL || table + DHD_OFS_SIG + 16 > fsize ||
          f_lseek(fil, table + DHD_OFS_TABLE) != FR_OK ||
          f_read(fil, data, DHD_OFS_SIG + 16 - DHD_OFS_TABLE, &n) != FR_OK ||
          n != DHD_OFS_SIG + 16 - DHD_OFS_TABLE)
        return 0;
      if (!memcmp_P(data + DHD_OFS_SIG - DHD_OFS_TABLE, dhd_sig, sizeof(dhd_sig)))
        break;
    }
    table += ((uint32_t)data[0] << 16) | ((uint16_t)data[1] << 8);
#endif
  } else {
    return 0;
  }

  if (table >= 0x1000000UL || table + 256 > fsize)
    return 0;
  return table >> 8;
}

/**
 * ct_entry - check a partition table entry
 * @e     : the 32 byte entry
 * @unit  : unit of the table entries in 256 byte blocks
 * @blocks: size of the container file in 256 byte blocks
 * @pstart: receives the start of the partition in 256 byte blocks
 * @pneed : receives the part of it its format uses, in 256 byte blocks
 *
 * Returns the type of a partition that can be a drive (1 native, 2
 * 1541, 3 1571, 4 1581), 0 for the others (empty, CP/M, print buffer,
 * system) and CT_INVALID if it does not lie in the file or has no room
 * for its format.
 */
#define CT_INVALID 0xff

static uint8_t ct_entry(const uint8_t *e, uint8_t unit, uint32_t blocks,
                        md_base_t *pstart, uint16_t *pneed) {
#ifdef CONFIG_MD_DHD
  uint32_t start, size;         // in 256 byte blocks, beyond 16 MB
  uint16_t need;
#else
  uint16_t start, size, need;   // in 256 byte blocks
#endif

  if (e[CE_TYPE] < CT_NATIVE || e[CE_TYPE] > 4)
    return 0;

#ifdef CONFIG_MD_DHD
  start = (((uint32_t)e[CE_START] << 16) |
           ((uint16_t)e[CE_START+1] << 8) | e[CE_START+2]) * unit;
  size  = (((uint16_t)e[CE_SIZE] << 8) | e[CE_SIZE+1]) * (uint32_t)unit;
#else
  /* A start beyond 16 MB cannot be in md_slot_base. A size beyond */
  /* is limited to 16 MB, no format uses more.                      */
  if (e[CE_START])
    return CT_INVALID;
  start = ((uint16_t)e[CE_START+1] << 8) | e[CE_START+2];
  size  = ((uint16_t)e[CE_SIZE] << 8) | e[CE_SIZE+1];
  if (unit == 2) {
    if (start & 0x8000)
      return CT_INVALID;
    start <<= 1;
    size = (size & 0x8000) ? 0xffff : size << 1;
  }
#endif

  /* the part of the partition its format uses */
  switch (e[CE_TYPE]) {
  case 2:  need =  683; break;
  case 3:  need = 1366; break;
  case 4:  need = 3200; break;
  default:                      // native: whole tracks of 64 KB
    need = size > 255 * 256U ? 255 * 256U : size & ~0xffU;
    if (need == 0)
      return CT_INVALID;
    break;
  }
  if (need > size || (uint32_t)start + need > blocks)
    return CT_INVALID;

  *pstart = start;
  *pneed  = need;
  return e[CE_TYPE];
}

/**
 * scan_table - check or mount the partitions of a container
 * @owner: slot with the open container file in its image handle
 * @dev  : device the partitions are for, MD_NO_DEVICE to only check
 * @table: offset of the partition table in 256 byte blocks
 * @unit : unit of the table entries in 256 byte blocks
 * @data : 256 byte work area
 * @force: mount as many partitions as there are drives for ("!")
 *
 * Partitions of the types 1541, 1571, 1581 and native become drives,
 * the others are left out. Every one of them must lie in the file and
 * have room for its format. Without @dev nothing is changed and the
 * number of partitions is returned, 0 with the error channel set for
 * an invalid table. With @dev each partition is mounted on a free slot,
 * the first one on @owner, and the number of slots used is returned,
 * 0 if a partition could not be mounted. A partition number above
 * MD_MAX_PART gives 70,NO CHANNEL, with @force such a partition is
 * left out, as are those for which no slot is left.
 */
static uint8_t scan_table(uint8_t owner, uint8_t dev, uint16_t table,
                          uint8_t unit, uint8_t *data, uint8_t force) {
  FIL      *fil   = &partition[owner].imagehandle;
  uint32_t blocks = fil->fsize >> 8;
  md_base_t start;
  uint16_t need;
  uint8_t  count = 0, k, i, num, slot = owner;
  uint8_t  *e;
  UINT     n;
  path_t   path;
  uint8_t  dnp[] = ".DNP";      // tells d64_mount a 3 track DNP from a D41

  for (k = 0; k < CT_MAX_BLOCKS && (uint32_t)table + k < blocks; k++) {
    if (f_lseek(fil, ((uint32_t)table + k) << 8) != FR_OK ||
        f_read(fil, data, 256, &n) != FR_OK || n != 256)
      goto invalid;

    for (i = 0, e = data; i < 8; i++, e += 32) {
      num = k * 8 + i;
      if (num == 0) {
        if (e[CE_TYPE] != CT_SYSTEM)
          goto invalid;
        continue;
      }
      if (e[CE_TYPE] < CT_NATIVE || e[CE_TYPE] > 4)
        continue;               // empty, or no drive (CP/M, print buffer, ...)
      if (num > MD_MAX_PART) {
        /* no drive number for it (a CMD HD has up to 254 partitions) */
        if (force)
          continue;
        set_error(ERROR_NO_CHANNEL);
        return 0;
      }

      if (ct_entry(e, unit, blocks, &start, &need) == CT_INVALID)
        goto invalid;

      if (dev == MD_NO_DEVICE) {
        count++;
        continue;
      }

      /* mount it on the next free slot, the first one on the owner; */
      /* a slot in a container always has its device                  */
      if (count) {
        for (slot = 0; slot < MD_MAX_SLOTS &&
                       md_slot_dev[slot] != MD_NO_DEVICE; slot++) ;
        if (slot == MD_MAX_SLOTS)
          return count;         // "!": no drive left for the others
      }
      partition[slot].fop             = &fatops;
      partition[slot].fatfs           = partition[owner].fatfs;
      partition[slot].current_dir.fat = md_slot_root[owner];
      md_slot_owner[slot] = owner;
      md_slot_base[slot]  = start;
      md_slot_size[slot]  = need;
      path.part = slot;
      path.dir  = partition[slot].current_dir;
      if (d64_mount(&path, dnp)) {
        md_slot_owner[slot] = MD_NO_SLOT;
        return 0;
      }
      partition[slot].fop         = &d64ops;
      partition[slot].current_dir = path.dir;
      md_slot_root[slot] = md_slot_root[owner];
      md_slot_imgroot   |= 1U << slot;
      md_slot_dev[slot]  = dev;
      md_slot_drv[slot]  = num;
      count++;
    }

    if (data[0] == 0)
      break;                    // no link to a further table block
  }

  if (count)
    return count;

 invalid:
  set_error(ERROR_IMAGE_INVALID);
  return 0;
}

/**
 * mount_container - set up all partitions of a container image
 * @path : path of the container file like for mount_slot, modified
 * @dev  : device the partitions are for
 * @owner: free slot for the first partition, which holds the file
 * @start: like for mount_slot
 * @force: "!": mount the partitions there are drives for, not all
 *
 * Returns the number of slots used, 0 with the error channel set if
 * the container could not be mounted completely (70,NO CHANNEL if not
 * all partitions can become drives and @force is not set). Then
 * nothing changed. md_active must be 0, like for mount_slot.
 */
static uint8_t mount_container(uint8_t *path, uint8_t dev, uint8_t owner,
                               uint8_t start, uint8_t force) {
  uint8_t     *name, *p, saved = 0, unit = 0, count, nfree, i, err;
  uint16_t    table = 0;
  buffer_t    *buf;
  cbmdirent_t *dent;
  path_t      dir;
  FRESULT     res;
  FIL         *fil = &partition[owner].imagehandle;

  /* the directory part goes to mount_slot, the name is the file */
  strip_trailing(path);
  name = path;
  for (p = path; *p; p++)
    if (*p == '/' || *p == ':')
      name = p + 1;
  if (!*name) {
    set_error(ERROR_SYNTAX_NONAME);
    return 0;
  }
  if (name == path || name[-1] == ':') {
    if (name != path)
      name[-1] = 0;             // "2:NAME": partition 2, ":NAME": start dir
    p = (name == path) ? name + ustrlen(name) : path;
  } else {
    saved   = *name;            // "...DIR/NAME": keep the slash
    *name   = 0;
    p       = path;
  }
  i = mount_slot(p, owner, start);
  if (saved)
    *name = saved;
  if (!i)
    return 0;
  if (partition[owner].fop != &fatops) {
    image_unmount(owner);       // a directory part inside an image
    set_error(ERROR_FILE_TYPE_MISMATCH);
    return 0;
  }
  if (start == MD_NO_SLOT)
    asc2pet(name);

  buf = alloc_system_buffer();
  if (!buf)
    return 0;
  dent = (cbmdirent_t *)buf->data;
  count = 0;

  /* find and open the file */
  dir.part = owner;
  dir.dir  = partition[owner].current_dir;
  if (first_match(&dir, name, FLAG_HIDDEN, dent))
    goto done;
  if ((dent->typeflags & TYPE_MASK) == TYPE_DIR) {
    set_error(ERROR_FILE_TYPE_MISMATCH);
    goto done;
  }
  part_fatfs(owner)->curr_dir = dir.dir.fat;
  res = f_open(part_fatfs(owner), fil, dent->pvt.fat.realname,
               FA_OPEN_EXISTING | FA_READ | FA_WRITE);
  if (res == FR_DENIED || res == FR_WRITE_PROTECTED)
    res = f_open(part_fatfs(owner), fil, dent->pvt.fat.realname,
                 FA_OPEN_EXISTING | FA_READ);
  if (res != FR_OK) {
    parse_error(res, 1);
    goto done;
  }
  table = container_table(fil, dent->pvt.fat.realname, &unit, buf->data);
  if (table == 0) {
    set_error(ERROR_FILE_TYPE_MISMATCH);
    goto close;
  }

  /* check everything first, the partitions must all fit */
  count = scan_table(owner, MD_NO_DEVICE, table, unit, buf->data, force);
  if (count == 0)
    goto close;
  for (i = 0, nfree = 0; i < MD_MAX_SLOTS; i++)
    if (md_slot_dev[i] == MD_NO_DEVICE)
      nfree++;
  if (count > nfree && !force) {
    count = 0;
    set_error(ERROR_NO_CHANNEL);
    goto close;
  }

  count = scan_table(owner, dev, table, unit, buf->data, force);
  if (count) {
    md_dev[dev].table = table;
    set_error(ERROR_OK);
    goto done;
  }

  /* undo: a partition could not be mounted */
  err = current_error;
  for (i = 0; i < MD_MAX_SLOTS; i++)
    if (md_slot_owner[i] == owner)
      md_slot_dev[i] = MD_NO_DEVICE;
  if (partition[owner].fop != &fatops) {
    image_unmount(owner);       // closes the file too
    set_error(err);
    goto done;
  }
  md_slot_owner[owner] = MD_NO_SLOT;
  set_error(err);

 close:
  f_close(fil);
 done:
  free_buffer(buf);
  return count;
}

/**
 * md_table_name - read a partition name from the table of a container
 * @part: a partition of the container
 * @num : partition number, 0 for the system partition
 * @name: receives the name, CBM_NAME_LENGTH+1 bytes
 *
 * The name is 0-terminated, without its padding. Returns 0 if
 * successful, otherwise the error channel is set.
 */
uint8_t md_table_name(uint8_t part, uint8_t num, uint8_t *name) {
  FIL     *fil = &partition[md_slot_owner[part]].imagehandle;
  FRESULT res;
  UINT    n;
  uint8_t i;

  res = f_lseek(fil, ((uint32_t)md_dev[md_slot_dev[part]].table << 8) +
                     num * 32 + CE_NAME);
  if (res == FR_OK)
    res = f_read(fil, name, CBM_NAME_LENGTH, &n);
  if (res != FR_OK) {
    parse_error(res, 1);
    return 1;
  }
  name[CBM_NAME_LENGTH] = 0;
  for (i = CBM_NAME_LENGTH; i-- && (name[i] == 0xa0 || name[i] == ' '); )
    name[i] = 0;
  return 0;
}

/* ------------------------------------------------------------------------- */
/*  XI3/XI4: a container entered with CD                                     */
/* ------------------------------------------------------------------------- */

/* With XI3 or XI4 CD enters a container file like an image. It shows   */
/* its partitions of the types 1541, 1571, 1581 and native as entries   */
/* "<number> <name>.<D64|D71|D81|DNP>" (PRG with XI3, DIR with XI4).    */
/* CD into one of them enters that partition like an image file on the  */
/* same slot: the container stays open in the image handle of the slot, */
/* the slot is the owner of itself with the start and size of the       */
/* partition. Left arrow returns to the list, from there to the FAT     */
/* directory. CP, G-P and the partition table of $2A00 still refer to   */
/* the drives of the device, not to the partitions of the container.    */

extern const PROGMEM fileops_t ctrops;

static const PROGMEM uint8_t ctr_ext[4][3] = {
  { 'D', 'N', 'P' }, { 'D', '6', '4' }, { 'D', '7', '1' }, { 'D', '8', '1' }
};

/* Read entry num of the table of the container entered on part */
static uint8_t ctr_read_entry(uint8_t part, uint16_t num, uint8_t *e,
                              uint8_t len) {
  FIL     *fil = &partition[part].imagehandle;
  FRESULT res;
  UINT    n;

  res = f_lseek(fil, ((uint32_t)ctr_table[part] << 8) + num * 32);
  if (res == FR_OK)
    res = f_read(fil, e, len, &n);
  if (res == FR_OK && n != len)
    res = FR_RW_ERROR;
  if (res != FR_OK) {
    parse_error(res, 1);
    return 1;
  }
  return 0;
}

static uint8_t ctr_unit(uint8_t part) {
  return (ctr_unit1 & (1U << part)) ? 1 : 2;
}

uint8_t md_ctr_enter(path_t *path, cbmdirent_t *dent) {
  uint8_t  part = path->part, unit;
  uint16_t table;
  FIL      *fil = &partition[part].imagehandle;
  FRESULT  res;

  /* only a slot of the card, the slot is the owner of the partitions */
  if (part >= MD_MAX_SLOTS) {
    set_error(ERROR_SYNTAX_UNABLE);
    return 1;
  }

  free_multiple_buffers(FMB_DEV_USER_CLEAN);
  res = f_open(part_fatfs(part), fil, dent->pvt.fat.realname,
               FA_OPEN_EXISTING | FA_READ | FA_WRITE);
  if (res == FR_DENIED || res == FR_WRITE_PROTECTED)
    res = f_open(part_fatfs(part), fil, dent->pvt.fat.realname,
                 FA_OPEN_EXISTING | FA_READ);
  if (res != FR_OK) {
    parse_error(res, 1);
    return 1;
  }

  table = container_table(fil, dent->pvt.fat.realname, &unit, ops_scratch);
  ctr_table[part] = table;
  if (table == 0 || ctr_read_entry(part, 0, ops_scratch, 32) ||
      ops_scratch[CE_TYPE] != CT_SYSTEM) {
    f_close(fil);
    set_error(ERROR_IMAGE_INVALID);
    return 1;
  }

  if (unit == 1)
    ctr_unit1 |= 1U << part;
  else
    ctr_unit1 &= ~(1U << part);
  md_ctr_mask |= 1U << part;
  partition[part].fop = &ctrops;
  return 0;
}

/* Back from a partition to the list of the container */
uint8_t md_ctr_leave(uint8_t part) {
  free_multiple_buffers(FMB_DEV_USER_CLEAN);
  if (partition[part].fop == &d64ops)
    d64_unmount(part);
  md_slot_owner[part] = MD_NO_SLOT;
  partition[part].fop = &ctrops;
  return 0;
}

static uint8_t ctr_opendir(dh_t *dh, path_t *path) {
  dh->part    = path->part;
  dh->dir.ctr = 1;              // 0 is the system partition
  return 0;
}

static int8_t ctr_readdir(dh_t *dh, cbmdirent_t *dent) {
  uint8_t   part   = dh->part;
  uint32_t  blocks = partition[part].imagehandle.fsize >> 8;
  uint8_t   *e     = ops_scratch;
  uint8_t   *p, type, i, max;
  uint16_t  num, k, need;
  md_base_t start;

  while ((num = dh->dir.ctr) < CT_MAX_BLOCKS * 8) {
    k = num / 8;
    if ((uint32_t)ctr_table[part] + k >= blocks)
      break;
    if ((num & 7) == 0) {
      /* a further table block only if the previous one links to it */
      if (ctr_read_entry(part, num - 8, e, 1))
        return 1;
      if (e[0] == 0)
        break;
    }
    dh->dir.ctr++;

    if (ctr_read_entry(part, num, e, 32))
      return 1;
    type = ct_entry(e, ctr_unit(part), blocks, &start, &need);
    if (type == 0 || type == CT_INVALID)
      continue;

    /* "<number> <name>.<ext>", the name cut to fit */
    memset(dent, 0, sizeof(cbmdirent_t));
    p = dent->name;
    if (num >= 100)
      *p++ = '0' + num / 100;
    if (num >= 10)
      *p++ = '0' + (num / 10) % 10;
    *p++ = '0' + num % 10;
    *p++ = ' ';
    max = CBM_NAME_LENGTH - 4 - (p - dent->name);
    for (i = 0; i < max && e[CE_NAME + i] != 0xa0 && e[CE_NAME + i]; i++)
      *p++ = e[CE_NAME + i];
    *p++ = '.';
    memcpy_P(p, ctr_ext[type - 1], 3);

    if (image_as_dir == IMAGE_DIR_ALL) {
      /* a directory: a DNP shows its size in tracks, the others 0 */
      dent->typeflags = TYPE_DIR;
      dent->blocksize = (type == 1) ? need >> 8 : 0;
    } else {
      dent->typeflags = TYPE_PRG;
      dent->blocksize = need;
    }
    dent->remainder   = 0xff;
    dent->date.year   = 82;
    dent->date.month  = 8;
    dent->date.day    = 31;
    dent->opstype     = OPSTYPE_CTR;
    dent->pvt.ctr.num = num;
    return 0;
  }
  return -1;
}

static uint8_t ctr_chdir(path_t *path, cbmdirent_t *dent) {
  uint8_t   part = path->part, type;
  uint16_t  need;
  md_base_t start;
  uint8_t   dnp[] = ".DNP";     // as in scan_table

  if (dent == NULL || dent->name[0] == 0) {
    /* the container is the root of this drive, there is no way out */
    if (md_root_locked(part))
      return 0;

    /* left arrow: back to the FAT directory, "//": to its root */
    free_multiple_buffers(FMB_DEV_USER_CLEAN);
    md_ctr_mask &= ~(1U << part);
    partition[part].fop = &fatops;
    if (dent != NULL)
      path->dir.fat = md_root_cluster(part);
    if (f_close(&partition[part].imagehandle) != FR_OK) {
      set_error(ERROR_IMAGE_INVALID);
      return 1;
    }
    return 0;
  }

  if (dent->opstype != OPSTYPE_CTR ||
      ctr_read_entry(part, dent->pvt.ctr.num, ops_scratch, 32))
    return 1;
  type = ct_entry(ops_scratch, ctr_unit(part),
                  partition[part].imagehandle.fsize >> 8, &start, &need);
  if (type == 0 || type == CT_INVALID) {
    set_error(ERROR_IMAGE_INVALID);
    return 1;
  }

  free_multiple_buffers(FMB_DEV_USER_CLEAN);
  md_slot_owner[part] = part;
  md_slot_base[part]  = start;
  md_slot_size[part]  = need;
  if (d64_mount(path, dnp)) {
    md_slot_owner[part] = MD_NO_SLOT;
    return 1;
  }
  partition[part].fop = &d64ops;
  return 0;
}

/* The list of partitions cannot be changed, files cannot be opened */
static void ctr_unable(void) {
  set_error(ERROR_SYNTAX_UNABLE);
}

static void ctr_open_read(path_t *path, cbmdirent_t *dent, buffer_t *buf,
                          uint8_t flags) {
  (void)path; (void)dent; (void)buf; (void)flags;
  ctr_unable();
}

static void ctr_open_write(path_t *path, cbmdirent_t *dent, uint8_t type,
                           buffer_t *buf, uint8_t append) {
  (void)path; (void)dent; (void)type; (void)buf; (void)append;
  ctr_unable();
}

static void ctr_open_rel(path_t *path, cbmdirent_t *dent, buffer_t *buf,
                         uint8_t length, uint8_t mode) {
  (void)path; (void)dent; (void)buf; (void)length; (void)mode;
  ctr_unable();
}

static uint8_t ctr_delete(path_t *path, cbmdirent_t *dent) {
  (void)path; (void)dent;
  ctr_unable();
  return 255;
}

/* the header: the name of the system partition, 16 characters  */
/* padded with spaces and not terminated - it goes straight into */
/* the header line of the listing, the quote follows it          */
static uint8_t ctr_getdirlabel(path_t *path, uint8_t *label) {
  uint8_t i, c;

  if (ctr_read_entry(path->part, 0, ops_scratch, CE_NAME + CBM_NAME_LENGTH))
    return 1;
  for (i = 0; i < CBM_NAME_LENGTH; i++) {
    c = ops_scratch[CE_NAME + i];
    label[i] = (c == 0xa0) ? ' ' : c;
  }
  return 0;
}

/* the same, 0-terminated without the trailing spaces */
static uint8_t ctr_getdisklabel(uint8_t part, uint8_t *label) {
  path_t  path;
  uint8_t *ptr = label + CBM_NAME_LENGTH;

  path.part = part;
  if (ctr_getdirlabel(&path, label))
    return 1;
  do
    *ptr-- = 0;
  while (ptr >= label && *ptr == ' ');
  return 0;
}

static void ctr_format(path_t *path, uint8_t *name, uint8_t *id) {
  (void)path; (void)name; (void)id;
  ctr_unable();
}

static void ctr_rename(path_t *path, cbmdirent_t *dent, uint8_t *newname) {
  (void)path; (void)dent; (void)newname;
  ctr_unable();
}

static void ctr_set_attrib(path_t *path, cbmdirent_t *dent, uint8_t attr) {
  (void)path; (void)dent; (void)attr;
  ctr_unable();
}

static void ctr_set_headername(path_t *path, uint8_t *newname, uint8_t *newid) {
  (void)path; (void)newname; (void)newid;
  ctr_unable();
}

#ifndef CONFIG_DISABLE_EC_AND_ET
static void ctr_change_type(path_t *path, cbmdirent_t *dent, uint8_t newtype) {
  (void)path; (void)dent; (void)newtype;
  ctr_unable();
}

static void ctr_convert(path_t *path, cbmdirent_t *dent, uint8_t *newname) {
  (void)path; (void)dent; (void)newname;
  ctr_unable();
}
#endif

const PROGMEM fileops_t ctrops = {
  ctr_open_read,
  ctr_open_write,
  ctr_open_rel,
  ctr_delete,
  ctr_getdisklabel,
  ctr_getdirlabel,
  fat_getid,
  fat_freeblocks,
  fat_read_sector,
  fat_write_sector,
  ctr_format,
  ctr_opendir,
  ctr_readdir,
  image_mkdir,
  ctr_chdir,
  ctr_rename,
  ctr_set_attrib,
  ctr_set_headername,
#ifndef CONFIG_DISABLE_EC_AND_ET
  ctr_change_type,
  ctr_convert
#endif
};
#endif

/**
 * apply_line - parse one line of the configuration file
 * @line : 0-terminated line, ASCII
 * @slot : next free partition slot
 *
 * Returns the number of slots used (more than one for a container),
 * 0 if none. The line buffer must be the command buffer, it is
 * modified in place.
 */
static uint8_t apply_line(uint8_t *line, uint8_t slot) {
  uint8_t dev;
  md_head_t h;

  if (!parse_head(line, &h))
    return 0;

  /* devices were created in the first pass, drive 0 made them dual */
  dev = find_device(file_key(h.address));
  if (dev != MD_NO_DEVICE && md_is_lp(dev))
    return 0;
#ifdef CONFIG_MD_CONTAINERS
  /* a container device has its partitions and nothing else */
  if (dev != MD_NO_DEVICE && h.drive == MD_CONTAINER) {
    if (md_dev[dev].dual || first_drive(dev) != MD_NO_SLOT)
      return 0;
    return mount_container(line + h.path_start, dev, slot, MD_NO_SLOT, h.force);
  }
  if (dev != MD_NO_DEVICE && md_dev[dev].table)
    return 0;
#endif
  if (dev == MD_NO_DEVICE || (md_dev[dev].dual && h.drive > 1) ||
      find_slot(dev, h.drive) != MD_NO_SLOT)
    return 0;

  if (!mount_slot(line + h.path_start, slot, MD_NO_SLOT))
    return 0;

  md_slot_dev[slot] = dev;
  md_slot_drv[slot] = h.drive;
  return 1;
}

/**
 * read_line - read the next line of the configuration file
 * @fh : file
 * @pos: file position, advanced past the line
 *
 * Puts the line 0-terminated into the command buffer. Lines too long
 * for it are skipped. Returns 1 if a line was read, 0 at the end.
 */
static uint8_t read_line(FIL *fh, uint32_t *pos) {
  UINT     n;
  uint8_t  *p;
  uint8_t  skipping = 0;

  for (;;) {
    if (f_lseek(fh, *pos) != FR_OK)
      return 0;
    if (f_read(fh, command_buffer, CONFIG_COMMAND_BUFFER_SIZE - 1, &n) != FR_OK)
      return 0;
    if (n == 0)
      return 0;
    /* a 0 byte ends a line too, else the position would not advance */
    for (p = command_buffer; p < command_buffer + n; p++)
      if (*p == 0)
        *p = '\n';
    command_buffer[n] = 0;

    p = command_buffer;
    while (*p && *p != '\r' && *p != '\n')
      p++;
    *pos += p - command_buffer;

    if (*p == 0 && n == CONFIG_COMMAND_BUFFER_SIZE - 1) {
      /* line too long for the buffer, ignore it */
      skipping = 1;
      continue;
    }
    if (*p)
      (*pos)++;     // skip one line terminator, empty lines are ignored
    *p = 0;

    if (skipping) {
      skipping = 0;
      continue;
    }
    return 1;
  }
}

#ifdef CONFIG_MD_IDENT
/* ------------------------------------------------------------------------- */
/*  Identity of a device: "<address> : XR = <identity>", like XR=<identity>  */
/* ------------------------------------------------------------------------- */

/**
 * ident_head - parse the start of an XR line
 * @line: 0-terminated line, ASCII; a line end ends it as well
 * @h   : receives address, addr_start and addr_len, drive MD_IDENT_LINE
 *
 * Returns the offset of the identity, 0 if it is no XR line.
 */
static uint8_t ident_head(uint8_t *line, md_head_t *h) {
  uint8_t i = 0;

#define BLANKS() while (line[i] == ' ' || line[i] == '\t') i++

  BLANKS();
  i = head_address(line, i, h);
  if (!i)
    return 0;
  BLANKS();
  if (line[i++] != ':')
    return 0;
  BLANKS();
  if ((line[i] & 0xdf) != 'X' || (line[i + 1] & 0xdf) != 'R')
    return 0;
  i += 2;
  BLANKS();
  if (line[i++] != '=')
    return 0;
  BLANKS();
  h->drive = MD_IDENT_LINE;
#ifdef CONFIG_MD_CONTAINERS
  h->force = 0;
#endif
  return i;

#undef BLANKS
}

_Static_assert(MD_MAX_DEVICES <= 8, "apply_ident: one bit per device");

/**
 * apply_ident - apply an XR line in the second pass of md_load
 * @line: the line, modified in place
 * @done: one bit per device that got its identity already
 *
 * The first valid XR line of a device counts, like the first line of
 * a drive. An invalid identity makes the line a comment. Returns 1 if
 * it is an XR line, valid or not.
 */
static uint8_t apply_ident(uint8_t *line, uint8_t *done) {
  md_head_t h;
  uint8_t   ofs, dev, sel;
  uint8_t   *p;

  ofs = ident_head(line, &h);
  if (!ofs)
    return 0;

  dev = find_device(file_key(h.address));
  if (dev == MD_NO_DEVICE || md_is_lp(dev) || (*done & (1 << dev)))
    return 1;

  p = line + ofs;
  strip_trailing(p);
  for (; *p; p++)
    if (*p >= 'a' && *p <= 'z')
      *p -= 'a' - 'A';
  p = line + ofs;
  sel = ident_parse(p, ustrlen(p));
  if (sel != 0xff) {
    md_dev[dev].romsel = sel;
    *done |= 1 << dev;
  }
  return 1;
}
#endif

/**
 * open_config - open DRIVES.CFG for reading
 * @fh: file handle
 *
 * If md_edit_save was interrupted between deleting the old file and
 * renaming the new one, only DRIVES.TMP exists, which was complete at
 * that point: the rename is done here.
 */
static FRESULT open_config(FIL *fh) {
  FATFS   *fs = &fatvol[0];
  uint8_t name_cfg[] = MD_CONFIG_FILE;
  uint8_t name_tmp[] = MD_TEMP_FILE;
  FRESULT res;

  fs->curr_dir = 0;
  res = f_open(fs, fh, name_cfg, FA_READ | FA_OPEN_EXISTING);
  if (res != FR_NO_FILE)
    return res;

  res = f_rename(fs, name_tmp, name_cfg);
  if (res == FR_NO_FILE)
    return res;
  if (res == FR_OK)
    return f_open(fs, fh, name_cfg, FA_READ | FA_OPEN_EXISTING);
  /* the rename failed (write protected card), read the new file as it is */
  return f_open(fs, fh, name_tmp, FA_READ | FA_OPEN_EXISTING);
}

/**
 * md_edit_load - read the drive lines of DRIVES.CFG for editing
 * @tab   : table to fill, path pointers set by the caller
 * @max   : number of entries in tab
 * @exists: set to 1 if the file exists
 *
 * Duplicate lines are skipped like md_load does. Returns the number of
 * entries filled. Uses the command buffer.
 */
#ifdef MD_EDIT_MENU
uint8_t md_edit_load(md_edit_t *tab, uint8_t max, uint8_t *exists) {
  FIL       fh;
  uint32_t  pos = 0;
  uint8_t   count = 0, i;
  md_head_t h;
  uint8_t   *path;

  *exists = 0;
  if (open_config(&fh) != FR_OK)
    return 0;
  *exists = 1;

  while (count < max && read_line(&fh, &pos)) {
    if (!parse_head(command_buffer, &h))
      continue;
    for (i = 0; i < count; i++)
      if (tab[i].file_address == h.address && tab[i].file_drive == h.drive)
        break;
    if (i < count)
      continue;

    path = command_buffer + h.path_start;
    strip_trailing(path);
    ustrncpy(tab[count].path, path, MD_PATH_MAX - 1);
    tab[count].path[MD_PATH_MAX - 1] = 0;
    tab[count].file_address = h.address;
    tab[count].address      = h.address;
    tab[count].file_drive   = h.drive;
    tab[count].drive        = h.drive;
#ifdef CONFIG_MD_CONTAINERS
    tab[count].flags        = h.force ? MDE_FORCE : 0;
#else
    tab[count].flags        = 0;
#endif
    count++;
  }

  f_close(&fh);
  return count;
}
#endif

#ifdef MD_EDIT_SAVE
/* write to a file, a short write means the card is full */
static FRESULT put(FIL *out, const void *data, UINT len) {
  UINT    done;
  FRESULT res = f_write(out, data, len, &done);

  if (res == FR_OK && done != len)
    res = FR_DENIED;
  return res;
}

#ifdef MD_EDIT_MENU
/* write a line end, CR LF or LF */
static FRESULT put_eol(FIL *out, uint8_t crlf) {
  static const uint8_t eol[] = "\r\n";

  return put(out, eol + !crlf, 1 + crlf);
}

#endif

/* write the address as decimal number */
static FRESULT put_address(FIL *out, uint8_t address) {
  uint8_t digits[2], n = 0;

  if (address >= 10)
    digits[n++] = '0' + address / 10;
  digits[n++] = '0' + address % 10;
  return put(out, digits, n);
}

#ifdef MD_EDIT_MENU
/* write a complete drive line "<address>:<drive> = <path>" */
static FRESULT put_line(FIL *out, md_edit_t *e, uint8_t crlf) {
  uint8_t mid[5] = { ':', '0', ' ', '=', ' ' };
  FRESULT res;

#ifdef CONFIG_MD_CONTAINERS
  if (e->drive == MD_CONTAINER)
    mid[1] = '*';
  else
#endif
    mid[1] += e->drive;
  res = FR_OK;
#ifdef CONFIG_MD_CONTAINERS
  if (e->flags & MDE_FORCE)
    res = put(out, "!", 1);
  if (res == FR_OK)
#endif
    res = put_address(out, e->address);
  if (res == FR_OK)
    res = put(out, mid, sizeof(mid));
  if (res == FR_OK)
    res = put(out, e->path, ustrlen(e->path));
  if (res == FR_OK)
    res = put_eol(out, crlf);
  return res;
}

static const PROGMEM uint8_t cfg_header[] =
  "# Drive configuration, written by the menu Configure drives\r\n"
  "# Format: device:drive = path   (drive 0..9, path like CD, from the root)\r\n"
  "# Drive 0: single/dual drive (0 and 1), otherwise partitions 1..9\r\n"
  "# Device 0: the own address of the device (EEPROM)\r\n"
  "\r\n";
#endif

/**
 * md_edit_save - write DRIVES.CFG with changes, line by line
 * @tab   : changed drive lines
 * @count : number of entries in tab
 * @create: create the file if it does not exist
 *
 * Lines of entries with a file address get the new address, are
 * written anew (MDE_NEWPATH, MDE_NEWDRIVE) or dropped (MDE_REMOVED).
 * MDE_ALLDRIVES entries match the lines of all drives of their file
 * address. Entries without a file address are appended. Comments,
 * blank lines and all other lines stay as they are. The new contents
 * go to DRIVES.TMP first, which replaces DRIVES.CFG at the end, so a
 * card pulled in between leaves the old file intact. Returns 0 if
 * successful, otherwise the error channel is set.
 *
 * Without the drives menu (MD_EDIT_MENU) only the address change of XW
 * is left: MDE_ALLDRIVES entries with a file address, no new file.
 */
uint8_t md_edit_save(md_edit_t *tab, uint8_t count, uint8_t create) {
  FATFS    *fs = &fatvol[0];
  FIL      in, out;
  FRESULT  res;
  UINT     n;
  uint32_t pos = 0;
  uint16_t len;
  uint8_t  midline = 0, have_in, i;
#ifdef MD_EDIT_MENU
  uint8_t  crlf = 1, eol_seen = 0;
#endif
  uint8_t  name_cfg[] = MD_CONFIG_FILE;
  uint8_t  name_tmp[] = MD_TEMP_FILE;
  uint32_t saved_dir = fs->curr_dir;
  md_head_t h;
  md_edit_t *e;
  buffer_t *buf;
  uint8_t  *line;

  buf = alloc_system_buffer();
  if (!buf)
    return 1;               // error set by alloc
  line = buf->data;

  fs->curr_dir = 0;
  res = f_open(fs, &in, name_cfg, FA_READ | FA_OPEN_EXISTING);
  have_in = (res == FR_OK);
#ifdef MD_EDIT_MENU
  if (!have_in && (res != FR_NO_FILE || !create))
#else
  (void)create;
  if (!have_in)
#endif
    goto fail;

  res = f_open(fs, &out, name_tmp, FA_WRITE | FA_CREATE_ALWAYS);
  if (res != FR_OK) {
    if (have_in)
      f_close(&in);
    goto fail;
  }

#ifdef MD_EDIT_MENU
  if (!have_in) {
    memcpy_P(line, cfg_header, sizeof(cfg_header) - 1);
    res = put(&out, line, sizeof(cfg_header) - 1);
  }
#endif

  while (have_in && res == FR_OK) {
    res = f_lseek(&in, pos);
    if (res == FR_OK)
      res = f_read(&in, line, 255, &n);
    if (res != FR_OK || n == 0)
      break;
    line[n] = 0;                // for parse_head

    /* one line including its terminator, or a 255 byte piece of it */
    for (len = 0; len < n && line[len] != '\n'; len++) ;
    if (len < n)
      len++;
    pos += len;

#ifdef MD_EDIT_MENU
    /* new lines get the line end of the file */
    if (!eol_seen && line[len - 1] == '\n') {
      eol_seen = 1;
      crlf = (len >= 2 && line[len - 2] == '\r');
    }
#endif

    e = NULL;
    if (!midline && parse_head(line, &h)) {
      for (i = 0; i < count; i++)
        if (tab[i].file_address == h.address &&
            ((tab[i].flags & MDE_ALLDRIVES) || tab[i].file_drive == h.drive)) {
          e = &tab[i];
          break;
        }
    }
#ifdef CONFIG_MD_IDENT
    else if (!midline && ident_head(line, &h)) {
      /* an XR line follows the first remaining drive of its device, */
      /* and is dropped with the last one                             */
      for (i = 0; i < count; i++) {
        if (tab[i].file_address != h.address)
          continue;
        e = &tab[i];
        if (!(e->flags & MDE_REMOVED))
          break;
      }
    }
#endif

    if (e == NULL) {
      res = put(&out, line, len);
#ifdef MD_EDIT_MENU
    } else if (e->flags & MDE_REMOVED) {
      /* drop the line */
    } else if (h.drive != MD_IDENT_LINE &&
               (e->flags & (MDE_NEWPATH | MDE_NEWDRIVE))) {
      res = put_line(&out, e, crlf);
#endif
    } else {
      /* only the address changes */
      res = put(&out, line, h.addr_start);
      if (res == FR_OK)
        res = put_address(&out, e->address);
      if (res == FR_OK)
        res = put(&out, line + h.addr_start + h.addr_len,
                  len - h.addr_start - h.addr_len);
    }
    midline = (line[len - 1] != '\n');
  }

#ifdef MD_EDIT_MENU
  /* append new lines */
  for (i = 0; i < count && res == FR_OK; i++) {
    e = &tab[i];
    if (e->file_address || (e->flags & MDE_REMOVED))
      continue;
    if (midline) {
      /* the file ended without a line end */
      res = put_eol(&out, crlf);
      midline = 0;
    }
    if (res == FR_OK)
      res = put_line(&out, e, crlf);
  }
#endif

  if (res == FR_OK)
    res = f_close(&out);
  else
    f_close(&out);
  if (have_in)
    f_close(&in);

  if (res == FR_OK && have_in)
    res = f_unlink(fs, name_cfg);
  if (res == FR_OK)
    res = f_rename(fs, name_tmp, name_cfg);
  else
    f_unlink(fs, name_tmp);

 fail:
  fs->curr_dir = saved_dir;
  free_buffer(buf);
  if (res != FR_OK) {
    parse_error(res, 0);
    return 1;
  }
  return 0;
}
#endif

#ifndef CONFIG_MD_NO_ADDR_STORE
/**
 * md_store_address - store an address change of the current device
 *
 * Called by XW. If U0> or M-W 119 changed the address of the addressed
 * device, the drive lines of that device in DRIVES.CFG get the new
 * address. Other devices are not touched. If another device still has
 * the new address in the file, nothing is written (30 SYNTAX ERROR),
 * as both would become one device at the next start. A device with
 * address 0 in the file has the address of the SD2IEC itself, which
 * XW stores in the EEPROM: the file stays as it is.
 */
void md_store_address(void) {
  md_device_t *dev = &md_dev[md_cur];
  md_edit_t   e;
  uint8_t     i;

  /* XVA-: DRIVES.CFG is not in use, devices of XV+ are not in it, */
  /* and a file read with XVL:name is never written                 */
  if (!md_active || !dev->file_address || dev->address == dev->file_address ||
      dev->file_address == MD_FA_RUNTIME || (globalflags & MD_NOAUTO) ||
      md_other_cfg)
    return;

  for (i = 0; i < MD_MAX_DEVICES; i++) {
    if (i != md_cur && md_dev[i].address &&
        md_dev[i].file_address == dev->address) {
      set_error(ERROR_SYNTAX_UNKNOWN);
      return;
    }
  }

  e.file_address = dev->file_address;
  e.file_drive   = 0;
  e.drive        = 0;
  e.address      = dev->address;
  e.flags        = MDE_ALLDRIVES;
  e.path         = NULL;

  if (md_edit_save(&e, 1, 0) == 0)
    dev->file_address = dev->address;
}
#endif

/* Reset to the legacy single drive state (the partition table aside) */
static void md_reset(void) {
  lp_forget();
  md_active = 0;
  md_cur    = 0;
  md_slots  = 0;
  md_merge_own = 0;
  md_implicit  = MD_NO_DEVICE;
  md_slot_imgroot = 0;
  memset(md_dev, 0, sizeof(md_dev));
  memset(md_slot_dev, MD_NO_DEVICE, sizeof(md_slot_dev));
#ifdef CONFIG_MD_CONTAINERS
  memset(md_slot_owner, MD_NO_SLOT, sizeof(md_slot_owner));
  md_ctr_mask = 0;
#endif
}

/* The slot a device starts with: drive 0 of a CBM DOS 2 drive (which  */
/* needs it), otherwise its lowest drive. MD_NO_SLOT if it has none.   */
static uint8_t first_drive(uint8_t dev) {
  uint8_t d, s;

  for (d = 0; d <= MD_MAX_PART; d++) {
    if (d == 0 && !md_dev[dev].dual)
      continue;
    s = find_slot(dev, d);
    if (s != MD_NO_SLOT || d == 0)
      return s;
  }
  return MD_NO_SLOT;
}

/**
 * md_load - read the configuration file and set up the drive slots
 * @prev_address: bus address that stays the current device if it exists
 *
 * Leaves legacy mode active if there is no card or no configuration
 * file, or if reading it is switched off (XVA-) and not requested
 * (XVL). Clears load_req if the file was found.
 */
static void md_load(uint8_t prev_address) {
  FIL      fh;
  FRESULT  res;
  uint32_t pos;
  uint8_t  i, d, pass;
  uint8_t  saved_error, saved_track, saved_sector;
#ifdef CONFIG_MD_IDENT
  uint8_t  ident_done = 0;
#endif
  uint8_t  name[MD_CFG_NAME_MAX + 1];
  buffer_t *save;
  md_head_t h;

  md_reset();
  md_other_cfg = 0;

  /* XVL:name points into the command buffer, which is used below */
  if (load_name)
    ustrcpy(name, load_name);

  /* fatops_init mounted the FAT volumes as partitions 1..max_part */
  md_volumes = max_part;

  if (max_part == 0 || partition[0].fop != &fatops)
    return;

  if (load_req == MD_LOAD_NEVER ||
      (load_req == MD_LOAD_AUTO && (globalflags & MD_NOAUTO)))
    return;

  if (load_name) {
    part_fatfs(0)->curr_dir = 0;
    res = f_open(part_fatfs(0), &fh, name, FA_READ | FA_OPEN_EXISTING);
  } else {
    res = open_config(&fh);
  }
  if (res != FR_OK)
    return;
  load_req = MD_LOAD_AUTO;
  md_other_cfg = (load_name != NULL);

  saved_error  = current_error;
  saved_track  = current_error_track;
  saved_sector = current_error_sector;

  /* After a card change this runs right before the pending command is */
  /* executed, so the command buffer must survive reading the file.    */
  save = alloc_system_buffer();
  if (save)
    memcpy(save->data, command_buffer, sizeof(command_buffer));

  /* allow the legacy partition syntax in do_chdir to reach every slot */
  max_part = MD_MAX_SLOTS;

  /* first pass: devices and their semantics, second pass: the drives */
  for (pass = 0; pass < 2; pass++) {
    pos = 0;
    while (read_line(&fh, &pos)) {
      if (pass) {
#ifdef CONFIG_MD_IDENT
        /* read to the end even with all slots used, for the XR lines */
        if (apply_ident(command_buffer, &ident_done))
          continue;
#endif
        if (md_slots >= MD_MAX_SLOTS)
          continue;
#ifdef CONFIG_MD_LP
        if (lp_head(command_buffer, &d))
          md_slots += lp_apply(command_buffer, md_slots);
        else
#endif
        md_slots += apply_line(command_buffer, md_slots);
      } else if (parse_head(command_buffer, &h)) {
        d = get_device(h.address);
        if (d != MD_NO_DEVICE && h.drive == 0 && !md_is_lp(d))
          md_dev[d].dual = 1;
#ifdef CONFIG_MD_LP
      } else if (lp_head(command_buffer, &i) && i != device_address &&
                 find_device(i) == MD_NO_DEVICE) {
        /* the first line of an address decides what it is */
        d = get_device(i);
        if (d != MD_NO_DEVICE)
          md_dev[d].lp = 1;
#endif
      }
    }

    /* the own address as number and as 0: one device */
    if (pass == 0) {
      i = find_device(0);
      d = find_device(device_address);
      if (i != MD_NO_DEVICE && d != MD_NO_DEVICE) {
        md_dev[i].dual   |= md_dev[d].dual;
        md_dev[d].address = 0;
        md_merge_own      = 1;
      }
    }
  }

  f_close(&fh);

  /* a device needs a drive, a dual drive device its drive 0 */
  for (i = 0; i < MD_MAX_DEVICES; i++) {
    if (!md_dev[i].address)
      continue;

    md_dev[i].cur_part = first_drive(i);
    if (md_dev[i].cur_part == MD_NO_SLOT) {
      md_dev[i].address = 0;
      for (d = 0; d < md_slots; d++) {
        if (md_slot_dev[d] == i) {
          md_slot_dev[d] = MD_NO_DEVICE;
          if (partition[d].fop != &fatops)
            image_unmount(d);
        }
      }
    }
  }

  if (save) {
    memcpy(command_buffer, save->data, sizeof(command_buffer));
    free_buffer(save);
  } else {
    memset(command_buffer, 0, sizeof(command_buffer));
  }
  set_error_ts(saved_error, saved_track, saved_sector);

  for (i = 0; i < MD_MAX_DEVICES; i++)
    if (md_dev[i].address)
      break;

  if (i == MD_MAX_DEVICES) {
    /* nothing usable configured, fall back to legacy mode */
    md_slots = 0;
    fatops_init(0);
    return;
  }

  /* every device starts with its power-on message */
  for (i = 0; i < MD_MAX_DEVICES; i++) {
    md_dev[i].err_code   = ERROR_DOSVERSION;
    md_dev[i].err_track  = 0;
    md_dev[i].err_sector = 0;
  }

  /* The slots keep their place, so XV+ can fill the free ones. The */
  /* EEPROM file system gets the partition behind them.             */
  max_part  = MD_MAX_SLOTS;
  md_active = 1;

  /* device_address stays untouched: it is the legacy address */
  /* from the EEPROM, used again when the file is removed.     */
  i = md_find(prev_address);
  if (i == MD_NO_DEVICE)
    for (i = 0; !md_dev[i].address; i++) ;
  md_cur       = i;
  current_part = md_dev[md_cur].cur_part;
}

/**
 * md_init - read the configuration file and set up the drive slots
 *
 * Called by filesystem_init after fatops_init. Sets md_device_lost if
 * the device addressed before (e.g. by a command that is still pending
 * after a card change) does not exist anymore and md_layout_changed if
 * the list of bus addresses differs from the one before.
 */
void md_init(void) {
  uint8_t old_address[MD_MAX_DEVICES];
  uint8_t old_active = md_active;
  uint8_t prev_address = MD_CUR_ADDRESS;
  uint8_t i;

  if (md_active) {
    /* an open file would go on in the image of another drive */
    free_multiple_buffers(FMB_ALL);
    change_forget(MD_NO_SLOT);
  }

  for (i = 0; i < MD_MAX_DEVICES; i++)
    old_address[i] = md_dev[i].address;

  md_load(prev_address);

  md_device_lost = (md_find(prev_address) == MD_NO_DEVICE);

  if (md_active != old_active)
    md_layout_changed = 1;
  for (i = 0; i < MD_MAX_DEVICES; i++)
    if (md_dev[i].address != old_address[i])
      md_layout_changed = 1;
}

/* ------------------------------------------------------------------------- */
/*  XV: drives without DRIVES.CFG                                            */
/* ------------------------------------------------------------------------- */

/* the EEPROM file system goes to the partition behind the FAT ones */
#ifdef CONFIG_HAVE_EEPROMFS
static void place_eefs(void) {
  if (eefs_partition != 255)
    partition[eefs_partition].fop = &fatops;
  eefsops_init();
}
#else
#  define place_eefs() do {} while (0)
#endif

/* set the current slot of a device */
static void set_cur(uint8_t dev, uint8_t slot) {
  if (dev == md_cur)
    current_part = slot;
  else
    md_dev[dev].cur_part = slot;
}

/**
 * close_slots - close the channels of a device and free slots
 * @dev : device index
 * @slot: slot to free, MD_NO_SLOT for all slots of the device
 *
 * All channels of the device are closed, like when a drive is switched
 * off, and the images of the freed slots are unmounted.
 */
static void close_slots(uint8_t dev, uint8_t slot) {
  uint8_t cur = md_cur, i;

  if (md_is_lp(dev))
    lp_close(dev);

  md_cur = dev;               // for FMB_CUR_DEVICE in both calls
  free_multiple_buffers(FMB_DEV_USER_CLEAN);
  for (i = 0; i < md_slots; i++) {
    if (md_slot_dev[i] == dev && (slot == MD_NO_SLOT || slot == i)) {
      change_forget(i);       // the slot may get another device
      if (partition[i].fop != &fatops)
        image_unmount(i);
      md_slot_dev[i] = MD_NO_DEVICE;
    }
  }
  md_cur = cur;
}

/**
 * md_reinit - close everything and set up the drives again
 * @req: MD_LOAD_FORCE to read DRIVES.CFG, MD_LOAD_NEVER for single drive
 *
 * Like a card change, but the channels are closed properly and the
 * images flushed. Returns non-zero if DRIVES.CFG was requested and
 * not found.
 */
uint8_t md_reinit(uint8_t req) {
  uint8_t i;

  lp_close_all();             // the files of LP devices onto the card

  change_forget(MD_NO_SLOT);  // the slots are set up anew
  free_multiple_buffers(FMB_USER_CLEAN);
  for (i = 0; i < (md_active ? md_slots : md_volumes); i++)
    if ((!md_active || md_slot_dev[i] != MD_NO_DEVICE) &&
        partition[i].fop != &fatops)
      image_unmount(i);
  free_multiple_buffers(FMB_ALL);

  load_req = req;
  filesystem_init(0);
  req = (load_req == MD_LOAD_FORCE);
  load_req = MD_LOAD_AUTO;
  return req;
}

/**
 * to_multi - turn the single drive into the first device
 *
 * The device keeps its address and gets each FAT partition as drive,
 * with CMD semantics. Current directories, images and channels stay.
 */
static void to_multi(void) {
  uint8_t i, n = md_volumes;

  if (n > MD_MAX_SLOTS)
    n = MD_MAX_SLOTS;

  /* the partitions behind the slots become unreachable */
  for (i = n; i < md_volumes; i++)
    if (partition[i].fop != &fatops)
      image_unmount(i);
  if (current_part >= n)
    current_part = 0;

  md_dev[0].address = device_address;   // file_address 0: follows it
  for (i = 0; i < n; i++) {
    md_slot_dev[i]  = 0;
    md_slot_drv[i]  = i + 1;
    md_slot_root[i] = 0;
  }
  md_slots    = n;
  md_implicit = 0;
  md_active   = 1;
  max_part    = MD_MAX_SLOTS;
  place_eefs();
  md_layout_changed = 1;
}

/* Back to the single drive after to_multi. A container entered with CD */
/* stays entered, md_reset would drop the bounds of its partition.       */
static void undo_multi(void) {
#ifdef CONFIG_MD_CONTAINERS
  uint8_t  owner[MD_MAX_SLOTS], i;
  uint16_t mask = md_ctr_mask;

  memcpy(owner, md_slot_owner, sizeof(owner));
#endif
  md_reset();
#ifdef CONFIG_MD_CONTAINERS
  for (i = 0; i < md_volumes && i < MD_MAX_SLOTS; i++) {
    md_slot_owner[i] = owner[i];
    md_ctr_mask     |= mask & (1U << i);
  }
#endif
  max_part = md_volumes;
  place_eefs();
}

#ifdef CONFIG_MD_LP
/**
 * xv_add_lp - XV+: add an LP device
 * @spec: path after "LP=", PETSCII
 * @addr: its bus address, which must be free
 *
 * Relative paths start in the current directory like for a drive.
 */
static void xv_add_lp(uint8_t *spec, uint8_t addr) {
  uint8_t dev, slot, ok, was_single = !md_active;

  if (addr == device_address || md_find(addr) != MD_NO_DEVICE) {
    set_error(ERROR_SYNTAX_UNKNOWN);
    return;
  }

  if (was_single)
    to_multi();

  for (dev = 0; dev < MD_MAX_DEVICES && md_dev[dev].address; dev++) ;
  if (dev == MD_MAX_DEVICES)
    goto nochannel;
  memset(&md_dev[dev], 0, sizeof(md_device_t));   // still unused

  for (slot = 0; slot < MD_MAX_SLOTS && md_slot_dev[slot] != MD_NO_DEVICE; slot++) ;
  if (slot == MD_MAX_SLOTS)
    goto nochannel;

  md_active = 0;
  ok = lp_mount(spec, slot, current_part, dev);
  md_active = 1;
  if (!ok)
    goto undo;

  md_dev[dev].address      = addr;
  md_dev[dev].file_address = MD_FA_RUNTIME;
  md_dev[dev].err_code     = ERROR_DOSVERSION;
  md_dev[dev].cur_part     = slot;
  md_dev[dev].lp           = 1;
  if (slot >= md_slots)
    md_slots = slot + 1;
  set_error(ERROR_OK);
  return;

 nochannel:
  set_error(ERROR_NO_CHANNEL);
 undo:
  if (was_single)
    undo_multi();
}
#endif

/**
 * xv_add - XV+: add a drive
 * @line: "<address>:<drive>=<path>" like a line of DRIVES.CFG, PETSCII
 *
 * A new address creates a device. The first drive of a device decides
 * its semantics like in DRIVES.CFG: drive 0 makes it a CBM DOS 2 drive.
 * In single drive mode the device itself stays as it is and its address
 * cannot get drives.
 */
static void xv_add(uint8_t *line) {
  md_head_t h;
  uint8_t   addr, dev, slot, i, ok, was_single = !md_active;
  uint8_t   newdev = MD_NO_DEVICE;

#ifdef CONFIG_MD_LP
  i = lp_head(line, &addr);
  if (i) {
    xv_add_lp(line + i, addr);
    return;
  }
#endif
  if (!parse_head(line, &h))
    goto syntax;

  addr = h.address ? h.address : device_address;
  dev  = md_find(addr);
  if (dev != MD_NO_DEVICE && md_is_lp(dev))
    goto syntax;
#ifdef CONFIG_MD_CONTAINERS
  /* a container makes a new device, which takes no other drives */
  if (dev != MD_NO_DEVICE &&
      (h.drive == MD_CONTAINER || md_dev[dev].table))
    goto syntax;
#endif
  if (dev != MD_NO_DEVICE) {
    if (was_single || dev == md_implicit ||
        find_slot(dev, h.drive) != MD_NO_SLOT)
      goto syntax;
    /* drive 0 makes a CBM DOS 2 drive, which has drive 1 at most */
    if (md_dev[dev].dual && h.drive > 1)
      goto syntax;
    for (i = 0; i < md_slots; i++)
      if (h.drive == 0 && md_slot_dev[i] == dev && md_slot_drv[i] > 1)
        goto syntax;
  }

  if (was_single)
    to_multi();

  if (dev == MD_NO_DEVICE) {
    for (newdev = 0; newdev < MD_MAX_DEVICES && md_dev[newdev].address; newdev++) ;
    if (newdev == MD_MAX_DEVICES)
      goto nochannel;
    memset(&md_dev[newdev], 0, sizeof(md_device_t));   // still unused
  }

  for (slot = 0; slot < MD_MAX_SLOTS && md_slot_dev[slot] != MD_NO_DEVICE; slot++) ;
  if (slot == MD_MAX_SLOTS)
    goto nochannel;

  md_active = 0;
#ifdef CONFIG_MD_CONTAINERS
  if (h.drive == MD_CONTAINER)
    ok = mount_container(line + h.path_start, newdev, slot, current_part, h.force);
  else
#endif
    ok = mount_slot(line + h.path_start, slot, current_part);
  md_active = 1;
  if (!ok)
    goto undo;

  if (newdev != MD_NO_DEVICE) {
    dev = newdev;
    md_dev[dev].address      = addr;
    md_dev[dev].file_address = MD_FA_RUNTIME;
    md_dev[dev].err_code     = ERROR_DOSVERSION;
    md_dev[dev].cur_part     = slot;
  }
  if (h.drive == 0) {
    md_dev[dev].dual = 1;
    set_cur(dev, slot);
  }
#ifdef CONFIG_MD_CONTAINERS
  if (h.drive == MD_CONTAINER) {
    /* the partitions have their slots already, the first one is current */
    for (i = 0; i < MD_MAX_SLOTS; i++)
      if (md_slot_dev[i] != MD_NO_DEVICE && i >= md_slots)
        md_slots = i + 1;
    set_error(ERROR_OK);
    return;
  }
#endif
  md_slot_dev[slot] = dev;
  md_slot_drv[slot] = h.drive;
  if (slot >= md_slots)
    md_slots = slot + 1;
  set_error(ERROR_OK);
  return;

 nochannel:
  set_error(ERROR_NO_CHANNEL);
 undo:
  if (was_single)
    undo_multi();
  return;

 syntax:
  set_error(ERROR_SYNTAX_UNKNOWN);
}

/**
 * xv_delete - XV-: delete a drive or a device
 * @addr : bus address, 0 for the own one
 * @drive: drive number, MD_NO_SLOT for the whole device
 *
 * Without devices left the SD2IEC returns to single drive mode like
 * after a card change, with 00,OK in the error channel. A device that
 * deletes itself is gone, like a drive that is switched off.
 */
static void xv_delete(uint8_t addr, uint8_t drive) {
  uint8_t dev = md_find(addr ? addr : device_address);
  uint8_t slot = MD_NO_SLOT, cur, i;

  if (dev == MD_NO_DEVICE)
    goto syntax;

  if (drive != MD_NO_SLOT) {
    /* the device made from the single drive has fixed drives, */
    /* a container device has all partitions of the container  */
    if (!md_active || dev == md_implicit)
      goto syntax;
#ifdef CONFIG_MD_CONTAINERS
    if (md_dev[dev].table)
      goto syntax;
#endif
    slot = find_slot(dev, drive);
    if (slot == MD_NO_SLOT)
      goto syntax;
  }

  if (md_active) {
    close_slots(dev, slot);
    if (drive == 0)
      md_dev[dev].dual = 0;   // drive 1 alone has CMD semantics

    cur = (dev == md_cur) ? current_part : md_dev[dev].cur_part;
    if (slot == MD_NO_SLOT || cur == slot)
      cur = first_drive(dev);
    if (cur != MD_NO_SLOT) {
      set_cur(dev, cur);
      set_error(ERROR_OK);
      return;
    }

    /* no drive left: the device is gone */
    md_dev[dev].address = 0;
    if (dev == md_implicit)
      md_implicit = MD_NO_DEVICE;
    for (i = 0; i < MD_MAX_DEVICES; i++) {
      if (md_dev[i].address) {
        if (dev == md_cur)
          md_select(i);
        else
          set_error(ERROR_OK);
        return;
      }
    }
  }

  md_reinit(MD_LOAD_NEVER);
  set_error(ERROR_OK);
  return;

 syntax:
  set_error(ERROR_SYNTAX_UNKNOWN);
}

/**
 * md_xcommand - XV commands, command_buffer+2 follows the XV
 *
 *   XV+a:d=path  add drive d of device a, path like in DRIVES.CFG
 *   XV-a:d       delete drive d of device a
 *   XV-a         delete device a
 *   XV-          delete all devices: single drive
 *   XVL          read DRIVES.CFG now
 *   XVL:name     read another file instead, until the next card change
 *   XVA+/XVA-    read DRIVES.CFG at power-on and card change (XW)
 *
 * Address 0 is the own address of the SD2IEC.
 */
void md_xcommand(void) {
  uint8_t  *str = command_buffer + 3;
  uint16_t addr;
  uint8_t  drive = MD_NO_SLOT;

  switch (command_buffer[2]) {
  case '+':
    xv_add(str);
    return;

  case '-':
    if (!*str) {
      md_reinit(MD_LOAD_NEVER);
      set_error(ERROR_OK);
      return;
    }
    if (!isdigit(*str))
      break;
    addr = parse_number(&str);
    if (*str == ':') {
      str++;
      if (!isdigit(*str))
        break;
      drive = *str++ - '0';
    }
    if (*str || (addr && (addr < 4 || addr > 30)))
      break;
    xv_delete(addr, drive);
    return;

  case 'L':
    if (*str) {
      /* XVL:name, in the root directory of the first partition */
      if (*str != ':' || !str[1] || ustrlen(str + 1) > MD_CFG_NAME_MAX)
        break;
      load_name = str + 1;
    }
    drive = md_reinit(MD_LOAD_FORCE);
    load_name = NULL;
    if (drive)
      set_error(ERROR_FILE_NOT_FOUND);
    else
      set_error(md_active ? ERROR_OK : ERROR_SYNTAX_UNKNOWN);
    return;

  case 'A':
    if (*str == '+')
      globalflags &= (uint8_t)~MD_NOAUTO;
    else if (*str == '-')
      globalflags |= MD_NOAUTO;
    else
      break;
    set_error_ts(ERROR_STATUS, MD_CUR_ADDRESS, 0);
    return;
  }

  set_error(ERROR_SYNTAX_UNKNOWN);
}
