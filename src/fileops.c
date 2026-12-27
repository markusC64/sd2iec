/* sd2iec - SD/MMC to Commodore serial bus interface/controller
   Copyright (C) 2007-2022  Ingo Korb <ingo@akana.de>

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


   fileops.c: Generic file operations

*/

#include <ctype.h>
#include <stdint.h>
#include <string.h>
#include "config.h"
#include "buffers.h"
#include "d64ops.h"
#include "dirent.h"
#include "display.h"
#include "doscmd.h"
#include "eefs-ops.h"
#include "errormsg.h"
#include "fatops.h"
#include "flags.h"
#include "ff.h"
#include "m2iops.h"
#include "parser.h"
#include "progmem.h"
#include "uart.h"
#include "ustring.h"
#include "utils.h"
#include "wrapops.h"
#include "fileops.h"
#include "multidrive.h"
#include "cmdlog.h"

/* XI: non-zero if a FAT entry of this name is listed as a directory */
/* (in place of its own type, or with XI2 a second time)              */
static uint8_t listed_as_dir(uint8_t *name) {
  uint8_t image = check_imageext(name) != IMG_UNKNOWN;

#ifdef CONFIG_MD_CONTAINERS
  if (image_as_dir >= IMAGE_DIR_CTR)
    return md_container_ext(name) || (image_as_dir == IMAGE_DIR_ALL && image);
#endif
  return image;
}

/* XI1/XI4: list a FAT entry as a directory. XI4 shows the size of a DNP */
/* in tracks (what N needs to create one of the same size), else 0 as   */
/* CMD drives show for directories.                                     */
static void list_as_dir(cbmdirent_t *dent) {
  dent->typeflags = (dent->typeflags & 0xf0) | TYPE_DIR;
#ifdef CONFIG_MD_CONTAINERS
  if (image_as_dir == IMAGE_DIR_ALL) {
    dent->blocksize = (check_imageext(dent->pvt.fat.realname) == IMG_IS_DNP) ?
                      dent->pvt.fat.size64k : 0;
    dent->remainder = 0xff;
  }
#endif
}

/* ------------------------------------------------------------------------- */
/*  global variables                                                         */
/* ------------------------------------------------------------------------- */

uint8_t       image_as_dir;

/* The file LOAD"*" opens again. With CONFIG_MD_LAST_FILE_PER_DEVICE  */
/* each device has its own, like real drives (about 53 bytes of RAM for */
/* each device). Otherwise all devices share one, which md_select       */
/* clears when another device is addressed: a device forgets its last   */
/* file then, but never loads the one of another device.                */
#if defined(CONFIG_MULTIDRIVE) && defined(CONFIG_MD_LAST_FILE_PER_DEVICE)
#  define LAST_FILE (previous_files[md_cur])
static previous_file_t previous_files[MD_MAX_DEVICES];
#else
#  define LAST_FILE (previous_files[0])
static previous_file_t previous_files[1];
#endif


/* ------------------------------------------------------------------------- */
/*  Some constants used for directory generation                             */
/* ------------------------------------------------------------------------- */

#define HEADER_OFFSET_DRIVE 4
#define HEADER_OFFSET_NAME  8
#define HEADER_OFFSET_ID   26

/* offsets within a D64 BAM sector for raw directory emulation */
#define BAM_OFFSET_NAME  0x90
#define BAM_OFFSET_ID    0xa2
#define BAM_A0_AREA_SIZE (0xaa - 0x90 + 1)

/* NOTE: I wonder if RLE-packing would save space in flash? */
const PROGMEM uint8_t dirheader[] = {
  1, 4,                            /* BASIC start address */
  1, 1,                            /* next line pointer */
  0, 0,                            /* line number 0 */
  0x12, 0x22,                      /* Reverse on, quote */
  'S','D','2','I','E','C',' ',' ', /* 16 spaces as the disk name */
  ' ',' ',' ',' ',' ',' ',' ',' ', /* will be overwritten if needed */
  0x22,0x20,                       /* quote, space */
  'I','K',' ','2','A',             /* id IK, shift-space, dosmarker 2A */
  00                               /* line-end marker */
};

const PROGMEM uint8_t syspart_line[] = {
    1, 1, /* next line pointer */
    0, 0, /* number of free blocks (to be filled later) */
    ' ',' ',' ',
    '"','S','Y','S','T','E','M','"',
    ' ',' ',' ',' ',' ',' ',' ',' ',' ',' ',' ',
    'S','Y','S',
    0x20, 0x20, 0x00 /* Filler and end marker */
  };

const PROGMEM uint8_t dirfooter[] = {
  1, 1, /* next line pointer */
  0, 0, /* number of free blocks (to be filled later */
  'B','L','O','C','K','S',' ','F','R','E','E','.',
  0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, /* Filler and end marker */
  0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00
};

const PROGMEM uint8_t filetypes[] = {
  'D','E','L', // 0
  'S','E','Q', // 1
  'P','R','G', // 2
  'U','S','R', // 3
  'R','E','L', // 4
  'C','B','M', // 5
  'D','I','R', // 6
  '?','?','?', // 7
  'N','A','T', // 8
  '4','1',' ', // 9
  '7','1',' ', // 10
  '8','1',' ', // 11
  '8','0',' ', // 12
  '8','2',' ', // 13
#ifdef CONFIG_CVT
  'C','V','T', // 14 = TYPE_CVT
#elif defined(CONFIG_D67)
  '?','?','?', // 14
#endif
#ifdef CONFIG_D67
  '6','7',' ', // 15 = TYPE_D67 (partition directory)
#endif
};

/* ------------------------------------------------------------------------- */
/*  Utility functions                                                        */
/* ------------------------------------------------------------------------- */

/**
 * createentry - create a single directory entry in buf
 * @dent  : directory entry to be added
 * @buf   : buffer to be used
 * @format: entry format
 *
 * This function creates a directory entry for dent in the selected format
 * in the given buffer.
 */
static void createentry(cbmdirent_t *dent, buffer_t *buf, dirformat_t format) {
  uint8_t i;
  uint8_t *data = buf->data;

  if(format == DIR_FMT_CMD_LONG)
    i=63;
  else if(format == DIR_FMT_CMD_SHORT)
    i=41;
  else
    i=31;

  buf->lastused  = i;
  /* Clear the line */
  memset(data, ' ', i);
  /* Line end marker */
  data[i] = 0;

  /* Next line pointer, 1571-compatible =) */
  if (dent->remainder != 0xff)
    /* store remainder in low byte of link pointer          */
    /* +2 so it is never 0 (end-marker) or 1 (normal value) */
    *data++ = dent->remainder+2;
  else
    *data++ = 1;
  *data++ = 1;

  *data++ = dent->blocksize & 0xff;
  *data++ = dent->blocksize >> 8;

  /* Filler before file name */
  data++;
  if (dent->blocksize < 100)
    data++;
  if (dent->blocksize < 10)
    data++;
  *data++ = '"';

  /* copy and adjust the filename - C783 */
  memcpy(data, dent->name, CBM_NAME_LENGTH);
  for (i=0;i<=CBM_NAME_LENGTH;i++)
    if (dent->name[i] == 0x22 || dent->name[i] == 0 || i == 16) {
      data[i] = '"';
      while (i<=CBM_NAME_LENGTH) {
        if (data[i] == 0)
          data[i] = ' ';
        else
          data[i] &= 0x7f;
        i++;
      }
    }

  /* Skip name and final quote */
  data += CBM_NAME_LENGTH+1;

  if (dent->typeflags & FLAG_SPLAT)
    *data = '*';

  /* File type */
  memcpy_P(data+1, filetypes + TYPE_LENGTH * (dent->typeflags & EXT_TYPE_MASK),
           (format & DIR_FMT_CMD_SHORT) ? 1 : TYPE_LENGTH);

  /* RO marker */
  if (dent->typeflags & FLAG_RO)
    data[4] = '<';

  if(format & DIR_FMT_CMD_LONG) {
    data += 7;
    data = appendnumber(data,dent->date.month);
    *data++ = '/';
    data = appendnumber(data,dent->date.day);
    *data++ = '/';
    data = appendnumber(data,dent->date.year % 100) + 3;
    data = appendnumber(data,(dent->date.hour>12?dent->date.hour-12:dent->date.hour));
    *data++ = '.';
    data = appendnumber(data,dent->date.minute) + 1;
    *data++ = (dent->date.hour>11?'P':'A');
    *data++ = 'M';
    while (*data)
      *data++ = 1;
  } else if(format == DIR_FMT_CMD_SHORT) {
    /* Add date/time stamp */
    data+=3;
    data = appendnumber(data,dent->date.month);
    *data++ = '/';
    data = appendnumber(data,dent->date.day) + 1;
    data = appendnumber(data,(dent->date.hour>12?dent->date.hour-12:dent->date.hour));
    *data++ = '.';
    data = appendnumber(data,dent->date.minute) + 1;
    *data++ = (dent->date.hour>11?'P':'A');
    while(*data)
      *data++ = 1;
  } else {
    /* Extension: Hidden marker */
    if (dent->typeflags & FLAG_HIDDEN)
      data[5] = 'H';
  }
}

/* ------------------------------------------------------------------------- */
/*  Callbacks                                                                */
/* ------------------------------------------------------------------------- */

/**
 * dir_footer - generate the directory footer
 * @buf: buffer to be used
 *
 * This is the final callback used during directory generation. It generates
 * the "BLOCKS FREE" message and indicates that this is the final buffer to
 * be sent. Always returns 0 for success.
 */
static uint8_t dir_footer(buffer_t *buf) {
  uint16_t blocks;

  /* Copy the "BLOCKS FREE" message */
  memcpy_P(buf->data, dirfooter, sizeof(dirfooter));

  blocks = disk_free(buf->pvt.dir.dh.part);
  buf->data[2] = blocks & 0xff;
  buf->data[3] = blocks >> 8;

  buf->position = 0;
  buf->lastused = 31;
  buf->sendeoi  = 1;

#ifdef CONFIG_MULTIDRIVE
  if (buf->pvt.dir.nextpart != MD_NO_SLOT) {
    /* Dual drive without drive number: continue with drive 1 like */
    /* CBM DOS 2 does. The footer line ends at offset 29, the next */
    /* header (without load address) follows directly.             */
    path_t   path;
    uint8_t *hdr = buf->data + 30;

    path.part = buf->pvt.dir.nextpart;
    path.dir  = partition[path.part].current_dir;
    buf->pvt.dir.nextpart = MD_NO_SLOT;

    memcpy_P(hdr, dirheader + 2, sizeof(dirheader) - 2);
    hdr[HEADER_OFFSET_DRIVE - 2] = md_slot_drive(path.part);

    if (dir_label(&path, hdr + HEADER_OFFSET_NAME - 2) ||
        disk_id(&path, hdr + HEADER_OFFSET_ID - 2) ||
        opendir(&buf->pvt.dir.dh, &path)) {
      /* drive 1 not readable, end the listing after drive 0 */
      buf->data[30] = buf->data[31] = 0;   // restore end of program
      set_error(ERROR_OK);
      return 0;
    }

    buf->lastused = 30 + sizeof(dirheader) - 2 - 1;
    buf->sendeoi  = 0;
  }
#endif

  return 0;
}

/* Callback for the partition directory */
static uint8_t pdir_refill(buffer_t* buf) {
  cbmdirent_t dent;

  uint8_t part;

  buf->position = 0;

  /* read volume name */
  /* multi-drive: the drives of the addressed device by drive number */
  while (buf->pvt.pdir.part < (md_active ? MD_MAX_PART + 1 : max_part)) {
    part = buf->pvt.pdir.part++;
#ifdef CONFIG_MULTIDRIVE
    if (md_active) {
      /* drive 0 of a CMD device is the current partition, not a drive */
      if (part == 0 && !md_is_cbmdos())
        continue;
      part = md_drive_slot(part);
      if (part == MD_NO_SLOT)
        continue;
    }

#ifdef CONFIG_MD_CONTAINERS
    if (md_ctr_drive(part)) {
      /* a partition of a container: its name in the partition table */
      if (md_table_name(part, md_slot_drive(part), dent.name)) {
        free_buffer(buf);
        return 1;
      }
    } else
#endif
    if (md_active && partition[part].fop == &fatops) {
      /* a directory: its name, like the header of its directory */
      path_t root;

      root.part    = part;
      root.dir.fat = md_root_cluster(part);
      if (dir_label(&root, dent.name)) {
        free_buffer(buf);
        return 1;
      }
      dent.name[CBM_NAME_LENGTH] = 0;
      for (uint8_t i = CBM_NAME_LENGTH; i-- && dent.name[i] == ' '; )
        dent.name[i] = 0;
    } else
#endif
    if (disk_label(part, dent.name)) {
      free_buffer(buf);
      return 1;
    }

    dent.blocksize = md_part_number(part);

    if (partition[part].fop == &d64ops) {
      /* Use the correct partition type for Dxx images */
      dent.typeflags = (partition[part].imagetype & D64_TYPE_MASK)
                       + TYPE_NAT - 1;
#ifdef CONFIG_D67
      if (dent.typeflags == D64_TYPE_D67 + TYPE_NAT - 1)
        dent.typeflags = TYPE_D67;
#endif
    } else {
      /* Anything else is "native" */
      dent.typeflags = TYPE_NAT;
    }

    /* Parse the name pattern */
    if (buf->pvt.pdir.matchstr &&
        !match_name(buf->pvt.pdir.matchstr, &dent, 0))
      continue;
    if (buf->pvt.dir.filetype && dent.typeflags != buf->pvt.dir.filetype)  
      continue;

    createentry(&dent, buf, DIR_FMT_CBM);
    return 0;
  }
  buf->lastused = 1;
  buf->sendeoi = 1;
  memset(buf->data,0,2);
  return 0;
}

/**
 * dir_refill - generate the next directory entry
 * @buf: buffer to be used
 *
 * This function generates a single directory entry with the next matching
 * file. If there is no more matching file the footer will be generated
 * instead. Used as a callback during directory generation.
 */
static uint8_t dir_refill(buffer_t *buf) {
  cbmdirent_t dent;

  uart_putc('+');

  buf->position = 0;

  if (buf->pvt.dir.counter) {
    /* Redisplay image file as directory */
    buf->pvt.dir.counter = 0;
    memcpy(&dent, buf->data+256-sizeof(dent), sizeof(dent));
    dent.typeflags = TYPE_DIR;
    createentry(&dent, buf, buf->pvt.dir.format);
    return 0;
  }

  /* The type filter (=P, =B, ...) applies to the type as listed, which */
  /* XI may have changed to DIR, so it is checked here after XI and not */
  /* in next_match. Only the hidden flag is passed on.                  */
  uint8_t want = buf->pvt.dir.filetype & TYPE_MASK;

  while (1) {
    switch (next_match(&buf->pvt.dir.dh,
                       buf->pvt.dir.matchstr,
                       buf->pvt.dir.match_start,
                       buf->pvt.dir.match_end,
                       buf->pvt.dir.filetype & ~TYPE_MASK,
                       &dent)) {
    case 0:
      if (image_as_dir != IMAGE_DIR_NORMAL &&
          dent.opstype == OPSTYPE_FAT &&
          listed_as_dir(dent.pvt.fat.realname)) {
        if (image_as_dir != IMAGE_DIR_BOTH) {
          list_as_dir(&dent);
        } else if (want == TYPE_DIR) {
          /* XI2 with =B/=D: only the entry as directory */
          dent.typeflags = TYPE_DIR;
        } else if (!want) {
          /* Prepare to redisplay image file as directory */
          buf->pvt.dir.counter = 1;
          /* Use the end of the buffer as temporary storage */
          memcpy(buf->data+256-sizeof(dent), &dent, sizeof(dent));
        }
        /* XI2 with any other filter: only the entry with its own type */
      }
      if (want && (dent.typeflags & TYPE_MASK) != want)
        continue;
      createentry(&dent, buf, buf->pvt.dir.format);
      return 0;

    case -1:
      return dir_footer(buf);

    default:
      free_buffer(buf);
      return 1;
    }
  }
}

/**
 * rawdir_dummy_refill - generate raw dummy directory entries
 * @buf: buffer to be used
 *
 * This function generates an empty raw directory entry which is
 * used to pad a raw directory to its correct size.
 */
static uint8_t rawdir_dummy_refill(buffer_t *buf) {
  if (buf->pvt.dir.counter++)
    buf->position = 0;
  else
    buf->position = 2;

  if (buf->pvt.dir.counter == 8)
    buf->sendeoi = 1;

  return 0;
}

/**
 * rawdir_refill - generate the next raw directory entry
 * @buf: buffer to be used
 *
 * This function generates a single raw directory entry for the next file.
 * Used as a callback during directory generation.
 */
static uint8_t rawdir_refill(buffer_t *buf) {
  cbmdirent_t dent;

  memset(buf->data, 0, 32);

  if ((buf->pvt.dir.counter & 0x80) == 0) {
    switch (readdir(&buf->pvt.dir.dh, &dent)) {
    case -1:
      /* last entry, switch to dummy entries */
      return rawdir_dummy_refill(buf);

    default:
      /* error in readdir */
      free_buffer(buf);
      return 1;

    case 0:
      /* entry found, creation below */
      break;
    }

    if (image_as_dir != IMAGE_DIR_NORMAL &&
        dent.opstype == OPSTYPE_FAT &&
        listed_as_dir(dent.pvt.fat.realname)) {
      if (image_as_dir != IMAGE_DIR_BOTH) {
        list_as_dir(&dent);
      } else {
        /* Prepare to redisplay image file as directory */
        buf->pvt.dir.counter |= 0x80;
        memcpy(buf->data+256-sizeof(dent), &dent, sizeof(dent));
      }
    }
  } else {
    /* Redisplay image file as directory */
    buf->pvt.dir.counter &= 0x7f;
    memcpy(&dent, buf->data+256-sizeof(dent), sizeof(dent));
    dent.typeflags = TYPE_DIR;
  }

  buf->data[DIR_OFS_TRACK]     = 1;
  buf->data[DIR_OFS_SIZE_LOW]  = dent.blocksize & 0xff;
  buf->data[DIR_OFS_SIZE_HI ]  = dent.blocksize >> 8;
  buf->data[DIR_OFS_FILE_TYPE] = dent.typeflags ^ FLAG_SPLAT;

  /* Copy file name without 0-byte */
  memset(buf->data + DIR_OFS_FILE_NAME, 0xa0, CBM_NAME_LENGTH);
  memcpy(buf->data + DIR_OFS_FILE_NAME, dent.name, ustrlen(dent.name));

  /* Every 8th entry is two bytes shorter   */
  /* because the t/s link bytes are skipped */
  if ((buf->pvt.dir.counter++) & 0x7f)
    buf->position = 0;
  else
    buf->position = 2;

  buf->lastused = 31;

  if ((buf->pvt.dir.counter & 0x7f) == 8)
    buf->pvt.dir.counter &= 0x80;

  return 0;
}

/**
 * load_directory - Prepare directory generation and create header
 * @secondary: secondary address used for reading the directory
 *
 * This function prepeares directory reading and fills the buffer
 * with the header line of the directory listing.
 * BUG: There is a not-well-known feature in the 1541/1571 disk
 * drives (and possibly others) that returns unparsed directory
 * sectors if $ is opened with a secondary address != 0. This
 * is not emulated here.
 */
static void load_directory(uint8_t secondary) {
  buffer_t *buf;
  path_t path;
  uint8_t pos=1;

  buf = alloc_buffer();
  if (!buf)
    return;

  uint8_t *name;
#ifdef CONFIG_MD_CONTAINERS
  uint8_t *sysname;
#endif

  buf->secondary = secondary;
  buf->read      = 1;
  buf->lastused  = 31;
#ifdef CONFIG_MULTIDRIVE
  buf->pvt.dir.nextpart = MD_NO_SLOT;
#endif

  if (command_length > 2 && secondary == 0) {
    if(command_buffer[1]=='=') {
      if(command_buffer[2]=='P') {
        /* Parse Partition Directory */

        /* copy static header to start of buffer */
        memcpy_P(buf->data, dirheader, sizeof(dirheader));
        memcpy_P(buf->data + 32, syspart_line, sizeof(syspart_line));
        buf->lastused  = 63;

        /* set partition number */
        buf->data[HEADER_OFFSET_DRIVE] = max_part;

#ifdef CONFIG_MULTIDRIVE
        if (md_active) {
          /* the number of drives of the addressed device */
          buf->data[HEADER_OFFSET_DRIVE] = 0;
          for (pos = 0; pos < max_part; pos++)
            if (md_part_visible(pos))
              buf->data[HEADER_OFFSET_DRIVE]++;
          pos = 1;

          /* a CBM DOS 2 drive has no partitions, so no system partition */
          if (md_is_cbmdos())
            buf->lastused = 31;
        }
#endif
#ifdef CONFIG_MD_CONTAINERS
        /* a container has a system partition with a name of its own */
        sysname = buf->data + 128;
        if (md_ctr_drive(current_part) &&
            !md_table_name(current_part, 0, sysname)) {
          uint8_t *p = buf->data + 32 + 8;  // behind the quote

          memset(p, ' ', 18);
          memcpy(p, sysname, ustrlen(sysname));
          p[ustrlen(sysname)] = '"';
        } else {
          ustrcpy_P(sysname, PSTR("SYSTEM"));
        }
#endif

        /* Let the refill callback handle everything else */
        buf->refill = pdir_refill;

        if(command_length>3) {
          name = ustrchr(command_buffer+3, '=');
          if (name != NULL) {
              *name++ = 0;
              switch (*name) {
              case 'N':
                buf->pvt.dir.filetype = 8;
                buf->lastused  = 31;
                break;
      
              case '4':
                buf->pvt.dir.filetype = 9;
                buf->lastused  = 31;
                break;
      
              case '7':
                buf->pvt.dir.filetype = 10;
                buf->lastused  = 31;
                break;
      
              case '8':
                buf->pvt.dir.filetype = 11;
                buf->lastused  = 31;
                break;
      
              case 'C':
                buf->pvt.dir.filetype = 12;
                buf->lastused  = 31;
                break;

#ifdef CONFIG_D67
              case '6':
                buf->pvt.dir.filetype = TYPE_D67;
                buf->lastused  = 31;
                break;
#endif
              }
          }
          /* Parse the name pattern */
          if (parse_path(command_buffer+3, &path, &name, 0))
            return;

          buf->pvt.pdir.matchstr = name;
#ifdef CONFIG_MD_CONTAINERS
          if (!match_name_str(buf->pvt.pdir.matchstr, sysname, 0))
#else
          if (!match_name_str(buf->pvt.pdir.matchstr, (uint8_t*) "SYSTEM", 0))
#endif
            buf->lastused  = 31;
        }
        stick_buffer(buf);

        return;
      } else if(command_buffer[2]=='T') {
        buf->pvt.dir.format = DIR_FMT_CMD_SHORT;
        pos=3;
      }
    }
  }

  if (command_buffer[pos]) { /* do we have a path to scan? */
    if (command_length > 2) {
      /* Parse the name pattern */
      if (parse_path(command_buffer+pos, &path, &name, 0))
        return;

      if (opendir(&buf->pvt.dir.dh, &path))
        return;

      buf->pvt.dir.matchstr = name;

      /* Check for a filetype match */
      name = ustrchr(name, '=');
      if (name != NULL) {
        *name++ = 0;
        switch (*name) {
        case 'S':
          buf->pvt.dir.filetype = TYPE_SEQ;
          break;

        case 'P':
          buf->pvt.dir.filetype = TYPE_PRG;
          break;

        case 'U':
          buf->pvt.dir.filetype = TYPE_USR;
          break;

        case 'R':
          buf->pvt.dir.filetype = TYPE_REL;
          break;

        case 'C': /* This is guessed, not verified */
          buf->pvt.dir.filetype = TYPE_CBM;
          break;

        case 'B': /* CMD compatibility */
        case 'D': /* Specifying DEL matches everything anyway */
          buf->pvt.dir.filetype = TYPE_DIR;
          break;

        case 'H': /* Extension: Also show hidden files */
          buf->pvt.dir.filetype = FLAG_HIDDEN;
          break;
        }
        if(buf->pvt.dir.filetype) {
          name++;
          if(*name++ != ',') {
            goto scandone;
          }
        }
        while(*name) {
          switch(*name++) {
          case '>':
            if(parse_date(&date_match_start,&name))
              goto scandone;
            if(date_match_start.month && date_match_start.day) // ignore 00/00/00
              buf->pvt.dir.match_start = &date_match_start;
            break;
          case '<':
            if(parse_date(&date_match_end,&name))
              goto scandone;
            if(date_match_end.month && date_match_end.day) // ignore 00/00/00
              buf->pvt.dir.match_end = &date_match_end;
            break;
          case 'L':
            /* don't switch to long format if 'N' has already been sent */
            if(buf->pvt.dir.format != DIR_FMT_CBM)
              buf->pvt.dir.format = DIR_FMT_CMD_LONG;
            break;
          case 'N':
            buf->pvt.dir.format=DIR_FMT_CBM; /* turn off extended listing */
            break;
          default:
            goto scandone;
          }
          if(*name && *name++ != ',') {
            goto scandone;
          }
        }
      }
    } else {
      /* Command string is two characters long, parse the drive */
#ifdef CONFIG_MULTIDRIVE
      md_drive_given = 1;
      if (md_active && isdigit(command_buffer[1]))
        path.part = md_drive_slot(command_buffer[1] - '0');
      else
#endif
      if (command_buffer[1] == '0')
        path.part = current_part;
      else if (isdigit(command_buffer[1]))
        path.part = command_buffer[1] - '0' - 1;
#ifdef CONFIG_HAVE_EEPROMFS
      else if (command_buffer[1] == '!' && eefs_partition != 255)
        path.part = eefs_partition;
#endif
      else {
        buf->pvt.dir.matchstr = command_buffer + 1;
        path.part = current_part;
#ifdef CONFIG_MULTIDRIVE
        md_drive_given = 0;
#endif
      }
      if (path.part >= max_part) {
        set_error(ERROR_DRIVE_NOT_READY);
        return;
      }
      path.dir = partition[path.part].current_dir;
      if (opendir(&buf->pvt.dir.dh, &path))
        return;
    }
  } else {
#ifdef CONFIG_MULTIDRIVE
    md_drive_given = 0;
#endif
    path.part = current_part;
    path.dir  = partition[path.part].current_dir;  // if you do not do this, get_label will fail below.
    if (opendir(&buf->pvt.dir.dh, &path))
      return;
  }

scandone:
  if (secondary != 0) {
    /* Raw directory */

    if (partition[path.part].fop == &d64ops) {
      /* No need to fake it for D64 files */
      d64_raw_directory(&path, buf);
      return;
    }

    /* prepare a fake BAM sector */
    memset(buf->data, 0, 256);
    memset(buf->data + BAM_OFFSET_NAME - 2, 0xa0, BAM_A0_AREA_SIZE);

    /* fill label and id */
    if (dir_label(&path, buf->data + BAM_OFFSET_NAME - 2))
      return;

    if (disk_id(&path, buf->data + BAM_OFFSET_ID - 2))
      return;

    /* change padding of label and id to 0xa0 */
    name = buf->data + BAM_OFFSET_NAME - 2 + CBM_NAME_LENGTH;
    while (*--name == ' ')
      *name = 0xa0;

    if (buf->data[BAM_OFFSET_ID+2-2] == 0x20)
      buf->data[BAM_OFFSET_ID+2-2] = 0xa0;

    /* DOS version marker */
    buf->data[0] = 'A';

    buf->refill = rawdir_refill;
    buf->lastused = 253;
  } else {

    /* copy static header to start of buffer */
    memcpy_P(buf->data, dirheader, sizeof(dirheader));

    /* set partition number */
    buf->data[HEADER_OFFSET_DRIVE] = path.part+1;

#ifdef CONFIG_MULTIDRIVE
    if (md_active) {
      /* CBM style: the header line number is the drive number */
      buf->data[HEADER_OFFSET_DRIVE] = md_slot_drive(path.part);

      /* no drive number on a dual drive: list drive 1 afterwards */
      if (md_is_dual() && !md_drive_given &&
          path.part == md_drive_slot(0))
        buf->pvt.dir.nextpart = md_drive_slot(1);
    }
#endif

    /* read directory name */
    if (dir_label(&path, buf->data+HEADER_OFFSET_NAME))
      return;

    /* read id */
    if (disk_id(&path,buf->data+HEADER_OFFSET_ID))
      return;

    /* Let the refill callback handle everything else */
    buf->refill = dir_refill;
  }

  /* Keep the buffer around */
  stick_buffer(buf);

  return;

}

/**
 * directbuffer_refill - refill callback for direct buffers
 * @buf: buffer to be used
 *
 * This function is used as the refill callback for direct buffers ('#')
 * and will switch to the next or the first buffer in the chain. Always
 * returns 0.
 */
uint8_t directbuffer_refill(buffer_t *buf) {
  uint8_t sec = buf->secondary;

  buf->secondary = BUFFER_SEC_CHAIN - sec;

  if (buf->pvt.buffer.next == NULL)
    buf = buf->pvt.buffer.first;
  else
    buf = buf->pvt.buffer.next;

  buf->secondary = sec;
  buf->position  = 0;
  buf->mustflush = 0;
  return 0;
}

/**
 * largebuffer_cleanup - cleanup callback for large buffers
 * @buf: buffer to be cleaned
 *
 * This function is used as the cleanup callback for large buffer and
 * will free all buffers used in the large buffer chain. This does mean
 * that the free_buffer call done after calling cleanup will be
 * passed an already-freed buffer, but that case is accounted for in
 * free_buffer and results in a no-op. Always returns 0.
 */
static uint8_t largebuffer_cleanup(buffer_t *buf) {
  buf = buf->pvt.buffer.first;
  while (buf != NULL) {
    free_buffer(buf);
    buf = buf->pvt.buffer.next;
  }
  return 0;
}

/* ------------------------------------------------------------------------- */
/*  External interface for the various operations                            */
/* ------------------------------------------------------------------------- */

/**
 * open_buffer - function to open a direct-access buffer
 * @secondary: secondary address used
 *
 * This function is called when the computer wants to open a direct
 * access buffer (#).
 */
static void open_buffer(uint8_t secondary) {
  buffer_t *buf,*prev;
  uint8_t count;

  if (command_length == 3 && command_buffer[1] == '#') {
    /* Open a large buffer */
    count = command_buffer[2] - '0';
    if (count == 0)
      return;

    /* Allocate a chain of linked buffers */
    buf = alloc_linked_buffers(count);
    if (buf == NULL)
      return;

    do {
      buf->secondary       = BUFFER_SEC_CHAIN - secondary;
      buf->refill          = directbuffer_refill;
      buf->cleanup         = largebuffer_cleanup;
      buf->read            = 1;
      buf->lastused        = 255;
      buf->pvt.buffer.part = current_part; // for completeness, not needed for large buffers yet
      mark_write_buffer(buf);
      prev = buf;
      buf = buf->pvt.buffer.next;
    } while (buf != NULL);

    prev->sendeoi = 1;
    buf = prev->pvt.buffer.first;

    /* Set the first buffer as active by using the real secondary */
    buf->secondary = secondary;

  } else {
    /* Normal buffer request */
    // FIXME: This command can specify a specific buffer number.
    buf = alloc_buffer();
    if (!buf)
      return;

    buf->secondary        = secondary;
    buf->read             = 1;
    buf->position         = 1;  /* Sic! */
    buf->lastused         = 255;
    buf->sendeoi          = 1;
    buf->pvt.buffer.size  = 1;
    buf->pvt.buffer.part  = current_part;
    /* directbuffer_refill is used to check for # buffers in iec.c */
    buf->refill           = directbuffer_refill;
    buf->pvt.buffer.first = buf;
    mark_write_buffer(buf);
  }
  return;
}

/**
 * free_unopened_buffer - free a buffer if opening a file on it failed
 * @buf: buffer that was passed to open_read/open_write/open_rel
 *
 * The open functions leave the buffer allocated when they fail, but
 * fastloaders that call file_open() check for success by calling
 * find_buffer(), so the buffer must be freed in that case.
 */
static void free_unopened_buffer(buffer_t *buf) {
  if (!buf->read && !buf->write)
    free_buffer(buf);
}

previous_file_t *previous_file(void) {
  previous_file_t *file = &LAST_FILE;

  return file->dent.name[0] ? file : NULL;
}

void set_previous_file(path_t *path, cbmdirent_t *dent) {
  LAST_FILE.path = *path;
  LAST_FILE.dent = *dent;
}

void clear_previous_file(void) {
  LAST_FILE.dent.name[0] = 0;
}

void clear_previous_files(uint8_t part) {
  for (uint8_t i = 0; i < sizeof(previous_files) / sizeof(previous_files[0]); i++)
    if (part == 0xff || part == previous_files[i].path.part)
      previous_files[i].dent.name[0] = 0;
}

/**
 * file_open_previous - reopens the last opened file
 *
 * This function reopens the last opened file in read mode.
 * The secondary address for this is always 0.
 */
#ifdef CONFIG_CVT
uint8_t record_select = RECSEL_NONE;

/* Open flags for an open for reading: the selected record, if any. */
/* It is used up by that.                                            */
static uint8_t take_record_select(void) {
  uint8_t flags = 0;

  if (record_select != RECSEL_NONE)
    flags = OPENFLAG_RECORD | record_select;
  record_select = RECSEL_NONE;
  return flags;
}
#endif

void file_open_previous(void) {
  cbmdirent_t dent = LAST_FILE.dent;
  path_t      path = LAST_FILE.path;
  buffer_t *buf = alloc_buffer();

  if (!buf)
    return;

  buf->secondary = 0;

  display_filename_read(path.part, CBM_NAME_LENGTH, dent.name);
#ifdef CONFIG_CVT
  open_read(&path, &dent, buf, take_record_select());
#else
  open_read(&path, &dent, buf, 0);
#endif
  free_unopened_buffer(buf);
}

/**
 * file_open - open a file on given secondary
 * @secondary: secondary address used in OPEN call
 *
 * This function opens the file named in command_buffer on the given
 * secondary address. All special names and prefixes/suffixed are handled
 * here, e.g. $/#/@/,S,W
 */
void file_open(uint8_t secondary) {
  buffer_t *buf;
  uint8_t i = 0;
  uint8_t recordlen = 0;

  cmdlog(CMDLOG_OPEN, secondary, command_buffer, command_length);

  /* If the secondary is already in use, close the existing buffer */
  buf = find_buffer(secondary);
  if (buf != NULL) {
    /* FIXME: What should we do if an error occurs? */
    cleanup_and_free_buffer(buf);
  }

  /* Assume everything will go well unless proven otherwise */
  set_error(ERROR_OK);

  /* Strip 0x0d characters from end of name (C2BD-C2CA).
   * Exception: a REL open ends in ",L,<reclen>", where <reclen> is the last
   * byte and may legitimately be 0x0d (record length 13). Detect that pattern
   * ("L," directly before the last byte) and keep the reclen; otherwise the
   * record length is lost and e.g. "NAME,L,"+CHR$(13) cannot create the file. */
  if (command_length > 1 &&
      !(command_length >= 3 &&
        command_buffer[command_length-2] == ',' &&
        command_buffer[command_length-3] == 'L')) {
    if (command_buffer[command_length-1] == 0x0d)
      command_length -= 1;
    else if (command_buffer[command_length-2] == 0x0d)
      command_length -= 2;
  }

  /* Clear the remainder of the command buffer, simplifies parsing */
  memset(command_buffer+command_length, 0, sizeof(command_buffer)-command_length);

  uart_trace(command_buffer,0,command_length);

  /* Direct access? */
  if (command_buffer[0] == '#') {
    open_buffer(secondary);
    return;
  }

  /* Parse type+mode suffixes */
  uint8_t *ptr = command_buffer;
  enum open_modes mode = OPEN_READ;
  uint8_t filetype = TYPE_DEL;
  uint8_t openflags = 0;

  /* check for a single * to load the previous file */
  if (secondary         == 0 &&
      command_length    == 1 &&
      command_buffer[0] == '*') {
    if (previous_file()) {
      /* previous file is valid */
      file_open_previous();
      return;
    }

    /* force file type to PRG - d7cd/d81c */
    filetype = TYPE_PRG;
  }

  /* a listing with $= has options with commas, load_directory needs them */
  if (secondary == 0 && command_buffer[0] == '$' && command_buffer[1] == '=')
    i = 2;

  /* check file type and mode */
  while(i++ < 2 && *ptr && (ptr = ustrchr(ptr, ','))) {
    *ptr = 0;
    ptr++;
    switch (*ptr) {
    case 0:
      break;

    case 'R': /* Read */
      mode = OPEN_READ;
      break;

    case 'W': /* Write */
      mode = OPEN_WRITE;
      break;

    case 'A': /* Append */
      mode = OPEN_APPEND;
      break;

    case 'M': /* Modify */
      mode = OPEN_MODIFY;
      break;

#ifdef CONFIG_CVT
    case 'V': /* deliver the file as a GEOS CVT stream */
      openflags |= OPENFLAG_CVT;
      break;
#endif

    case 'D': /* DEL */
      filetype = TYPE_DEL;
      break;

    case 'S': /* SEQ */
      filetype = TYPE_SEQ;
      break;

    case 'P': /* PRG */
      filetype = TYPE_PRG;
      break;

    case 'U': /* USR */
      filetype = TYPE_USR;
      break;

    case 'L': /* REL */
      filetype = TYPE_REL;
      mode = OPEN_WRITE;
      if((ptr = ustrchr(ptr, ',')))
        recordlen = *(++ptr);
      i = 2;  // stop the scan
      break;
    }
  }

  /* Load directory? */
  if (command_buffer[0] == '$') {
    load_directory(secondary);
    return;
  }

#ifdef CONFIG_CVT
  /* A record selected with P on channel 15 is for this open, if it reads */
  /* (the directory above leaves it alone: it is listed before a copy).   */
  /* Secondary 0 always reads, 1 always writes.                           */
  if (secondary == 0 ||
      (secondary != 1 && mode != OPEN_WRITE && mode != OPEN_APPEND)) {
    uint8_t rec = take_record_select();
    if (rec)
      openflags = rec;
  }
#  ifdef RECSEL_CLEAR_ON_WRITE
  record_select = RECSEL_NONE;
#  endif
#endif

  /* Parse path+partition numbers */
  uint8_t *fname;
  int8_t res;
  cbmdirent_t dent;
  path_t path;

  /* Parse path and file name */
  if (parse_path(command_buffer, &path, &fname, 0))
      return;

#ifdef CONFIG_MULTIDRIVE
 match_again:
#endif
#ifdef CONFIG_M2I
  /* For M2I only: Remove trailing spaces from name */
  if (partition[path.part].fop == &m2iops) {
    res = ustrlen(fname);
    while (--res && fname[res] == ' ')
      fname[res] = 0;
  }
#endif

  /* Filename matching */
  if (opendir(&matchdh, &path))
    return;

  do {
    res = next_match(&matchdh, fname, NULL, NULL, FLAG_HIDDEN, &dent);
    if (res > 0)
      /* Error, abort */
      return;

    /* Don't match on DEL, INV(alid) or DIR */
    if ((dent.typeflags & TYPE_MASK) != TYPE_DEL &&
        (dent.typeflags & TYPE_MASK) != TYPE_INV &&
        (dent.typeflags & TYPE_MASK) != TYPE_DIR)
      break;

    /* But do match if it's for writing */
    if (mode == OPEN_WRITE || secondary == 1)
      break;
  } while (res == 0);

#ifdef CONFIG_MULTIDRIVE
  /* Dual drive, no drive number, reading: CBM DOS 2 searches drive 1 */
  /* too if the file is not on drive 0. Not if a path was given.      */
  if (res < 0 && md_is_dual() && !md_drive_given &&
      mode != OPEN_WRITE && secondary != 1 && filetype != TYPE_REL &&
      path.part == md_drive_slot(0) && !ustrchr(command_buffer, '/')) {
    path.part = md_drive_slot(1);
    path.dir  = partition[path.part].current_dir;
    md_drive_given = 1;    // search drive 1 only once
    goto match_again;
  }
#endif

  if(res && filetype == TYPE_REL && !recordlen) {
    set_error(ERROR_SYNTAX_UNABLE);
    return;
  }

  /* If match found is a REL... */
  if(!res && (dent.typeflags & TYPE_MASK) == TYPE_REL
#ifdef CONFIG_CVT
     && !openflags      /* with V it is read like any other file, as a CVT */
#endif
    ) {
    /* requested type must be REL or DEL */
    if(filetype != TYPE_REL && filetype != TYPE_DEL) {
      set_error(ERROR_FILE_TYPE_MISMATCH);
      return;
    }
    filetype = TYPE_REL;
    mode = OPEN_MODIFY;
  }
  
  if ((globalflags & CHECK_TYPE) && filetype != TYPE_DEL && (dent.typeflags & TYPE_MASK) != TYPE_DEL)
  {
     if ((dent.typeflags & TYPE_MASK) != filetype)
     {
         set_error(ERROR_FILE_TYPE_MISMATCH);
         return;
     }
  }

  /* Force mode+type for secondaries 0/1 */
  switch (secondary) {
  case 0:
    mode = OPEN_READ;
    if (filetype == TYPE_DEL)
      filetype = TYPE_PRG;
    break;

  case 1:
    mode = OPEN_WRITE;
    if (filetype == TYPE_DEL)
      filetype = TYPE_PRG;
    break;

  default:
    if (filetype == TYPE_DEL)
      filetype = TYPE_SEQ;
  }

#ifdef CONFIG_CVT
  /* A CVT is read, or written to a new file in one go. Appending would  */
  /* break the structure and ",L" would create a REL file.                */
  if (openflags) {
    if (mode == OPEN_APPEND || filetype == TYPE_REL) {
      set_error(ERROR_SYNTAX_UNABLE);
      return;
    }
    if (mode == OPEN_WRITE)
      filetype = TYPE_CVT;
  }
#endif

  if (mode == OPEN_WRITE) {
    if (res == 0) {
      /* Match found */
      if (command_buffer[0] == '@') {
        uint8_t res2;
        /* Make sure there is a free buffer to open the new file later */
        if (!check_free_buffers()) {
          set_error(ERROR_NO_CHANNEL);
          return;
        }

        /* The old file, dent becomes the new one */
        cbmdirent_t dentcopy = dent;

#ifdef CONFIG_M2I
        /* Force fatops to create a new name based on the (long) CBM- */
        /* name instead of creating one with the old SFN and no LFN.  */
        if (dent.opstype == OPSTYPE_FAT || dent.opstype == OPSTYPE_FAT_X00)
          dent.pvt.fat.realname[0] = 0;
#endif
        if (!ustrchr(fname, '*') && !ustrchr(fname, '?') && (*fname != 160))
        {
           memset(&dent, 0, sizeof(dent));
           ustrncpy(dent.name, fname, CBM_NAME_LENGTH);
        }

        /* Delete the old file, but only if the new one can be created */
        if (partition[path.part].fop == &fatops &&
            fat_name_taken(&path, &dentcopy, dent.name, filetype))
          res2 = 255;
        else
          res2 = file_delete(&path, &dentcopy);
        if (res2 == 255)
          return;
        if (res2 == 0) {
           set_error(ERROR_WRITE_PROTECT);
           return;
        }
      } else {
        /* Write existing file without replacement: Raise error */
        set_error(ERROR_FILE_EXISTS);
        return;
      }
    } else {
      /* Normal write or non-existing rewrite */
      /* Doesn't exist: Copy name to dent */
      if (ustrchr(fname, '*') || ustrchr(fname, '?') || (*fname == 160))
      {
         if (command_buffer[0] == '@')
            set_error(64);
         else
            set_error(33);
         return;
      }
      memset(&dent, 0, sizeof(dent));
      ustrncpy(dent.name, fname, CBM_NAME_LENGTH);
      set_error(ERROR_OK); // because first_match has set FNF
    }
  } else if (res != 0) {
    /* File not found */
    set_error(ERROR_FILE_NOT_FOUND);
    return;
  }

  /* Grab a buffer */
  buf = alloc_buffer();
  if (!buf)
    return;

  buf->secondary = secondary;

  if(filetype == TYPE_REL) {
    display_filename_write(path.part,CBM_NAME_LENGTH,dent.name);
    open_rel(&path, &dent, buf, recordlen, (mode == OPEN_MODIFY));
    free_unopened_buffer(buf);
    return;
  }

  set_previous_file(&path, &dent);

  switch (mode) {
  case OPEN_MODIFY:
  case OPEN_READ:
    /* Modify is the same as read, but allows reading *ed files.        */
    /* FAT doesn't have anything equivalent, so both are mapped to READ */
    display_filename_read(path.part,CBM_NAME_LENGTH,dent.name);
    open_read(&path, &dent, buf, openflags);
    break;

  case OPEN_WRITE:
  case OPEN_APPEND:
    display_filename_write(path.part,CBM_NAME_LENGTH,dent.name);
    open_write(&path, &dent, filetype, buf, (mode == OPEN_APPEND));
    break;
  }

  free_unopened_buffer(buf);
}
