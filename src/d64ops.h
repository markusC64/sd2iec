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


   d64ops.h: Definitions for the D64 operations

*/

#ifndef D64OPS_H
#define D64OPS_H

#include "wrapops.h"

/* Offsets in a D64 directory entry, also needed for raw dirs */
#define DIR_OFS_FILE_TYPE       2
#define DIR_OFS_TRACK           3
#define DIR_OFS_SECTOR          4
#define DIR_OFS_FILE_NAME       5
#define DIR_OFS_SIDE_TRACK      0x15  /* REL: first (super) side sector */
#define DIR_OFS_SIDE_SECTOR     0x16
#define DIR_OFS_YEAR            0x19
#define DIR_OFS_MONTH           0x1a
#define DIR_OFS_DAY             0x1b
#define DIR_OFS_HOUR            0x1c
#define DIR_OFS_MINUTE          0x1d
#define DIR_OFS_SIZE_LOW        0x1e
#define DIR_OFS_SIZE_HI         0x1f

/* Disk image types - values must match G-P partition type byte */
#define D64_TYPE_MASK 0x3f
#define D64_TYPE_NONE 0
#define D64_TYPE_DNP  1
#define D64_TYPE_D41  2
#define D64_TYPE_D71  3
#define D64_TYPE_D81  4
#define D64_TYPE_D80  5
#define D64_TYPE_D82  6
#ifdef CONFIG_D67
#define D64_TYPE_D67  7   /* 2040/3040 DOS 1: tracks 18-24 with 20 sectors */
#endif
#define D64_IS_READLNLY 64
#define D64_HAS_ERRORINFO 128

/* Disk image sizes */
#define D41_SIZE          174848
#define D71_SIZE          349696
#define D81_SIZE          819200

extern const fileops_t d64ops;

/* Last read track/sector, required by N0S loaders */
typedef struct d64_lastread_s {
  uint8_t track;  // $18
  uint8_t sector; // $19
} d64_lastread_t;

extern d64_lastread_t d64_lastread;
uint16_t d64_sectors_per_track(uint8_t part, uint8_t track);

uint8_t d64_mount(path_t *path, uint8_t *name);
void    d64_unmount(uint8_t part);
#ifdef CONFIG_CMD_DUPLICATE
uint8_t d64_duplicate(uint8_t dst, uint8_t src);
#endif

#ifdef CONFIG_CVT
/* Non-zero if P selects a VLIR record on this channel */
uint8_t d64_is_cvt_channel(buffer_t *buf);
#endif

/* commit BAM buffer and errorcache contents to storage medium */
uint8_t d64_commit(void);

void d64_raw_directory(path_t *path, buffer_t *buf);
void d64_invalidate(void);

/* add extended tracks to a D41 image */
uint8_t d64_extend_image(uint8_t part, uint8_t tracks);

/* set an error code for a sector */
uint8_t d64_set_error(uint8_t part, uint8_t track, uint8_t sector, uint8_t error);

#ifdef CONFIG_D64_VALIDATE
/* V: rebuild the BAM from the directory */
#define VALIDATE_GEOS    1    /* GEOS structures, off with G-          */
#define VALIDATE_OPEN    2    /* O: keep open files, end their chains  */
#define VALIDATE_BLOCKS  4    /* B: correct the block counts of files  */
void d64_validate(uint8_t part, uint8_t flags);
#endif

#ifdef CONFIG_EINFO
/* E?: what kind of file it is (GEOS VLIR/GEOS SEQ/CBM) */
uint8_t d64_describe(path_t *path, cbmdirent_t *dent, uint8_t *out);
#endif

#endif
