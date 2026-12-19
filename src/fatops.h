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


   fatops.h: Definitions for the FAT operations

*/

#ifndef FATOPS_H
#define FATOPS_H

#include "buffers.h"
#include "dirent.h"
#include "wrapops.h"
#include "ff.h"

/* API */
void     fatops_init(uint8_t preserve_dir);
void     parse_error(FRESULT res, uint8_t readflag);
uint8_t  fat_delete(path_t *path, cbmdirent_t *dent);
uint8_t  fat_chdir(path_t *path, cbmdirent_t *dent);
void     fat_mkdir(path_t *path, uint8_t *dirname);
void     fat_open_read(path_t *path, cbmdirent_t *filename, buffer_t *buf, uint8_t modify);
void     fat_open_write(path_t *path, cbmdirent_t *filename, uint8_t type, buffer_t *buf, uint8_t append);
uint8_t  fat_getdirlabel(path_t *path, uint8_t *label);
uint8_t  fat_getid(path_t *path, uint8_t *id);
uint16_t fat_freeblocks(uint8_t part);
uint8_t  fat_opendir(dh_t *dh, path_t *dir);
int8_t   fat_readdir(dh_t *dh, cbmdirent_t *dent);
void     fat_read_sector(buffer_t *buf, uint8_t part, uint8_t track, uint8_t sector);
void     fat_write_sector(buffer_t *buf, uint8_t part, uint8_t track, uint8_t sector);
void     fat_format_image(path_t *path, uint8_t *name, uint8_t *id);
#ifdef CONFIG_XE5
void     fat_to_petscii(uint8_t *name);
uint8_t  fat_petscii_length(const uint8_t *name);
#endif

extern const fileops_t fatops;

#ifndef CONFIG_NO_FAST_COPY
/* C: copies the rest of a FAT file into another one, 2 if not possible */
uint8_t fat_copy_fast(buffer_t *src, buffer_t *dst);
#endif

#ifdef CONFIG_EINFO
/* E?: what a file is on FAT (kind, physical names, canonical) */
uint8_t fat_describe(path_t *path, cbmdirent_t *dent, uint8_t *typed, uint8_t *out);
#endif
extern uint8_t file_extension_mode;
extern uint8_t file_extension_lock;

#ifdef CONFIG_XEB
/* XEB: braces in xe5 names. The bits are those of the fileexts byte in */
/* the EEPROM, so brace_mode is stored and read back without shifting.  */
/*  XEB+/XEB-: in xe0..xe4 a FAT name with a { is read as an xe5 name    */
/*  XEB0/XEB1: in xe5 (and for the xe5 form of a CVT name) an empty {}   */
/*             is put in front of every name that has no { otherwise,   */
/*             so XEB+ recognizes it. XEB1 sets XEB+ as well.          */
extern uint8_t brace_mode;
#define XEB_WRITE_MASK (3<<4)  /* number of XEBn, only 0 and 1 so far */
#define XEB_WRITE_SHIFT 4
#define XEB_READ       (1<<6)  /* bit 7 is XEL */
#endif

/* Generic helpers */
uint8_t image_unmount(uint8_t part);
uint8_t image_chdir(path_t *path, cbmdirent_t *dent);
void    image_mkdir(path_t *path, uint8_t *dirname);
void    image_set_attrib(path_t *path, cbmdirent_t *dent, uint8_t mask, uint8_t attr);
void    image_set_headername(path_t *path, uint8_t *newname, uint8_t *newid);
void    image_change_type(path_t *path, cbmdirent_t *dent, uint8_t newtype);
void    image_convert(path_t *path, cbmdirent_t *dent, uint8_t *newname);
/* The open file of a mounted image and its size. A partition of a */
/* container image has the file of the container and its own size. */
#ifdef CONFIG_MD_CONTAINERS
FIL     *image_fil(uint8_t part);
uint32_t image_size(uint8_t part);
#else
#  define image_fil(part)  (&partition[part].imagehandle)
#  define image_size(part) f_size(&partition[part].imagehandle)
#endif
uint8_t image_read(uint8_t part, DWORD offset, void *buffer, uint16_t bytes);
uint8_t image_write(uint8_t part, DWORD offset, void *buffer, uint16_t bytes, uint8_t flush);

typedef enum {
   IMG_UNKNOWN = 0,
   IMG_IS_M2I  = 1<<0,
   IMG_IS_DNP  = 1<<1,
   IMG_IS_D41  = 1<<2,
   IMG_IS_D71  = 1<<3,
   IMG_IS_D80  = 1<<5,
   IMG_IS_D81  = 1<<4,
   IMG_IS_D82  = 1<<6
#ifdef CONFIG_D67
   , IMG_IS_D67 = 1<<7
#endif
} imgtype_t;

#ifdef CONFIG_D67
#define IMG_IS_DISK (IMG_IS_DNP|IMG_IS_D41|IMG_IS_D67|IMG_IS_D71|IMG_IS_D81)
#else
#define IMG_IS_DISK (IMG_IS_DNP|IMG_IS_D41|IMG_IS_D71|IMG_IS_D81)
#endif

imgtype_t check_imageext(uint8_t *name);

#endif
