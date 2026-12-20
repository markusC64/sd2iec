/* sd2iec - SD/MMC to Commodore serial bus interface/controller
   Copyright (C) 2007-2026  Ingo Korb <ingo@akana.de>

   Inspired by MMC2IEC by Lars Pontoppidan et al.

   FAT filesystem access based on code from ChaN, see ff.c|h.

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


   ffcompat.c: the functions of FatFs R0.16 in sd2iec that the legacy
               FatFs (CONFIG_FATFS_LEGACY) does not have
*/

#include <stddef.h>
#include "config.h"
#include "../ff.h"

/* f_readdir without the volume label, as l_readdir of R0.16 */
FRESULT l_readdir_novol(DIR *dj, FILINFO *finfo) {
  FRESULT res;

  do {
    res = (f_readdir)(dj, finfo);
  } while (res == FR_OK && finfo->fname[0] &&
           (finfo->fattrib & (uint8_t)~AM_ARC) == AM_VOL);
  return res;
}

/* Start cluster of the parent of the directory at clst (0: root) */
FRESULT l_parent(FATFS *fs, DWORD clst, DWORD *parent) {
  FILINFO finfo;
  FRESULT res;
  DWORD   saved = fs->cdir;

  finfo.lfn = NULL;
  fs->cdir  = clst;
  res = f_stat(fs, (const UCHAR *)"..", &finfo);
  fs->cdir  = saved;
  if (res == FR_OK)
    *parent = finfo.clust;
  return res;
}

/* Volume label without the dot of the 8.3 name, empty if there is none */
FRESULT l_getlabel(FATFS *fs, BYTE *label) {
  DIR     dh;
  FILINFO finfo;
  FRESULT res;
  uint8_t i, j;

  finfo.lfn = NULL;
  res = l_opendir(fs, 0, &dh);
  if (res != FR_OK)
    return res;

  while ((res = (f_readdir)(&dh, &finfo)) == FR_OK && finfo.fname[0]) {
    if ((finfo.fattrib & (AM_VOL | AM_SYS | AM_HID)) == AM_VOL) {
      for (i = j = 0; finfo.fname[i]; i++)
        if (finfo.fname[i] != '.')
          label[j++] = finfo.fname[i];
      label[j] = 0;
      break;
    }
  }
  return res;
}
