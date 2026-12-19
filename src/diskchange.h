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


   diskchange.h: Disk image changer

*/

#ifndef DISKCHANGE_H
#define DISKCHANGE_H

#include "dirent.h"

#ifdef CONFIG_ONBOARD_DISPLAY
/* Disk images are selected with the menu, there are no swap lists */
static inline void change_init(void) {}
static inline void change_disk(void) {}
static inline void set_changelist(path_t *path, uint8_t *filename) {
  (void)path;
  (void)filename;
}
#  define change_forget(part) do {} while (0)
#  define change_own_list() 1
#else
void change_init(void);
void change_disk(void);
void set_changelist(path_t *path, uint8_t *filename);

#  ifdef CONFIG_MULTIDRIVE
/* drop the swap list if it is the one of partition part (MD_NO_SLOT: any) */
void change_forget(uint8_t part);

/* non-zero if the swap list is the one of the current device */
uint8_t change_own_list(void);
#  else
#    define change_own_list() 1
#  endif
#endif

#endif
