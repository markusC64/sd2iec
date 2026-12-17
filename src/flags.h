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


   flags.h: Definitions for some global flags
GPIOR0
*/

#ifndef FLAGS_H
#define FLAGS_H

#ifdef __AVR__
/* GPIOR0 is a bit-addressable register reserved for user data */
#  define globalflags (GPIOR0)
#  define globalflagsInt (GPIOR1)
#else
/* Global flags, variable defined in doscmd.c */
extern uint8_t globalflags;
extern uint8_t globalflagsInt;
#endif

/** flag values **/
/* transient flags */
#define VC20MODE         (1<<0)
#define AUTOSWAP_ACTIVE  (1<<2)
#define SWAPLIST_ASCII   (1<<5)
#define CMD_LOG_ON       (1<<1) /* XK+: bus commands go to CMDLOG.TXT, */
                                /* off at power-on (CONFIG_CMD_LOG)    */

/* permanent (EEPROM-saved) flags */
/* 1<<1 was JIFFY_ENABLED */
#define CHECK_TYPE       (1<<0)
#define D64_WITH_HIDDEN  (1<<1)
#define EXTENSION_HIDING (1<<3)
#define POSTMATCH        (1<<4)
#define FASTFORMAT       (1<<6)
#define MD_NOAUTO        (1<<2) /* XVA-: DRIVES.CFG is not read at power-on and */
                                /* card change. Set means off, so an EEPROM     */
                                /* without it keeps reading the file.           */
/* The transient flags above are in globalflagsInt, a name space of their */
/* own now. Older firmware kept them in this byte, so an EEPROM saved by  */
/* it can have bit 2 or 5 set, and patches that add flags (LCD) may take  */
/* bits too. Check them before using one. This flag is saved by XW.       */
#define CVT_FSNAME       (1<<7) /* CVT files are listed with the name of the file */
                                /* system, not with the name inside the CVT       */
#define PETSCII_CLASSES  (1<<5) /* XP+: file names are compared by PETSCII        */
                                /* equivalence classes (192-223 = 96-127,         */
                                /* 224-254 = 160-190, 255 = 126). Bit 5 was       */
                                /* SWAPLIST_ASCII in old firmware, see above.     */

/* Disk image-as-directory mode, defined in fileops.c */
extern uint8_t image_as_dir;

#define IMAGE_DIR_NORMAL 0
#define IMAGE_DIR_DIR    1
#define IMAGE_DIR_BOTH   2
#define IMAGE_DIR_CTR    3    /* containers as directories, CD enters them */
#define IMAGE_DIR_ALL    4    /* as IMAGE_DIR_DIR, and containers too      */
#ifdef CONFIG_MD_CONTAINERS
#  define IMAGE_DIR_MAX  IMAGE_DIR_ALL
#else
#  define IMAGE_DIR_MAX  IMAGE_DIR_BOTH
#endif

#endif
