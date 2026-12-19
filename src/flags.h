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


   flags.h: Definitions for some global flags

*/

#ifndef FLAGS_H
#define FLAGS_H

#ifdef __AVR__
/* GPIOR0 is a bit-addressable register reserved for user data */
#  define globalflags    (GPIOR0)
/* GPIOR1 is not bit-addressable, but still cheaper than a variable */
#  define globalflagsInt (GPIOR1)
#else
/* Global flags, variables defined in doscmd.c */
extern uint8_t globalflags;
extern uint8_t globalflagsInt;
#endif

/* The numbering is the one of the markusC64 fork, so that both read the */
/* same EEPROM contents (see eeprom-conf.c).                             */

/** transient flags, in globalflagsInt **/
#define VC20MODE         (1<<0)
#define CMD_LOG_ON       (1<<1) /* XK+: bus commands go to CMDLOG.TXT, */
                                /* off at power-on (CONFIG_CMD_LOG)    */
#define AUTOSWAP_ACTIVE  (1<<2)
#define SWAPLIST_ASCII   (1<<5)

/** permanent flags, in globalflags, which XW saves as a whole **/
#define CHECK_TYPE       (1<<0) /* XET+ */
#define D64_WITH_HIDDEN  (1<<1) /* XH+ */
#define MD_NOAUTO        (1<<2) /* XVA-: DRIVES.CFG is not read at power-on */
                                /* and card change. Set means off, so an    */
                                /* EEPROM without it keeps reading the file */
                                /* (CONFIG_MULTIDRIVE)                      */
#define EXTENSION_HIDING (1<<3)
#define POSTMATCH        (1<<4)
/* 1<<5 is PETSCII_CLASSES (XP+) in the markusC64 fork: not used here, but */
/* kept as read from the EEPROM, so XW does not change it.                 */
#define FASTFORMAT       (1<<6)
#define CVT_FSNAME       (1<<7) /* XEC+: CVT files are listed with the name */
                                /* of the file system, not with the name    */
                                /* inside the CVT (CONFIG_CVT)              */

/* Disk image-as-directory mode, defined in fileops.c */
extern uint8_t image_as_dir;

#define IMAGE_DIR_NORMAL 0
#define IMAGE_DIR_DIR    1
#define IMAGE_DIR_BOTH   2
#ifdef CONFIG_MD_CONTAINERS
#  define IMAGE_DIR_CTR  3    /* containers as directories                 */
#  define IMAGE_DIR_ALL  4    /* as IMAGE_DIR_DIR, and containers too      */
#  define IMAGE_DIR_MAX  IMAGE_DIR_ALL
/* non-zero if mode m lists an image as a directory instead of its file */
#  define IMAGE_DIR_REPLACES(m) ((m) != IMAGE_DIR_BOTH)
#else
#  define IMAGE_DIR_MAX  IMAGE_DIR_BOTH
#  define IMAGE_DIR_REPLACES(m) ((m) == IMAGE_DIR_DIR)
#endif

#endif
