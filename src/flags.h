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

/* Optional features with flags in globalflags2 */
#if defined(CONFIG_CVT) || defined(CONFIG_CMD_LOG) || defined(CONFIG_MULTIDRIVE) || \
    defined(CONFIG_MD_IDENT)
#  define NEED_GLOBALFLAGS2
#endif

#ifdef __AVR__
/* GPIOR0 is a bit-addressable register reserved for user data */
#  define globalflags (GPIOR0)
#  ifdef NEED_GLOBALFLAGS2
/* GPIOR1 is not bit-addressable, but still cheaper than a variable */
#    define globalflags2 (GPIOR1)
#  endif
#else
/* Global flags, variable defined in doscmd.c */
extern uint8_t globalflags;
#  ifdef NEED_GLOBALFLAGS2
extern uint8_t globalflags2;
#  endif
#endif

/** flag values **/
/* transient flags */
#define VC20MODE         (1<<0)
#define AUTOSWAP_ACTIVE  (1<<2)
#define SWAPLIST_ASCII   (1<<5)

/* permanent (EEPROM-saved) flags */
/* 1<<1 was JIFFY_ENABLED, now CHECK_TYPE (saved with the extension mode) */
#define CHECK_TYPE       (1<<1)
#define EXTENSION_HIDING (1<<3)
#define POSTMATCH        (1<<4)
#define FASTFORMAT       (1<<6)
#define D64_WITH_HIDDEN  (1<<7)

/* globalflags2: flags of optional features, globalflags has no free bit */
#define CVT_FSNAME       (1<<0) /* XEC+: CVT files are listed with the name of */
                                /* the file system, not with the name inside   */
                                /* the CVT. Saved by XW (CONFIG_CVT)           */
#define CMD_LOG_ON       (1<<1) /* XK+: bus commands go to CMDLOG.TXT, off at  */
                                /* power-on, not saved (CONFIG_CMD_LOG)        */
#define MD_NOAUTO        (1<<2) /* XVA-: DRIVES.CFG is not read at power-on    */
                                /* and card change. Set means off, so an       */
                                /* EEPROM without it keeps reading the file.   */
                                /* Saved by XW (CONFIG_MULTIDRIVE)             */
#define IDENT_WHEELS     (1<<3) /* XRW+: automatic drive identity as Wheels    */
                                /* needs it. Saved by XW (CONFIG_MD_IDENT,     */
                                /* with CONFIG_CVT or CONFIG_MULTIDRIVE)       */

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
