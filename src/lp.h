/* sd2iec - SD/MMC to Commodore serial bus interface/controller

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


   lp.h: LP devices - everything sent to an address recorded in a file

*/

#ifndef LP_H
#define LP_H

#include <stdint.h>
#include "config.h"

/* ------------------------------------------------------------------------- */
/*  File format                                                              */
/* ------------------------------------------------------------------------- */

/* The file holds the bytes as they came over the bus. A 0x00 byte starts  */
/* an event, the byte after it says which one; its length follows from     */
/* that byte alone, so a reader can skip what it does not know:           */
/*                                                                        */
/*   00 00              a data byte 0x00                                   */
/*   00 01 hh ll        pause of hhll seconds before what follows          */
/*                      (65535: at least that long)                        */
/*   00 02 y m d h n s  date and time (y: years since 1900, m: 1-12),      */
/*                      only with a clock                                  */
/*   00 03              recording continues, the file was opened again     */
/*   00 04              reserved, no further bytes                         */
/*   00 05 C P R T v    first bytes of a new file, v: format version       */
/*   00 06..0f          reserved, no further bytes                         */
/*   00 10..3f l ...    reserved, l further bytes                          */
/*   00 40..5f          reserved, no further bytes                         */
/*   00 60+n            the following bytes came on secondary address n    */
/*   00 70              the following bytes came without secondary address */
/*   00 71..7f          reserved, no further bytes                         */
/*   00 80..df          reserved, no further bytes                         */
/*   00 e0+n            CLOSE of secondary address n                       */
/*   00 f0+n            the following bytes came with OPEN on secondary    */
/*                      address n (the "file name")                        */
/*                                                                        */
/* The bus codes are the ones of the bus itself. Events are written when */
/* they happen, a pause of at least one second before the next one.      */
/* Since version 2 every LISTEN of the device and every CLOSE writes its */
/* code (60+n, 70, f0+n, e0+n), also without data and when it is the    */
/* same as before; version 1 wrote it only when it changed, so two       */
/* transfers on the same secondary address looked like one.              */

#define LP_ESC          0x00
#define LP_E_ZERO       0x00
#define LP_E_PAUSE      0x01
#define LP_E_TIME       0x02
#define LP_E_REOPEN     0x03
#define LP_E_MAGIC      0x05
#define LP_E_DATA       0x60   /* + secondary address */
#define LP_E_NOSA       0x70
#define LP_E_CLOSE      0xe0   /* + secondary address */
#define LP_E_OPEN       0xf0   /* + secondary address */

#define LP_VERSION      2

#ifdef CONFIG_MD_LP

#ifndef CONFIG_MULTIDRIVE
#  error CONFIG_MD_LP needs CONFIG_MULTIDRIVE
#endif

/* Set the file of LP device dev, the directory is its slot. name is   */
/* PETSCII, type TYPE_SEQ, TYPE_PRG or TYPE_USR. The file is opened    */
/* with the first event.                                              */
void lp_configure(uint8_t dev, const uint8_t *name, uint8_t type);

/* Write all data of an LP device and close its file */
void lp_close(uint8_t dev);

/* lp_close for all LP devices */
void lp_close_all(void);

/* Forget all LP devices, their buffers may be gone (card change) */
void lp_forget(void);

/* A bus phase of LP device dev begins: LP_E_DATA+sa, LP_E_OPEN+sa or */
/* LP_E_NOSA. The bytes of it follow with lp_byte.                    */
void lp_listen(uint8_t dev, uint8_t code);

/* A byte of the current bus phase of LP device dev */
void lp_byte(uint8_t dev, uint8_t c);

/* CLOSE of a secondary address of LP device dev */
void lp_closecmd(uint8_t dev, uint8_t sa);

/* From the idle loop: counts pauses, writes the data to the card */
/* two seconds after the last byte                                 */
void lp_tick(void);

#else

#  define lp_close(d)       do {} while (0)
#  define lp_close_all()    do {} while (0)
#  define lp_forget()       do {} while (0)
#  define lp_tick()         do {} while (0)

#endif

#endif
