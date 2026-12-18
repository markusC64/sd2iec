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


   eeprom-conf.c: Persistent configuration storage

*/

#include <string.h>
#include "config.h"
#include "arch-eeprom.h"
#include "diskio.h"
#include "fatops.h"
#include "flags.h"
#include "iec.h"
#include "timer.h"
#include "ustring.h"
#include "uart.h"
#include "eeprom-conf.h"

#ifdef HAVE_ROMFILE
uint8_t rom_filename[ROM_NAME_LENGTH+1];
#ifdef CONFIG_MD_IDENT
uint8_t rom_names[ROM_KEYS-1][ROM_NAME_LENGTH+1];
#endif
#endif

/**
 * struct storedconfig - in-eeprom data structure
 * @dummy      : EEPROM position 0 is unused
 * @checksum   : Checksum over the EEPROM contents
 * @structsize : size of the eeprom structure
 * @unused     : unused byte kept for structure compatibility
 * @globalflags: subset of the globalflags variable
 * @address    : device address set by software
 * @hardaddress: device address set by jumpers
 * @fileexts   : file extension mapping mode
 * @drvflags0  : 16 bits of drv mappings, organized as 4 nybbles.
 * @drvflags1  : 16 bits of drv mappings, organized as 4 nybbles.
 * @imagedirs  : Disk images-as-directory mode, with CONFIG_MD_IDENT
 *               bit 7 is XRW+ (XI modes only take the low bits)
 * @romname    : M-R rom emulation file name (zero-padded, but not terminated),
 *               with CONFIG_MD_IDENT the one of identity VFAT
 * @romnames   : CONFIG_MD_IDENT only: the files of 1541, 1571, 1581, FD4K
 *
 * This is the data structure for the contents of the EEPROM.
 *
 * Do not remove any fields!
 * Only add fields at the end!
 */
static EEMEM struct {
  uint8_t  dummy;
  uint8_t  checksum;
  uint16_t structsize;
  uint8_t  unused;
  uint8_t  global_flags;
  uint8_t  address;
  uint8_t  hardaddress;
  uint8_t  fileexts;
  uint16_t drvconfig0;
  uint16_t drvconfig1;
  uint8_t  imagedirs;
  uint8_t  romname[ROM_NAME_LENGTH];
#ifdef CONFIG_MD_IDENT
  uint8_t  romnames[ROM_KEYS-1][ROM_NAME_LENGTH];
#endif
} __attribute__((packed)) storedconfig;

/* The checksum is stored XORed with this byte, so only a configuration */
/* written by this firmware is accepted. One written by sd2iec.de, an   */
/* older version or another fork may use the fields differently: it is  */
/* ignored and the defaults are used, as with an empty EEPROM. The      */
/* other firmwares ignore ours in the same way. Change the value when   */
/* the stored configuration becomes incompatible or new defaults must   */
/* reach everybody.                                                     */
#define EEPROM_MAGIC 0x4d
#define CONFIG_MEMBER_ADDRESS(member) ((uint8_t*)(member)-(uint8_t*)&storedconfig)

/**
 * read_configuration - reads configuration from EEPROM
 *
 * This function reads the stored configuration values from the EEPROM.
 * If the stored checksum doesn't match the calculated one nothing will
 * be changed.
 */
 
 extern int8_t lockXE;
#ifdef CONFIG_MD_IDENT
extern uint8_t ident_wheels;   /* XRW+, doscmd.c */
#endif
 
void read_configuration(void) {
// poldi ESP not use variable "size"
#ifdef __ets__
  uint_fast16_t i;
#else
  uint_fast16_t i,size;
#endif
  uint8_t checksum, tmp;

  /* Set default values */
  globalflags         |= POSTMATCH;            /* Post-* matching enabled */
  file_extension_mode  = 1;                    /* Store x00 extensions except for PRG */
  set_drive_config(get_default_driveconfig()); /* Set the default drive configuration */
#ifdef HAVE_ROMFILE
  memset(rom_filename, 0, sizeof(rom_filename));
#  ifdef CONFIG_MD_IDENT
  memset(rom_names, 0, sizeof(rom_names));
#  endif
#endif

  /* Use the NEXT button to skip reading the EEPROM configuration */
  if (!(buttons_read() & BUTTON_NEXT)) {
    ignore_keys();
#ifdef CONFIG_MULTIDRIVE
    /* as if XVA- was saved: a DRIVES.CFG on the card is not read */
    globalflags |= MD_NOAUTO;
#endif
    return;
  }

#ifdef __ets__
  eeprom_read_block(&storedconfig, 0, sizeof(storedconfig));
  uart_trace((void*)&storedconfig, 0, sizeof(storedconfig));
  /* abort if the size bytes are not set */
  if (storedconfig.structsize != sizeof(storedconfig)) {
    eeprom_safety();
    return;
  }
  uint8_t *p;
  for (checksum = 0, p = (uint8_t *)&storedconfig, i=2;i<sizeof(storedconfig);i++) {
    checksum += p[i];
  }
  if (storedconfig.checksum != checksum) {
    ETS_DEBUG("Checksum mismatch %x %x ", checksum, storedconfig.checksum);
    eeprom_safety();
    return;
  }

  tmp = storedconfig.global_flags;
  globalflags &= (uint8_t)~(POSTMATCH | EXTENSION_HIDING);
  globalflags |= tmp;

  if (storedconfig.hardaddress == device_hw_address())
    device_address = storedconfig.hardaddress;

  file_extension_mode = storedconfig.fileexts;

#ifdef NEED_DISKMUX
  set_drive_config(storedconfig.drvconfig0 | storedconfig.drvconfig1 << 16);

  /* sanity check.  If the user has truly turned off all drives, turn the
   * defaults back on
   */
  if(drive_config == 0xffffffff)
    set_drive_config(get_default_driveconfig());
#endif

  image_as_dir = storedconfig.imagedirs;
  strcpy((char*)rom_filename, (char*)&storedconfig.romname);

#else
  size = eeprom_read_word(&storedconfig.structsize);

  /* abort if the size bytes are not set */
  if (size == 0xffff) {
    eeprom_safety();
    return;
  }

  /* Calculate checksum of EEPROM contents */
  checksum = 0;
  for (i=2; i<size; i++)
    checksum += eeprom_read_byte((uint8_t *)i);

  /* Abort if the checksum doesn't match */
  if ((checksum ^ EEPROM_MAGIC) != eeprom_read_byte(&storedconfig.checksum)) {
    eeprom_safety();
    return;
  }

  /* Read data from EEPROM */
  tmp = eeprom_read_byte(&storedconfig.global_flags);
  globalflags = tmp;

  if (eeprom_read_byte(&storedconfig.hardaddress) == device_hw_address())
    device_address = eeprom_read_byte(&storedconfig.address);

  tmp = eeprom_read_byte(&storedconfig.fileexts);
  file_extension_mode = tmp & 0xf;
#ifdef CONFIG_XEB
  brace_mode = tmp & (XEB_WRITE_MASK | XEB_READ);
#endif
  lockXE = (tmp >> 7)&1;

#ifdef NEED_DISKMUX
  if (size > 9) {
    uint32_t tmpconfig;
    tmpconfig = eeprom_read_word(&storedconfig.drvconfig0);
    tmpconfig |= (uint32_t)eeprom_read_word(&storedconfig.drvconfig1) << 16;
    set_drive_config(tmpconfig);
  }

  /* sanity check.  If the user has truly turned off all drives, turn the
   * defaults back on
   */
  if(drive_config == 0xffffffff)
    set_drive_config(get_default_driveconfig());
#endif

  if (size > 13) {
    tmp = eeprom_read_byte(&storedconfig.imagedirs);
#ifdef CONFIG_MD_IDENT
    ident_wheels = tmp >> 7;
#endif
    /* also without CONFIG_MD_IDENT: the EEPROM may come from a build */
    /* with it, bit 7 is no XI mode                                   */
    image_as_dir = tmp & 0x7f;
  }

#ifdef HAVE_ROMFILE
  if (size > 29)
    eeprom_read_block(rom_filename, &storedconfig.romname, ROM_NAME_LENGTH);
#endif

#  ifdef CONFIG_MD_IDENT
  /* the last field: only if it was written by a firmware that has it */
  if (size >= sizeof(storedconfig))
    for (i = 0; i < ROM_KEYS-1; i++)
      eeprom_read_block(rom_names[i], &storedconfig.romnames[i], ROM_NAME_LENGTH);
#  endif
#endif

  /* Prevent problems due to accidental writes */
  eeprom_safety();
}

/**
 * write_configuration - stores configuration data to EEPROM
 *
 * This function stores the current configuration values to the EEPROM.
 */
void write_configuration(void) {
  uint_fast16_t i;
  uint8_t checksum;

#ifdef __ets__
  uint8_t *p;
  storedconfig.structsize = sizeof(storedconfig);
  storedconfig.global_flags = globalflags & (POSTMATCH | EXTENSION_HIDING);
  storedconfig.address = device_address;
  storedconfig.hardaddress = device_hw_address();
  storedconfig.fileexts = file_extension_mode;
#ifdef NEED_DISKMUX
  storedconfig.drvconfig0 = drive_config;
  storedconfig.drvconfig1 = drive_config >> 16;
#endif
  storedconfig.imagedirs = image_as_dir;
  memset(&storedconfig.romname, 0, sizeof(storedconfig.romname));
  strncpy((char*)&storedconfig.romname, (char*)rom_filename, sizeof(storedconfig.romname));
  for (checksum = 0, p = (uint8_t *)&storedconfig, i=2;i<sizeof(storedconfig);i++) {
    checksum += p[i];
  }
  storedconfig.checksum = checksum;
  eeprom_write_block(&storedconfig, 0, sizeof(storedconfig));
  uart_trace((void*)&storedconfig, 0, sizeof(storedconfig));

#else
  /* Write configuration to EEPROM */
  eeprom_write_word(&storedconfig.structsize, sizeof(storedconfig));
  eeprom_write_byte(&storedconfig.global_flags, globalflags);
  eeprom_write_byte(&storedconfig.address, device_address);
  eeprom_write_byte(&storedconfig.hardaddress, device_hw_address());
  eeprom_write_byte(&storedconfig.fileexts, file_extension_mode |
#ifdef CONFIG_XEB
                    brace_mode |
#endif
                    (lockXE << 7));
#ifdef NEED_DISKMUX
  eeprom_write_word(&storedconfig.drvconfig0, drive_config);
  eeprom_write_word(&storedconfig.drvconfig1, drive_config >> 16);
#endif
  eeprom_write_byte(&storedconfig.imagedirs, image_as_dir
#ifdef CONFIG_MD_IDENT
                    | (ident_wheels << 7)
#endif
                    );
#ifdef HAVE_ROMFILE
  memset(rom_filename+ustrlen(rom_filename), 0, sizeof(rom_filename)-ustrlen(rom_filename));
  eeprom_write_block(rom_filename, &storedconfig.romname, ROM_NAME_LENGTH);
#  ifdef CONFIG_MD_IDENT
  for (i = 0; i < ROM_KEYS-1; i++) {
    memset(rom_names[i]+ustrlen(rom_names[i]), 0, ROM_NAME_LENGTH+1-ustrlen(rom_names[i]));
    eeprom_write_block(rom_names[i], &storedconfig.romnames[i], ROM_NAME_LENGTH);
  }
#  endif
#endif

  /* Calculate checksum over EEPROM contents */
  checksum = 0;
  for (i=2;i<sizeof(storedconfig);i++)
    checksum += eeprom_read_byte((uint8_t *) i);

  /* Store checksum to EEPROM */
  eeprom_write_byte(&storedconfig.checksum, checksum ^ EEPROM_MAGIC);
#endif

  /* Prevent problems due to accidental writes */
  eeprom_safety();
}

