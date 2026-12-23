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

#include <stdio.h>
#include <string.h>
#include "config.h"
#include "arch-eeprom.h"
#include "diskio.h"
#include "fatops.h"
#include "flags.h"
#include "bus.h"
#include "timer.h"
#include "ustring.h"
#include "eeprom-conf.h"
#include "uart.h"
#include "lcd.h"

uint8_t rom_filename[ROM_NAME_LENGTH+1];
#ifdef CONFIG_MD_IDENT
uint8_t rom_names[ROM_KEYS-1][ROM_NAME_LENGTH+1];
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
 * @active_bus : IEC or IEEE488
 * @menu_system_enabled : control LCD menu with buttons / buttons set device addr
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
  uint8_t  active_bus;
  uint8_t  menu_system_enabled;
  uint8_t  lcd_contrast;
  uint8_t  lcd_brightness;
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

/**
 * read_configuration - reads configuration from EEPROM
 *
 * This function reads the stored configuration values from the EEPROM.
 * If the stored checksum doesn't match the calculated one nothing will
 * be changed.
 *
 * Some situations cause (re-)writing the EEPROM:
 *   - unset size bytes
 *   - bad CRC
 *   - device addr jumper changed since last reboot
 */
 
 extern int8_t lockXE;
#ifdef CONFIG_MD_IDENT
extern uint8_t ident_wheels;   /* XRW+, doscmd.c */
#endif

bool eeprom_config_ignored = false;

void read_configuration(void) {
  uint_fast16_t i,size;
  uint8_t checksum, tmp;
  bool rewrite_required = false;
#ifdef HAVE_DUAL_INTERFACE
  /* active_bus reflects the last user selection once the system is up; only
     the first (power-on) call may load it from EEPROM. Otherwise the periodic
     re-reads in the main loop and on every IFC (PET reset) would revert an
     unsaved bus switch made from the menu. */
  static bool active_bus_from_eeprom = true;
  bool load_active_bus = active_bus_from_eeprom;
  active_bus_from_eeprom = false;
#endif

  /* Set default values */
  globalflags         |= POSTMATCH;            /* Post-* matching enabled */
  file_extension_mode  = 0;                    /* Never write x00 format files */
  set_drive_config(get_default_driveconfig()); /* Set the default drive configuration */
  memset(rom_filename, 0, sizeof(rom_filename));
#ifdef CONFIG_MD_IDENT
  memset(rom_names, 0, sizeof(rom_names));
#endif

  /* Failsafe: PREV+NEXT held at power-on (see main.c) - keep the
     compile-time defaults set above, don't touch the EEPROM */
  if (eeprom_config_ignored) {
    uart_puts_P(PSTR("EEPROM config ignored, using defaults\r\n"));
#ifdef CONFIG_MULTIDRIVE
    /* as if XVA- was saved: a DRIVES.CFG on the card is not read */
    globalflags |= MD_NOAUTO;
#endif
    return;
  }

#if 0
  FIXME!
  /* Use the NEXT button to skip reading the EEPROM configuration */
  if (!(buttons_read() & BUTTON_NEXT)) {
    ignore_keys();
    return;
  }
#endif

  size = eeprom_read_word(&storedconfig.structsize);
  printf("%d/%d bytes read from EEPROM\n", size, sizeof(storedconfig));

  /* write, then abort if the size bytes are not set */
  if (size == 0xffff) {
    write_configuration();
    return;
  }

  /* Calculate checksum of EEPROM contents */
  checksum = 0;
  for (i=2; i<size; i++)
    checksum += eeprom_read_byte((uint8_t *)i);

  /* Write, Abort if the checksum doesn't match */
  if ((checksum ^ EEPROM_MAGIC) != eeprom_read_byte(&storedconfig.checksum)) {
    uart_puts_P(PSTR("EEPROM checksum error\r\n"));
    write_configuration();
    return;
  }

  /* Read data from EEPROM */

#ifdef CONFIG_HW_ADDR_OR_BUTTONS
  if (size > 31)
    /* Read this first because it affects device_hw_address() */
    menu_system_enabled = eeprom_read_byte(&storedconfig.menu_system_enabled);
#endif

  tmp = eeprom_read_byte(&storedconfig.global_flags);
  globalflags = tmp;

  uint8_t current_hw_addr = device_hw_address();
  uint8_t stored_hw_addr  = eeprom_read_byte(&storedconfig.hardaddress);
  uint8_t stored_sw_addr  = eeprom_read_byte(&storedconfig.address);
  if (current_hw_addr != stored_hw_addr) {
    device_address = current_hw_addr;
    rewrite_required = true;
  } else {
    device_address = stored_sw_addr;
  }
  /* Reject an implausible stored address (valid CBM range is 4..30) - e.g.
     from a stale EEPROM with a different struct layout. */
  if (device_address < 4 || device_address > 30) {
    device_address = current_hw_addr;
    rewrite_required = true;
  }
  printf("current hw addr: %d\r\n", current_hw_addr);
  printf("stored  hw addr: %d, stored sw addr: %d\r\n", stored_hw_addr,
      stored_sw_addr);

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

  if (size > 29)
    eeprom_read_block(rom_filename, &storedconfig.romname, ROM_NAME_LENGTH);

#ifdef HAVE_DUAL_INTERFACE
  if (load_active_bus && size > 30)
    active_bus = eeprom_read_byte(&storedconfig.active_bus);
  /* Reject an implausible bus value (only IEC=0 / IEEE488=1 are valid). A
     garbage value - e.g. from a stale EEPROM written by a firmware with a
     different struct layout - would otherwise hit bus.h's "else" branch and
     select the 16 MHz prescaler while F_CPU is 8 MHz, mistiming I2C, the
     buttons and the bus so the device looks dead right after booting. */
  if (active_bus != IEC && active_bus != IEEE488) {
    active_bus = IEEE488;
    rewrite_required = true;
  }
#endif

#ifdef CONFIG_ONBOARD_DISPLAY
  if (size > 32) {
    lcd_contrast = eeprom_read_byte(&storedconfig.lcd_contrast);
    lcd_brightness = eeprom_read_byte(&storedconfig.lcd_brightness);
    printf("lcd_contrast -> %d\n", lcd_contrast);
    lcd_set_contrast(lcd_contrast);
    printf("lcd_brightness -> %d\n", lcd_brightness);
    lcd_set_brightness(lcd_brightness);
  }
#endif

#ifdef CONFIG_MD_IDENT
  /* the last field: only if it was written by a firmware that has it */
  if (size >= sizeof(storedconfig))
    for (i = 0; i < ROM_KEYS-1; i++)
      eeprom_read_block(rom_names[i], &storedconfig.romnames[i], ROM_NAME_LENGTH);
#endif

  /* Prevent problems due to accidental writes */
  eeprom_safety();

  if (rewrite_required) write_configuration();
}

/**
 * write_configuration - stores configuration data to EEPROM
 *
 * This function stores the current configuration values to the EEPROM.
 */
void write_configuration(void) {
  uint_fast16_t i;
  uint8_t checksum;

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
  memset(rom_filename+ustrlen(rom_filename), 0, sizeof(rom_filename)-ustrlen(rom_filename));
  eeprom_write_block(rom_filename, &storedconfig.romname, ROM_NAME_LENGTH);
  eeprom_write_byte(&storedconfig.active_bus, active_bus);
#ifdef CONFIG_HW_ADDR_OR_BUTTONS
  eeprom_write_byte(&storedconfig.menu_system_enabled, menu_system_enabled);
#endif
#ifdef CONFIG_ONBOARD_DISPLAY
  eeprom_write_byte(&storedconfig.lcd_contrast, lcd_contrast);
  eeprom_write_byte(&storedconfig.lcd_brightness, lcd_brightness);
#endif
#ifdef CONFIG_MD_IDENT
  for (i = 0; i < ROM_KEYS-1; i++) {
    memset(rom_names[i]+ustrlen(rom_names[i]), 0, ROM_NAME_LENGTH+1-ustrlen(rom_names[i]));
    eeprom_write_block(rom_names[i], &storedconfig.romnames[i], ROM_NAME_LENGTH);
  }
#endif

  /* Calculate checksum over EEPROM contents */
  checksum = 0;
  for (i=2;i<sizeof(storedconfig);i++)
    checksum += eeprom_read_byte((uint8_t *) i);

  /* Store checksum to EEPROM */
  eeprom_write_byte(&storedconfig.checksum, checksum ^ EEPROM_MAGIC);

  /* Prevent problems due to accidental writes */
  eeprom_safety();
}

