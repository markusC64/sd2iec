# sd2iec with LCD and OLED display support

sd2iec firmware with support for parallel HD44780 and ST7036 character LCDs and WS0010 OLED displays. The default branch `lcd` combines these repositories:

- [thierer/sd2iec](https://github.com/thierer/sd2iec): current unofficial sd2iec firmware, the base of this branch (`master` follows it)
- [SvOlli/sd2iec-lcd](https://github.com/SvOlli/sd2iec-lcd): LCD support, last updated in 2023 on an older sd2iec
- [markusC64/sd2iec](https://github.com/markusC64/sd2iec): fork of thierer/sd2iec with extension mode 5, attribute and lock commands, fast format and fixes
- [sd2iec.de](https://www.sd2iec.de): the original sd2iec by Ingo Korb, `git clone http://www.sd2iec.de/sd2iec.git`. Newer changes from its master are added to this branch

LCD code copied from SvOlli/sd2iec-lcd and adapted to current thierer/sd2iec, with small improvements and cleanup.

## What's new

All together:

### Display

- Parallel HD44780 and ST7036 LCDs and WS0010 OLED displays, the OLED dims after inactivity, `XOn` sets the time
- Scrolling of names and long error messages, the long file name of a mounted image, no flashing of the directory or an error when the image is changed with Next and Prev
- Line 2 shows statuses below 20 for a few seconds with the prefix `I:`: files scratched, selected partition, answers of the X commands

### Base

- FatFs updated to R0.16

### Boards and images

- Boards `petSD+` and `cbmSD-mini` (configs `petSD+` and `cbmSDmini`) with an on-board display and menu, the bus (IEC or IEEE-488) is selected at runtime
- D80 and D82 disk images (8050 and 8250) in all builds
- `N:name.dnp,nnn` creates a DNP image (CMD native partition with subdirectories) with nnn tracks, 001 to 255
- Partition listing filtered by image type, `$=P:*=N`
- D67 disk images (2040/3040 with DOS 1), build option `CONFIG_D67`, the same format as in NODISKEMU
- GEOS files as CVT on FAT, the `,V` open mode, `CCVT` and single VLIR records with `P`, build option `CONFIG_CVT`, see [GEOS files and CVT](#geos-files-and-cvt)
- Drive identity: a D64/D71/D81 answers `M-R` as a 1541/1571/1581 with its own rom file, `XR=` forces one, build option `CONFIG_MD_IDENT`, see [Drive identity](#drive-identity)
- `D<dst>=<src>` duplicates a disk image onto another drive of the same type and size, e.g. a partition of a container into an image file, build option `CONFIG_CMD_DUPLICATE`
- LP devices: an address records everything sent to it in a file, like a printer, build option `CONFIG_MD_LP`
- Container images (D1M, D2M, D4M, RL as tech preview, DHD) as devices with all their partitions, build options `CONFIG_MD_CONTAINERS` and `CONFIG_MD_DHD`
- Multiple drives: up to 8 bus addresses with their own drives (directories or disk images), set up in `DRIVES.CFG` or with `XV`, build option `CONFIG_MULTIDRIVE`, see [Multiple drives](#multiple-drives)
- `E?:name` shows what a file physically is: type extension, x00, CVT, long and 8.3 name, and whether the name is the one sd2iec would write
- Command log for debugging: `XK+` writes the bus commands, OPENs and the answers to `CMDLOG.TXT`, build option `CONFIG_CMD_LOG`

### Commands and names

- Extension mode 5 (`XE5`): any PETSCII name on FAT, written as `{HH}` escapes where FAT cannot store a character. File names with more than one dot, x00 names longer than 8 characters, directories starting with a dot are listed
- Commands `A:`, `L`/`EL`/`EU`, `EH`, `R-H` and `D:` for attributes, locking and hiding of files and the header, `EL:$` locks a whole disk image
- `XN+`/`XN-` fast format, `XET+`/`XET-` strict file type check, `XEL`/`XEU` lock of the extension settings, `XH+`/`XH-` hidden files in images
- `ET:name,t` changes the file type, `EC` converts a file to a temporary name and back to switch the extension mode of a directory tree, `XEB` marks mode 5 names with `{}` so the other modes read them (builds with `CONFIG_XEB`)

### Fastloaders

- New: ULoad Model 4 (Ultima IV Remastered, D64, D71 and D81 images), Another World and Wings of Fury (need a 1541 ROM image set with `XR`)
- New: GMA, the fastloader of the disk versions of Elite (tried with Elite 64, Elite 128 v2 and Elite Unbound), cracks with their own loader are not supported
- New: TCS, the fastloader of the TCS version of Elite 64 (`elite64tcs.d64`)
- New: the TURBOBOOT of Wheels 64 4.4 on a 1581 disk ("Turbo81")
- ULoad Model 3 (Ultima 3 Gold): the D71 and D81 versions are detected, the display keeps scrolling while the loader waits
- A long key press leaves a fastloader on boards with a display, `M-R $FEA0` answers as a 1581 on D81 images

### Fixes

- `COPY` checks all sources before it creates the target, `N` refuses `*`, `?`, `=` and `"` in a name, wildcards in new names give 33
- REL record length 13, locked files in images, read-only images, DOS device names, names with shifted spaces, one-letter DNP directories, error codes
- An overwrite keeps the case of the typed name, GEOS and Wheels sector jobs clear the error first
- The software I2C no longer waits for ever for a slave that holds SCL, a device address outside 4 to 30 in the EEPROM is ignored, a build with only Hypra-Load works

## Display

Line 1 shows the directory or the mounted image, line 2 the loaded or saved file, the error message or `READY:` with the device address. Names longer than 14 characters scroll, a mounted image shows its long file name.

Statuses below 20 show on line 2 with the prefix `I:` for about 5 seconds, then `READY:` returns. `S` shows `I:SCRATCHED nn` (files scratched), `CP` shows `I:PARTITION nn`, the X commands that answer with their settings and `X?` show the text, a long text scrolls twice. A new text on line 2 (LOAD, SAVE, error) or closing the last channel brings `READY:` sooner. `00, OK` is not shown, `READY:` stays.

| | LCD (HD44780, ST7036) | OLED (WS0010) |
|---|---|---|
| Configs | `larsp-lcd`, `evo2-lcd` | `larsp-oled`, `evo2-oled` |
| Scroll step | 700 ms | 300 ms |
| Dimming | no | after 45 seconds without a change, `XOn` sets the time |

A dimmed OLED lights up on a change of content. The first press of Next, Prev or Home only wakes it, the next press acts. Pins: `doc/lcd-pinout.txt`.

## Commands

Sent on the command channel, for example `OPEN15,8,15,"N:TEST,01":CLOSE15`, or `@N:TEST,01` with JiffyDOS. "Dxx image" means D64, D71, D81 and DNP.

### DOS commands

| Command | Action |
|---|---|
| `$` | Directory.<br>`$=B` or `$=D` lists only directories.<br>`$=T` is the CMD style listing with time stamps and timestamp filters.<br>`*=H` includes hidden files, they are marked with an `H` after the lock mark: `PRG<H` or `PRG H`. |
| `$=P` | CMD style partition directory with name and type filters, `$=P:S*`.<br>All partitions are listed as `NAT`, mounted images with their actual type.<br>Type filters: `=N` NAT, `=4` D41, `=7` D71, `=8` D81. `$=P:*=8` lists all D81 images, `$=P:A*=N` the NAT partitions starting with A.<br>The SYSTEM line is listed only if the name filter matches it and no type filter is given.<br>`$!` lists the EEPROM file system, `$1` to `$9` the partitions 1 to 9. |
| `CD:name`, `CD:_` | Change directory, CMD syntax, drive and partition numbers are ignored.<br>`CD:_` or `CD_` goes up (`_` is the left arrow), `CD:foo` or `CD/foo` enters foo, `CD//foo` enters `\foo`, `CD/foo/:bar` or `CD/foo/bar` enters `foo\bar`.<br>Wildcards work anywhere in the path.<br>An image file as the last component, after a slash or a colon, is mounted, `CD:_` leaves it. Images are recognized by extension and size, a broken image is not detected. |
| `MD:name`, `RD:name` | `MD` creates the directory after the colon relative to the directories before it: `MD/foo/:bar` creates `bar` in `foo`, `MD//foo/:bar` creates `bar` in `\foo`.<br>`RD:foo` removes a subdirectory of the current directory only. |
| `CP`, `G-P` | `CP<num>` selects the partition, `num` is an ASCII number from 1 to 255, `C<Shift-P>` (`$42 $D0`) takes a binary number as the third character. Partition 0 means the selected partition, 1 by default. `!:` in place of a partition number addresses the EEPROM file system.<br>`G-P` returns the partition info as for CMD FD/HD, partly faked. |
| `N:name,id` | Formats the mounted image. A name with `*`, `?`, `=` or `"` returns `30,SYNTAX ERROR`. In a DNP image only in its root directory, otherwise ignored. An id followed by `+` or `-` turns fast format on or off for this command, see `XN+`.<br>Without a mounted image and without an existing file of that name, a name with the extension `.D64`, `.D41`, `.D71` or `.D81` creates an image of that type (`.D41` is a D64), the label is the name without the extension, the id is required. An existing file is formatted like a mounted image.<br>A name without a known extension gets `.D64`, an existing file of that name is not formatted and the command ends with `63,FILE EXISTS`.<br>Paths work: `N//SUBDIR:D64TEST.D64,XX` creates the image in `/SUBDIR`.<br>On the EEPROM file system `N` formats it, name and id are ignored. |
| `N:name.dnp,nnn` | Creates an empty DNP image with nnn tracks, 001 to 255, `N:TEST.DNP,100`. An existing file ends the command with `63,FILE EXISTS`. The image is not formatted, mount it and use `N` again. |
| `S:name,name` | Scratch. Wildcards work, directories are skipped. The number of names is limited by the command length only, 100 to 120 characters. |
| `R:new=old` | Rename, as on CMD drives, the error for an invalid character may differ. Names that FAT cannot store return `33,SYNTAX ERROR`. On FAT the case of a name can be changed. |
| `C:target=source,source` | Copy, CMD syntax `C[partition][path]:target=[[partition][path]:]source[,...]`.<br>Several sources are appended to one target. Every source is relative to the current directory. Wildcards work, only the first match is copied. All sources are checked before the target is created.<br>REL files work but are little tested, REL and non-REL files cannot be mixed in one append.<br>With `CONFIG_CVT`, `CCVT[partition][path]:target=source` copies a file as a CVT, the source is read and the target written as with `,V`. A 1541 only looks at the `C` and copies normally. A VLIR record selected with `P` on channel 15 makes a normal copy copy only that record of the first source, `CCVT` drops the selection.<br>From FAT to FAT the copy goes through all free buffers at once in whole sectors of the card, much faster than 254 bytes at a time. `CONFIG_NO_FAST_COPY` leaves that out. |
| `A:R=foo`, `A:H=foo`, `A:=foo` | Set the attributes of a file and remove all others: `A:=foo` none, `A:R=foo` read-only, `A:H=foo` hidden, `A:RH=foo` both.<br>Works on FAT and in Dxx images. In Dxx images hidden counts only with `XH+`, without it setting hidden returns `31,SYNTAX ERROR`. Not on M2I images and not on the EEPROM file system. |
| `L:foo`, `EL:foo`, `EU:foo` | Read-only flag, a locked file cannot be scratched or overwritten.<br>`L:foo` toggles it on the first match, `EL:foo` sets it and `EU:foo` clears it on all matches. `XL` and `XU` are the same as `EL` and `EU`. Several names separated by commas, directories are skipped.<br>`EL:$` locks a mounted Dxx image, `EU:$` unlocks it. Writing to a locked image returns `26,WRITE PROTECT ON`. The lock is the DOS version byte of the root header, 1 to 63 counts as locked. `N` never creates a locked image. |
| `EH/:foo` | Toggles the hidden flag of the first match. The path must be present, otherwise it is a header change. In Dxx images needs `XH+`. |
| `ET:name,t` | Change the file type of the first match to `t`: `P`, `S` or `U`, with `CONFIG_CVT` also `V`, anything else returns `31,SYNTAX ERROR`. A path is allowed.<br>In a Dxx image the type in the directory entry changes, the closed and locked flags stay.<br>On FAT the name is built for the new type in the current `XEn` mode. An x00 file stays an x00 file with the new extension, `FOO.P00` becomes `FOO.S00`.<br>Not on M2I images and not on the EEPROM file system, they return `31,SYNTAX ERROR`.<br>`V` renames a FAT file to `name.CVT`, it is read as a CVT from then on, an x00 file returns `64,FILE TYPE MISMATCH`. `P` on a CVT makes it a normal PRG file that contains the CVT. In a Dxx image `V` returns `31,SYNTAX ERROR`, `EC:name,C` converts there. A shifted letter changes the type inside a CVT, the one the directory shows, the file stays a CVT. For other files it is the same as the unshifted letter. |
| `EC:name`, `EC:name=TMPn`, `EC:name,C`, `EC:name,G` | Convert a file to a temporary name and back, for programs that convert a directory tree between extension modes, see [Converting between extension modes](#converting-between-extension-modes).<br>`EC:name` renames the first match to `TMPn`, `n` is the smallest free number, and reports the name in the error channel: `80,TMP1,0,0`. An x00 file loses its header, it is copied and the source is deleted. Returns `31,SYNTAX ERROR` in `XE1` and `XE2`, the temporary file would get a header again.<br>`EC:name=TMPn` renames `TMPn` back to `name` in the form the current mode requires. If that form is an x00 file (SEQ, USR and REL in `XE1`, every type in `XE2`), the file is copied with a new header and the source is deleted. `name` must not exist, `63,FILE EXISTS`. An x00 file as `TMPn` returns `31,SYNTAX ERROR`.<br>A directory is renamed, never copied. FAT only, Dxx images, M2I images and the EEPROM file system return `31,SYNTAX ERROR`.<br>With `CONFIG_CVT`, in a Dxx image `EC:name,C` converts the GEOS file into a CVT stored as a PRG file of the same name, `EC:name,G` converts it back. Both work in place, only one or two sectors are allocated or freed. A CVT with sectors behind the last VLIR record is damaged and not converted. On FAT both return `31,SYNTAX ERROR`, a CVT on FAT already is that form. |
| `E?:name` | What the first match physically is, as message 81 in the error channel. On FAT `81,<kind>:<LFN>[:<8.3>][:NK\|:N/A],0,0`: kind is the type extension `PRG`, `SEQ`, `USR`, `REL`, or `NOTYPE`, `X00`, `DIR`, with `CONFIG_CVT` also `CVT SEQ`/`CVT VLIR`/`CVT REL` with `V1`/`V2` (GeoConvert98 V2) and `I` (INFO block), `CVT?` for a `.CVT` that is no CVT. The 8.3 name only if there is no long name or it differs. `NK`: not the name sd2iec would write in the current mode, `N/A`: can't be said (x00, CVT with `XEC-`).<br>In a Dxx image `81,CBM,0,0`, `81,GEOS SEQ,0,0` or `81,GEOS VLIR,0,0`. M2I images and the EEPROM file system return `31,SYNTAX ERROR`.<br>Useful to check what `EC`, `ET` and `XE` did to a file. `CONFIG_EINFO_WITHOUT_NAMES` reports only the kind, `CONFIG_NO_EINFO` leaves `E?` out. |
| `V[drive][O][B][G-]` | Validate a disk image, build option `CONFIG_D64_VALIDATE`: rebuilds the BAM from the directory, with REL side sectors, DNP subdirectories, D81 partitions and, unless `G-` is given, the GEOS structures. Open files are scratched as on the CBM drives, with `O` a PRG, SEQ, USR or DEL file is kept and closed instead. `B` also corrects the block counts. A bad link stops with `67`, a broken DNP directory with `71`. On FAT nothing happens. Details in `README`. |
| `D:name,id`, `R-H:name` | Change the header name and id of a mounted Dxx image, in a DNP image of the current directory. The id is optional, two characters.<br>`D:foo,ba` sets name and id, `R-H:foo` only the name, `EH:foo,ba` and `XH:foo,ba` are the same as `D:`, `EH:` must not have a path.<br>Not on FAT, not on M2I images, not on the EEPROM file system. |
| `P` | Position in a REL file, or in a regular file on FAT: `"P"+chr$(channel)+chr$(lo)+chr$(midlo)+chr$(midhi)+chr$(hi)` seeks to the 0-based offset `hi*2^24+midhi*65536+256*midlo+lo`, missing bytes are zero.<br>The file then is in random access mode and is not closed at EOF. The IEC protocol cannot send an empty payload, so reads after EOF time out until the file is positioned again.<br>With `CONFIG_CVT`, on a channel opened with `,V` an offset below 128 selects a VLIR record (0 to 126), the channel then delivers only that record, the last byte with EOI. From 128 on it is a position in the file as before, on FAT this ends the record mode, in a Dxx image it returns `31,SYNTAX ERROR`. `"P"+chr$(15)+chr$(record)` on the command channel selects the record for the next open for reading or the next copy, any other command and any open for writing drop it. `64,FILE TYPE MISMATCH`: not a VLIR file, `50,RECORD NOT PRESENT`: no such record, the channel then delivers a single CR. |
| `U1`, `U2`, `B-R`, `B-W`, `B-P` | Block access while a Dxx image is mounted. `B-P` is not checked against the original ROM and takes a third parameter, the high byte of the position in a large buffer: `B-P 9 4 1` positions to byte 260 of channel 9. |
| `D<dst>=<src>` | Only with `CONFIG_CMD_DUPLICATE`. Copies the disk image on drive `src` onto the one on drive `dst`, like `D1=0` on the CBM dual drives (`BACKUP D0 TO D1`), with the drive numbers of the device. Both need a mounted image of the same type and size (`CD`, `DRIVES.CFG`, a partition of a container, also one entered with `XI3`/`XI4`), `N` makes one of the right size. The open files of the device are closed as with `I`, `dst` is overwritten as a whole, error info included, and is then in its root directory. Errors: `30` syntax, `31` the same drive, `74` no such drive, `64` not the same type and size, `26` `dst` write protected. The bus waits until the copy is done. |
| `DI`, `DR`, `DW` | Direct sector access of the storage device, needs a large buffer of 512 bytes or more (`OPEN9,8,9,"##2"`), a smaller one returns `78,BUFFER TOO SMALL`. `bufchan` is the secondary address of the buffer.<br>`"DI"+chr$(bufchan)+chr$(device)+chr$(page)` reads info page 0 into the buffer: valid bytes of the structure, highest page (0), disk type (0 IDE, 2 SD), sector size divided by 256, number of sectors (4 bytes, little endian). A missing device gives `DRIVE NOT READY` and 0 valid bytes. Device numbers are not stable between releases, scan at least 0 to 7. Page 0 fits in a standard buffer.<br>`"DR"+chr$(bufchan)+chr$(device)+` sector as 4 bytes, little endian, reads a sector into the buffer, `DW` writes it. Errors: `20,READ ERROR`, `25,WRITE ERROR`, `26,WRITE PROTECT ON`. |
| `T-R`, `T-W` | Read or set the time, boards with an RTC. Without an RTC both return `30,SYNTAX ERROR`, with an RTC that is not set `T-R` returns `31,SYNTAX ERROR`.<br>The fourth character selects the format, `T-W` takes the new time right after it:<br>`A` ASCII, `SUN. 01/20/08 01:23:45 PM`+CR, day of week `SUN.`, `MON.`, `TUES`, `WED.`, `THUR`, `FRI.`, `SAT.`, year modulo 100.<br>`B` BCD and `D` decimal, 9 bytes: day of week (0 Sunday), year (BCD modulo 100, decimal minus 1900), month, day, hour 1 to 12, minute, second, AM/PM (0 AM), CR. A year below 80 is read as 20xx.<br>`I` ISO 8601 subset, `2008-01-20T13:23:45 SUN`+CR, `T-W` ignores everything after the seconds and calculates the day of week, the year has the century. |
| `M-R`, `M-W`, `M-E` | Memory access for drive detection and the fastloaders.<br>`M-R` without `XR` answers from a table of common detection addresses and sets most fastloaders to a compatible mode (1541 mode for Dreamload and ULoad Model 3, no fastloader for Action Replay 6), unknown addresses return arbitrary data. The mounted image type gives the drive type: 1541 for D41, 1571 for D71, 1581 for D81.<br>`M-W` to the address of the device number changes the address of sd2iec, and the written data are compared with the known fastloaders, so `M-E` runs the right emulation.<br>Programs that need to detect sd2iec must use `UI` and look for `sd2iec` or `uiec`, not `M-R`. |
| `U0>` + address | Changes the device address, `"U0>"+chr$(address)`. Other `U0` commands are not implemented. Saved with `XW`, used only while the hardware address of the board is the same as when it was saved. |
| `UI+`, `UI-` | Slightly faster bus protocol for the VC20 on or off, little tested. |
| `UI`, `UJ`, `U` + Shift-J | `UI` sets the `73,...` message. `UJ` closes all buffers and keeps the directory, mounted image and swap list. `U` + Shift-J (code 202) restarts the processor and skips the bootloader. |

### Extended commands

With JiffyDOS X commands need quotes, `@"XE5"`: `@X` is a JiffyDOS command (destination drive), unquoted the drive gets nothing. A change lasts until the next reset, `XW` saves the settings marked in the XW column to the EEPROM.

| Command | Action | XW | Default |
|---|---|---|---|
| `X` | Shows the current settings, the ones `XW` saves, in the error channel: `03,E01-:*+:ET-:I00:N-:H-:O45:R,08,00`.<br>Fixed order, a field ends with `:`: `E` extension mode and hiding flag (`<` in place of the `:` when `XEL` locked them), `*` 1581 style matching, `ET` strict file type, `EB` XEB write and read flag (`EB00-`, only with `CONFIG_XEB`), `EC` CVT names (`EC-`, only with `CONFIG_CVT`), `K` command log (`K-`, only with `CONFIG_CMD_LOG`), `I` image display, `N` fast format, `H` hidden flag in images, `VA` reading of `DRIVES.CFG` (only with `CONFIG_MULTIDRIVE`), `O` OLED dim time (OLED builds only), `R` file name of `XR` (empty without one), with `CONFIG_MD_IDENT` the identity instead (`R1581`, `W` with `XRW+`, `=` if forced, `!` without sd2iec detection). Flags are `+` or `-`, numbers have two digits. The track is the device address, the sector 0. | | |
| `X?` | Extended version: version, processor type of the build and suffix of the config file, usually the short name of the board. | | |
| `XW` | Writes the settings to the EEPROM: the ones marked in the XW column, the device address and, on boards with an on-board display, the bus, the menu setting, brightness and contrast. With a device address changed by software, sd2iec starts with it unless the address jumpers differ from their setting at the time of the save. Hardware overrides software, so a board stays reachable when its saved address is taken by another device on the bus. | | |
| `XEn` | Extension mode, how files on FAT are written:<br>`0` never x00 files<br>`1` x00 for SEQ, USR and REL, not for PRG<br>`2` always x00<br>`3` file extension SEQ, USR, REL, no x00 header<br>`4` as 3, also for PRG<br>`5` as 4, characters FAT cannot store are escaped, only with `CONFIG_XE5`.<br>Modes 3 to 5 turn extension hiding on.<br>Mode 5 writes characters FAT cannot store as hex in curly braces: codes below 32 or above 95 (shifted letters too), `:/\*"<>?`, a leading `.`, a trailing `.` or space. A run of them shares one pair of braces, `A/B` is `A{2F}B`. Listings show the decoded name, in upper case if FAT stores lower case. Names are case sensitive, trailing shifted spaces are dropped. DOS device names (`CON`, `PRN`, `AUX`, `NUL`, `COM1-9`, `LPT1-9`) get an empty `{}` in front. A directory, or a file without type extension, whose name ends in `.PRG`, `.SEQ`, `.USR` or `.REL` gets an empty `{}` appended.<br>PRG files with the extension D64, D41, D71, D81, DNP or M2I are always written without x00 header and without `.PRG`. | yes | 1 |
| `XE+` / `XE-` | Hide the type extension of FAT files: `APPLICATION.PRG` becomes a PRG file `APPLICATION`, `README.SEQ` a SEQ file `README`. | yes | off |
| `XET+` / `XET-` | Refuse an explicit file type that differs from the type of an existing file: `"NAME,S"` on a PRG file returns `64,FILE TYPE MISMATCH`. | yes | off |
| `XEL` / `XEU` | Lock / unlock `XEn`, `XE+` and `XE-` (with `CONFIG_MD_CONTAINERS` `XIn` too), they are ignored without a message while locked. The lock shows as `<` after the extension hiding flag in `X`. | yes | unlocked |
| `XEB+` / `XEB-` | Only with `CONFIG_XEB`. In modes 0 to 4 a FAT name that contains `{` is read as a mode 5 name: the escapes are decoded and a type extension is evaluated and removed, with `XE+` off too. Other names are read as before. Modes 0 to 4 never write `{`. Mode 5 always decodes. Not locked by `XEL`. | yes | off |
| `XEB0` / `XEB1` | Only with `CONFIG_XEB`. In mode 5 `XEB1` puts an empty `{}` in front of every name that has no `{`, `FOO` is written as `{}FOO.PRG`, so `XEB+` recognizes every file written in mode 5. This includes directories. `XEB1` sets `XEB+` as well. Mode 5 reads names with and without `{}` the same way.<br>Files written before `XEB1` have no marker, `EC:name` followed by `EC:name=TMPn` adds it. Not locked by `XEL`. | yes | 0 |
| `XEC+` / `XEC-` | Only with `CONFIG_CVT`. CVT files on FAT are listed with the name of the FAT file (`XEC+`) or with the name inside the CVT (`XEC-`). With `XEC-` a rename changes the name inside the CVT, the FAT file follows if possible. | yes | `-` |
| `XIn` | Disk images and M2I files in the directory: `0` with their normal type, `1` as directories (still readable as files), `2` both, twice. `1` or `2` helps software written for CMD drives that does not recognize images as mountable, but its `CD` may still fail to mount them.<br>With `CONFIG_MD_CONTAINERS` `CD` also enters container files (D1M, D2M, D4M, RL, DHD) in every mode and lists their 1541, 1571, 1581 and native partitions as `<number> <name>.D64` (D71, D81, DNP), `CD` into one enters it like a disk image, left arrow goes back. Two more modes: `3` lists containers as directories, disk images normally, partitions as PRG; `4` is `1` plus containers, partitions as directories, a DNP with its size in tracks. Ignored while `XEL` is active (C64 OS sends `XI0` at startup). | yes | 0 |
| `XN+` / `XN-` | Fast format: only the directory track of an image is wiped by `N`. | yes | off |
| `XH+` / `XH-` | Honor the hidden flag (bit 5 of the file type) in Dxx images, ignored when off. | yes | off |
| `X*+` / `X*-` | 1581 style `*`: characters after a `*` are matched against the end of the name. When off they are ignored. | yes | on |
| `XK+` / `XK-` | Only with `CONFIG_CMD_LOG`, a debugging aid. Appends every command on the command channel, every OPEN with its name and every CLOSE to `CMDLOG.TXT` in the root directory of partition 0, one line per entry: `08/15 K 4D 2D 52 C5 E5 02  M-R...` is device and secondary address, kind (`K` command, `O` open, `A` answer, `C` close, `L` fastloader), the bytes in hex and as text. After each command and OPEN an `A` line shows the error channel, after `M-R` the bytes read. A running fastloader is not logged, an `L` line shows its number in the firmware, start address and CRC. `XK+` and `XK-` are logged themselves. The file only grows. | no | off |
| `XDdrv=val` | Drive slots, only for boards with several drive types (the `uIEC` build, SD and ATA). `drv` is the slot 0 to 7, `val`: `0` master ATA, `1` slave ATA, `4` primary SD/MMC, `5` secondary SD/MMC, `6` reserved, `15` no device. Only devices of the board can be set, a device cannot be in two slots. Reordering ATA devices is discouraged, use the master/slave jumpers. Setting all slots to `15` resets the configuration.<br>`XD?` shows it, `03,D:00=04:01=00:02=01,10,01`: track is the device address, sector is status information. | yes | board default |
| `XR:name` / `XR` | File for `M-R` emulation / disable it. A ROM image of a 1541, 1571 or 1581, headers are skipped, name up to 16 characters. It is searched in the current directory, in the root of the current partition and in the root of the first partition. Answers `M-R` from `$8000` to `$FFFF`, the internal table is used if the file is missing or unreadable. Needed where detection reads large parts of the ROM (GEOS), lowers fastloader compatibility, most fastloaders accept only the 1541 variant.<br>With `CONFIG_MD_IDENT` one file per identity instead, see [Drive identity](#drive-identity). | yes | none |
| `XV+a:d=path` | Only with `CONFIG_MULTIDRIVE`. Sets up drive `d` of device `a` with a directory or disk image, written like a line of `DRIVES.CFG`, see [Multiple drives](#multiple-drives). Address 0 is the own address. A relative path starts in the current directory of the device that gets the command. A new address creates the device. | no | |
| `XV+a:*=path`, `XV+!a:*=path` | Only with `CONFIG_MD_CONTAINERS`. Sets up device `a` with all partitions of a container image (D1M, D2M, D4M, RL as tech preview, DHD with `CONFIG_MD_DHD`), see [Container images](#container-images). With `!` the partitions there are drives for, otherwise all or none (`70,NO CHANNEL`). | no | |
| `XV+a:LP=path,t` | Only with `CONFIG_MD_LP`. Makes address `a` an LP device that records everything sent to it in the file `path` (type `,S` default, `,P`, `,U`), see [LP devices](#lp-devices). | no | |
| `XV-a:d`, `XV-a`, `XV-` | Only with `CONFIG_MULTIDRIVE`. Deletes drive `d` of device `a`, device `a`, or all devices: sd2iec is a single drive again. | no | |
| `XVL`, `XVL:name` | Only with `CONFIG_MULTIDRIVE`. Reads `DRIVES.CFG`, or another file in the root of the first partition, now, also with `XVA-`. All files are closed first. | no | |
| `XVA+` / `XVA-` | Only with `CONFIG_MULTIDRIVE`. Read `DRIVES.CFG` at power-on and after a card change, or not. Skipping the EEPROM settings at power-on acts as `XVA-`. | yes | on |
| `XS:name` / `XS` | Set up a swap list / disable it. Text file with one image or directory per line (anything `CD` accepts), `;` starts a comment, empty lines are ignored, ASCII, or PETSCII if the first line is `#PETSCII`. The NEXT and PREV buttons walk through it and wrap around, both together go to the first entry (HOME). Without an active list `AUTOSWAP.LST` in the current directory is used and drops out on `CD`. HOME without it generates `AUTOSWAP.GEN` with all images of the directory, rename it to `AUTOSWAP.LST` to keep it. | | none |
| `XT1text`, `XT2text` | Show `text` on line 1 or 2 of the LCD, the line is cleared first. Builds with `CONFIG_LCD_DISPLAY`. | | |
| `XTC` + command byte + data | Send a command byte and data bytes to the display controller, `OPEN15,8,15,"XTC"+CHR$(1)` clears the display. | | |
| `XA` | Show the version and the author of the LCD code. | | |
| `XG` | Show the credits. | | |
| `XCnn` | Contrast 0 to 63, ST7036 only. | | |
| `XOn` | Seconds until the WS0010 OLED dims, 1 to 254, `0` always off, `255` never dims, OLED builds only. | yes | 45 |

## Configuration

### File names and extension modes

FAT has no file type and does not take every C64 name. `XEn` selects how a file is stored.

| Mode | File on the card |
|---|---|
| 0 | plain file, no header, no type |
| 1 (default) | PRG plain, SEQ, USR and REL as x00: `NAME.S00`, `NAME.U00`, `NAME.R00` |
| 2 | every type as x00, PRG as `NAME.P00` |
| 3 | SEQ, USR and REL as `NAME.SEQ`, `NAME.USR`, `NAME.REL`, PRG plain |
| 4 | like 3, PRG as `NAME.PRG` |
| 5 | like 4, characters FAT cannot hold are escaped |

An x00 file keeps the type and the C64 name in a header. With `XE+` the directory takes the type from a `.SEQ`, `.USR`, `.REL` or `.PRG` extension and hides it, modes 3 to 5 turn `XE+` on. Without it every file with another extension, or without one, lists as PRG.

In modes 0 to 4 a name with a character other than letters, digits, space and `! # $ % & ' ( ) - .` is stored as x00, whatever the mode says. The file name has `_` for every character that is not accepted, the C64 name is in the header. `A/B` as PRG becomes `A_B.P00`.

Mode 5 writes these characters as the PETSCII code in hex between braces: codes below 32 and from 96 up, `: / \ * " < > ?`, a dot at the start and a dot or space at the end. Following characters of this kind share one pair of braces.

| C64 name | File on the card |
|---|---|
| `A/B` | `A{2F}B` |
| `GAME*` | `GAME{2A}` |
| shifted A, code `C1` | `{C1}` |
| `CON` | `{}CON` |
| directory `DIR.PRG` | `DIR.PRG{}` |

`CON`, `PRN`, `AUX`, `NUL`, `COM1` to `COM9` and `LPT1` to `LPT9` get `{}` in front. A directory, or a file stored without type suffix such as a disk image, whose name ends in `.PRG`, `.SEQ`, `.USR` or `.REL` gets `{}` appended. The directory shows the decoded name, in mode 5 names are matched with case, trailing shifted spaces are dropped.

### Converting between extension modes

Files keep their FAT names when `XEn` changes, so files written in mode 5 do not show their PETSCII names in mode 2. A program on the C64 converts a directory tree with `EC`: every file gets a temporary name in a mode that reads it correctly, the mode is switched, and the file gets its name back in the form of the target mode. `TMPn` looks the same in all modes.

For one directory:

1. Switch to the source mode: `XE5` for files written in mode 5, `XE4` for files written in modes 0 to 4, it reads x00 files and type extensions. `EC:name` does not work in `XE1` and `XE2`.
2. Read the directory including hidden files (`*=H`), note the subdirectories and convert each one the same way, `CD` into it and `CD:_` back.
3. Read the directory again and send `EC:name` for every file and subdirectory. Note the temporary name from the error channel, `80,TMP1,0,0`, with the name.
4. Switch to the target mode. For modes 0 to 2 turn `XE+` on so the temporary files are found with their type, and restore it afterwards. After mode 5 with `XEB1` send `XEB+` as well, the temporary names were written as `{}TMPn`.
5. Send `EC:name=TMPn` for every noted pair. Switch back to the source mode before the parent directory continues.

Subdirectories are converted after their contents, so the names for `CD` stay valid. Disk images are files, their content is not changed.

### Multiple drives

With `CONFIG_MULTIDRIVE` sd2iec answers on up to 8 bus addresses. Each address is a device with its own drives, current partition and error channel, each drive is a directory or a disk image on the card. A sensible setting is `CONFIG_MAX_PARTITIONS=9` and `CONFIG_MAX_VOLUMES=2`: 8 drives on the first two FAT partitions. Without a configuration nothing changes.

`DRIVES.CFG` in the root of the first partition sets up the drives, one line `address:drive = path` each, address 0 is the own address:

```
0:1  = //
0:2  = //GAMES/
0:3  = 2//BACKUP/
9:0  = //CBM8050/DISK1.D80
9:1  = //CBM8050/DISK2.D80
```

A device with drive 0 is a CBM DOS 2 drive (single, or dual with drive 0 and 1, `$` lists both, reading searches drive 1 too). A device without drive 0 is a CMD drive: drives 1 to 9 are its partitions, `CP` selects one, `$=P` lists them. Each drive is confined to its directory or image, `//` and left arrow stop there. The path is written like a `CD` command typed on the C64, a partition number in front selects the FAT partition. Other lines are comments.

`XV` sets up drives by command, `XVA-` stops reading the file. `U0>` and `M-W 119` change the address of the addressed device, `XW` writes the new address into `DRIVES.CFG` (not with `CONFIG_MD_NO_ADDR_STORE`). A card change reads the file of the new card, also while the bus is idle. Details in `README`, section "Multiple drives". On the petSD+ and cbmSD-mini the menu entry "Configure drives" (in place of "Change device number") edits `DRIVES.CFG`, and "Browse files" first asks for the drive.

### Container images

With `CONFIG_MD_CONTAINERS` (needs `CONFIG_MULTIDRIVE`) a device can be a CMD drive with all partitions of a container image: D1M, D2M, D4M of the CMD FD-2000/FD-4000, RL of the CMD RAMLink, and with `CONFIG_MD_DHD` also DHD of the CMD HD. The drive is `*`: `10:* = //GAMES/COLLECTION.D4M` in `DRIVES.CFG` or `XV+10:*=//GAMES/COLLECTION.D4M`. Every partition of the types 1541, 1571, 1581 and native becomes a drive with its partition number, `$=P` lists them with the names of the table. A `!` in front of the address mounts as many partitions as there are drives, without it the container is mounted completely or not at all. A partition behaves like a disk image of its type and cannot grow beyond its end. DHD partitions may lie beyond 16 MB, that costs 2 bytes of RAM per drive.

RL is a tech preview: only the plain RAMLink layout is recognized, RLXL images are not supported.

### LP devices

With `CONFIG_MD_LP` (needs `CONFIG_MULTIDRIVE`) an address can be an LP device: like a printer or plotter it only listens, everything sent to it is appended to a file on the card. sd2iec only records the bus, a program on a computer that knows the printer can turn it into a picture or text. `4:LP = //PRINT/LOG,S` in `DRIVES.CFG` or `XV+4:LP=//PRINT/LOG,S`. The file is created or appended to and follows the `XE` mode. A `00` byte starts an event: `00 00` a data byte 0, `00 01 hh ll` a pause in seconds, `00 02 y m d h n s` date and time (with a clock), `00 03` reopened, `00 05 C P R T v` start of a new file, `00 60+n` LISTEN with secondary address n, `00 70` LISTEN without secondary address, `00 e0+n` CLOSE, `00 f0+n` OPEN and its name; every LISTEN and CLOSE writes its code (format version 2). Two seconds after the last byte the data is written to the card. IEC only, on the IEEE-488 bus an LP address is ignored. Details in `README`.

### Drive identity

With `CONFIG_MD_IDENT` the answer to `M-R` depends on the image of the current partition, so GEOS MegaPatch, Wheels and C64 OS detect the drive that fits it without switching the `XR` file each time. A D64, D71 or D81 is a 1541, 1571 or 1581: it returns the identification bytes of that drive (`1541` etc. in the DOS version string) and uses the rom file of its identity. FAT, DNP and the other images are `VFAT` and behave as without the option. The sd2iec detection stays visible. With `CONFIG_MULTIDRIVE` a disk image that is a drive of its own (the image a `DRIVES.CFG` line names, or a partition of a container image) is that drive: a DNP or a device with several drives is a CMD FD, a D64/D71/D81 a 1541/1571/1581, without sd2iec detection. The identity is then per device, `10:XR = VFAT` in `DRIVES.CFG` sets it each time the file is read (e.g. for a DNP used with the sd2iec native driver of MegaPatch), and the rom files are only searched in the root of the first FAT partition.

| Command | Action |
|---|---|
| `XR1541:name`, `XR1571:name`, `XR1581:name`, `XRFD4K:name`, `XRVFAT:name` | Rom file of an identity, searched like the `XR` file. `XRVFAT` is the old `XR` file. `XR<key>:` clears one, `XRALL:` all. `XW` saves them. |
| `XR` | Lists the files that are set: `03,1541:DOS1541.IMG 1581:DOS1581.IMG,00,00`. |
| `XRW+`, `XRW-` | `XRW+` switches the automatic choice to the one Wheels needs, `XRW-` back (default), `XW` saves it. With `XRW+` only the image type counts, not how the image is mounted: D64/D71 are a 1541/1571 with sd2iec detection, D81, DNP and a device with several drives a CMD FD (Wheels uses native and 1581 partitions with its CMD drivers), FAT and other images `VFAT`. Switch back with `XRW-` before booting GEOS MegaPatch or GDOS. `XR=` and the `XR` lines of `DRIVES.CFG` override it. |
| `XR=1541`, `XR=1571`, `XR=1581`, `XR=FD4K`, `XR=VFAT`, `XR=AUTO` | Forces an identity until the next restart (with `CONFIG_MULTIDRIVE`: of the current device, until `DRIVES.CFG` is read again), `AUTO` is the automatic choice again. With `!` appended (`XR=1581!`) the sd2iec detection is hidden: addresses that aren't emulated return zeros. `FD4K` (CMD FD, `CMD FD` at `$FEA0`, `4000` at `$FEF0`) never shows it. |

`XR:name` returns `30,SYNTAX ERROR` on purpose, MegaPatch sends `XR:DOS1581.BIN` and ignores the error. For the CMD FD drivers of MegaPatch `M-R $2A00` (partition types), `M-R $2C68` (current partition), `G-D` (always 0) and the `GEOS` command (taken as an upload of the 1581 turbo, needs `CONFIG_LOADER_GEOS`) are emulated as well.

### GEOS files and CVT

With `CONFIG_CVT` GEOS files are stored on FAT as CVT files, the format of GEOS Convert, including the GeoConvert98 format V2 and CVT files without INFO block. In Dxx images they stay GEOS files, as on the 1541, 1571 and 1581. The `,V` open mode connects both.

A file with the extension `.CVT` and a valid CVT inside is listed with the type and size of the GEOS file and, with `XEC-`, the name inside the CVT. With `XEC+` and `XE+` the `.CVT` is hidden. A `.CVT` file without a valid CVT is a normal PRG file. A name FAT cannot store gets the mode 5 form, in builds with `CONFIG_XE5`. A normal open behaves like a real drive: a sequential GEOS file delivers its data, a VLIR file cannot be read that way.

`OPEN 2,8,2,"NAME,V"` delivers any file as a CVT: a CVT on FAT as stored, every other file on FAT and every file in a Dxx image as if it were stored as one, REL files included. The signature, INFO and RECORD blocks are built from the directory entry and the GEOS sectors.

`OPEN 2,8,2,"NAME,V,W"` writes a CVT. On FAT it is stored as `NAME.CVT`, the content is not checked. In a Dxx image it is written as a PRG file and converted into the GEOS file at the close, with name, date and flags from the CVT. If that fails the PRG file stays and the error channel says why. `,V` with `,A`, `,M` or `,L` returns `31,SYNTAX ERROR`, so do M2I images and the EEPROM file system.

Single VLIR records are read with `P`, `CCVT` copies files as CVT between Dxx images and FAT, `EC:name,C` and `EC:name,G` convert in a Dxx image, see the [DOS commands](#dos-commands).

### Emergency start

Hold NEXT while powering on to skip the settings saved in the EEPROM. The firmware starts with the defaults and takes the device address from the board. The EEPROM keeps its content until `XW` overwrites it. The first button change after the start is ignored, so releasing NEXT does not switch the disk image.

## Builds

The builds are for the ATmega1284P (128 KB flash), `uIEC` and `uIEC3` for the ATmega1281.

The `uIEC` build mounts 15 partitions at most, the other builds keep the number of their config.

`CONFIG_XEB` is on in the configs `uIEC`, `uIEC3`, `larsp`, `sw1`, `sw2`, `petSD`, `XS-1541`, `arm2iec1`, `mbed` and `example`. `ET` and `EC` are in every build.

The boards `petSD+` and `cbmSD-mini` have an ATmega1284P that runs at 8 MHz on the IEC bus and at 16 MHz on the IEEE-488 bus. A menu on the on-board display selects the bus, the device address, the disk image and the settings. All fastloaders are built except the burst and parallel ones, which need an SRQ interrupt and a parallel port these boards do not have. A long key press leaves a running loader.

## Programming

ATmega1284P with a USBasp programmer, `larsp-oled` as the example. Fuses (from `scripts/avr/variables.mk`): efuse 0xFD, hfuse 0xD2, lfuse 0xE7. Check them with:

```
avrdude -c usbasp -P usb -p m1284p \
  -U lfuse:r:-:h \
  -U hfuse:r:-:h \
  -U efuse:r:-:h
```

### Standalone firmware

Every update needs the programmer. avrdude erases the whole chip.

```
avrdude -c usbasp -P usb -p m1284p \
  -U flash:w:dist/sd2iec-1.208.1-jpu-m1284p-larsp-oled.bin:r \
  -U efuse:w:0xFD:m \
  -U hfuse:w:0xD2:m \
  -U lfuse:w:0xE7:m
```

Fuses already set, firmware only:

```
avrdude -c usbasp -P usb -p m1284p \
  -U flash:w:dist/sd2iec-1.208.1-jpu-m1284p-larsp-oled.bin:r
```

### With bootloader

1. Program the bootloader once, together with the fuses. `make dist-bootloader` downloads it from [sd2iec.de](https://sd2iec.de/bootloader/) into `dist/`. It exists for larsp, sw1 and sw2.

```
avrdude -c usbasp -P usb -p m1284p \
  -U flash:w:dist/newboot-0.4.1-larsp-m1284p.hex:i \
  -U efuse:w:0xFD:m \
  -U hfuse:w:0xD2:m \
  -U lfuse:w:0xE7:m
```

2. Copy the `.bin` to the root of the SD card and power on. The file name does not matter. Builds of this fork are development versions, the bootloader flashes them whenever the file differs from the chip.
3. Updates: copy the new `.bin` to the card.

To write the firmware with the programmer and keep the bootloader, add `-D`:

```
avrdude -c usbasp -P usb -p m1284p -D \
  -U flash:w:dist/sd2iec-1.208.1-jpu-m1284p-larsp-oled.bin:r
```

## Build

Needs `avr-gcc` and `avr-libc`. One config:

```
make CONFIG=configs/config-larsp-oled
```

The binary is `obj-m1284p-larsp-oled/sd2iec.bin`. All configs, into `dist/` as `sd2iec-<version>-<mcu>-<config>.bin`, for example `sd2iec-1.208.1-jpu-m1284p-larsp-oled.bin`:

```
make dist
```

`DISTCONFIGS="larsp-lcd evo2-lcd"` builds only some configs.

`make check-size` builds everything and fails when a build outgrows flash or leaves too little RAM for the stack. Limits: `scripts/check-size.py`.

## Version

The version format is `<major>.<build>[.<revision>]-JPU[+LCD|+OLED]`, for example `1.208.1-JPU`, `1.208.1-JPU+LCD` and `1.208.1-JPU+OLED`.

| Part | Meaning |
|---|---|
| `<major>` | 1 |
| `<build>` | build number of the upstream tag, `v1.0.0atentdead0-208-g799296af` gives 208 |
| `<revision>` | revision, left out when there is none |
| `-JPU` | this fork |
| `+LCD` | builds with LCD support |
| `+OLED` | builds with WS0010 OLED support |

| Where | Example |
|---|---|
| Error channel (`UI`) | `SD2IEC V1.208.1-JPU+OLED` |
| LCD line 1 | `SD2IEC 1.208.1` |
| File name | `sd2iec-1.208.1-jpu-m1284p-larsp-oled.bin` |

The version is set in `version.mk`. The boot loader flashes every build.

## Credits

LCD code by Draco, Seanser, Sascha Bader, andi6510, CapFuture1975 and Sven Oliver Moll, based on the LCD library by Peter Fleury. sd2iec by Ingo Korb and contributors, see `README`. `ET`, `EC` and `XEB` by MarcusC64.

FAT file system: [FatFs](https://elm-chan.org/fsw/ff/) by ChaN, adapted for sd2iec (`src/fatfs`).

Free software under GPL version 2 only, see `COPYING`.
