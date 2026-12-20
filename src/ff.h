/* sd2iec - SD/MMC to Commodore serial bus interface/controller
   Copyright (C) 2007-2026  Ingo Korb <ingo@akana.de>

   Inspired by MMC2IEC by Lars Pontoppidan et al.

   FAT filesystem access based on code from ChaN, see fatfs/ff.c|h.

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


   ff.h: FatFs API with the calling conventions sd2iec uses

   The FatFs functions that take a path have no volume argument, the macros
   below select the volume first. The current directory is FATFS.cdir, the
   start cluster of the directory (0 is the root).

   With CONFIG_FATFS_LEGACY the FatFs of sd2iec before R0.16 is used
   instead (fatfs-legacy/), with the same names for the call sites.
*/

#ifndef SD2IEC_FF_H
#define SD2IEC_FF_H

#include "integer.h"

#ifdef CONFIG_FATFS_LEGACY
/* --------------------------------------------------------------------- */
/* The FatFs of sd2iec before R0.16 (fatfs-legacy/), smaller in flash and */
/* RAM, for builds that are short of both (ATmega644P). Its functions    */
/* have the calling conventions above natively, the lines below give the */
/* call sites the names of R0.16.                                        */
/* --------------------------------------------------------------------- */

#include "fatfs-legacy/ff.h"

typedef DIR DIRC;                       /* directory handle of l_opendir */

#define f_size(fp)    ((fp)->fsize)
#define f_isopen(fp)  ((fp)->fs != NULL)

/* The same casts of the path as with R0.16 below */
#define f_open(fs,fp,path,mode)      (f_open)(fs, fp, (const UCHAR *)(path), mode)
#define f_stat(fs,path,fno)          (f_stat)(fs, (const UCHAR *)(path), fno)
#define f_unlink(fs,path)            (f_unlink)(fs, (const UCHAR *)(path))
#define f_mkdir(fs,path)             (f_mkdir)(fs, (const UCHAR *)(path))
#define f_chmod(fs,path,attr,mask)   (f_chmod)(fs, (const UCHAR *)(path), attr, mask)
#define f_rename(fs,old,new)         (f_rename)(fs, (const UCHAR *)(old), (const UCHAR *)(new))

/* l_getfree has a path argument here, it is not used */
#define l_getfree(fs,nclst,maxclst) (l_getfree)(fs, (const UCHAR *)"", nclst, maxclst)

/* Like l_readdir of R0.16, f_readdir skips the volume label */
FRESULT l_readdir_novol(DIR *dj, FILINFO *finfo);
#define f_readdir(dp,fno)  l_readdir_novol(dp, fno)

/* in fatfs-legacy/ffcompat.c */
FRESULT l_parent(FATFS *fs, DWORD clst, DWORD *parent);
FRESULT l_getlabel(FATFS *fs, BYTE *label);

#else /* FatFs R0.16 */

#include "fatfs/ff.h"

#define f_isopen(fp)  ((fp)->obj.fs != NULL)

/* Longest long name that is created or returned in FILINFO.lfn */
#define _MAX_LFN_LENGTH FF_MAX_LFN

#define FR_RW_ERROR FR_DISK_ERR

/* Calls with a volume argument */
#define f_open(fs,fp,path,mode)      (l_select(fs), (f_open)(fp, (const TCHAR *)(path), mode))
#define f_stat(fs,path,fno)          (l_select(fs), (f_stat)((const TCHAR *)(path), fno))
#define f_unlink(fs,path)            (l_select(fs), (f_unlink)((const TCHAR *)(path)))
#define f_mkdir(fs,path)             (l_select(fs), (f_mkdir)((const TCHAR *)(path)))
#define f_chmod(fs,path,attr,mask)   (l_select(fs), (f_chmod)((const TCHAR *)(path), attr, mask))
#define f_rename(fs,old,new)         (l_select(fs), (f_rename)((const TCHAR *)(old), (const TCHAR *)(new)))
#define f_mount(drv,fs)              l_mount(drv, fs)
#define f_readdir(dp,fno)            l_readdir(dp, fno)

#endif /* CONFIG_FATFS_LEGACY */

#endif
