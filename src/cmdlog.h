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


   cmdlog.h: Debug log of bus commands to a file on the card

*/

#ifndef CMDLOG_H
#define CMDLOG_H

#include <stdint.h>

/* Kinds of log entries */
#define CMDLOG_COMMAND 'K'   /* command on secondary address 15 */
#define CMDLOG_OPEN    'O'   /* OPEN with file name             */
#define CMDLOG_CLOSE   'C'   /* CLOSE                           */
#define CMDLOG_ANSWER  'A'   /* error channel after K or O      */
#define CMDLOG_LOADER  'L'   /* fastloader started by a command */

#ifdef CONFIG_CMD_LOG
void cmdlog(uint8_t kind, uint8_t secondary, const uint8_t *data, uint8_t len);
void cmdlog_answer(void);
void cmdlog_loader_start(uint8_t loader, uint16_t address, uint16_t crc);
void cmdlog_loader_end(void);
#else
#  define cmdlog(kind, secondary, data, len) do {} while (0)
#  define cmdlog_answer() do {} while (0)
#  define cmdlog_loader_start(loader, address, crc) do {} while (0)
#  define cmdlog_loader_end() do {} while (0)
#endif

#endif
