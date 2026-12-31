/* vidhd.h -- Blue Shift VidHD card (Super Hi-Res video on Apple II/IIe/IIe+)
 *
 * Minimal hardware model matching AppleWin's VidHD card and Apple2TS's vidhd.ts:
 *   - slot 3 ROM signature $C300 = $24 $EA $4C $58 $FF (BIT $EA; JMP $FF58)
 *   - $C022 SCREENCOLOR, $C029 NEWVIDEO, $C034 BORDERCOLOR, $C035 SHADOW
 *   - SHR screen data is in aux RAM $2000-$9FFF (32 KB): palettes at $9E00,
 *     scan-line control bytes at $9D00 (200 bytes).
 */
#pragma once

#include <stdint.h>

extern int g_vidhd_enabled;
extern int g_vidhd_slot;
extern uint8_t g_vidhd_newvideo, g_vidhd_screencolor, g_vidhd_bordercolor, g_vidhd_shadow;

void vidhd_reset(void);
int  vidhd_init(int slot);                      /* 1 on success; accepts slot 3 normally */
int  vidhd_shr_active(void);                    /* SHR enabled ($C029 bit 7) */
uint8_t vidhd_rom_byte(unsigned offset);        /* $Cn00-$CnFF signature */
uint8_t vidhd_read_reg(uint16_t address);       /* $C029 reads NEWVIDEO; other addresses 0 */
int  vidhd_write_reg(uint16_t address, uint8_t value); /* 1 if handled ($C022/C029/C034/C035) */
