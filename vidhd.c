/* vidhd.c -- VidHD Super Hi-Res video card model (slot 3).
 * Hardware behaviour follows Apple2TS src/worker/devices/vidhd.ts (MIT) and
 * AppleWin VidHD.cpp.  The SHR framebuffer itself lives in the machine's aux
 * RAM at $2000-$9FFF; the web renderer decodes it from a2_aux_ram(). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "a2core.h"
#include "vidhd.h"

int g_vidhd_enabled = 0;
int g_vidhd_slot = 3;
uint8_t g_vidhd_screencolor = 0;
uint8_t g_vidhd_newvideo = 0;
uint8_t g_vidhd_bordercolor = 0;
uint8_t g_vidhd_shadow = 0;

void vidhd_reset(void) {
	g_vidhd_screencolor = 0;
	g_vidhd_newvideo = 0;
	g_vidhd_bordercolor = 0;
	g_vidhd_shadow = 0;
}

int vidhd_init(int slot) {
	if (slot != 3) return 0;                 /* Packager exposes VidHD only in Slot 3 */
	g_vidhd_slot = slot;
	g_vidhd_enabled = 1;
	vidhd_reset();
	return 1;
}

int vidhd_shr_active(void) {
	return g_vidhd_enabled && (g_vidhd_newvideo & 0x80) != 0;
}

uint8_t vidhd_rom_byte(unsigned offset) {
	offset &= 0xFF;
	if (offset == 0) return 0x24;            /* BIT $EA */
	if (offset == 1) return 0xEA;
	if (offset == 2) return 0x4C;            /* JMP $FF58 */
	if (offset == 3) return 0x58;
	if (offset == 4) return 0xFF;
	return 0x60;                             /* RTS */
}

uint8_t vidhd_read_reg(uint16_t address) {
	if (!g_vidhd_enabled) return 0;
	if (address == 0xC029) return g_vidhd_newvideo;
	return 0;
}

int vidhd_write_reg(uint16_t address, uint8_t value) {
	if (!g_vidhd_enabled) return 0;
	switch (address) {
	case 0xC022: g_vidhd_screencolor = value; return 1;
	case 0xC029: g_vidhd_newvideo = value; return 1;
	case 0xC034: g_vidhd_bordercolor = value; return 1;
	case 0xC035: g_vidhd_shadow = value; return 1;
	}
	return 0;
}
