/* softcard.c -- Microsoft Z-80 SoftCard (slot 2 or slot 4). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "a2core.h"
#include "softcard.h"

extern uint8_t readMemSlow(uint16_t address);
extern void writeMemSlow(uint16_t address, uint8_t value);

int g_softcard_slot = 0;
static z80 g_sc_z80;
static int z80_active = 0;
static int z80_initialized = 0;

uint16_t softcard_translate(uint16_t a) {
	static const uint8_t map[16] = {
		0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0x7, 0x8,
		0x9, 0xA, 0xB, 0xD, 0xE, 0xF, 0xC, 0x0
	};
	return (uint16_t)((map[(a >> 12) & 0x0F] << 12) | (a & 0x0FFF));
}

static uint8_t sc_bus_read(void *ctx, uint16_t addr) {
	(void)ctx;
	return readMemSlow(softcard_translate(addr));
}

static void sc_bus_write(void *ctx, uint16_t addr, uint8_t value) {
	(void)ctx;
	uint16_t apple = softcard_translate(addr);
	if (apple == (uint16_t)(0xC000 | (g_softcard_slot << 8))) {
		softcard_deactivate_z80();          /* Z80 write to $Cn00 returns to 6502 */
		return;
	}
	writeMemSlow(apple, value);
}

static uint8_t sc_io_read(void *ctx, uint16_t port) {
	(void)ctx; (void)port;
	return 0xFF;
}

static void sc_io_write(void *ctx, uint16_t port, uint8_t value) {
	(void)ctx; (void)port; (void)value;
}

int softcard_init(int slot) {
	if (slot != 2 && slot != 4) return 0;
	g_softcard_slot = slot;
	z80_init(&g_sc_z80);
	z80_set_bus(&g_sc_z80, NULL, sc_bus_read, sc_bus_write);
	z80_set_io_bus(&g_sc_z80, NULL, sc_io_read, sc_io_write);
	z80_active = 0;
	z80_initialized = 0;
	z80_reset(&g_sc_z80);
	return 1;
}

void softcard_reset(void) {
	z80_reset(&g_sc_z80);
	z80_active = 0;
	z80_initialized = 0;
}

int softcard_z80_active(void) { return z80_active; }

void softcard_activate_z80(void) {
	if (z80_active) return;
	if (!z80_initialized) {
		z80_reset(&g_sc_z80);
		z80_initialized = 1;
	}
	z80_active = 1;
}

void softcard_deactivate_z80(void) {
	z80_active = 0;
}

int softcard_z80_step(void) {
	if (!z80_active) return 0;
	return z80_step(&g_sc_z80);
}

z80 *softcard_z80_cpu(void) { return &g_sc_z80; }
