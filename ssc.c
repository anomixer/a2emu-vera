/* ssc.c -- Apple Super Serial Card (SSC) as a virtual printer.
 *
 * The 6551 ACIA register protocol follows AppleWin's Super Serial Card model
 * (SerialComms.cpp) and Apple2TS's SY6551 / serial card model (MIT):
 *   $C080 + 16*slot + 1/2 : DIP switch 1/2 (read)
 *   +8                     : data register (transmit captured to the printer)
 *   +9                     : status (read) / program reset (write)
 *   +10                    : command
 *   +11                    : control (baud/word length/stop bits)
 * An optional 2048-byte Apple SSC firmware (341-0065-A) is mapped as on the
 * real card: its last 256 bytes at $Cn00 and its 2 KB image at $C800-$CFFF
 * while the card's expansion ROM is selected.  The firmware is Apple
 * copyright, so it is not included: put it at rom/ssc.rom or set A2_SSC_ROM.
 * Without it the ACIA registers still work, but PR#1 has no firmware code.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "a2core.h"
#include "ssc.h"

int     g_ssc_slot = 0;
uint8_t g_ssc_slot_rom[256];

/* 6551 status bits. */
#define ST_IRQ       0x80u
#define ST_DSR       0x40u
#define ST_DCD       0x20u
#define ST_TX_EMPTY  0x10u
#define ST_RX_FULL   0x08u
#define ST_OVERRUN   0x04u
#define ST_FRAMING   0x02u
#define ST_PARITY    0x01u

/* DIP switches for printer use: 9600 baud (DIPSW1 high nibble = 0xE) in
 * PPC/printer firmware mode (low nibble 2), DIPSW2 = 0x28 (the Apple2TS
 * printer-side switch image).  The firmware reads these to identify the
 * personality and baud.
 */
#define DIPSW1_READ 0xE2u
#define DIPSW2_READ 0x28u

static uint8_t ssc_rom2k[SSC_ROM_SIZE];
static int     have_rom;
static char    rom_dir[1024];
static char    rom_file[1100];

static uint8_t command_reg;
static uint8_t control_reg;
static uint8_t status_reg;
static int     tx_busy;
static unsigned tx_ready_tick;
static int     c800_active;

static uint8_t *printer_buf;
static size_t   printer_len, printer_cap;
static FILE    *printer_out;

/* 6551 baud rates for control bits 3:0. */
static const unsigned long baud_rates[16] = {
	115200UL, 50UL, 75UL, 109UL, 134UL, 150UL, 300UL, 600UL,
	1200UL, 1800UL, 2400UL, 3600UL, 4800UL, 7200UL, 9600UL, 19200UL
};

static void printer_put(uint8_t b) {
	if (printer_len == printer_cap) {
		size_t ncap = printer_cap ? printer_cap * 2 : 4096;
		if (ncap > (4u << 20)) ncap = 4u << 20;
		if (ncap <= printer_len) return;
		uint8_t *nb = (uint8_t *)realloc(printer_buf, ncap);
		if (!nb) return;
		printer_buf = nb;
		printer_cap = ncap;
	}
	printer_buf[printer_len++] = b;
	if (printer_out) {
		fwrite(&b, 1, 1, printer_out);
		fflush(printer_out);
	}
}

size_t ssc_printer_size(void) { return printer_len; }
const uint8_t *ssc_printer_data(void) { return printer_buf; }
void ssc_printer_clear(void) {
	printer_len = 0;
	if (printer_buf) memset(printer_buf, 0, printer_cap);
}

static int load_rom_file(const char *path) {
	if (!path || !*path) return 0;
	FILE *f = fopen(path, "rb");
	if (!f) return 0;
	uint8_t buf[SSC_ROM_SIZE];
	size_t n = fread(buf, 1, sizeof buf, f);
	int extra = fgetc(f);
	fclose(f);
	if (n != SSC_ROM_SIZE || extra != EOF) return 0;
	memcpy(ssc_rom2k, buf, SSC_ROM_SIZE);
	/* the slot ROM page is the last 256 bytes of the firmware */
	memcpy(g_ssc_slot_rom, ssc_rom2k + 0x700, 256);
	have_rom = 1;
	return 1;
}

static int load_rom(void) {
	const char *env = getenv("A2_SSC_ROM");
	if (env && *env) return load_rom_file(env);
	if (rom_file[0]) return load_rom_file(rom_file);
	if (rom_dir[0]) {
		char p[1200];
		snprintf(p, sizeof p, "%s/ssc.rom", rom_dir);
		if (load_rom_file(p)) return 1;
	}
	if (load_rom_file("rom/ssc.rom")) return 1;
	return 0;
}

void ssc_set_rom_dir(const char *dir) {
	if (!dir) { rom_dir[0] = 0; return; }
	snprintf(rom_dir, sizeof rom_dir, "%s", dir);
	if (g_ssc_slot && !have_rom && load_rom()) {
		fetchSyncCx();
	}
}

void ssc_set_rom_file(const char *path) {
	snprintf(rom_file, sizeof rom_file, "%s", path ? path : "");
	if (g_ssc_slot && !have_rom && load_rom()) fetchSyncCx();
}

int ssc_have_rom(void) { return have_rom; }
const uint8_t *ssc_slot_code(void) { return g_ssc_slot_rom; }

static void reset_regs(void) {
	command_reg = 0;
	control_reg = 0;
	/* The SSC firmware's printer setup waits for (status & 0x70) == 0x10:
	 * TX empty, with /DCD and /DSR inactive-low (Apple2TS's HW_RESET). */
	status_reg = ST_TX_EMPTY;
	tx_busy = 0;
	c800_active = 0;
}

void ssc_reset(void) {
	reset_regs();
	if (have_rom) memcpy(g_ssc_slot_rom, ssc_rom2k + 0x700, 256);
}

int ssc_init(int slot) {
	if (slot < 1 || slot > 7) return 0;
	g_ssc_slot = slot;
	reset_regs();
	memset(g_ssc_slot_rom, 0, sizeof g_ssc_slot_rom);
	if (!have_rom) load_rom();
	if (have_rom) memcpy(g_ssc_slot_rom, ssc_rom2k + 0x700, 256);
	else fprintf(stderr, "a2emu: SSC firmware missing (rom/ssc.rom or A2_SSC_ROM); 6551 registers only, no PR#1 code\n");
	const char *out = getenv("A2_PRINTER_OUT");
	if (out && *out) {
		if (printer_out) fclose(printer_out);
		printer_out = fopen(out, "wb");
		if (!printer_out) fprintf(stderr, "a2emu: cannot write printer output %s\n", out);
	}
	return 1;
}

int ssc_expansion_active(void) { return c800_active; }
const uint8_t *ssc_expansion_code(void) { return have_rom ? ssc_rom2k : NULL; }

uint8_t ssc_read_expansion(uint16_t address) {
	if (!have_rom || !c800_active) return 0xFF;
	unsigned off = (unsigned)(address - 0xC800u);
	return ssc_rom2k[off & 0x7FFu];
}

void ssc_note_access(uint16_t address) {
	/* Keep the 2 KB SSC firmware resident at $C800 once selected.  The real
	 * card deselects its expansion ROM on a $CFFF access, but the SSC driver
	 * writes $CFFF during PR#1 initialization and then calls the same $C800
	 * helpers on every PRINT; our instruction fetch uses fetchMem directly,
	 * so dropping the mapping would strand the output routine.  No other
	 * emulated card has a $C800-$CFFF firmware image. */
	if (address >= 0xC800 && address < 0xD000) return;
	if (!g_ssc_slot || address < 0xC100 || address >= 0xC800) return;
	unsigned slot = (address >> 8) & 7u;
	if (slot == (unsigned)g_ssc_slot && !c800_active && (!g_iie || !INTCXROM)) {
		c800_active = 1;
		fetchSyncCx();
	}
}

static unsigned tx_cycles(void) {
	unsigned baud = (unsigned)baud_rates[control_reg & 0x0F];
	unsigned word = (unsigned)(8 - ((control_reg >> 5) & 3u));
	unsigned stop = (control_reg & 0x80u) ? 2u : 1u;
	unsigned parity = (command_reg & 0x20u) ? 1u : 0u;
	unsigned bits = 1u + word + stop + parity;
	unsigned cycles = baud ? (unsigned)(1020484.0 * (double)bits / (double)baud) : 16u;
	if (cycles < 8u) cycles = 8u;
	return cycles;
}

static void transmit_byte(uint8_t value) {
	/* AppleWin: RTS high / transmitter disabled discards the byte. */
	if ((command_reg & 0x0Cu) == 0u) return;
	printer_put(value);
	status_reg &= (uint8_t)~(ST_TX_EMPTY | ST_IRQ | ST_DSR | ST_DCD);
	tx_busy = 1;
	tx_ready_tick = ticks + tx_cycles();
}

void ssc_tick(unsigned now) {
	if (tx_busy && (int32_t)(now - tx_ready_tick) >= 0) {
		tx_busy = 0;
		status_reg |= ST_TX_EMPTY;
		if ((command_reg & 0x0Cu) == 0x04u) status_reg |= ST_IRQ;
	}
}

int ssc_irq(void) { return (status_reg & ST_IRQ) ? 1 : 0; }

static void program_reset(void) {
	/* AppleWin CommProgramReset: command parity bits survive; control
	 * survives; status overrun clears. */
	command_reg &= 0xE0u;
	status_reg &= (uint8_t)~(ST_IRQ | ST_OVERRUN | ST_FRAMING | ST_PARITY);
	if (!tx_busy) status_reg |= ST_TX_EMPTY;
}

uint8_t ssc_io(uint16_t address, uint8_t value, int write) {
	unsigned reg = address & 0x0Fu;
	switch (reg) {
	case 1:                           /* DIPSW1 */
		return write ? 0 : DIPSW1_READ;
	case 2:                           /* DIPSW2 */
		return write ? 0 : DIPSW2_READ;
	case 8:                           /* data register */
		if (write) {
			transmit_byte(value);
			return value;
		}
		/* no serial device is feeding the receiver */
		status_reg &= (uint8_t)~(ST_RX_FULL | ST_OVERRUN | ST_FRAMING | ST_PARITY);
		return 0;
	case 9:                           /* status / program reset */
		if (write) {
			program_reset();
			return status_reg;
		} else {
			uint8_t v = status_reg;
			status_reg &= (uint8_t)~ST_IRQ;
			return v;
		}
	case 10:                          /* command */
		if (write) command_reg = value;
		return command_reg;
	case 11:                          /* control */
		if (write) control_reg = value;
		return control_reg;
	default:
		return 0;
	}
}
