#ifndef SSC_H
#define SSC_H

#include <stdint.h>
#include <stddef.h>

/* Apple Super Serial Card (SSC) in slot 1, used as a virtual printer.
 * The 2048-byte SSC firmware (341-0065-A) is not part of the repository:
 * put it at rom/ssc.rom or point A2_SSC_ROM at it.  Without it the 6551 ACIA
 * registers still work, but the Apple II PR#1 firmware has no code.
 * Registers live at $C080 + 16 * slot + 8..$B (slot 1: $C098-$C09B): */
#define SSC_ROM_SIZE 2048

extern int     g_ssc_slot;                    /* 0 = no card */
extern uint8_t g_ssc_slot_rom[256];          /* visible slot page, $Cn00-$CnFF */

int      ssc_init(int slot);                 /* 1 on success */
void     ssc_set_rom_dir(const char *dir);   /* rom/: look for ssc.rom there */
void     ssc_set_rom_file(const char *path); /* explicit file (A2_SSC_ROM) */
int      ssc_have_rom(void);

void     ssc_reset(void);                    /* 6551 reset + deselect expansion ROM */
void     ssc_tick(unsigned ticks);           /* baud timing for the transmitter */
int      ssc_irq(void);                      /* 6551 IRQ summary bit */

/* Slot I/O select window.  read/write are selected by the int argument. */
uint8_t  ssc_io(uint16_t address, uint8_t value, int write);

/* Expansion ROM mapping at $C800-$CFFF (the SSC firmware is 2 KB). */
void     ssc_note_access(uint16_t address);  /* a slot page access selects the $C800 firmware */
int      ssc_expansion_active(void);
uint8_t  ssc_read_expansion(uint16_t address);
const uint8_t *ssc_expansion_code(void);    /* 2 KB expansion image, or NULL without ROM */
const uint8_t *ssc_slot_code(void);

/* Captured printer output (the bytes sent through the 6551 data register).
 * A2_PRINTER_OUT=FILE optionally mirrors them to a native file. */
size_t         ssc_printer_size(void);
const uint8_t *ssc_printer_data(void);
void           ssc_printer_clear(void);

#endif /* SSC_H */
