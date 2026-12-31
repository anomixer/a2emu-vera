#ifndef MOCKINGBOARD_H
#define MOCKINGBOARD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Dual Mockingboard support: up to 2 cards in any of slots 1-7, each card with
 * two 6522 VIAs and two AY-3-8913 PSGs (the usual slot 4 + slot 5 setup).
 * Registers are exposed at the slot ROM window ($Cn00-$CnFF) and the slot I/O
 * select window ($C0n0-$C0nF) like the real boards; the second VIA/AY is
 * selected by address bit 7. */
#define MOCKINGBOARD_MAX_CARDS 2
#define MOCKINGBOARD_MAX_SUBUNITS 2

/* Replace the configured cards with the comma/space separated slot list
 * ("4", "4,5"). Returns the number of valid, distinct cards configured. */
int  mockingboard_configure(const char *spec);
/* Add one card in slot; returns 0 for an invalid/duplicate/full slot list. */
int  mockingboard_init(int slot);

/* Reset all configured cards (and the timer cycle baseline). */
void mockingboard_reset(unsigned int ticks);
/* Advance the 6522 timers to ticks (called after every CPU instruction). */
void mockingboard_tick(unsigned int ticks);
/* Advance by an explicit number of CPU cycles (test/debug helper). */
void mockingboard_advance(unsigned int cycles);
/* Re-establish the cycle baseline after a save-state load. */
void mockingboard_resync(unsigned int ticks);
/* 1 if any configured VIA currently asserts the card /IRQ line. */
int  mockingboard_irq(void);

int  mockingboard_slot_count(void);
int  mockingboard_slot_at(int index);
int  mockingboard_has_slot(int slot);

/* Bus access helpers: address is any address in an installed card's slot ROM
 * or slot I/O select window. */
int      mockingboard_addr_owned(uint16_t address);
uint8_t  mockingboard_read_address(uint16_t address);
void     mockingboard_write_address(uint16_t address, uint8_t value);
uint8_t  mockingboard_read(int slot, int offset);
void     mockingboard_write(int slot, int offset, uint8_t value);

/* Add the stereo AY-3-8913 output to an existing S16 stereo buffer.  The AY
 * tone/noise/envelope generators advance by CPU time at rate; subunit 0 of a
 * card feeds the left channel and subunit 1 feeds the right channel (the same
 * stereo wiring AppleWin uses), summed over both cards. */
void mockingboard_mix(int16_t *buf, int frames, double rate);

/* R6S2 extension tail: appended after the VERA snapshot tail, magic
 * "MBSNP1\0". Old save files ending at the VERA tail still load. */
int  mockingboard_save_snapshot(const char *path);
int  mockingboard_load_snapshot_from(const char *path, long offset);
long mockingboard_snapshot_tail_bytes(void);

#ifdef __cplusplus
}
#endif

#endif /* MOCKINGBOARD_H */
