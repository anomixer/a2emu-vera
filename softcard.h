/* softcard.h -- Microsoft Z-80 SoftCard (slots 2 or 4)
 *
 * Hardware model following Apple2TS src/worker/devices/softcard.ts /
 * web-a2e / MAME a2softcard.cpp:
 *   - slot ROM pages have no firmware (reads floating); writing the slot page
 *     $Cn00-$CnFF from the 6502 switches the machine to the Z80;
 *   - Z80 writes to $Cn00 (Z80 $En00) switch back to the 6502;
 *   - Z80 RAM is Apple RAM mapped by high nibble; Z80 runs at ~2x 6502 clock.
 */
#pragma once

#include <stdint.h>
#include "z80.h"

extern int g_softcard_slot;
int  softcard_init(int slot);                 /* only slots 2 or 4 */
void softcard_reset(void);
int  softcard_z80_active(void);
void softcard_activate_z80(void);
void softcard_deactivate_z80(void);
int  softcard_z80_step(void);                 /* returns Z80 T-states */
uint16_t softcard_translate(uint16_t z80_addr);
z80 *softcard_z80_cpu(void);
