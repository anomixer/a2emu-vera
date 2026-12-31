/*
 * z80.h - standalone Z80 CPU core for the a2emu-vera SoftCard integration.
 *
 * Ported from Apple2TS src/worker/z80.ts (MIT License).
 * Copyright (c) Apple2TS contributors; ported to C for a2emu-vera.
 */

#ifndef Z80_H
#define Z80_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Z80 flag-register bits (F). */
#define Z80_FLAG_S   0x80u  /* Sign */
#define Z80_FLAG_Z   0x40u  /* Zero */
#define Z80_FLAG_Y   0x20u  /* Undocumented bit 5 */
#define Z80_FLAG_H   0x10u  /* Half carry */
#define Z80_FLAG_X   0x08u  /* Undocumented bit 3 */
#define Z80_FLAG_PV  0x04u  /* Parity / overflow */
#define Z80_FLAG_N   0x02u  /* Add / subtract */
#define Z80_FLAG_C   0x01u  /* Carry */

/*
 * Complete Z80 CPU state.
 *
 * The read/write callbacks are optional; a missing memory callback reads 0
 * and ignores writes.  A missing I/O callback reads 0 and ignores writes.
 * Interrupt requests are latched by z80_irq()/z80_nmi() and serviced at the
 * next z80_step() instruction boundary.
 */
typedef struct z80 {
    /* Main 8-bit registers. */
    uint8_t a, f, b, c, d, e, h, l;

    /* Alternate (shadow) register set: AF', BC', DE', HL'. */
    uint8_t a_prime, f_prime, b_prime, c_prime, d_prime, e_prime, h_prime, l_prime;

    /* Index registers and special 16-bit registers. */
    uint16_t ix, iy;
    uint16_t sp, pc;

    /* Interrupt vector / refresh registers. */
    uint8_t i, r;

    /* Interrupt state. */
    uint8_t iff1, iff2;
    uint8_t im;
    uint8_t halted;

    /* Pending interrupt/NMI request state (internal, but kept public so the
     * core remains a complete, self-contained struct). */
    uint8_t irq_pending;
    uint8_t irq_data;
    uint8_t nmi_pending;
    uint8_t ei_delay;        /* EI one-instruction interrupt-enable delay */

    /* Main memory bus. */
    void *bus_ctx;
    uint8_t (*bus_read)(void *ctx, uint16_t addr);
    void (*bus_write)(void *ctx, uint16_t addr, uint8_t value);

    /* Optional I/O bus. */
    void *io_ctx;
    uint8_t (*io_read)(void *ctx, uint16_t port);
    void (*io_write)(void *ctx, uint16_t port, uint8_t value);
} z80;

/* Initialize all state and callbacks to zero, then perform z80_reset(). */
void z80_init(z80 *z);

/*
 * Reset the CPU: PC=0, SP=0xFFFF, I=0, R=0, IM=1, all registers/flags and
 * alternate registers cleared, IX=IY=0, halted=false, iff1=iff2=false, and
 * pending interrupt/NMI requests cleared.  Bus callbacks are preserved.
 */
void z80_reset(z80 *z);

/* Install/remove the main memory read/write callbacks.  Callbacks may be NULL. */
void z80_set_bus(z80 *z, void *ctx,
                 uint8_t (*read)(void *ctx, uint16_t addr),
                 void (*write)(void *ctx, uint16_t addr, uint8_t value));

/* Install/remove the optional I/O callbacks.  Callbacks may be NULL. */
void z80_set_io_bus(z80 *z, void *ctx,
                    uint8_t (*read)(void *ctx, uint16_t port),
                    void (*write)(void *ctx, uint16_t port, uint8_t value));

/*
 * Execute one instruction (or acknowledge a pending NMI/maskable interrupt at
 * the instruction boundary) and return the total T-states consumed.
 * While halted with no interrupt pending this models HALT NOP cycles (4 T).
 */
int z80_step(z80 *z);

/* Direct I/O-port access using the installed I/O callbacks.  Missing read
 * callback returns 0; missing write callback is ignored. */
uint8_t z80_io_read(z80 *z, uint16_t port);
void z80_io_write(z80 *z, uint16_t port, uint8_t value);

/*
 * Latch a maskable interrupt with its bus-supplied vector/opcode byte.
 * IM0 executes data as the acknowledge opcode, IM1 vectors to 0x0038, and
 * IM2 reads the vector at (I<<8)|data.  Serviced at an instruction boundary
 * when IFF1 is set and the EI-enable delay has elapsed.
 */
void z80_irq(z80 *z, uint8_t data);

/* Latch a non-maskable interrupt request (vectors to 0x0066, clears IFF1,
 * preserves IFF2 for RETN). */
void z80_nmi(z80 *z);

#endif /* Z80_H */
