/*
 * z80.c - standalone Z80 CPU emulator core for the a2emu-vera SoftCard.
 *
 * Ported from Apple2TS src/worker/z80.ts (MIT License).
 * Copyright (c) Apple2TS contributors; ported to C for a2emu-vera.
 *
 * Existing instruction semantics (including flag formulas and T-state
 * counts) follow z80.ts.  Documented instructions missing from that source
 * (ED IN/OUT (C), block I/O INI/IND/INIR/INDR/OUTI/OUTD/OTIR/OTDR, RRD/RLD,
 * and DD CB/FD CB indexed bit operations) are implemented here as well.
 */

#include "z80.h"

#include <string.h>

/* ------------------------------------------------------------------------- */
/* Internal memory / bus helpers.                                            */
/* ------------------------------------------------------------------------- */

static uint8_t z80_mem_read(z80 *z, uint16_t addr)
{
    if (z->bus_read != 0) {
        return (uint8_t)(z->bus_read(z->bus_ctx, addr) & 0xffu);
    }
    return 0u;
}

static void z80_mem_write(z80 *z, uint16_t addr, uint8_t value)
{
    if (z->bus_write != 0) {
        z->bus_write(z->bus_ctx, addr, value);
    }
}

static uint16_t z80_mem_read16(z80 *z, uint16_t addr)
{
    uint8_t low = z80_mem_read(z, addr);
    uint8_t high = z80_mem_read(z, (uint16_t)(addr + 1u));
    return (uint16_t)(((uint16_t)high << 8) | low);
}

static void z80_mem_write16(z80 *z, uint16_t addr, uint16_t value)
{
    z80_mem_write(z, addr, (uint8_t)(value & 0xffu));
    z80_mem_write(z, (uint16_t)(addr + 1u), (uint8_t)(value >> 8));
}

/* Idiomatic 8/16-bit memory access macros used throughout the core. */
#define Z80_READ8(z, addr)        z80_mem_read((z), (uint16_t)(addr))
#define Z80_WRITE8(z, addr, val)  z80_mem_write((z), (uint16_t)(addr), (uint8_t)(val))
#define Z80_READ16(z, addr)       z80_mem_read16((z), (uint16_t)(addr))
#define Z80_WRITE16(z, addr, val) z80_mem_write16((z), (uint16_t)(addr), (uint16_t)(val))

/* Register pair accessors. */
static uint16_t z80_get_bc(const z80 *z)
{
    return (uint16_t)(((uint16_t)z->b << 8) | z->c);
}

static void z80_set_bc(z80 *z, uint16_t value)
{
    z->b = (uint8_t)(value >> 8);
    z->c = (uint8_t)(value & 0xffu);
}

static uint16_t z80_get_de(const z80 *z)
{
    return (uint16_t)(((uint16_t)z->d << 8) | z->e);
}

static void z80_set_de(z80 *z, uint16_t value)
{
    z->d = (uint8_t)(value >> 8);
    z->e = (uint8_t)(value & 0xffu);
}

static uint16_t z80_get_hl(const z80 *z)
{
    return (uint16_t)(((uint16_t)z->h << 8) | z->l);
}

static void z80_set_hl(z80 *z, uint16_t value)
{
    z->h = (uint8_t)(value >> 8);
    z->l = (uint8_t)(value & 0xffu);
}

static uint16_t z80_get_af(const z80 *z)
{
    return (uint16_t)(((uint16_t)z->a << 8) | z->f);
}

static void z80_set_af(z80 *z, uint16_t value)
{
    z->a = (uint8_t)(value >> 8);
    z->f = (uint8_t)(value & 0xffu);
}

static uint16_t z80_get_idx(const z80 *z, int is_ix)
{
    return is_ix ? z->ix : z->iy;
}

static void z80_set_idx(z80 *z, int is_ix, uint16_t value)
{
    if (is_ix) {
        z->ix = value;
    } else {
        z->iy = value;
    }
}

/* 8-bit register index: 0=B, 1=C, 2=D, 3=E, 4=H, 5=L, 6=(HL), 7=A. */
static uint8_t z80_get_reg_idx(z80 *z, unsigned idx)
{
    switch (idx & 7u) {
    case 0u: return z->b;
    case 1u: return z->c;
    case 2u: return z->d;
    case 3u: return z->e;
    case 4u: return z->h;
    case 5u: return z->l;
    case 6u: return Z80_READ8(z, z80_get_hl(z));
    case 7u: return z->a;
    default: return 0u;
    }
}

static void z80_set_reg_idx(z80 *z, unsigned idx, uint8_t value)
{
    switch (idx & 7u) {
    case 0u: z->b = value; break;
    case 1u: z->c = value; break;
    case 2u: z->d = value; break;
    case 3u: z->e = value; break;
    case 4u: z->h = value; break;
    case 5u: z->l = value; break;
    case 6u: Z80_WRITE8(z, z80_get_hl(z), value); break;
    case 7u: z->a = value; break;
    default: break;
    }
}

/* Stack helpers. */
static void z80_push16(z80 *z, uint16_t value)
{
    z->sp = (uint16_t)(z->sp - 2u);
    Z80_WRITE16(z, z->sp, value);
}

static uint16_t z80_pop16(z80 *z)
{
    uint16_t value = Z80_READ16(z, z->sp);
    z->sp = (uint16_t)(z->sp + 2u);
    return value;
}

/* Fetch helpers; every fetched byte increments R's low seven bits, matching
 * z80.ts's fetch8() behavior. */
static uint8_t z80_fetch8(z80 *z)
{
    uint8_t value = Z80_READ8(z, z->pc);
    z->pc = (uint16_t)(z->pc + 1u);
    z->r = (uint8_t)((z->r & 0x80u) | ((z->r + 1u) & 0x7fu));
    return value;
}

static uint16_t z80_fetch16(z80 *z)
{
    uint8_t low = z80_fetch8(z);
    uint8_t high = z80_fetch8(z);
    return (uint16_t)(((uint16_t)high << 8) | low);
}

static int z80_fetch_signed8(z80 *z)
{
    uint8_t value = z80_fetch8(z);
    return value >= 0x80u ? (int)value - 0x100 : (int)value;
}

/* Even-parity test (P/V for logic/parity operations). */
static int z80_parity_even(uint8_t value)
{
    unsigned x = value;
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return (int)((~x) & 1u);
}

/* ------------------------------------------------------------------------- */
/* Arithmetic / flag helpers.                                                */
/* ------------------------------------------------------------------------- */

static uint8_t z80_inc8(z80 *z, uint8_t value)
{
    uint8_t res = (uint8_t)(value + 1u);
    uint8_t f = (uint8_t)(z->f & Z80_FLAG_C);

    if (res == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(res & Z80_FLAG_S);
    if ((res & 0x0fu) == 0u) f |= Z80_FLAG_H;
    if (value == 0x7fu) f |= Z80_FLAG_PV;
    f |= (uint8_t)(res & (Z80_FLAG_Y | Z80_FLAG_X));

    z->f = f;
    return res;
}

static uint8_t z80_dec8(z80 *z, uint8_t value)
{
    uint8_t res = (uint8_t)(value - 1u);
    uint8_t f = (uint8_t)(z->f & Z80_FLAG_C);

    f |= Z80_FLAG_N;
    if (res == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(res & Z80_FLAG_S);
    if ((value & 0x0fu) == 0u) f |= Z80_FLAG_H;
    if (value == 0x80u) f |= Z80_FLAG_PV;
    f |= (uint8_t)(res & (Z80_FLAG_Y | Z80_FLAG_X));

    z->f = f;
    return res;
}

static void z80_add8(z80 *z, uint8_t value)
{
    unsigned res = (unsigned)z->a + value;
    uint8_t res8 = (uint8_t)res;
    unsigned carry_bits = (unsigned)(z->a ^ value ^ res8);
    uint8_t f = 0u;

    if (res8 == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(res8 & Z80_FLAG_S);
    if ((carry_bits & 0x10u) != 0u) f |= Z80_FLAG_H;
    if ((carry_bits & 0x80u) != 0u) f |= Z80_FLAG_PV;
    if (res > 0xffu) f |= Z80_FLAG_C;
    f |= (uint8_t)(res8 & (Z80_FLAG_Y | Z80_FLAG_X));

    z->a = res8;
    z->f = f;
}

static void z80_adc8(z80 *z, uint8_t value)
{
    unsigned c = (z->f & Z80_FLAG_C) != 0u ? 1u : 0u;
    unsigned res = (unsigned)z->a + value + c;
    uint8_t res8 = (uint8_t)res;
    unsigned carry_bits = (unsigned)(z->a ^ value ^ res8);
    uint8_t f = 0u;

    if (res8 == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(res8 & Z80_FLAG_S);
    if ((carry_bits & 0x10u) != 0u) f |= Z80_FLAG_H;
    if ((carry_bits & 0x80u) != 0u) f |= Z80_FLAG_PV;
    if (res > 0xffu) f |= Z80_FLAG_C;
    f |= (uint8_t)(res8 & (Z80_FLAG_Y | Z80_FLAG_X));

    z->a = res8;
    z->f = f;
}

static void z80_sub8(z80 *z, uint8_t value)
{
    int res = (int)z->a - (int)value;
    uint8_t res8 = (uint8_t)(res & 0xff);
    unsigned carry_bits = (unsigned)(z->a ^ value ^ res8);
    uint8_t f = Z80_FLAG_N;

    if (res8 == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(res8 & Z80_FLAG_S);
    if ((carry_bits & 0x10u) != 0u) f |= Z80_FLAG_H;
    if ((carry_bits & 0x80u) != 0u) f |= Z80_FLAG_PV;
    if (res < 0) f |= Z80_FLAG_C;
    f |= (uint8_t)(res8 & (Z80_FLAG_Y | Z80_FLAG_X));

    z->a = res8;
    z->f = f;
}

static void z80_sbc8(z80 *z, uint8_t value)
{
    unsigned c = (z->f & Z80_FLAG_C) != 0u ? 1u : 0u;
    int res = (int)z->a - (int)value - (int)c;
    uint8_t res8 = (uint8_t)(res & 0xff);
    unsigned carry_bits = (unsigned)(z->a ^ value ^ res8);
    uint8_t f = Z80_FLAG_N;

    if (res8 == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(res8 & Z80_FLAG_S);
    if ((carry_bits & 0x10u) != 0u) f |= Z80_FLAG_H;
    if ((carry_bits & 0x80u) != 0u) f |= Z80_FLAG_PV;
    if (res < 0) f |= Z80_FLAG_C;
    f |= (uint8_t)(res8 & (Z80_FLAG_Y | Z80_FLAG_X));

    z->a = res8;
    z->f = f;
}

static void z80_and8(z80 *z, uint8_t value)
{
    z->a = (uint8_t)(z->a & value);

    z->f = (uint8_t)(Z80_FLAG_H |
                     (z->a == 0u ? Z80_FLAG_Z : 0u) |
                     (z->a & Z80_FLAG_S) |
                     (z80_parity_even(z->a) ? Z80_FLAG_PV : 0u) |
                     (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
}

static void z80_xor8(z80 *z, uint8_t value)
{
    z->a = (uint8_t)(z->a ^ value);

    z->f = (uint8_t)((z->a == 0u ? Z80_FLAG_Z : 0u) |
                     (z->a & Z80_FLAG_S) |
                     (z80_parity_even(z->a) ? Z80_FLAG_PV : 0u) |
                     (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
}

static void z80_or8(z80 *z, uint8_t value)
{
    z->a = (uint8_t)(z->a | value);

    z->f = (uint8_t)((z->a == 0u ? Z80_FLAG_Z : 0u) |
                     (z->a & Z80_FLAG_S) |
                     (z80_parity_even(z->a) ? Z80_FLAG_PV : 0u) |
                     (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
}

static void z80_cp8(z80 *z, uint8_t value)
{
    int res = (int)z->a - (int)value;
    uint8_t res8 = (uint8_t)(res & 0xff);
    unsigned carry_bits = (unsigned)(z->a ^ value ^ res8);
    uint8_t f = Z80_FLAG_N;

    if (res8 == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(res8 & Z80_FLAG_S);
    if ((carry_bits & 0x10u) != 0u) f |= Z80_FLAG_H;
    if ((carry_bits & 0x80u) != 0u) f |= Z80_FLAG_PV;
    if (res < 0) f |= Z80_FLAG_C;
    f |= (uint8_t)(value & (Z80_FLAG_Y | Z80_FLAG_X));

    z->f = f;
}

static void z80_add_hl(z80 *z, uint16_t value)
{
    uint16_t hl = z80_get_hl(z);
    unsigned res = (unsigned)hl + value;
    unsigned carry_bits = (unsigned)hl ^ value ^ res;
    uint8_t f = (uint8_t)(z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV));

    if ((carry_bits & 0x1000u) != 0u) f |= Z80_FLAG_H;
    if (res > 0xffffu) f |= Z80_FLAG_C;
    f |= (uint8_t)(((res >> 8) & 0xffu) & (Z80_FLAG_Y | Z80_FLAG_X));

    z->f = f;
    z80_set_hl(z, (uint16_t)(res & 0xffffu));
}

static void z80_sbc_hl(z80 *z, uint16_t value)
{
    unsigned c = (z->f & Z80_FLAG_C) != 0u ? 1u : 0u;
    uint16_t hl = z80_get_hl(z);
    int res = (int)hl - (int)value - (int)c;
    uint16_t res16 = (uint16_t)(res & 0xffff);
    unsigned carry_bits = (unsigned)(hl ^ value ^ res16);
    uint8_t f = Z80_FLAG_N;

    if (res16 == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(((uint32_t)res16 >> 8) & Z80_FLAG_S);
    if ((carry_bits & 0x1000u) != 0u) f |= Z80_FLAG_H;
    if ((carry_bits & 0x8000u) != 0u) f |= Z80_FLAG_PV;
    if (res < 0) f |= Z80_FLAG_C;

    z->f = f;
    z80_set_hl(z, res16);
}

static void z80_adc_hl(z80 *z, uint16_t value)
{
    unsigned c = (z->f & Z80_FLAG_C) != 0u ? 1u : 0u;
    uint16_t hl = z80_get_hl(z);
    unsigned res = (unsigned)hl + value + c;
    uint16_t res16 = (uint16_t)(res & 0xffffu);
    unsigned carry_bits = (unsigned)(hl ^ value ^ res16);
    uint8_t f = 0u;

    if (res16 == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(((uint32_t)res16 >> 8) & Z80_FLAG_S);
    if ((carry_bits & 0x1000u) != 0u) f |= Z80_FLAG_H;
    if ((carry_bits & 0x8000u) != 0u) f |= Z80_FLAG_PV;
    if (res > 0xffffu) f |= Z80_FLAG_C;

    z->f = f;
    z80_set_hl(z, res16);
}

static void z80_daa(z80 *z)
{
    uint8_t a = z->a;
    uint8_t old_f = z->f;
    unsigned incr = 0u;
    int carry = 0;

    if ((old_f & Z80_FLAG_H) != 0u || (a & 0x0fu) > 0x09u) {
        incr |= 0x06u;
    }
    if ((old_f & Z80_FLAG_C) != 0u || a > 0x99u) {
        incr |= 0x60u;
        carry = 1;
    }

    if ((old_f & Z80_FLAG_N) != 0u) {
        a = (uint8_t)(a - incr);
    } else {
        a = (uint8_t)(a + incr);
    }

    {
        uint8_t f = (uint8_t)(old_f & Z80_FLAG_N);
        if (a == 0u) f |= Z80_FLAG_Z;
        f |= (uint8_t)(a & Z80_FLAG_S);
        if (z80_parity_even(a)) f |= Z80_FLAG_PV;
        if (carry) f |= Z80_FLAG_C;
        f |= (uint8_t)(a & (Z80_FLAG_Y | Z80_FLAG_X));
        z->a = a;
        z->f = f;
    }
}

/* Flags for ED IN r,(C) (and IN (C)). */
static void z80_in_flags(z80 *z, uint8_t value)
{
    uint8_t f = (uint8_t)(z->f & Z80_FLAG_C);

    f |= (uint8_t)(value & Z80_FLAG_S);
    if (value == 0u) f |= Z80_FLAG_Z;
    if (z80_parity_even(value)) f |= Z80_FLAG_PV;
    f |= (uint8_t)(value & (Z80_FLAG_Y | Z80_FLAG_X));

    z->f = f;
}

/* Flags for block I/O (INI/IND/INIR/INDR/OUTI/OUTD/OTIR/OTDR).  On the Z80
 * H and C are both set together when the byte plus the adjusted port/address
 * byte carries past eight bits. */
static void z80_block_io_flags(z80 *z, uint8_t b, uint8_t value, unsigned t)
{
    uint8_t f = 0u;

    f |= (uint8_t)(b & Z80_FLAG_S);
    if (b == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(b & (Z80_FLAG_Y | Z80_FLAG_X));
    if ((value & 0x80u) != 0u) f |= Z80_FLAG_N;
    if ((t & 0x100u) != 0u) f |= Z80_FLAG_H | Z80_FLAG_C;
    if (z80_parity_even((uint8_t)((t & 0x07u) ^ b))) f |= Z80_FLAG_PV;

    z->f = f;
}

/* ------------------------------------------------------------------------- */
/* CB-prefix helpers.                                                        */
/* ------------------------------------------------------------------------- */

static uint8_t z80_cb_rotate(z80 *z, unsigned op_type, uint8_t value)
{
    uint8_t val = value;
    int carry = 0;

    switch (op_type & 7u) {
    case 0u: { /* RLC */
        carry = (val & 0x80u) != 0u;
        val = (uint8_t)((val << 1) | (carry ? 1u : 0u));
        break;
    }
    case 1u: { /* RRC */
        carry = (val & 0x01u) != 0u;
        val = (uint8_t)((val >> 1) | (carry ? 0x80u : 0u));
        break;
    }
    case 2u: { /* RL */
        int old_c = (z->f & Z80_FLAG_C) != 0u;
        carry = (val & 0x80u) != 0u;
        val = (uint8_t)((val << 1) | (old_c ? 1u : 0u));
        break;
    }
    case 3u: { /* RR */
        int old_c = (z->f & Z80_FLAG_C) != 0u;
        carry = (val & 0x01u) != 0u;
        val = (uint8_t)((val >> 1) | (old_c ? 0x80u : 0u));
        break;
    }
    case 4u: { /* SLA */
        carry = (val & 0x80u) != 0u;
        val = (uint8_t)(val << 1);
        break;
    }
    case 5u: { /* SRA */
        carry = (val & 0x01u) != 0u;
        val = (uint8_t)((val >> 1) | (val & 0x80u));
        break;
    }
    case 6u: { /* SLL (undocumented) */
        carry = (val & 0x80u) != 0u;
        val = (uint8_t)((val << 1) | 1u);
        break;
    }
    case 7u: { /* SRL */
        carry = (val & 0x01u) != 0u;
        val = (uint8_t)(val >> 1);
        break;
    }
    default:
        break;
    }

    {
        uint8_t f = 0u;
        if (val == 0u) f |= Z80_FLAG_Z;
        f |= (uint8_t)(val & Z80_FLAG_S);
        if (z80_parity_even(val)) f |= Z80_FLAG_PV;
        if (carry) f |= Z80_FLAG_C;
        z->f = f;
    }

    return val;
}

static int z80_execute_cb(z80 *z)
{
    uint8_t cb_op = z80_fetch8(z);
    unsigned reg_idx = (unsigned)(cb_op & 0x07u);
    unsigned op_type = (unsigned)((cb_op >> 3) & 0x07u);
    unsigned group = (unsigned)((cb_op >> 6) & 0x03u);
    uint8_t val = z80_get_reg_idx(z, reg_idx);

    if (group == 0u) {
        val = z80_cb_rotate(z, op_type, val);
        z80_set_reg_idx(z, reg_idx, val);
        return reg_idx == 6u ? 15 : 8;
    } else if (group == 1u) {
        int bit_set = (val & (1u << op_type)) != 0u;
        z->f = (uint8_t)((z->f & Z80_FLAG_C) |
                         Z80_FLAG_H |
                         (bit_set ? 0u : (Z80_FLAG_Z | Z80_FLAG_PV)) |
                         (val & (Z80_FLAG_Y | Z80_FLAG_X)));
        return reg_idx == 6u ? 12 : 8;
    } else if (group == 2u) {
        val = (uint8_t)(val & ~(1u << op_type));
        z80_set_reg_idx(z, reg_idx, val);
        return reg_idx == 6u ? 15 : 8;
    } else {
        val = (uint8_t)(val | (1u << op_type));
        z80_set_reg_idx(z, reg_idx, val);
        return reg_idx == 6u ? 15 : 8;
    }
}

/* DD CB / FD CB indexed operation on (IX+d)/(IY+d).  Low three bits select
 * an optional register copy of the result (undocumented register aliases);
 * BIT operations ignore those bits. */
static int z80_execute_cb_indexed(z80 *z, uint16_t addr, uint8_t cb_op)
{
    unsigned reg_idx = (unsigned)(cb_op & 0x07u);
    unsigned op_type = (unsigned)((cb_op >> 3) & 0x07u);
    unsigned group = (unsigned)((cb_op >> 6) & 0x03u);
    uint8_t val = z80_mem_read(z, addr);

    if (group == 0u) {
        val = z80_cb_rotate(z, op_type, val);
        z80_mem_write(z, addr, val);
        if (reg_idx != 6u) {
            z80_set_reg_idx(z, reg_idx, val);
        }
        return 23;
    } else if (group == 1u) {
        int bit_set = (val & (1u << op_type)) != 0u;
        z->f = (uint8_t)((z->f & Z80_FLAG_C) |
                         Z80_FLAG_H |
                         (bit_set ? 0u : (Z80_FLAG_Z | Z80_FLAG_PV)) |
                         (val & (Z80_FLAG_Y | Z80_FLAG_X)));
        return 20;
    } else if (group == 2u) {
        val = (uint8_t)(val & ~(1u << op_type));
    } else {
        val = (uint8_t)(val | (1u << op_type));
    }

    z80_mem_write(z, addr, val);
    if (reg_idx != 6u) {
        z80_set_reg_idx(z, reg_idx, val);
    }
    return 23;
}

/* ------------------------------------------------------------------------- */
/* ED-prefix helpers.                                                       */
/* ------------------------------------------------------------------------- */

static void z80_neg(z80 *z)
{
    uint8_t old_a = z->a;
    z->a = 0u;
    z80_sub8(z, old_a);
}

static int z80_retn(z80 *z)
{
    z->pc = z80_pop16(z);
    z->iff1 = z->iff2;
    return 14;
}

static void z80_rrd(z80 *z)
{
    uint16_t hl = z80_get_hl(z);
    uint8_t mem = z80_mem_read(z, hl);
    uint8_t a = z->a;
    uint8_t old_f = z->f;
    uint8_t new_mem = (uint8_t)((mem >> 4) | (a << 4));
    uint8_t new_a = (uint8_t)((a & 0xf0u) | (mem & 0x0fu));
    uint8_t f = (uint8_t)(old_f & Z80_FLAG_C);

    z80_mem_write(z, hl, new_mem);
    if (new_a == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(new_a & Z80_FLAG_S);
    if (z80_parity_even(new_a)) f |= Z80_FLAG_PV;
    f |= (uint8_t)(new_a & (Z80_FLAG_Y | Z80_FLAG_X));

    z->a = new_a;
    z->f = f;
}

static void z80_rld(z80 *z)
{
    uint16_t hl = z80_get_hl(z);
    uint8_t mem = z80_mem_read(z, hl);
    uint8_t a = z->a;
    uint8_t old_f = z->f;
    uint8_t new_mem = (uint8_t)((mem << 4) | (a & 0x0fu));
    uint8_t new_a = (uint8_t)((a & 0xf0u) | (mem >> 4));
    uint8_t f = (uint8_t)(old_f & Z80_FLAG_C);

    z80_mem_write(z, hl, new_mem);
    if (new_a == 0u) f |= Z80_FLAG_Z;
    f |= (uint8_t)(new_a & Z80_FLAG_S);
    if (z80_parity_even(new_a)) f |= Z80_FLAG_PV;
    f |= (uint8_t)(new_a & (Z80_FLAG_Y | Z80_FLAG_X));

    z->a = new_a;
    z->f = f;
}

/* INI/IND single step. */
static uint8_t z80_block_in(z80 *z, int inc)
{
    uint8_t val = z80_io_read(z, z80_get_bc(z)); /* old B on port address */
    uint8_t b = (uint8_t)(z->b - 1u);
    uint16_t hl = z80_get_hl(z);
    uint8_t c_adjusted = inc ? (uint8_t)(z->c + 1u) : (uint8_t)(z->c - 1u);
    unsigned t;

    z->b = b;
    z80_mem_write(z, hl, val);
    hl = inc ? (uint16_t)(hl + 1u) : (uint16_t)(hl - 1u);
    z80_set_hl(z, hl);

    t = (unsigned)c_adjusted + val;
    z80_block_io_flags(z, b, val, t);
    return val;
}

/* OUTI/OUTD single step.  B is decremented before the port address is used. */
static uint8_t z80_block_out(z80 *z, int inc)
{
    uint16_t hl = z80_get_hl(z);
    uint8_t val = z80_mem_read(z, hl);
    uint8_t b = (uint8_t)(z->b - 1u);
    uint16_t new_hl = inc ? (uint16_t)(hl + 1u) : (uint16_t)(hl - 1u);
    unsigned t;

    z->b = b;
    z80_io_write(z, (uint16_t)(((uint16_t)b << 8) | z->c), val);
    z80_set_hl(z, new_hl);

    /* Flags use L after the HL increment/decrement. */
    t = (unsigned)z->l + val;
    z80_block_io_flags(z, b, val, t);
    return val;
}

/*
 * Undocumented flag adjustment when a repeating block I/O instruction
 * (INIR/INDR/OTIR/OTDR) is interrupted between iterations.  The datum byte is
 * the one just transferred; N/C/H/P/V and Y/X follow the Z80's interrupted
 * block-I/O state rules.
 */
static void z80_block_io_interrupted(z80 *z, uint8_t value)
{
    uint8_t old_f = z->f;
    uint8_t pv_old = (uint8_t)(old_f & Z80_FLAG_PV);
    uint8_t f = (uint8_t)(old_f & (uint8_t)~(Z80_FLAG_Y | Z80_FLAG_X));
    unsigned pv_value;
    uint8_t new_pv;

    f |= (uint8_t)(((uint16_t)(z->pc >> 8)) & (Z80_FLAG_Y | Z80_FLAG_X));

    if ((f & Z80_FLAG_C) != 0u) {
        f = (uint8_t)(f & (uint8_t)~Z80_FLAG_H);
        if ((value & Z80_FLAG_S) != 0u) {
            pv_value = (unsigned)((z->b - 1u) & 0x07u);
            if ((z->b & 0x0fu) == 0u) f |= Z80_FLAG_H;
        } else {
            pv_value = (unsigned)((z->b + 1u) & 0x07u);
            if ((z->b & 0x0fu) == 0x0fu) f |= Z80_FLAG_H;
        }
    } else {
        pv_value = (unsigned)(z->b & 0x07u);
    }

    new_pv = (uint8_t)(z80_parity_even((uint8_t)pv_value) ? Z80_FLAG_PV : 0u);
    f = (uint8_t)(f & (uint8_t)~Z80_FLAG_PV);
    if ((pv_old ^ new_pv) != 0u) f |= Z80_FLAG_PV;

    z->f = f;
}

static int z80_execute_ed(z80 *z)
{
    uint8_t ed_op = z80_fetch8(z);

    switch (ed_op) {
    case 0x40u: { /* IN B,(C) */
        uint8_t val = z80_io_read(z, z80_get_bc(z));
        z->b = val;
        z80_in_flags(z, val);
        return 12;
    }
    case 0x41u: /* OUT (C),B */
        z80_io_write(z, z80_get_bc(z), z->b);
        return 12;
    case 0x42u: /* SBC HL,BC */
        z80_sbc_hl(z, z80_get_bc(z));
        return 15;
    case 0x43u: { /* LD (nn),BC */
        uint16_t addr = z80_fetch16(z);
        z80_mem_write16(z, addr, z80_get_bc(z));
        return 20;
    }
    case 0x44u: case 0x54u: case 0x64u: case 0x74u:
    case 0x4cu: case 0x5cu: case 0x6cu: case 0x7cu: /* NEG aliases */
        z80_neg(z);
        return 8;
    case 0x45u: case 0x55u: case 0x65u: case 0x75u: /* RETN */
    case 0x4du: case 0x5du: case 0x6du: case 0x7du: /* RETI */
        return z80_retn(z);
    case 0x46u: case 0x4eu: case 0x66u: case 0x6eu: /* IM 0 */
        z->im = 0u;
        return 8;
    case 0x47u: /* LD I,A */
        z->i = z->a;
        return 9;
    case 0x48u: { /* IN C,(C) */
        uint8_t val = z80_io_read(z, z80_get_bc(z));
        z->c = val;
        z80_in_flags(z, val);
        return 12;
    }
    case 0x49u: /* OUT (C),C */
        z80_io_write(z, z80_get_bc(z), z->c);
        return 12;
    case 0x4au: /* ADC HL,BC */
        z80_adc_hl(z, z80_get_bc(z));
        return 15;
    case 0x4bu: { /* LD BC,(nn) */
        uint16_t addr = z80_fetch16(z);
        z80_set_bc(z, z80_mem_read16(z, addr));
        return 20;
    }
    case 0x4fu: /* LD R,A */
        z->r = z->a;
        return 9;
    case 0x50u: { /* IN D,(C) */
        uint8_t val = z80_io_read(z, z80_get_bc(z));
        z->d = val;
        z80_in_flags(z, val);
        return 12;
    }
    case 0x51u: /* OUT (C),D */
        z80_io_write(z, z80_get_bc(z), z->d);
        return 12;
    case 0x52u: /* SBC HL,DE */
        z80_sbc_hl(z, z80_get_de(z));
        return 15;
    case 0x53u: { /* LD (nn),DE */
        uint16_t addr = z80_fetch16(z);
        z80_mem_write16(z, addr, z80_get_de(z));
        return 20;
    }
    case 0x56u: case 0x76u: /* IM 1 */
        z->im = 1u;
        return 8;
    case 0x57u: /* LD A,I */
        z->a = z->i;
        z->f = (uint8_t)((z->f & Z80_FLAG_C) |
                         (z->a == 0u ? Z80_FLAG_Z : 0u) |
                         (z->a & Z80_FLAG_S) |
                         (z->iff2 ? Z80_FLAG_PV : 0u));
        return 9;
    case 0x58u: { /* IN E,(C) */
        uint8_t val = z80_io_read(z, z80_get_bc(z));
        z->e = val;
        z80_in_flags(z, val);
        return 12;
    }
    case 0x59u: /* OUT (C),E */
        z80_io_write(z, z80_get_bc(z), z->e);
        return 12;
    case 0x5au: /* ADC HL,DE */
        z80_adc_hl(z, z80_get_de(z));
        return 15;
    case 0x5bu: { /* LD DE,(nn) */
        uint16_t addr = z80_fetch16(z);
        z80_set_de(z, z80_mem_read16(z, addr));
        return 20;
    }
    case 0x5eu: case 0x7eu: /* IM 2 */
        z->im = 2u;
        return 8;
    case 0x5fu: /* LD A,R */
        z->a = z->r;
        z->f = (uint8_t)((z->f & Z80_FLAG_C) |
                         (z->a == 0u ? Z80_FLAG_Z : 0u) |
                         (z->a & Z80_FLAG_S) |
                         (z->iff2 ? Z80_FLAG_PV : 0u));
        return 9;
    case 0x60u: { /* IN H,(C) */
        uint8_t val = z80_io_read(z, z80_get_bc(z));
        z->h = val;
        z80_in_flags(z, val);
        return 12;
    }
    case 0x61u: /* OUT (C),H */
        z80_io_write(z, z80_get_bc(z), z->h);
        return 12;
    case 0x62u: /* SBC HL,HL */
        z80_sbc_hl(z, z80_get_hl(z));
        return 15;
    case 0x63u: { /* LD (nn),HL */
        uint16_t addr = z80_fetch16(z);
        z80_mem_write16(z, addr, z80_get_hl(z));
        return 20;
    }
    case 0x67u: /* RRD */
        z80_rrd(z);
        return 18;
    case 0x68u: { /* IN L,(C) */
        uint8_t val = z80_io_read(z, z80_get_bc(z));
        z->l = val;
        z80_in_flags(z, val);
        return 12;
    }
    case 0x69u: /* OUT (C),L */
        z80_io_write(z, z80_get_bc(z), z->l);
        return 12;
    case 0x6au: /* ADC HL,HL */
        z80_adc_hl(z, z80_get_hl(z));
        return 15;
    case 0x6bu: { /* LD HL,(nn) */
        uint16_t addr = z80_fetch16(z);
        z80_set_hl(z, z80_mem_read16(z, addr));
        return 20;
    }
    case 0x6fu: /* RLD */
        z80_rld(z);
        return 18;
    case 0x70u: { /* IN (C) / IN F,(C) */
        uint8_t val = z80_io_read(z, z80_get_bc(z));
        z80_in_flags(z, val);
        return 12;
    }
    case 0x71u: /* OUT (C),0 (NMOS behavior) */
        z80_io_write(z, z80_get_bc(z), 0u);
        return 12;
    case 0x72u: /* SBC HL,SP */
        z80_sbc_hl(z, z->sp);
        return 15;
    case 0x73u: { /* LD (nn),SP */
        uint16_t addr = z80_fetch16(z);
        z80_mem_write16(z, addr, z->sp);
        return 20;
    }
    case 0x77u: /* NOP alias */
    case 0x7fu:
        return 8;
    case 0x78u: { /* IN A,(C) */
        uint8_t val = z80_io_read(z, z80_get_bc(z));
        z->a = val;
        z80_in_flags(z, val);
        return 12;
    }
    case 0x79u: /* OUT (C),A */
        z80_io_write(z, z80_get_bc(z), z->a);
        return 12;
    case 0x7au: /* ADC HL,SP */
        z80_adc_hl(z, z->sp);
        return 15;
    case 0x7bu: { /* LD SP,(nn) */
        uint16_t addr = z80_fetch16(z);
        z->sp = z80_mem_read16(z, addr);
        return 20;
    }
    case 0xa0u: { /* LDI */
        uint16_t hl = z80_get_hl(z);
        uint16_t de = z80_get_de(z);
        uint16_t bc;
        uint8_t val = z80_mem_read(z, hl);
        z80_mem_write(z, de, val);
        z80_set_hl(z, (uint16_t)(hl + 1u));
        z80_set_de(z, (uint16_t)(de + 1u));
        bc = (uint16_t)(z80_get_bc(z) - 1u);
        z80_set_bc(z, bc);
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_C)) |
                         (bc != 0u ? Z80_FLAG_PV : 0u));
        return 16;
    }
    case 0xb0u: { /* LDIR */
        uint16_t hl = z80_get_hl(z);
        uint16_t de = z80_get_de(z);
        uint16_t bc;
        uint8_t val = z80_mem_read(z, hl);
        z80_mem_write(z, de, val);
        z80_set_hl(z, (uint16_t)(hl + 1u));
        z80_set_de(z, (uint16_t)(de + 1u));
        bc = (uint16_t)(z80_get_bc(z) - 1u);
        z80_set_bc(z, bc);
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_C)) |
                         (bc != 0u ? Z80_FLAG_PV : 0u));
        if (bc != 0u) {
            z->pc = (uint16_t)(z->pc - 2u);
            return 21;
        }
        return 16;
    }
    case 0xa8u: { /* LDD */
        uint16_t hl = z80_get_hl(z);
        uint16_t de = z80_get_de(z);
        uint16_t bc;
        uint8_t val = z80_mem_read(z, hl);
        z80_mem_write(z, de, val);
        z80_set_hl(z, (uint16_t)(hl - 1u));
        z80_set_de(z, (uint16_t)(de - 1u));
        bc = (uint16_t)(z80_get_bc(z) - 1u);
        z80_set_bc(z, bc);
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_C)) |
                         (bc != 0u ? Z80_FLAG_PV : 0u));
        return 16;
    }
    case 0xb8u: { /* LDDR */
        uint16_t hl = z80_get_hl(z);
        uint16_t de = z80_get_de(z);
        uint16_t bc;
        uint8_t val = z80_mem_read(z, hl);
        z80_mem_write(z, de, val);
        z80_set_hl(z, (uint16_t)(hl - 1u));
        z80_set_de(z, (uint16_t)(de - 1u));
        bc = (uint16_t)(z80_get_bc(z) - 1u);
        z80_set_bc(z, bc);
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_C)) |
                         (bc != 0u ? Z80_FLAG_PV : 0u));
        if (bc != 0u) {
            z->pc = (uint16_t)(z->pc - 2u);
            return 21;
        }
        return 16;
    }
    case 0xa1u: { /* CPI */
        uint16_t hl = z80_get_hl(z);
        uint16_t bc;
        uint8_t val = z80_mem_read(z, hl);
        uint8_t res = (uint8_t)((unsigned)z->a - (unsigned)val);
        z80_set_hl(z, (uint16_t)(hl + 1u));
        bc = (uint16_t)(z80_get_bc(z) - 1u);
        z80_set_bc(z, bc);
        z->f = (uint8_t)(Z80_FLAG_N |
                         (res == 0u ? Z80_FLAG_Z : 0u) |
                         (res & Z80_FLAG_S) |
                         (bc != 0u ? Z80_FLAG_PV : 0u) |
                         (z->f & Z80_FLAG_C));
        return 16;
    }
    case 0xb1u: { /* CPIR */
        uint16_t hl = z80_get_hl(z);
        uint16_t bc;
        uint8_t val = z80_mem_read(z, hl);
        uint8_t res = (uint8_t)((unsigned)z->a - (unsigned)val);
        z80_set_hl(z, (uint16_t)(hl + 1u));
        bc = (uint16_t)(z80_get_bc(z) - 1u);
        z80_set_bc(z, bc);
        z->f = (uint8_t)(Z80_FLAG_N |
                         (res == 0u ? Z80_FLAG_Z : 0u) |
                         (res & Z80_FLAG_S) |
                         (bc != 0u ? Z80_FLAG_PV : 0u) |
                         (z->f & Z80_FLAG_C));
        if (bc != 0u && res != 0u) {
            z->pc = (uint16_t)(z->pc - 2u);
            return 21;
        }
        return 16;
    }
    case 0xa9u: { /* CPD */
        uint16_t hl = z80_get_hl(z);
        uint16_t bc;
        uint8_t val = z80_mem_read(z, hl);
        uint8_t res = (uint8_t)((unsigned)z->a - (unsigned)val);
        z80_set_hl(z, (uint16_t)(hl - 1u));
        bc = (uint16_t)(z80_get_bc(z) - 1u);
        z80_set_bc(z, bc);
        z->f = (uint8_t)(Z80_FLAG_N |
                         (res == 0u ? Z80_FLAG_Z : 0u) |
                         (res & Z80_FLAG_S) |
                         (bc != 0u ? Z80_FLAG_PV : 0u) |
                         (z->f & Z80_FLAG_C));
        return 16;
    }
    case 0xb9u: { /* CPDR */
        uint16_t hl = z80_get_hl(z);
        uint16_t bc;
        uint8_t val = z80_mem_read(z, hl);
        uint8_t res = (uint8_t)((unsigned)z->a - (unsigned)val);
        z80_set_hl(z, (uint16_t)(hl - 1u));
        bc = (uint16_t)(z80_get_bc(z) - 1u);
        z80_set_bc(z, bc);
        z->f = (uint8_t)(Z80_FLAG_N |
                         (res == 0u ? Z80_FLAG_Z : 0u) |
                         (res & Z80_FLAG_S) |
                         (bc != 0u ? Z80_FLAG_PV : 0u) |
                         (z->f & Z80_FLAG_C));
        if (bc != 0u && res != 0u) {
            z->pc = (uint16_t)(z->pc - 2u);
            return 21;
        }
        return 16;
    }
    case 0xa2u: { /* INI */
        z80_block_in(z, 1);
        return 16;
    }
    case 0xaau: { /* IND */
        z80_block_in(z, 0);
        return 16;
    }
    case 0xb2u: { /* INIR */
        uint8_t val = z80_block_in(z, 1);
        if (z->b != 0u) {
            z->pc = (uint16_t)(z->pc - 2u);
            z80_block_io_interrupted(z, val);
            return 21;
        }
        return 16;
    }
    case 0xbau: { /* INDR */
        uint8_t val = z80_block_in(z, 0);
        if (z->b != 0u) {
            z->pc = (uint16_t)(z->pc - 2u);
            z80_block_io_interrupted(z, val);
            return 21;
        }
        return 16;
    }
    case 0xa3u: { /* OUTI */
        z80_block_out(z, 1);
        return 16;
    }
    case 0xabu: { /* OUTD */
        z80_block_out(z, 0);
        return 16;
    }
    case 0xb3u: { /* OTIR */
        uint8_t val = z80_block_out(z, 1);
        if (z->b != 0u) {
            z->pc = (uint16_t)(z->pc - 2u);
            z80_block_io_interrupted(z, val);
            return 21;
        }
        return 16;
    }
    case 0xbbu: { /* OTDR */
        uint8_t val = z80_block_out(z, 0);
        if (z->b != 0u) {
            z->pc = (uint16_t)(z->pc - 2u);
            z80_block_io_interrupted(z, val);
            return 21;
        }
        return 16;
    }
    default:
        return 8;
    }
}

/* ------------------------------------------------------------------------- */
/* DD / FD prefix.                                                          */
/* ------------------------------------------------------------------------- */

static int z80_execute_opcode(z80 *z, uint8_t op);

static int z80_execute_ixiy(z80 *z, int is_ix)
{
    uint8_t op = z80_fetch8(z);

    /* Repeated DD/FD prefixes: the last one selects IX/IY. */
    if (op == 0xddu) return z80_execute_ixiy(z, 1);
    if (op == 0xfdu) return z80_execute_ixiy(z, 0);

    if (op == 0xedu) {
        return z80_execute_ed(z);
    }

    if (op == 0xcbu) {
        int d = z80_fetch_signed8(z);
        uint8_t cb_op = z80_fetch8(z);
        uint16_t addr = (uint16_t)(z80_get_idx(z, is_ix) + d);
        return z80_execute_cb_indexed(z, addr, cb_op);
    }

    switch (op) {
    case 0x21u: /* LD IX/IY,nn */
        z80_set_idx(z, is_ix, z80_fetch16(z));
        return 14;
    case 0x22u: { /* LD (nn),IX/IY */
        uint16_t addr = z80_fetch16(z);
        z80_mem_write16(z, addr, z80_get_idx(z, is_ix));
        return 20;
    }
    case 0x2au: { /* LD IX/IY,(nn) */
        uint16_t addr = z80_fetch16(z);
        z80_set_idx(z, is_ix, z80_mem_read16(z, addr));
        return 20;
    }
    case 0x23u: /* INC IX/IY */
        z80_set_idx(z, is_ix, (uint16_t)(z80_get_idx(z, is_ix) + 1u));
        return 10;
    case 0x2bu: /* DEC IX/IY */
        z80_set_idx(z, is_ix, (uint16_t)(z80_get_idx(z, is_ix) - 1u));
        return 10;
    case 0xe1u: /* POP IX/IY */
        z80_set_idx(z, is_ix, z80_pop16(z));
        return 14;
    case 0xe5u: /* PUSH IX/IY */
        z80_push16(z, z80_get_idx(z, is_ix));
        return 15;
    case 0xf9u: /* LD SP,IX/IY */
        z->sp = z80_get_idx(z, is_ix);
        return 10;
    case 0xe3u: { /* EX (SP),IX/IY */
        uint16_t tmp = z80_mem_read16(z, z->sp);
        z80_mem_write16(z, z->sp, z80_get_idx(z, is_ix));
        z80_set_idx(z, is_ix, tmp);
        return 23;
    }
    case 0xe9u: /* JP (IX/IY) */
        z->pc = z80_get_idx(z, is_ix);
        return 8;
    case 0x09u: case 0x19u: case 0x29u: case 0x39u: { /* ADD IX/IY,rr */
        uint16_t base = z80_get_idx(z, is_ix);
        uint16_t rhs = (op == 0x09u) ? z80_get_bc(z) :
                       (op == 0x19u) ? z80_get_de(z) :
                       (op == 0x29u) ? base : z->sp;
        unsigned res = (unsigned)base + rhs;
        unsigned carry_bits = (unsigned)base ^ rhs ^ res;
        uint8_t f = (uint8_t)(z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV));

        if ((carry_bits & 0x1000u) != 0u) f |= Z80_FLAG_H;
        if (res > 0xffffu) f |= Z80_FLAG_C;
        z->f = f;
        z80_set_idx(z, is_ix, (uint16_t)(res & 0xffffu));
        return 15;
    }
    case 0x34u: { /* INC (IX+d) */
        int d = z80_fetch_signed8(z);
        uint16_t addr = (uint16_t)(z80_get_idx(z, is_ix) + d);
        uint8_t val = z80_mem_read(z, addr);
        z80_mem_write(z, addr, z80_inc8(z, val));
        return 23;
    }
    case 0x35u: { /* DEC (IX+d) */
        int d = z80_fetch_signed8(z);
        uint16_t addr = (uint16_t)(z80_get_idx(z, is_ix) + d);
        uint8_t val = z80_mem_read(z, addr);
        z80_mem_write(z, addr, z80_dec8(z, val));
        return 23;
    }
    case 0x36u: { /* LD (IX+d),n */
        int d = z80_fetch_signed8(z);
        uint8_t val = z80_fetch8(z);
        uint16_t addr = (uint16_t)(z80_get_idx(z, is_ix) + d);
        z80_mem_write(z, addr, val);
        return 19;
    }
    case 0x46u: case 0x4eu: case 0x56u: case 0x5eu:
    case 0x66u: case 0x6eu: case 0x7eu: { /* LD r,(IX+d) */
        int d = z80_fetch_signed8(z);
        uint16_t addr = (uint16_t)(z80_get_idx(z, is_ix) + d);
        uint8_t val = z80_mem_read(z, addr);
        unsigned r_idx = (unsigned)((op - 0x40u) >> 3);
        z80_set_reg_idx(z, r_idx, val);
        return 19;
    }
    case 0x70u: case 0x71u: case 0x72u: case 0x73u:
    case 0x74u: case 0x75u: case 0x77u: { /* LD (IX+d),r */
        int d = z80_fetch_signed8(z);
        uint16_t addr = (uint16_t)(z80_get_idx(z, is_ix) + d);
        unsigned r_idx = (unsigned)(op & 0x07u);
        z80_mem_write(z, addr, z80_get_reg_idx(z, r_idx));
        return 19;
    }
    case 0x86u: case 0x8eu: case 0x96u: case 0x9eu:
    case 0xa6u: case 0xaeu: case 0xb6u: case 0xbeu: { /* ALU A,(IX+d) */
        int d = z80_fetch_signed8(z);
        uint16_t addr = (uint16_t)(z80_get_idx(z, is_ix) + d);
        uint8_t val = z80_mem_read(z, addr);

        switch (op) {
        case 0x86u: z80_add8(z, val); break;
        case 0x8eu: z80_adc8(z, val); break;
        case 0x96u: z80_sub8(z, val); break;
        case 0x9eu: z80_sbc8(z, val); break;
        case 0xa6u: z80_and8(z, val); break;
        case 0xaeu: z80_xor8(z, val); break;
        case 0xb6u: z80_or8(z, val); break;
        case 0xbeu: z80_cp8(z, val); break;
        default: break;
        }
        return 19;
    }
    default:
        return z80_execute_opcode(z, op);
    }
}

/* ------------------------------------------------------------------------- */
/* Main opcode execution.                                                   */
/* ------------------------------------------------------------------------- */

static int z80_execute_opcode(z80 *z, uint8_t op)
{
    /* LD r,r' / LD r,(HL) / LD (HL),r / HALT. */
    if (op >= 0x40u && op <= 0x7fu) {
        unsigned dest;
        unsigned src;
        uint8_t val;

        if (op == 0x76u) {
            z->halted = 1u;
            return 4;
        }

        dest = (unsigned)((op >> 3) & 0x07u);
        src = (unsigned)(op & 0x07u);
        val = z80_get_reg_idx(z, src);
        z80_set_reg_idx(z, dest, val);
        return (dest == 6u || src == 6u) ? 7 : 4;
    }

    /* ALU A,r / ALU A,(HL). */
    if (op >= 0x80u && op <= 0xbfu) {
        unsigned src = (unsigned)(op & 0x07u);
        unsigned group = (unsigned)((op >> 3) & 0x07u);
        uint8_t val = (src == 6u) ? z80_mem_read(z, z80_get_hl(z)) :
                                    z80_get_reg_idx(z, src);

        switch (group) {
        case 0u: z80_add8(z, val); break;
        case 1u: z80_adc8(z, val); break;
        case 2u: z80_sub8(z, val); break;
        case 3u: z80_sbc8(z, val); break;
        case 4u: z80_and8(z, val); break;
        case 5u: z80_xor8(z, val); break;
        case 6u: z80_or8(z, val); break;
        case 7u: z80_cp8(z, val); break;
        default: break;
        }
        return src == 6u ? 7 : 4;
    }

    switch (op) {
    case 0x00u: /* NOP */
        return 4;

    /* 0x00 - 0x0f */
    case 0x01u: /* LD BC,nn */
        z80_set_bc(z, z80_fetch16(z));
        return 10;
    case 0x02u: /* LD (BC),A */
        z80_mem_write(z, z80_get_bc(z), z->a);
        return 7;
    case 0x03u: /* INC BC */
        z80_set_bc(z, (uint16_t)(z80_get_bc(z) + 1u));
        return 6;
    case 0x04u: /* INC B */
        z->b = z80_inc8(z, z->b);
        return 4;
    case 0x05u: /* DEC B */
        z->b = z80_dec8(z, z->b);
        return 4;
    case 0x06u: /* LD B,n */
        z->b = z80_fetch8(z);
        return 7;
    case 0x07u: { /* RLCA */
        int c = (z->a & 0x80u) != 0u;
        z->a = (uint8_t)((z->a << 1) | (c ? 1u : 0u));
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV)) |
                         (c ? Z80_FLAG_C : 0u) |
                         (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
        return 4;
    }
    case 0x08u: { /* EX AF,AF' */
        uint8_t tmp_a = z->a;
        uint8_t tmp_f = z->f;
        z->a = z->a_prime;
        z->a_prime = tmp_a;
        z->f = z->f_prime;
        z->f_prime = tmp_f;
        return 4;
    }
    case 0x09u: /* ADD HL,BC */
        z80_add_hl(z, z80_get_bc(z));
        return 11;
    case 0x0au: /* LD A,(BC) */
        z->a = z80_mem_read(z, z80_get_bc(z));
        return 7;
    case 0x0bu: /* DEC BC */
        z80_set_bc(z, (uint16_t)(z80_get_bc(z) - 1u));
        return 6;
    case 0x0cu: /* INC C */
        z->c = z80_inc8(z, z->c);
        return 4;
    case 0x0du: /* DEC C */
        z->c = z80_dec8(z, z->c);
        return 4;
    case 0x0eu: /* LD C,n */
        z->c = z80_fetch8(z);
        return 7;
    case 0x0fu: { /* RRCA */
        int c = (z->a & 0x01u) != 0u;
        z->a = (uint8_t)((z->a >> 1) | (c ? 0x80u : 0u));
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV)) |
                         (c ? Z80_FLAG_C : 0u) |
                         (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
        return 4;
    }

    /* 0x10 - 0x1f */
    case 0x10u: { /* DJNZ e */
        int offset = z80_fetch_signed8(z);
        z->b = (uint8_t)(z->b - 1u);
        if (z->b != 0u) {
            z->pc = (uint16_t)(z->pc + offset);
            return 13;
        }
        return 8;
    }
    case 0x11u: /* LD DE,nn */
        z80_set_de(z, z80_fetch16(z));
        return 10;
    case 0x12u: /* LD (DE),A */
        z80_mem_write(z, z80_get_de(z), z->a);
        return 7;
    case 0x13u: /* INC DE */
        z80_set_de(z, (uint16_t)(z80_get_de(z) + 1u));
        return 6;
    case 0x14u: /* INC D */
        z->d = z80_inc8(z, z->d);
        return 4;
    case 0x15u: /* DEC D */
        z->d = z80_dec8(z, z->d);
        return 4;
    case 0x16u: /* LD D,n */
        z->d = z80_fetch8(z);
        return 7;
    case 0x17u: { /* RLA */
        int old_c = (z->f & Z80_FLAG_C) != 0u;
        int new_c = (z->a & 0x80u) != 0u;
        z->a = (uint8_t)((z->a << 1) | (old_c ? 1u : 0u));
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV)) |
                         (new_c ? Z80_FLAG_C : 0u) |
                         (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
        return 4;
    }
    case 0x18u: { /* JR e */
        int offset = z80_fetch_signed8(z);
        z->pc = (uint16_t)(z->pc + offset);
        return 12;
    }
    case 0x19u: /* ADD HL,DE */
        z80_add_hl(z, z80_get_de(z));
        return 11;
    case 0x1au: /* LD A,(DE) */
        z->a = z80_mem_read(z, z80_get_de(z));
        return 7;
    case 0x1bu: /* DEC DE */
        z80_set_de(z, (uint16_t)(z80_get_de(z) - 1u));
        return 6;
    case 0x1cu: /* INC E */
        z->e = z80_inc8(z, z->e);
        return 4;
    case 0x1du: /* DEC E */
        z->e = z80_dec8(z, z->e);
        return 4;
    case 0x1eu: /* LD E,n */
        z->e = z80_fetch8(z);
        return 7;
    case 0x1fu: { /* RRA */
        int old_c = (z->f & Z80_FLAG_C) != 0u;
        int new_c = (z->a & 0x01u) != 0u;
        z->a = (uint8_t)((z->a >> 1) | (old_c ? 0x80u : 0u));
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV)) |
                         (new_c ? Z80_FLAG_C : 0u) |
                         (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
        return 4;
    }

    /* 0x20 - 0x2f */
    case 0x20u: { /* JR NZ,e */
        int offset = z80_fetch_signed8(z);
        if ((z->f & Z80_FLAG_Z) == 0u) {
            z->pc = (uint16_t)(z->pc + offset);
            return 12;
        }
        return 7;
    }
    case 0x21u: /* LD HL,nn */
        z80_set_hl(z, z80_fetch16(z));
        return 10;
    case 0x22u: { /* LD (nn),HL */
        uint16_t addr = z80_fetch16(z);
        z80_mem_write16(z, addr, z80_get_hl(z));
        return 16;
    }
    case 0x23u: /* INC HL */
        z80_set_hl(z, (uint16_t)(z80_get_hl(z) + 1u));
        return 6;
    case 0x24u: /* INC H */
        z->h = z80_inc8(z, z->h);
        return 4;
    case 0x25u: /* DEC H */
        z->h = z80_dec8(z, z->h);
        return 4;
    case 0x26u: /* LD H,n */
        z->h = z80_fetch8(z);
        return 7;
    case 0x27u: /* DAA */
        z80_daa(z);
        return 4;
    case 0x28u: { /* JR Z,e */
        int offset = z80_fetch_signed8(z);
        if ((z->f & Z80_FLAG_Z) != 0u) {
            z->pc = (uint16_t)(z->pc + offset);
            return 12;
        }
        return 7;
    }
    case 0x29u: /* ADD HL,HL */
        z80_add_hl(z, z80_get_hl(z));
        return 11;
    case 0x2au: { /* LD HL,(nn) */
        uint16_t addr = z80_fetch16(z);
        z80_set_hl(z, z80_mem_read16(z, addr));
        return 16;
    }
    case 0x2bu: /* DEC HL */
        z80_set_hl(z, (uint16_t)(z80_get_hl(z) - 1u));
        return 6;
    case 0x2cu: /* INC L */
        z->l = z80_inc8(z, z->l);
        return 4;
    case 0x2du: /* DEC L */
        z->l = z80_dec8(z, z->l);
        return 4;
    case 0x2eu: /* LD L,n */
        z->l = z80_fetch8(z);
        return 7;
    case 0x2fu: { /* CPL */
        z->a = (uint8_t)(~z->a);
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV | Z80_FLAG_C)) |
                         Z80_FLAG_H | Z80_FLAG_N |
                         (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
        return 4;
    }

    /* 0x30 - 0x3f */
    case 0x30u: { /* JR NC,e */
        int offset = z80_fetch_signed8(z);
        if ((z->f & Z80_FLAG_C) == 0u) {
            z->pc = (uint16_t)(z->pc + offset);
            return 12;
        }
        return 7;
    }
    case 0x31u: /* LD SP,nn */
        z->sp = z80_fetch16(z);
        return 10;
    case 0x32u: { /* LD (nn),A */
        uint16_t addr = z80_fetch16(z);
        z80_mem_write(z, addr, z->a);
        return 13;
    }
    case 0x33u: /* INC SP */
        z->sp = (uint16_t)(z->sp + 1u);
        return 6;
    case 0x34u: { /* INC (HL) */
        uint16_t addr = z80_get_hl(z);
        uint8_t val = z80_mem_read(z, addr);
        z80_mem_write(z, addr, z80_inc8(z, val));
        return 11;
    }
    case 0x35u: { /* DEC (HL) */
        uint16_t addr = z80_get_hl(z);
        uint8_t val = z80_mem_read(z, addr);
        z80_mem_write(z, addr, z80_dec8(z, val));
        return 11;
    }
    case 0x36u: { /* LD (HL),n */
        uint16_t addr = z80_get_hl(z);
        uint8_t val = z80_fetch8(z);
        z80_mem_write(z, addr, val);
        return 10;
    }
    case 0x37u: /* SCF */
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV)) |
                         Z80_FLAG_C |
                         (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
        return 4;
    case 0x38u: { /* JR C,e */
        int offset = z80_fetch_signed8(z);
        if ((z->f & Z80_FLAG_C) != 0u) {
            z->pc = (uint16_t)(z->pc + offset);
            return 12;
        }
        return 7;
    }
    case 0x39u: /* ADD HL,SP */
        z80_add_hl(z, z->sp);
        return 11;
    case 0x3au: { /* LD A,(nn) */
        uint16_t addr = z80_fetch16(z);
        z->a = z80_mem_read(z, addr);
        return 13;
    }
    case 0x3bu: /* DEC SP */
        z->sp = (uint16_t)(z->sp - 1u);
        return 6;
    case 0x3cu: /* INC A */
        z->a = z80_inc8(z, z->a);
        return 4;
    case 0x3du: /* DEC A */
        z->a = z80_dec8(z, z->a);
        return 4;
    case 0x3eu: /* LD A,n */
        z->a = z80_fetch8(z);
        return 7;
    case 0x3fu: { /* CCF */
        int old_c = (z->f & Z80_FLAG_C) != 0u;
        z->f = (uint8_t)((z->f & (Z80_FLAG_S | Z80_FLAG_Z | Z80_FLAG_PV)) |
                         (old_c ? Z80_FLAG_H : 0u) |
                         (old_c ? 0u : Z80_FLAG_C) |
                         (z->a & (Z80_FLAG_Y | Z80_FLAG_X)));
        return 4;
    }

    /* 0xc0 - 0xcf */
    case 0xc0u: /* RET NZ */
        if ((z->f & Z80_FLAG_Z) == 0u) {
            z->pc = z80_pop16(z);
            return 11;
        }
        return 5;
    case 0xc1u: /* POP BC */
        z80_set_bc(z, z80_pop16(z));
        return 10;
    case 0xc2u: { /* JP NZ,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_Z) == 0u) z->pc = addr;
        return 10;
    }
    case 0xc3u: /* JP nn */
        z->pc = z80_fetch16(z);
        return 10;
    case 0xc4u: { /* CALL NZ,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_Z) == 0u) {
            z80_push16(z, z->pc);
            z->pc = addr;
            return 17;
        }
        return 10;
    }
    case 0xc5u: /* PUSH BC */
        z80_push16(z, z80_get_bc(z));
        return 11;
    case 0xc6u: /* ADD A,n */
        z80_add8(z, z80_fetch8(z));
        return 7;
    case 0xc7u: /* RST 00h */
        z80_push16(z, z->pc);
        z->pc = 0x0000u;
        return 11;
    case 0xc8u: /* RET Z */
        if ((z->f & Z80_FLAG_Z) != 0u) {
            z->pc = z80_pop16(z);
            return 11;
        }
        return 5;
    case 0xc9u: /* RET */
        z->pc = z80_pop16(z);
        return 10;
    case 0xcau: { /* JP Z,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_Z) != 0u) z->pc = addr;
        return 10;
    }
    case 0xcbu: /* CB prefix */
        return z80_execute_cb(z);
    case 0xccu: { /* CALL Z,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_Z) != 0u) {
            z80_push16(z, z->pc);
            z->pc = addr;
            return 17;
        }
        return 10;
    }
    case 0xcdu: { /* CALL nn */
        uint16_t addr = z80_fetch16(z);
        z80_push16(z, z->pc);
        z->pc = addr;
        return 17;
    }
    case 0xceu: /* ADC A,n */
        z80_adc8(z, z80_fetch8(z));
        return 7;
    case 0xcfu: /* RST 08h */
        z80_push16(z, z->pc);
        z->pc = 0x0008u;
        return 11;

    /* 0xd0 - 0xdf */
    case 0xd0u: /* RET NC */
        if ((z->f & Z80_FLAG_C) == 0u) {
            z->pc = z80_pop16(z);
            return 11;
        }
        return 5;
    case 0xd1u: /* POP DE */
        z80_set_de(z, z80_pop16(z));
        return 10;
    case 0xd2u: { /* JP NC,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_C) == 0u) z->pc = addr;
        return 10;
    }
    case 0xd3u: { /* OUT (n),A */
        uint8_t port = z80_fetch8(z);
        z80_io_write(z, (uint16_t)(((uint16_t)z->a << 8) | port), z->a);
        return 11;
    }
    case 0xd4u: { /* CALL NC,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_C) == 0u) {
            z80_push16(z, z->pc);
            z->pc = addr;
            return 17;
        }
        return 10;
    }
    case 0xd5u: /* PUSH DE */
        z80_push16(z, z80_get_de(z));
        return 11;
    case 0xd6u: /* SUB n */
        z80_sub8(z, z80_fetch8(z));
        return 7;
    case 0xd7u: /* RST 10h */
        z80_push16(z, z->pc);
        z->pc = 0x0010u;
        return 11;
    case 0xd8u: /* RET C */
        if ((z->f & Z80_FLAG_C) != 0u) {
            z->pc = z80_pop16(z);
            return 11;
        }
        return 5;
    case 0xd9u: { /* EXX */
        uint8_t tmp;
        tmp = z->b; z->b = z->b_prime; z->b_prime = tmp;
        tmp = z->c; z->c = z->c_prime; z->c_prime = tmp;
        tmp = z->d; z->d = z->d_prime; z->d_prime = tmp;
        tmp = z->e; z->e = z->e_prime; z->e_prime = tmp;
        tmp = z->h; z->h = z->h_prime; z->h_prime = tmp;
        tmp = z->l; z->l = z->l_prime; z->l_prime = tmp;
        return 4;
    }
    case 0xdau: { /* JP C,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_C) != 0u) z->pc = addr;
        return 10;
    }
    case 0xdbu: { /* IN A,(n) */
        uint8_t port = z80_fetch8(z);
        uint16_t io_port = (uint16_t)(((uint16_t)z->a << 8) | port);
        z->a = z80_io_read(z, io_port);
        return 11;
    }
    case 0xdcu: { /* CALL C,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_C) != 0u) {
            z80_push16(z, z->pc);
            z->pc = addr;
            return 17;
        }
        return 10;
    }
    case 0xddu: /* DD prefix */
        return z80_execute_ixiy(z, 1);
    case 0xdeu: /* SBC A,n */
        z80_sbc8(z, z80_fetch8(z));
        return 7;
    case 0xdfu: /* RST 18h */
        z80_push16(z, z->pc);
        z->pc = 0x0018u;
        return 11;

    /* 0xe0 - 0xef */
    case 0xe0u: /* RET PO */
        if ((z->f & Z80_FLAG_PV) == 0u) {
            z->pc = z80_pop16(z);
            return 11;
        }
        return 5;
    case 0xe1u: /* POP HL */
        z80_set_hl(z, z80_pop16(z));
        return 10;
    case 0xe2u: { /* JP PO,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_PV) == 0u) z->pc = addr;
        return 10;
    }
    case 0xe3u: { /* EX (SP),HL */
        uint16_t old_hl = z80_get_hl(z);
        uint16_t val = z80_mem_read16(z, z->sp);
        z80_mem_write16(z, z->sp, old_hl);
        z80_set_hl(z, val);
        return 19;
    }
    case 0xe4u: { /* CALL PO,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_PV) == 0u) {
            z80_push16(z, z->pc);
            z->pc = addr;
            return 17;
        }
        return 10;
    }
    case 0xe5u: /* PUSH HL */
        z80_push16(z, z80_get_hl(z));
        return 11;
    case 0xe6u: /* AND n */
        z80_and8(z, z80_fetch8(z));
        return 7;
    case 0xe7u: /* RST 20h */
        z80_push16(z, z->pc);
        z->pc = 0x0020u;
        return 11;
    case 0xe8u: /* RET PE */
        if ((z->f & Z80_FLAG_PV) != 0u) {
            z->pc = z80_pop16(z);
            return 11;
        }
        return 5;
    case 0xe9u: /* JP (HL) */
        z->pc = z80_get_hl(z);
        return 4;
    case 0xeau: { /* JP PE,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_PV) != 0u) z->pc = addr;
        return 10;
    }
    case 0xebu: { /* EX DE,HL */
        uint16_t old_de = z80_get_de(z);
        uint16_t old_hl = z80_get_hl(z);
        z80_set_de(z, old_hl);
        z80_set_hl(z, old_de);
        return 4;
    }
    case 0xecu: { /* CALL PE,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_PV) != 0u) {
            z80_push16(z, z->pc);
            z->pc = addr;
            return 17;
        }
        return 10;
    }
    case 0xedu: /* ED prefix */
        return z80_execute_ed(z);
    case 0xeeu: /* XOR n */
        z80_xor8(z, z80_fetch8(z));
        return 7;
    case 0xefu: /* RST 28h */
        z80_push16(z, z->pc);
        z->pc = 0x0028u;
        return 11;

    /* 0xf0 - 0xff */
    case 0xf0u: /* RET P */
        if ((z->f & Z80_FLAG_S) == 0u) {
            z->pc = z80_pop16(z);
            return 11;
        }
        return 5;
    case 0xf1u: /* POP AF */
        z80_set_af(z, z80_pop16(z));
        return 10;
    case 0xf2u: { /* JP P,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_S) == 0u) z->pc = addr;
        return 10;
    }
    case 0xf3u: /* DI */
        z->iff1 = 0u;
        z->iff2 = 0u;
        return 4;
    case 0xf4u: { /* CALL P,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_S) == 0u) {
            z80_push16(z, z->pc);
            z->pc = addr;
            return 17;
        }
        return 10;
    }
    case 0xf5u: /* PUSH AF */
        z80_push16(z, z80_get_af(z));
        return 11;
    case 0xf6u: /* OR n */
        z80_or8(z, z80_fetch8(z));
        return 7;
    case 0xf7u: /* RST 30h */
        z80_push16(z, z->pc);
        z->pc = 0x0030u;
        return 11;
    case 0xf8u: /* RET M */
        if ((z->f & Z80_FLAG_S) != 0u) {
            z->pc = z80_pop16(z);
            return 11;
        }
        return 5;
    case 0xf9u: /* LD SP,HL */
        z->sp = z80_get_hl(z);
        return 6;
    case 0xfau: { /* JP M,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_S) != 0u) z->pc = addr;
        return 10;
    }
    case 0xfbu: /* EI */
        z->iff1 = 1u;
        z->iff2 = 1u;
        z->ei_delay = 2u;
        return 4;
    case 0xfcu: { /* CALL M,nn */
        uint16_t addr = z80_fetch16(z);
        if ((z->f & Z80_FLAG_S) != 0u) {
            z80_push16(z, z->pc);
            z->pc = addr;
            return 17;
        }
        return 10;
    }
    case 0xfdu: /* FD prefix */
        return z80_execute_ixiy(z, 0);
    case 0xfeu: /* CP n */
        z80_cp8(z, z80_fetch8(z));
        return 7;
    case 0xffu: /* RST 38h */
        z80_push16(z, z->pc);
        z->pc = 0x0038u;
        return 11;

    default:
        return 4;
    }
}

/* ------------------------------------------------------------------------- */
/* Interrupt handling.                                                      */
/* ------------------------------------------------------------------------- */

static void z80_increment_r(z80 *z)
{
    z->r = (uint8_t)((z->r & 0x80u) | ((z->r + 1u) & 0x7fu));
}

static int z80_take_nmi(z80 *z, uint16_t ret_pc)
{
    z->nmi_pending = 0u;
    z->halted = 0u;
    z->iff1 = 0u;                    /* IFF2 is retained for RETN */

    z80_increment_r(z);
    z80_push16(z, ret_pc);
    z->pc = 0x0066u;
    return 11;
}

static int z80_take_irq(z80 *z, uint16_t ret_pc)
{
    uint8_t data = z->irq_data;

    z->irq_pending = 0u;
    z->halted = 0u;
    z->ei_delay = 0u;
    z->iff1 = 0u;
    z->iff2 = 0u;

    z80_increment_r(z);

    if (z->im == 0u) {
        /* Mode 0: the byte supplied by the interrupting device is executed as
         * an opcode at the interrupt-acknowledge boundary.  Fixed 13 T-state
         * response, matching the standard Z80 ack timing for RST-style
         * vectors. */
        (void)z80_execute_opcode(z, data);
        return 13;
    }

    z80_push16(z, ret_pc);

    if (z->im == 1u) {
        z->pc = 0x0038u;
        return 13;
    }

    /* Mode 2: vector = (I << 8) | data; call through the vector table. */
    {
        uint16_t vector = (uint16_t)(((uint16_t)z->i << 8) | data);
        z->pc = z80_mem_read16(z, vector);
        return 19;
    }
}

/* ------------------------------------------------------------------------- */
/* Public API.                                                              */
/* ------------------------------------------------------------------------- */

void z80_init(z80 *z)
{
    memset(z, 0, sizeof(*z));
    z80_reset(z);
}

void z80_reset(z80 *z)
{
    z->a = 0u;
    z->f = 0u;
    z->b = 0u;
    z->c = 0u;
    z->d = 0u;
    z->e = 0u;
    z->h = 0u;
    z->l = 0u;

    z->a_prime = 0u;
    z->f_prime = 0u;
    z->b_prime = 0u;
    z->c_prime = 0u;
    z->d_prime = 0u;
    z->e_prime = 0u;
    z->h_prime = 0u;
    z->l_prime = 0u;

    z->ix = 0u;
    z->iy = 0u;
    z->sp = 0xffffu;
    z->pc = 0x0000u;

    z->i = 0u;
    z->r = 0u;
    z->iff1 = 0u;
    z->iff2 = 0u;
    z->im = 1u;
    z->halted = 0u;

    z->irq_pending = 0u;
    z->irq_data = 0u;
    z->nmi_pending = 0u;
    z->ei_delay = 0u;
}

void z80_set_bus(z80 *z, void *ctx,
                 uint8_t (*read)(void *ctx, uint16_t addr),
                 void (*write)(void *ctx, uint16_t addr, uint8_t value))
{
    z->bus_ctx = ctx;
    z->bus_read = read;
    z->bus_write = write;
}

void z80_set_io_bus(z80 *z, void *ctx,
                    uint8_t (*read)(void *ctx, uint16_t port),
                    void (*write)(void *ctx, uint16_t port, uint8_t value))
{
    z->io_ctx = ctx;
    z->io_read = read;
    z->io_write = write;
}

uint8_t z80_io_read(z80 *z, uint16_t port)
{
    if (z->io_read != 0) {
        return (uint8_t)(z->io_read(z->io_ctx, port) & 0xffu);
    }
    return 0u;
}

void z80_io_write(z80 *z, uint16_t port, uint8_t value)
{
    if (z->io_write != 0) {
        z->io_write(z->io_ctx, port, value);
    }
}

void z80_irq(z80 *z, uint8_t data)
{
    z->irq_data = data;
    z->irq_pending = 1u;
}

void z80_nmi(z80 *z)
{
    z->nmi_pending = 1u;
}

int z80_step(z80 *z)
{
    uint16_t PCI = z->pc;
    uint8_t OP;
    int cycles;

    if (z->nmi_pending != 0u) {
        return z80_take_nmi(z, PCI);
    }

    if (z->irq_pending != 0u && z->iff1 != 0u && z->ei_delay == 0u) {
        return z80_take_irq(z, PCI);
    }

    if (z->halted != 0u) {
        z80_increment_r(z);
        if (z->ei_delay != 0u) {
            z->ei_delay--;
        }
        return 4;
    }

    OP = z80_fetch8(z);
    cycles = z80_execute_opcode(z, OP);

    if (z->ei_delay != 0u) {
        z->ei_delay--;
    }

    return cycles;
}
