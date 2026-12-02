/*
 * PENTAX PRIME IV board: the K-1 Mark II's release drive, the mirror motor
 * and the shutter-charge motor with their cam switches (PentaxBody.drive).
 *
 * FACT (K-1 II 2.51 image B, ReleaseDriveService FUN_4057fe10 and its
 * helpers; pins dumped from the service's DDIM port and PWM objects):
 *  - Each motor is an H-bridge on two PWM channels of the PPG unit af.c
 *    also models (cycle +4, duty +8, control +0xC): the mirror motor on
 *    0x2C012030 / 0x2C012040 (service +0x4A0 / +0x4A4), the charge motor
 *    on 0x2C012830 / 0x2C012840 (+0x4A8 / +0x4AC). B drives a motor with
 *    one channel held low (0x200) and the other PWM'd (FUN_40578f50,
 *    FUN_40577c34, ramped by FUN_4057a4f8 / FUN_40579bc8), brakes with
 *    both held (FUN_40577a08, FUN_40578d84) and stops a run with a short
 *    reverse drive (FUN_405791d0). Both runs of each motor turn it the
 *    same way: mirror +0x4A4 low, charge +0x4AC low.
 *  - Two cam switches per motor, read as GPIO inputs on B's drive tick
 *    (reload timer ch4, IRQ 0x84, every 100 us: FUN_40577a34 posts drive
 *    flag 1): mirror P4.1 (0xD0002010 b1, +0x460) and P3.7 (0xD000200C
 *    b7, +0x464); charge P6.2 (0xD0002018 b2, +0x468) and P6.1
 *    (0xD0002018 b1, +0x46C).
 *  - Mirror up (drive states 1 and 6, FUN_4057a560) counts both edges of
 *    P4.1 while P3.7 is high (a low P3.7 zeroes the count): at 4 it brakes
 *    for 30 ticks, drives again and at 5 stops. Mirror down (states 2 and
 *    7, FUN_405793ec) counts P3.7's edges while P4.1 is high: brake at 2,
 *    stop at 5. The charge motor does the same with P6.2 counted while
 *    P6.1 is high (up: 2 then 5, FUN_40579ea0 / FUN_40578a4c) and P6.1
 *    while P6.2 is high (down: 4 then 5, FUN_40577fec). A run that sees
 *    no end in 1000 (mirror) or 2000 (charge) ticks is cut as an error
 *    (+0x534 / +0x533). Live-view entry (state 6, FUN_4057a794) skips the
 *    mirror when P4.1 reads low: low is the mirror up.
 * INF: so each cam turns once per up and down run, the same way: from rest
 * (counted switch high, gate low) the gate rises, the counted one toggles
 * five times and ends low (up), then rises again, and the gate toggles
 * five times and ends low (down, rest). Traced runs: viewfinder stills
 * (states 1, 2), live-view entry (6: both motors up, the mirror stays up),
 * a live-view still (the charge motor only: down, up, down) and exit (7:
 * both down), no run cut.
 * ponytail: the cam is a list of switch edges in drive units (drv_cam),
 * the motor a first-order speed (DRV_TAU driving, DRV_TAU_BRAKE braking)
 * with DRV_UPS units per second at full drive; the real geometry and
 * speeds are unknown and these are the calibration knobs. The motor is
 * brought up to date only when B reads a switch or writes a channel.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/timer.h"
#include "pentax.h"

#define R(a) ldl_le_p(pentax_w2c + ((a) - 0x2C000000))

#define DRV_UPS 250.0           /* cam units per second at full drive */
#define DRV_TAU 0.003           /* s, speed time constant, driving */
#define DRV_TAU_BRAKE 0.0005    /* s, braking (both outputs equal) */
#define DRV_TURN 12.0           /* units per cam turn */

/*
 * One cam turn, from rest (counted switch high, gate low): the edges at
 * these positions toggle the counted switch or the gate.
 */
static const struct {
    double at;
    bool gate;
} drv_cam[] = {
    { 0.5, true },                                  /* up: gate rises */
    { 1.5 }, { 2.5 }, { 3.5 }, { 4.5 }, { 5.5 },    /* counted x5, ends low */
    { 6.2 },                                        /* down: counted rises */
    { 6.7, true }, { 7.7, true }, { 8.7, true },    /* gate x5, ends low */
    { 9.7, true }, { 10.7, true },
};

typedef struct {
    hwaddr pwm[2];              /* the channel held low to turn it */
    hwaddr pin[2];              /* GPIO word of the counted, gate switch */
    uint32_t bit[2];
    double pos, v;              /* units, units/s */
    int64_t t;
} DrvMotor;

static DrvMotor drv_m[2] = {
    { { 0x2C012040, 0x2C012030 }, { 0xD0002010, 0xD000200C }, { 2, 0x80 } },
    { { 0x2C012840, 0x2C012830 }, { 0xD0002018, 0xD0002018 }, { 4, 2 } },
};

/* the fraction of time channel ch drives (its output low), as af.c's */
static double drv_low(hwaddr ch)
{
    uint32_t c = R(ch + 0xC);
    double h;

    if (c & 0x200) {
        return c & 1 ? 0 : 1;   /* held at OSEL's level */
    }
    if (!(c & 0x8000)) {
        return 0;
    }
    h = MIN(1.0, ((R(ch + 8) & 0xFFFF) + 1.0) / ((R(ch + 4) & 0xFFFF) + 1.0));
    return c & 1 ? h : 1 - h;
}

static void drv_update(DrvMotor *m)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double v = (drv_low(m->pwm[0]) - drv_low(m->pwm[1])) * DRV_UPS;
    double tau = v ? DRV_TAU : DRV_TAU_BRAKE;
    double dt = m->t ? (now - m->t) / 1e9 : 0, e = exp(-dt / tau);

    m->pos += v * dt + (m->v - v) * tau * (1 - e);
    m->v = v + (m->v - v) * e;
    m->t = now;
}

/* switch levels at the motor's position: bit 0 counted, bit 1 gate */
static unsigned drv_switches(const DrvMotor *m)
{
    double p = fmod(m->pos, DRV_TURN);
    unsigned s = 1;

    if (p < 0) {
        p += DRV_TURN;
    }
    for (int i = 0; i < ARRAY_SIZE(drv_cam) && drv_cam[i].at <= p; i++) {
        s ^= drv_cam[i].gate ? 2 : 1;
    }
    return s;
}

/* A PWM register write: bring the motors to now under the old drive. */
void pentax_drive_sync(hwaddr pa)
{
    if (pentax_body->drive &&
        ((pa >= 0x2C012030 && pa < 0x2C012050) ||
         (pa >= 0x2C012830 && pa < 0x2C012850))) {
        drv_update(&drv_m[pa >= 0x2C012800]);
    }
}

/* B reads GPIO word pa: the cam switches on it */
uint32_t pentax_drive_gpio(hwaddr pa, uint32_t word)
{
    if (!pentax_body->drive) {
        return word;
    }
    for (int i = 0; i < 2; i++) {
        DrvMotor *m = &drv_m[i];

        if (pa != m->pin[0] && pa != m->pin[1]) {
            continue;
        }
        drv_update(m);
        for (int k = 0; k < 2; k++) {
            if (pa == m->pin[k]) {
                word = (word & ~m->bit[k]) |
                       (drv_switches(m) >> k & 1 ? m->bit[k] : 0);
            }
        }
    }
    return word;
}
