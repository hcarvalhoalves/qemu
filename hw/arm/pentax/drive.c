/*
 * PENTAX PRIME IV board: the release drive, the motors that move the
 * mirror and charge the shutter and their cam switches (PentaxBody.drive:
 * 1 the K-1 Mark II's, 2 the KP's).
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
 *
 * FACT (KP 1.31 image B, its ReleaseDriveService task 0x4035ae4c; objects
 * dumped at the drive start 0x40359e38): one motor, on the K-1 II's mirror
 * channels 0x2C012030 / 0x2C012040 (driver object +0x70; 0x2C012830 is
 * not a motor on the KP), with four switches read on EXIU edges, each
 * edge counted by the switch's own encoder object (+0x28, FUN_403526a0)
 * and re-arming the other of its pair (count 0, or -1 when low,
 * FUN_4035286c): P4.1 (EXIU ch 1, +0x78), P3.7 (ch 11, +0x7C), P6.2 (ch
 * 13, +0x80), P6.1 (ch 12, +0x84). Its drive tick is 1 ms on timer ch4
 * and the curtain timer ch0 interrupts (kp.c). Three runs, parameters
 * from the drive table (+0x30..+0x3A, the same in all three): mirror up
 * (+0x64, FUN_40353174) drives forward, brakes 20 ms at the first P4.1
 * edge and stops at the third; mirror down (+0x68) the same on P3.7; the
 * charge (+0x6C, states FUN_40353a0c..) drives in reverse (0x2C012040
 * PWM'd, 0x2C012030 held low), waits for P6.1 high, then brakes at the
 * first P6.2 edge and stops at the third with a short forward pulse. At
 * rest P4.1 is high and P3.7 and P6.2 low (the start checks 0x4035ab38,
 * 0x40447380); after mirror up B wants P4.1 low and P3.7 high (0x4035a398:
 * P3.7 low means the mirror is already down, P4.1 and P3.7 high a mirror
 * in mid travel). A viewfinder still is mirror up and down; a live-view
 * still runs the charge twice; live-view entry and exit are a mirror up
 * and down.
 * INF: so the KP's mirror cam is the K-1 II's with three counted edges a
 * run, and reverse drive turns a separate charge cam (one-way clutches):
 * P6.1 falls and rises, then P6.2 toggles four times. Traced runs: three
 * viewfinder stills (with and without AF), live-view entry, a live-view still
 * and exit, with no "SEQUENCE TIMEOUT", "OverRun" or "Mechanical
 * Initialize" message.
 * FACT (both bodies, GPIO traces of M-mode viewfinder stills at 1/60,
 * 1/125 and 1/250 s): the shutter's curtain magnets are 0xD0002004 bits 0
 * (first curtain) and 1 (second), set while held. The drive task clears
 * bit 0 (K-1 II FUN_406712d0 on drive +0x410, KP lr 0x4073b3dc), runs the
 * Tv count on reload timer ch0 (K-1 II ctrl 0x1402, 0xCDC0 at 1/125 s,
 * 27 MHz / 4; KP 0xCDFF) and on its underflow clears bit 1 (+0x414): 1/125
 * s measured 7831 us (K-1 II) and 7836 us (KP) between the two. Before
 * the Tv count it runs a short one (K-1 II 0x82, KP 0x87: 19-20 us).
 * INF: that short count makes up for the first curtain starting later
 * after its release than the second (DRV_CURTAIN_LAG_US).
 * So the still's shutter time is the time from the first curtain's
 * release to the second's, less that lag (pentax_shutter_us, sensor.c),
 * whatever times it (one ch0 period, extra periods for slow speeds).
 * A live-view still first closes the shutter (the second curtain; the
 * first opened at live-view entry) after the CIS has switched to its
 * still mode, then runs both curtains at the Tv (FACT, both bodies:
 * "shutter open 0 us", then the Tv). The KP's first one after power-on
 * used to skip the second pair: see drv_rcam_kp.
 * Measured against the Tv set in M: 1/30 31216 us, 1 s 999912 us (K-1
 * II), 1/6000 173 us (KP); 1/1000 995 us (K-1 II, +1.8%).
 * ponytail: a cam is a list of switch edges in drive units (DrvEdge), the
 * motor a first-order speed (DRV_TAU driving, DRV_TAU_BRAKE braking) with
 * DRV_UPS units per second at full drive, and the clutches have DRV_PLAY
 * units of play, so a reverse braking pulse turns no cam; the real
 * geometry and speeds are unknown and these are the calibration knobs. The
 * motor is brought up to date when B reads a switch or writes a channel,
 * and every DRV_POLL_NS while it turns for the KP's EXIU edges.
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
#define DRV_PLAY 1.0            /* units of motor play between the clutches */
#define DRV_CURTAIN_LAG_US 20   /* the first curtain's extra start lag */
#define DRV_X_US 4000           /* first curtain release to X contact closed */

/* a cam edge: at this position switch sw toggles */
typedef struct {
    double at;
    uint8_t sw;
} DrvEdge;

typedef struct {
    hwaddr pwm[2];              /* the channel held low to turn it */
    hwaddr pin[4];              /* GPIO word of each cam switch */
    uint32_t bit[4];
    uint8_t exiu[4];            /* EXIU ch the switch interrupts on, 0 none */
    uint8_t rest;               /* switch levels at the rest position */
    const DrvEdge *cam;         /* turned forward */
    int ncam;
    double turn;                /* units per cam turn */
    const DrvEdge *rcam;        /* turned in reverse, or NULL */
    int nrcam;
    double rturn;
    double x, v;                /* the motor: units, units/s */
    double lo, hi;              /* the clutches' play window on x */
    double pos, rpos;           /* the forward and reverse cams */
    int64_t t;
    unsigned sw;                /* switch levels last sent to the EXIU */
} DrvMotor;

/*
 * K-1 II, both motors: one cam turn from rest (switch 0, the counted one,
 * high; switch 1, the gate, low): the gate rises, the counted switch
 * toggles five times and ends low (up), then rises again and the gate
 * toggles five times and ends low (down, rest).
 */
static const DrvEdge drv_cam_k1[] = {
    { 0.5, 1 },                                     /* up: gate rises */
    { 1.5 }, { 2.5 }, { 3.5 }, { 4.5 }, { 5.5 },    /* counted x5, ends low */
    { 6.2 },                                        /* down: counted rises */
    { 6.7, 1 }, { 7.7, 1 }, { 8.7, 1 },             /* gate x5, ends low */
    { 9.7, 1 }, { 10.7, 1 },
};

static DrvMotor drv_k1[] = {
    { { 0x2C012040, 0x2C012030 }, { 0xD0002010, 0xD000200C }, { 2, 0x80 },
      { 0 }, 1, drv_cam_k1, ARRAY_SIZE(drv_cam_k1), 12.0 },
    { { 0x2C012840, 0x2C012830 }, { 0xD0002018, 0xD0002018 }, { 4, 2 },
      { 0 }, 1, drv_cam_k1, ARRAY_SIZE(drv_cam_k1), 12.0 },
};

/*
 * KP: the mirror motor only, its four switches read on EXIU edges:
 * P4.1 (ch 1), P3.7 (ch 11), P6.2 (ch 13), P6.1 (ch 12). Rest: P4.1
 * high, P3.7 and P6.2 low. Mirror up counts three edges of P4.1, mirror
 * down three of P3.7 after P4.1 rises (see the header).
 */
static const DrvEdge drv_cam_kp[] = {
    { 0.5, 1 },                                     /* up: P3.7 rises */
    { 1.5 }, { 2.5 }, { 3.5 },                      /* P4.1 x3, ends low */
    { 4.2 },                                        /* down: P4.1 rises */
    { 4.7, 1 }, { 5.7, 1 }, { 6.7, 1 },             /* P3.7 x3, ends low */
};

/*
 * KP reverse (charge) cam, P6.1 (switch 3) high and P6.2 (2) low at rest:
 * P6.1 falls and rises, then P6.2 toggles four times and ends low. A
 * charge run stops 0.1-0.25 units past the last edge, so the turn starts
 * there: the cam at power-on is where a charge leaves it. FACT (KP 1.31,
 * charge state 1 FUN_40353A68): at P6.1's fall B energizes both curtain
 * magnets (FUN_40372314) only if the drive clock (FUN_40370C14) reads
 * more than 10 ms. With the edges 0.8 units earlier the first charge
 * after power-on (the cam at 0) reached P6.1 before that, so the first
 * live-view still ran no curtains ("shutter open 0 us" only, the raw's
 * own T); later ones start where a charge stops and got there in time.
 */
static const DrvEdge drv_rcam_kp[] = {
    { 1.3, 3 }, { 1.8, 3 },                         /* P6.1 low, high */
    { 2.3, 2 }, { 3.3, 2 }, { 4.3, 2 }, { 5.3, 2 }, /* P6.2 x4, ends low */
};

static DrvMotor drv_kp[] = {
    { { 0x2C012040, 0x2C012030 },
      { 0xD0002010, 0xD000200C, 0xD0002018, 0xD0002018 }, { 2, 0x80, 4, 2 },
      { 1, 11, 13, 12 }, 1 | 8, drv_cam_kp, ARRAY_SIZE(drv_cam_kp), 8.0,
      drv_rcam_kp, ARRAY_SIZE(drv_rcam_kp), 5.5 },
};

static DrvMotor *drv_m;
static int drv_n;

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

static unsigned drv_cam(const DrvEdge *cam, int n, double turn, double pos)
{
    double p = fmod(pos, turn);
    unsigned s = 0;

    for (int i = 0; i < n && cam[i].at <= p; i++) {
        s ^= 1u << cam[i].sw;
    }
    return s;
}

/* switch levels at the cams' positions, bit n = switch n */
static unsigned drv_switches(const DrvMotor *m)
{
    return m->rest ^ drv_cam(m->cam, m->ncam, m->turn, m->pos) ^
           (m->rcam ? drv_cam(m->rcam, m->nrcam, m->rturn, m->rpos) : 0);
}

static void drv_update(DrvMotor *m)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double v = (drv_low(m->pwm[0]) - drv_low(m->pwm[1])) * DRV_UPS;
    double tau = v ? DRV_TAU : DRV_TAU_BRAKE;
    double dt = m->t ? (now - m->t) / 1e9 : 0, e = exp(-dt / tau);

    m->x += v * dt + (m->v - v) * tau * (1 - e);
    m->v = v + (m->v - v) * e;
    if (m->x > m->hi) {         /* the forward clutch turns the cam */
        m->pos += m->x - m->hi;
        m->hi = m->x;
        m->lo = m->x - DRV_PLAY;
    } else if (m->x < m->lo) {  /* the reverse one */
        m->rpos += m->lo - m->x;
        m->lo = m->x;
        m->hi = m->x + DRV_PLAY;
    }
    m->t = now;
}

static bool drv_init(void)
{
    if (!drv_m && pentax_body->drive) {
        drv_m = pentax_body->drive == 2 ? drv_kp : drv_k1;
        drv_n = pentax_body->drive == 2 ? ARRAY_SIZE(drv_kp) :
                ARRAY_SIZE(drv_k1);
        for (int i = 0; i < drv_n; i++) {
            drv_m[i].sw = drv_m[i].rest;
            drv_m[i].lo = -DRV_PLAY;
        }
    }
    return drv_m;
}

/*
 * Switch edges as EXIU inputs (the KP's): while a motor turns, a
 * DRV_POLL_NS timer brings it to now and passes each switch change on.
 * ponytail: an edge comes up to DRV_POLL_NS late; upgrade by solving for
 * the next edge's time.
 */
#define DRV_POLL_NS 50000
static QEMUTimer *drv_tm;

static void drv_poll(void *opaque)
{
    bool on = false;

    for (int i = 0; i < drv_n; i++) {
        DrvMotor *m = &drv_m[i];
        unsigned s;

        drv_update(m);
        s = drv_switches(m);
        for (int k = 0; k < 4; k++) {
            if (m->exiu[k] && ((s ^ m->sw) >> k & 1)) {
                pentax_exiu_input(m->exiu[k], m->sw >> k & 1, s >> k & 1);
            }
        }
        m->sw = s;
        on |= fabs(m->v) > 1 || drv_low(m->pwm[0]) != drv_low(m->pwm[1]);
    }
    if (on) {
        timer_mod(drv_tm, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  DRV_POLL_NS);
    }
}

/* A PWM register write: bring the motors to now under the old drive. */
void pentax_drive_sync(hwaddr pa)
{
    if (!drv_init()) {
        return;
    }
    for (int i = 0; i < drv_n; i++) {
        DrvMotor *m = &drv_m[i];

        if ((pa & ~0xFULL) != m->pwm[0] && (pa & ~0xFULL) != m->pwm[1]) {
            continue;
        }
        drv_update(m);
        if (m->exiu[0]) {
            if (!drv_tm) {
                drv_tm = timer_new_ns(QEMU_CLOCK_VIRTUAL, drv_poll, NULL);
            }
            timer_mod(drv_tm, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      DRV_POLL_NS);
        }
    }
}

/* B writes the curtain magnets 0xD0002004: a cleared bit releases one */
uint32_t pentax_shutter_us;             /* the last still's, 0 = none yet */
static int64_t drv_open;                /* first curtain released, 0 none */

void pentax_drive_magnets(uint32_t old, uint32_t val)
{
    static unsigned mode_n;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t rel = old & ~val;

    if (rel & 1) {
        drv_open = now;
        mode_n = pentax_cis_mode_n;
    }
    if (rel & 2 && drv_open) {
        pentax_shutter_us = mode_n != pentax_cis_mode_n ? 0 :
            MAX((now - drv_open) / 1000 - DRV_CURTAIN_LAG_US, 1);
        drv_open = 0;
        qemu_log("pentax: %.3f s shutter open %u us\n", now / 1e9,
                 pentax_shutter_us);
    }
}

/* B reads GPIO word pa: the cam switches on it */
uint32_t pentax_drive_gpio(hwaddr pa, uint32_t word)
{
    /*
     * FACT (K-1 II 2.51 image B, drive object +0x470, read by FUN_40671328
     * as active low): 0xD0002004 bit 5. The exposure loop FUN_4057d630
     * runs until it reads low or timer ch0 underflows; on the underflow it
     * closes the second curtain (FUN_4057ca2c). Bulb (+0x4fe) loads a
     * 20 ms ch0 count (FUN_4057da34), and only after that loop does the
     * bulb loop FUN_4057ced0 hold the shutter while the release key is
     * down and store the time (+0x134). With the bit never low the
     * curtain closed at 20 ms, +0x134 stayed 0 and CaptureBayer asserted
     * dwExposureTimeMs.
     * INF: the X contact, closed once the first curtain has run.
     * ponytail: DRV_X_US is a guess under the K-1 II's 1/200 s X-sync; the
     * contact opens again with the second curtain's release. K-1 II only
     * (PentaxBody.x_contact): on the KP, driving the bit stopped live-view
     * entry after a viewfinder still in mode 2; its bulb needs none.
     */
    if (pa == 0xD0002004 && pentax_body->x_contact) {
        bool x = drv_open && qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                 drv_open >= DRV_X_US * SCALE_US;

        word = x ? word & ~0x20u : word | 0x20;
    }
    if (!drv_init()) {
        return word;
    }
    for (int i = 0; i < drv_n; i++) {
        DrvMotor *m = &drv_m[i];
        unsigned s = ~0u;

        for (int k = 0; k < 4; k++) {
            if (!m->bit[k] || pa != m->pin[k]) {
                continue;
            }
            if (s == ~0u) {
                drv_update(m);
                s = drv_switches(m);
            }
            word = (word & ~m->bit[k]) | (s >> k & 1 ? m->bit[k] : 0);
        }
    }
    return word;
}
