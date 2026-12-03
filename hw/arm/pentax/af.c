/*
 * PENTAX PRIME IV board: the M100 AF sensor's line-sensor readout and the
 * body AF motor (af=on; the M100 link and the lens ROM are in io.c, AF
 * hardware).
 *
 * FACT (K-1 II 2.51 image A, AfDriver / AfSensorReadout / AfMotor
 * decompile, MMIO traces of a half-press):
 *  - UDC1 (0x2C014020) counts the M100 pixel clock and UDC3 (0x2C014060) the
 *    AF motor's two-phase pulses (CCR 0x8800). Registers: count +0,
 *    reload/compare +4, CSR +0xC (bit 7 start FUN_4001d768, bit 6 compare
 *    interrupt enable FUN_4001d430, bit 4 compare flag cleared by writing 0
 *    FUN_4001d2e0, bits 1-0 count direction FUN_4001d784), CCR +0x14
 *    (bits 11-10 mode, FUN_4001d6a0). Before a readout A writes reload 0,
 *    CCR 0x8540 (bit 6 set) and then reload 0x16C8 (FUN_40040d8c).
 *  - Each pixel clock the ADC units convert one pixel of the sensor's two
 *    lines: unit 1 (data 0x2C010410) line 0, 5832 pixels; unit 0 (data
 *    0x2C010010) line 1, 3024 pixels. HDMAC1 ch5 / ch6 (0x2C030060 /
 *    0x2C030070: CONFA EB bit 31, IS bits 28-24 = 0x1D / 0x1C, TC bits
 *    15-0 = count - 1; CONFB 0x26000000; SRC +8, DST +0xC) move them,
 *    hardware-requested, as halfwords to 0x0100A000 / 0x0100CD90.
 *  - A waits on the count (0x3F0 pixels within 11 ms, FUN_40083c30) and,
 *    zone by zone, re-arms the compare (GIC 0x5D, InterruptUdcSpCompare
 *    FUN_400838d8) and the DMA destination and count for the next zone.
 *    The count must stop at 0x16C8 (AF_ADCLK_OVER_COUNT, FUN_4008a55c).
 * INF (FM3-style UDC and DMAC, consistent with every access traced): CCR
 * bit 6 (CTUT) written 1 loads the count from reload and reads 0; bit 3
 * (UDCC) written 0 clears the count and reads 1; mode 2 counts both edges
 * of one phase (x2); CSR bits 1-0 tell the last count's direction, 2 up
 * and 1 down; CONFB SS bits 18-16 = 5 at the end of a transfer; the M100
 * gives one ADCLK pulse per pixel of a line and stops.
 * F (K-1 II B, FocusService, live view's AF drive): B starts each drive
 * with an explicit UDCC write of 0 (FUN_403e4344(udc, 0)), arms a compare
 * at +-64999 and reads the pulses gone as count / 2 from 0
 * (FUN_404c1c38, FUN_404c1e00); its speed is negative when CSR bits 1-0
 * read 1 while it counts up, or 2 while it counts down (FUN_404c2168).
 * A changes the CCR only by read-modify-write (0x400F6444). With UDCC
 * reading 0, B's count kept the last drive's and its speed servo saw the
 * lens run backwards, so it drove at full duty to the hard stops.
 *  - The pixel clock is PWM 0x2C012C20 (cycle +4, duty +8, control +0xC,
 *    bit 15 CNTE). A runs it at cycle 4 / duty 1, stops it in the compare
 *    handler (control 0x5010, FUN_40040A9C) and starts it again (0xD010,
 *    FUN_40019250) once the next zone is set up; within a line it also
 *    switches to cycle 1 / duty 0 for a while (MMIO log of a half-press).
 * INF: the PWM unit counts a 27 MHz clock, the reload timers' (timer ch1's
 * 1 ms is 27000 counts), with the clock select (control bits 11-10) as
 * /1, /4, /16, /64: 185 ns per pixel, 1.08 ms per line at cycle 4.
 * ponytail: pixels are made lazily on each access to UDC1 / ch5 / ch6 /
 * the pixel clock and at the compare. The count stops at the compare (with
 * its interrupt enabled) until A next writes the pixel clock's control,
 * standing in for A's handler stopping the clock at once: the handler,
 * FUN_400838D8, asserts at AfSensorReadout.cpp:337 and cuts the readout
 * when the count is past the zone end or more than 0xA2 short of it.
 * F (UDC1 write log): A's interrupt entry clears the compare flag before
 * the handler stops the clock; between the two QEMU let 13-60 us of
 * virtual time pass (host latency, the other vCPU's slice), 70-300 pixels,
 * which was the assertion and, with the DMA zone set from that count, the
 * AF_SENSOR_READ_ERROR / AF_DMAC_TRANSFER_ERROR (a zone never finished).
 * UDC3 raises no interrupt.
 * F: with one pixel per microsecond whatever the PWM did (before), the
 * readouts A makes while the lens drives (only the Spot area's zones, area
 * 0x28 without 0xC) read hundreds to thousands of units off, also with the
 * picture frozen at one lens position; a sign flip reversed AF-S into a
 * search to a hard stop. Since, they read within a few units of the
 * neighbouring full readouts.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/timer.h"
#include "qemu/log.h"
#include "exec/cpu-common.h"
#include "system/address-spaces.h"
#include "pentax.h"

#define AF_DMA   0x2C030060             /* ch5; ch6 at +0x10 */
#define AF_PXCLK 0x2C012C20             /* the pixel clock's PWM channel */
#define AF_PCLK_HZ 27e6                 /* INF: the PWM unit's clock */
#define AF_LINE_PX 5832                 /* the M100's ADCLK pulses per line */
#define AF_STALL_NS 10000               /* INF: A's set-up windows, at most */
#define R(a)     ldl_le_p(pentax_w2c + ((a) - 0x2C000000))
#define W(a, v)  stl_le_p(pentax_w2c + ((a) - 0x2C000000), (v))

typedef struct {
    hwaddr base;
    uint32_t cnt;
    bool cmpf;
} AfUdc;

static AfUdc af_udc[2] = { { 0x2C014020 }, { 0x2C014060 } };
static QEMUTimer *af_tm;
static int64_t af_t0;                   /* virtual ns of pixel count 0 */
static double af_px = 5e9 / AF_PCLK_HZ; /* ns per pixel, now */
static bool af_hold;            /* at the compare until A stops the clock */

/* n counts (signed) on u while it runs; flags and registers follow */
static void af_udc_count(AfUdc *u, int n)
{
    uint32_t rcr = R(u->base + 4) & 0xFFFF, csr = R(u->base + 0xC);
    uint32_t c = u->cnt;

    if (!(csr & 0x80) || !n) {
        return;
    }
    u->cnt = (c + n) & 0xFFFF;
    if (n > 0 ? ((rcr - c - 1) & 0xFFFF) < (uint32_t)n
              : ((c - rcr - 1) & 0xFFFF) < (uint32_t)-n) {
        u->cmpf = true;
        af_hold = u == &af_udc[0] && (csr & 0x40);
    }
    W(u->base, u->cnt);
    W(u->base + 0xC, (csr & ~0x13u) | (u->cmpf ? 0x10 : 0) | (n > 0 ? 2 : 1));
}

/* true if the write reset the count */
static bool af_udc_wr(AfUdc *u, hwaddr pa)
{
    uint32_t v = R(pa);

    if (pa == u->base + 0x14 && (v & 0x48) != 0x08) {  /* CTUT or !UDCC */
        u->cnt = v & 0x40 ? R(u->base + 4) & 0xFFFF : 0;
        W(pa, (v & ~0x40u) | 8);
        W(u->base, u->cnt);
        return true;
    } else if (pa == u->base) {
        u->cnt = v & 0xFFFF;
    } else if (pa == u->base + 0xC) {
        u->cmpf &= !!(v & 0x10);
        W(pa, (v & ~0x10u) | (u->cmpf ? 0x10 : 0));
    }
    return false;
}

/*
 * The AF motor and the lens focus position, in AF pulses from the infinity
 * end (af_pos); the subject is sharp at pentax_af_focus (scene-focus=).
 * FACT (A's AfMotor / AfDriver): an H-bridge on PWM ch1 / ch2 (0x2C012010 /
 * 0x2C012020: cycle +4, duty +8, control +0xC). FUN_40019550 sets control
 * bits 9 and 0: 0x200 and 0x201 hold the output, 0x001 lets the PWM
 * through; bit 15 runs it (FUN_40019250). A drives with one channel held at
 * 0x201 and the other PWM'd (FUN_400400e8 / FUN_40040198, duty 0-99 %) or
 * held at 0x200 (FUN_4004001c / FUN_40040048, full), and brakes with both
 * equal (FUN_40040280 / FUN_4004025c). The pulses count down reload timer
 * ch2 in event-count mode (ctrl 0xC8F, reload 0xFFFF, AfDriver +0x6c;
 * soc.c) and UDC3, which AfMotor reads on its control tick (timer ch5,
 * GIC 0x85). Each tick AfMotor also polls EXIU ch 0x10's raw request
 * (EIRAWREQSTA bit 16, vtable FUN_40017a10) and clears it (FUN_40017a28);
 * if no edge was seen while the count moved for 20 ms (30 in some modes,
 * FUN_40050858) it stops the drive as stalled (FUN_40050928 ->
 * FUN_4005081c; AfMotor +0x59, which ends AfControl's sequence through
 * FUN_4002C894).
 * In the drives where AfMotor counts each pulse itself (+0x74 = 4) it
 * unmasks EXIU ch 0x10 (edge) and handles GIC 0xBC (OnInterrupt
 * FUN_40051634 -> FUN_40051124: re-drive, stall clock +0xA8); the end of
 * a drive (timer ch2 underflow, GIC 0x82, +0x4D) is acted on only at the
 * next edge, and in the backlash drive (+0x74 = 5) only if PWM control
 * bit 4 is set (FUN_400405B8 / FUN_400405C0). AfMotor takes up gear
 * backlash before it stops: a drive of 0x17 pulses back after each move
 * (AfBacklashDriveSequence FUN_4005258c).
 * Near the end of a drive AfMotor loads UDC3 with twice the pulses to go,
 * +2N for direction 1 and -2N for direction 0 (FUN_40050564), checks the
 * count direction (FUN_40040870: 2 for direction 1, 1 for direction 0) and
 * re-drives |count| / 2 (FUN_40050e8c).
 * INF: so UDC3 counts towards 0 while the motor turns the commanded way,
 * its direction flags following the count (above); 0x201 is the idle
 * level; ch1 (direction 1) moves the lens towards the closest-focus end;
 * the encoder is on the motor, so the lens follows it through AF_BACKLASH
 * pulses of dead band. The PWM channels: af_pwm_at, below.
 * KP (PentaxBody.af_enc_near_up), FACT (KP image A, 0x4006DC34 ->
 * 0x4005EB38): for a drive near A loads the remaining count negated (the
 * K-1 II positive), reads the count back each tick (0x4006D9E8 /
 * 0x4006E648) and sets the event timer to |count| / 2; the timer counts
 * rising edges (0x4003CCEC: 0x80; 0x100 falling, 0x180 both). INF: the
 * KP's UDC3 counts up driving near. F: with
 * the K-1 II's sense the count ran away from 0, A read 280 pulses still
 * to go at the subject and drove on to the near hard stop.
 * INF: without inertia the motor stopped dead on the brake: no edge followed
 * the end of a drive, so AfMotor never ended it (PWM_DRIVE_ERROR, AF-S
 * stuck mid-way); without edges between register accesses the stall clock
 * ran out (drives cut after about 20 ms).
 * ponytail: first-order speed, AF_TAU driving and AF_TAU_BRAKE braking (no
 * load, no coasting state); the speed a drive fraction gives is
 * AF_MOTOR_PPS; hard stops at 0 and AF_TRAVEL; a timer turns the encoder
 * at each pulse while the motor moves. The calibration knobs are
 * AF_MOTOR_PPS, AF_TRAVEL, AF_BACKLASH, AF_TAU, AF_TAU_BRAKE and AF_PD_K
 * (below). Ceiling: AfMotor's 1 ms loops run on the virtual clock; a host
 * too busy to run the guest on time (several QEMUs on few cores) makes it
 * see stalls and AF-S ends short.
 */
#define AF_MOTOR_PPS 4000.0             /* pulses/s at full drive */
#define AF_TRAVEL    1200               /* pulses, infinity to closest */
#define AF_BACKLASH  23                 /* pulses of gear dead band */
#define AF_TAU       0.003              /* s, speed time constant, driving */
#define AF_TAU_BRAKE 0.0005             /* s, braking (both outputs equal) */
uint32_t pentax_af_focus = 400;
static double af_pos = AF_TRAVEL / 2, af_motor = AF_TRAVEL / 2;
static double af_img = AF_TRAVEL / 2;   /* the lens the line being read sees */
static int64_t af_mt;
static double af_lastv, af_m0;       /* drive speed; motor at its start */
static double af_v, af_l0, af_vmax;     /* speed; lens and top speed of a run */
static int64_t af_t0run;

static void af_irq(void);
static QEMUTimer *af_mtm;

static void af_motor_tick(void *opaque)
{
    pentax_af_motor();
}

/*
 * The motor's PWM ch1 / ch2 (base 0x2C012010 + 0x10 * i), MB91-style PPG.
 * FACT (KP image A, the PWM driver 0x40039954..0x40039C60 and AfMotor's
 * calls of it): PCN writes go through one read-modify-write that always
 * writes IRQF as 1 (FUN_40039954: mask and value | 0x10), and A clears
 * IRQF by writing it 0 (0x4003988C): IRQF is write-0-to-clear. Output
 * modes (0x40039C60): 0 PWM (PGMS 0, OSEL 0), 1 inverted PWM (OSEL 1),
 * 2 held low (0x200), 3 held high (0x201). A converts a drive's two times
 * to counts at 843.75 kHz (CKS 3; x 0x34B / 1000 per us) and writes PCSR =
 * t1 + t2, PDUT = t2 (0x4005E744 / 0x4005E7B0). The PWM driver's object
 * for this block lists 225-228 per channel (constructor 0x400379B8).
 * INF (MB91 PPG): a trigger (CNTE and STGR written 1; STGR reads 0)
 * starts the count from PCSR; while running a trigger restarts it only
 * with RTRG (bit 12). The output is low for PCSR - PDUT counts, then high
 * for PDUT + 1, and OSEL inverts it; low drives the motor (held low,
 * 0x200, is A's full drive). MDSE (bit 13, one-shot) stops the count at
 * the end of its first cycle. IRQF is set by the IRS source: 00 a trigger,
 * x1 a borrow (each cycle end); with IREN its interrupt is GIC 225 + i
 * (INF: the driver's per-channel numbers).
 * F: the count's borrow and one-shot matter to the KP. Its servo brakes a
 * drive with a reverse one-shot pulse (0x7C35 / 0xFC35: one-shot,
 * inverted, IREN, IRS borrow; cycle 0x22B, duty 0x22A: about 0.66 ms) and
 * clears IRQF once it is set; with a channel that drove until written
 * again, the pulse ran the lens to the far hard stop. And with the output
 * low for PDUT + 1 counts whatever OSEL, AfMotor's slow drive (PWM, OSEL
 * 0) sped up each time A lengthened t2 to slow it, without end.
 * ponytail: the drive is the cycle's low fraction (no phase within a
 * cycle); a duty match (IRS 10) sets no IRQF; CKS 3 is A's 843.75 kHz,
 * the others 27 MHz / 4^CKS.
 */
typedef struct {
    int64_t t0;                 /* the last (re)trigger, virtual ns */
    int64_t tq;                 /* IRQF cleared (or the trigger) */
    bool run;
    bool irqf;
} AfPwm;

static AfPwm af_pwm[2];
static QEMUTimer *af_pwm_tm[2];

static void af_pwm_fire(void *opaque);

#define AF_PWM(i) (0x2C012010 + 0x10 * (i))

static int64_t af_pwm_period(int i)
{
    uint32_t c = R(AF_PWM(i) + 0xC);
    int cks = c >> 10 & 3;

    return ((R(AF_PWM(i) + 4) & 0xFFFF) + 1) *
           (cks == 3 ? 32 : 1 << 2 * cks) * (int64_t)1000000000 /
           (int64_t)AF_PCLK_HZ;
}

/* bring channel i's count and IRQF to now; then its register and IRQ */
static void af_pwm_at(int i)
{
    AfPwm *p = &af_pwm[i];
    uint32_t c = R(AF_PWM(i) + 0xC);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t T = af_pwm_period(i), t = now;

    if (!af_pwm_tm[i]) {
        af_pwm_tm[i] = timer_new_ns(QEMU_CLOCK_VIRTUAL, af_pwm_fire,
                                    (void *)(intptr_t)i);
    }
    if (p->run && (c & 0x2000) && t >= p->t0 + T) {
        p->run = false;                 /* one-shot: one cycle */
        t = p->t0 + T;
        p->irqf |= (c & 4) && p->tq < t;
    } else if (p->run && (c & 4) &&
               (t - p->t0) / T > (p->tq - p->t0) / T) {
        p->irqf = true;                 /* a borrow since IRQF cleared */
    }
    W(AF_PWM(i) + 0xC, (c & ~0x4010u) | (p->irqf ? 0x10 : 0));
    qemu_set_irq(pentax_irq(225 + i), p->irqf && (c & 0x20));
    /* the next event: a one-shot's end, or a borrow it interrupts on */
    if (p->run && ((c & 0x2000) || ((c & 0x24) == 0x24 && !p->irqf))) {
        timer_mod(af_pwm_tm[i], p->t0 + ((now - p->t0) / T + 1) * T);
    } else {
        timer_del(af_pwm_tm[i]);
    }
}

static void af_pwm_fire(void *opaque)
{
    pentax_af_motor();
    af_pwm_at((intptr_t)opaque);
}

/* A wrote PCN of channel i */
static void af_pwm_wr(int i)
{
    AfPwm *p = &af_pwm[i];
    uint32_t v = R(AF_PWM(i) + 0xC);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(v & 0x10)) {
        p->irqf = false;
        p->tq = now;
    }
    if (!(v & 0x8000)) {
        p->run = false;
    } else if ((v & 0x4000) && (!p->run || (v & 0x1000))) {
        p->run = true;
        p->t0 = p->tq = now;
        p->irqf |= !(v & 0xC);          /* IRS 00: the trigger */
    }
    W(AF_PWM(i) + 0xC, v & ~0x10u);     /* af_pwm_at sets IRQF */
    af_pwm_at(i);
}

/* the fraction of time channel i drives (its output low) */
static double af_drive(int i)
{
    uint32_t c = R(AF_PWM(i) + 0xC);
    double h;

    if (c & 0x200) {
        return c & 1 ? 0 : 1;           /* held at OSEL's level */
    }
    if (!(c & 0x8000) || !af_pwm[i].run) {
        return 0;
    }
    h = MIN(1.0, ((R(AF_PWM(i) + 8) & 0xFFFF) + 1.0) /
                 ((R(AF_PWM(i) + 4) & 0xFFFF) + 1.0));
    return c & 1 ? h : 1 - h;
}

/* Advance the lens to now; its pulses go to timer ch2 and UDC3 */
void pentax_af_motor(void)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double v = (af_drive(0) - af_drive(1)) * AF_MOTOR_PPS;
    double tau = v ? AF_TAU : AF_TAU_BRAKE;
    double dt = af_mt ? (now - af_mt) / 1e9 : 0, e = exp(-dt / tau);
    double m = af_motor + v * dt + (af_v - v) * tau * (1 - e), m0 = m;
    int n;

    af_v = v + (af_v - v) * e;

    /* the lens follows the motor through the gear's dead band */
    af_pos = MAX(0.0, MIN((double)AF_TRAVEL, MAX(m - AF_BACKLASH, MIN(af_pos, m))));
    m = MAX(af_pos, MIN(af_pos + AF_BACKLASH, m));       /* stalls at the stops */
    if (m != m0) {
        af_v = 0;
    }
    /* one line per run that moved (register writes make 0-pulse blips) */
    if (af_lastv && v * af_lastv <= 0 && fabs(m - af_m0) >= 1) {
        qemu_log("pentax-af: %.3f s motor ran %s for %.0f ms, up to %.0f "
                 "pulses/s: lens %.0f -> %.0f, moved %+.0f pulses%s\n",
                 af_t0run / 1e9, af_lastv > 0 ? "near" : "far",
                 (now - af_t0run) / 1e6, af_vmax, af_l0, af_pos, m - af_m0,
                 af_pos == 0 || af_pos == AF_TRAVEL ? ", at the hard stop"
                                                    : "");
    }
    if (v && v * af_lastv <= 0) {
        af_m0 = m;
        af_l0 = af_pos;
        af_t0run = now;
        af_vmax = 0;
    }
    af_vmax = MAX(af_vmax, fabs(v));
    af_lastv = v;
    n = floor(m) - floor(af_motor);
    if (af_mt && n) {
        pentax_tmr_pulse(2, abs(n));
        pentax_exiu_pulse(PENTAX_EXIU_AFM);
        af_udc_count(&af_udc[1], (pentax_body->af_enc_near_up ? 2 : -2) * n);
        af_irq();
    }
    af_motor = m;
    af_mt = now;
    /* turn the encoder while the motor moves: an update at the next pulse */
    if (v || fabs(af_v) > 1) {
        double s = fabs(af_v) > 1 ? fabs(af_v) : fabs(v) / 4;
        double to = af_v > 0 || (!af_v && v > 0) ? floor(m) + 1 - m
                                                  : m - ceil(m) + 1;

        if (!af_mtm) {
            af_mtm = timer_new_ns(QEMU_CLOCK_VIRTUAL, af_motor_tick, NULL);
        }
        /* at the next pulse, at the speed of now */
        timer_mod(af_mtm, now + MAX(10000, MIN(1e6, to / s * 1e9)));
    }
}

/* The lens now, in pulses from infinity (live view's contrast AF) */
double pentax_af_lens(void)
{
    pentax_af_motor();
    return af_pos;
}

/*
 * The line sensor's picture. FACT: AfSensorReadout's zone tables (0x400FDE12:
 * 13 segments of 12, 32, 17, 32, 32, 32, 10, 32, 32, 32, 17, 32, 12 blocks of
 * 18 pixels on line 0; 0x400FDE1F: an AF zone's two images are segments
 * 3 / 7, 4 / 8, 5 / 9 or 1 / 11, its "side" 0 and 1). A reads line 0 block
 * by block (FUN_40087FD0): a block is one image column, its 18 pixels two
 * halves of 9 sub-lines; it inverts each pixel (0x3FF - black - raw) and
 * corrects it per pixel and row (tables blank, 0xFF, on these bodies).
 * Line 1 (0x0100CD90) is read with the same block index, three line types
 * in its sub-lines (FUN_4008B6F4): 2 (sub-lines 2-6, zones 0x400FDDFD: 7,
 * 35, 35, 14, 35, 35, 163 blocks), 3 (0 and 8, 0x400FDDF8: 31, 22, 62, 22,
 * 187) and 4 (1 and 7, 0x400FDE04: 20, 22, 22, 40, 22, 22, 176); in each
 * the side 1 zone starts 84 blocks after its side 0 zone. A's correction
 * (FUN_40079F70) adds per-area offsets to the correlation shift; one of
 * them is (thermistor - 25 C) x a per-area factor (FUN_40079D60). The
 * defocus drives pulses = defocus x AfPulse +0x62 >> 8 (FUN_40058A78;
 * 0x128 with this lens) and AF-S is in focus when the Spot defocus is
 * within the focus width (8; FUN_40044F58, AfAccessor +0xB3).
 * ponytail: every image pair sees the same texture along the blocks, side 0
 * shifted by +d/2 and side 1 by -d/2 blocks, d = AF_PD_K x (lens -
 * subject) + AF_PD_0; sub-line j reads it AF_SUBLINE columns further, both
 * halves alike, line 1 (sides split at block 84) AF_LINE1 further; gaps
 * read AF_GAP (black once inverted). A's Spot defocus (SetBackupDefocusData
 * FUN_40034C1C, area 0x5D), lens at rest, is then linear through 0, about
 * 310 units per block, every area with the same sign. AF_PD_K makes A's
 * pulse conversion land on the subject (about 1 pulse per pulse); AF_PD_0 is
 * the phase where A's corrected defocus is 0 (it reads -17 at d = 0).
 * Ceiling: one smooth texture, no blur, blank per-pixel calibration (0xFF).
 * The whole line sees the
 * lens where it was when its readout started (UDC1 count reset, af_img):
 * with each pixel's own position, the defocus read while the lens ran at
 * full speed was garbage (thousands of units). ponytail: A captures the
 * motor count at the integration start (FUN_4005A22C), 1.5-5 ms before; at
 * 4000 pulses/s that is up to 20 pulses off, which a stopped measurement
 * corrects. Calibration knobs: AF_PD_K, AF_PD_0, AF_SUBLINE, AF_LINE1,
 * AF_GAP, AF_KNOT.
 * FACT (traced: the per-area result byte FUN_4007A940 copies, +2, which
 * FUN_40033D20 tests for area 0x5D): with a knot every 6 blocks A judged 26
 * of the 90 areas it computes unreliable at rest, among them both of the
 * Spot point's (0xC, 0x28), so in Spot the selected result (0x5D) was
 * never valid: no in-focus test (FUN_40044F58), no confirmation, and AF-C
 * never measured again after its first drive. With 3 only 2, 7, 0xC, 0x11
 * and 0x16 are, and Spot selects 0x28. INF: A wants detail at a few blocks.
 */
#define AF_PD_K    0.0027               /* blocks of phase per AF pulse */
#define AF_PD_0    0.055                /* phase at focus, blocks */
#define AF_SUBLINE 50                   /* texture columns per sub-line */
#define AF_LINE1   1000                 /* line 1's texture offset */
#define AF_GAP     0x3C0                /* raw level of the gaps */
#define AF_KNOT    3                    /* texture knot spacing, blocks */

/* Aperiodic texture (value noise, a knot every AF_KNOT columns), +-250 */
static double af_texture(double x)
{
    int64_t k = floor(x / AF_KNOT);
    double t = x / AF_KNOT - k, a, b;

    a = (int)(((uint32_t)k * 2654435761u) >> 16 & 0x1FF) - 256;
    b = (int)(((uint32_t)(k + 1) * 2654435761u) >> 16 & 0x1FF) - 256;
    return a + (b - a) * t * t * (3 - 2 * t);
}

/* the phase difference d the line being read shows, in blocks */
static double af_phase(void)
{
    return AF_PD_K * (af_img - (int)MIN(pentax_af_focus, AF_TRAVEL)) + AF_PD_0;
}

/* one pentax-af line per readout whose lens or subject changed */
static void af_log_read(double d, int px)
{
    static double seen = NAN;
    static uint32_t seen_focus;

    if (round(af_img) != seen || pentax_af_focus != seen_focus) {
        qemu_log("pentax-af: %.3f s sensor reads: lens %.0f, subject %u, "
                 "phase %+.2f blocks (%+.0f px)\n",
                 qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, af_img,
                 pentax_af_focus, d, d * px);
        seen = round(af_img);
        seen_focus = pentax_af_focus;
    }
}

static uint16_t af_pixel(int l, uint32_t p)
{
    static const uint8_t seg[13] = {
        12, 32, 17, 32, 32, 32, 10, 32, 32, 32, 17, 32, 12,
    };
    double d = af_phase(), x;
    uint32_t b = p / 18, o = 0;
    int s = 0, side;

    if (l) {
        side = b >= 84;
        x = b - side * 84 + AF_LINE1;
    } else {
        while (s < 12 && b >= o + seg[s]) {
            o += seg[s++];
        }
        if (!(s & 1) || s == 6) {
            return AF_GAP;
        }
        side = s > 6;
        x = b - o;
    }
    x += AF_SUBLINE * (p % 9) + (side ? -d / 2 : d / 2);
    return 0x200 + af_texture(x);
}

/* UDC1 / UDC3 compare: GIC 0x5D / 0x5F (AfMotor OnInterrupt 0x5F) */
static void af_irq(void)
{
    int i;

    for (i = 0; i < 2; i++) {
        AfUdc *u = &af_udc[i];

        qemu_set_irq(pentax_irq(0x5D + 2 * i),
                     u->cmpf && (R(u->base + 0xC) & 0x40));
    }
}

/* Clock pixels until the count is n. */
static void af_clock(uint32_t n)
{
    AfUdc *u = &af_udc[0];
    int ch;

    while (u->cnt < n && !af_hold) {
        for (ch = 0; ch < 2; ch++) {
            hwaddr c = AF_DMA + 0x10 * ch;
            uint32_t a = R(c), d = R(c + 0xC);
            uint16_t v;

            if (!(a & 0x80000000) || ((a >> 24) & 0x1F) != 0x1D - ch) {
                continue;
            }
            v = cpu_to_le16(af_pixel(ch, u->cnt));
            PENTAX_WR(d, &v, 2);
            W(c + 0xC, d + 2);
            if (a & 0xFFFF) {
                W(c, a - 1);
            } else {
                W(c, a & 0x7FFFFFFF);
                W(c + 4, (R(c + 4) & ~0x70000u) | 0x50000);
            }
        }
        af_udc_count(u, 1);
    }
}

/* UDC1 counts and the pixel clock runs */
static bool af_running(void)
{
    return (R(af_udc[0].base + 0xC) & 0x80) && (R(AF_PXCLK + 0xC) & 0x8000);
}

static void af_arm(void)
{
    uint32_t rcr = R(af_udc[0].base + 4) & 0xFFFF;

    if (af_running() && rcr > af_udc[0].cnt && rcr <= AF_LINE_PX) {
        timer_mod(af_tm, af_t0 + (int64_t)ceil(rcr * af_px));
    } else {
        timer_del(af_tm);
    }
}

static int af_which(hwaddr pa)
{
    int i;

    for (i = 0; pentax_af && i < 2; i++) {
        if (pa >= af_udc[i].base && pa < af_udc[i].base + 0x18) {
            return i;
        }
    }
    if (pentax_af && ((pa >= 0x2C012010 && pa < 0x2C012030) ||
                      (pa >= 0x2C011020 && pa < 0x2C011030))) {
        return 1;               /* the motor's PWM ch1 / ch2 and timer ch2 */
    }
    return pentax_af && ((pa >= AF_DMA && pa < AF_DMA + 0x20) ||
                         (pa >= AF_PXCLK && pa < AF_PXCLK + 0x10)) ? 0 : -1;
}

/*
 * Clock the pixels up to now, but (stall) no more than AF_STALL_NS of them
 * on A's write to UDC1, its access to UDC1's CSR (it changes the CSR by
 * read-modify-write) or while UDC1 counts with its interrupt off: A's
 * set-up windows, a few instructions long. Its long waits (the compare,
 * which the timer clocks; count polls every 10-25 us) are not capped.
 * The time beyond the cap is a pause of the clock.
 * F (UDC1 access log): at a readout start A enables the count (CSR 0xC1)
 * with the clock running, then turns the interrupt off (0x81), stops the
 * count (0x01) and sets the first compare (0x120); QEMU let up to 51 us
 * pass in that window (host latency, the other vCPU's slice), the count
 * passed 0x120 (291-688 seen), no compare matched, no DMA zone
 * ran and A's 31 ms wait timed out (AF_SENSOR_READ_ERROR, SP Count =
 * 5832, sometimes AF_DMAC_TRANSFER_ERROR).
 * ponytail: a fixed cap guesses which gaps are pauses; a deterministic
 * clock (icount) would make them all go.
 */
static void af_catch_up(bool stall)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t n = (now - af_t0) / af_px;
    int64_t cap = af_udc[0].cnt + (int64_t)(AF_STALL_NS / af_px);

    if (!af_running()) {
        return;
    }
    stall |= (R(af_udc[0].base + 0xC) & 0xC0) == 0x80;
    af_clock(MIN(stall ? MIN(n, cap) : n, AF_LINE_PX));
    if (stall && n > cap) {
        af_t0 = now - (int64_t)(af_udc[0].cnt * af_px);
        af_arm();
    }
}

/* Catch up before an access (wr: a write) to the AF counters or DMA. */
bool pentax_af_sync(hwaddr pa, bool wr)
{
    int i = af_which(pa);

    if (i < 0) {
        return false;
    }
    if (i) {
        pentax_af_motor();
        if (!wr && (pa == 0x2C01201C || pa == 0x2C01202C)) {
            af_pwm_at(pa == 0x2C01202C);
        }
    } else {
        af_catch_up(pa == af_udc[0].base + 0xC ||
                    (wr && pa >= af_udc[0].base && pa < af_udc[0].base + 0x18));
    }
    return true;
}

static void af_fire(void *opaque)
{
    if (af_running()) {             /* the compare: never capped */
        af_clock(MIN((qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - af_t0) / af_px,
                     AF_LINE_PX));
    }
    af_irq();
}

void pentax_af_wr(hwaddr pa)
{
    int i = af_which(pa);

    if (i < 0) {
        return;
    }
    if (!af_tm) {
        af_tm = timer_new_ns(QEMU_CLOCK_VIRTUAL, af_fire, NULL);
    }
    if (pa == 0x2C01201C || pa == 0x2C01202C) {
        af_pwm_wr(pa == 0x2C01202C);
    }
    if (af_udc_wr(&af_udc[i], pa & ~3ULL) && !i) {     /* a readout starts */
        af_hold = false;
        pentax_af_motor();
        af_img = af_pos;
        af_log_read(af_phase(), 18);
    }
    if (pa == AF_PXCLK + 0xC) {
        af_hold = false;                /* A's handler stopped the clock */
    }
    if (!i) {
        af_px = ((R(AF_PXCLK + 4) & 0xFFFF) + 1.0) *
                (1 << 2 * ((R(AF_PXCLK + 0xC) >> 10) & 3)) * 1e9 / AF_PCLK_HZ;
        af_t0 = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                (int64_t)(af_udc[0].cnt * af_px);
        af_arm();
    }
    af_irq();
}

/*
 * KP (PentaxBody.af_ppu): the PPU converts the M100's lines and keeps them;
 * image A reads them over its own link. FACT (KP 1.31 image A, Ghidra and
 * a register trace of a readout):
 *  - The link is MFS ch1 in CSIO mode, the DPU's channel, with its own chip
 *    select, GPIO 0xD0002020 bit 0 (low = selected; AfPPUDriver object
 *    +0x14, FUN_40076374). Frames as on B's PPU link (sensor.c): an 8-byte
 *    header (00 00 = write, else read; the register address LE at +2), then
 *    the data, u16 LE; a read sends the header, then 0x80-byte chunks of
 *    dummy bytes whose replies are the data (FUN_40076374, FUN_40075c78).
 *  - A starts the conversion by writing register 0x100010 with bit 0 set
 *    (and 0x100012; FUN_4005f0c0), stops it with bit 0 clear (FUN_4005f0cc).
 *  - AD1 ends when GPIO 0xD0002000 bit 4 (the PPU's INT1 line, also EXIU ch
 *    0x1C, GIC 0xD8) is set, AD0 when it is clear again; A waits 30 ms for
 *    each (AfSensorReadout FUN_400a250c, AD1 first, else asserts at
 *    AfSensorReadout.cpp:1138).
 *  - A then reads AD1 from 0x128000 (7 zones of 0x268 bytes from 0x1C,
 *    0x2A0 apart, into 0x0100C370) and AD0 from 0x110000 (5 zones of 0x4A4
 *    bytes from 0x38, 0x510 apart; into 0x0100A000) (FUN_400a22ec).
 * ponytail: the line rises AF_PPU_AD_NS after the start and falls as long
 * again after (on EXIU ch 0x1C as well, which A's INT1 handler FUN_400a20ac
 * follows, re-arming the trigger level for the other edge).
 *
 * The KP's line picture (FACT, KP 1.31 image A): A's buffers mirror the
 * PPU's (FUN_400a22ec reads each zone to the same offset), so a sample's
 * PPU address is its buffer index. A's 30 areas (FUN_400a8e14 /
 * FUN_400a8c20) read AD0 in zones of 648 samples (areas 0-17) and AD1 in
 * zones of 336 (18-29); a zone's samples are pixel pairs (two sub-lines,
 * interleaved), an area's image `n` pixels (32, 35 or 42; FUN_4009c2d4)
 * from a fixed pair offset, its other image a fixed number of pairs on
 * (FUN_4009c730 picks the zone, FUN_400a8c20 the offsets). Per zone that
 * gives two images per line type: AD0 type 0 (areas 0-2, 4-6, 8-10, 12-17,
 * three areas end to end) pairs 61 and 167, 96 pixels; type 1 (areas 3, 7,
 * 11) 14 and 279, 32; AD1 type 2 (areas 19-28, two areas) 7 and 91, 70;
 * type 3 (zones 0 and 6, areas 18 and 29) 20 and 106, 42. A reverses the
 * pixel order of areas 0-17 (FUN_4009c78c, FUN_400a63c4).
 * ponytail: as on the K-1 II (af_pixel), each pair of images sees one
 * texture (af_noise), image 0 shifted by +d/2 and image 1 by -d/2 pixels,
 * the second sub-line AF_SUBLINE further, each zone its own stretch; the
 * rest of the zone reads AF_GAP.
 * F (lldb on A's correlation 0x4007d2e0 and per-area result 0x4009877c):
 * with d of opposite sign on AD0 and AD1 the areas' shifts (+98) came out
 * about +280 and -290 at one lens position, so A had no consistent defocus;
 * with one sign they agree and AF-S reaches the subject. With one phase
 * per pulse for every line type, the drive from a still measurement and
 * the one from the slow drive's measurements disagreed by about 3x (the
 * image separations: type 1 265 pairs, types 2 / 3 84 / 86): d is
 * AF_KP_PD_K / separation per pulse (INF). AF_KP_PD_K is fitted on A's
 * own drive counts: in a slow approach A loads UDC3 / the event timer with
 * the pulses still to go (above), which at 0.70 came out 2.1 per pulse of
 * real distance from every lens position (the drives overran by 2x and
 * only A's re-measurements caught them); at 0.325 the count's end point
 * is the subject within 2% (F: 184 counts at 612 for subject 800).
 * Calibration knobs: AF_KP_PD_K, AF_KP_PD_0.
 */
#define AF_PPU_AD_NS 1000000            /* INF: per line, a calibration knob */
/* pixels of phase per AF pulse, times the image separation (pairs) */
#define AF_KP_PD_K   0.325
#define AF_KP_PD_0   0.0                /* phase at focus, pixels */

/* the phase between an area's images, sep pairs apart, in pixels */
static double af_kp_phase(int sep)
{
    return AF_KP_PD_K / sep *
           (af_img - (int)MIN(pentax_af_focus, AF_TRAVEL)) + AF_KP_PD_0;
}

/*
 * af_texture's knots take bits 16-24 of a multiplicative hash, which step
 * by about 23 from one knot to the next: a sawtooth, not noise. The KP's
 * filtered images (A's correlation input, traced) were then periodic within
 * A's search range and every area came out NG. These knots mix the bits
 * (lowbias32): aperiodic.
 */
static int af_knot(int64_t k)
{
    uint32_t x = k;

    x ^= x >> 16;
    x *= 0x7FEB352D;
    x ^= x >> 15;
    x *= 0x846CA68B;
    x ^= x >> 16;
    return (int)(x & 0x1FF) - 256;
}

static double af_noise(double x)
{
    int64_t k = floor(x / AF_KNOT);
    double t = x / AF_KNOT - k, a = af_knot(k), b = af_knot(k + 1);

    return a + (b - a) * t * t * (3 - 2 * t);
}

/* sample s of AD0 (l = 0) or AD1 (l = 1) */
static uint16_t af_pixel_kp(int l, uint32_t s)
{
    static const uint16_t img[4][3] = {     /* image 0, image 1, pixels */
        { 61, 167, 96 }, { 14, 279, 32 },   /* AD0: types 0, 1 */
        { 7, 91, 70 }, { 20, 106, 42 },     /* AD1: types 2, 3 */
    };
    uint32_t zs = l ? 336 : 648, z = s / zs, p = s % zs / 2;
    int t, side, x;

    for (t = 2 * l; t < 2 * l + 2; t++) {
        if (l && (t == 3) != (z == 0 || z == 6)) {
            continue;
        }
        for (side = 0; side < 2; side++) {
            x = p - img[t][side];
            if (x >= 0 && x < img[t][2]) {
                double d = af_kp_phase(img[t][1] - img[t][0]);

                return 0x200 + af_noise(x + AF_SUBLINE * (s & 1) +
                                        AF_LINE1 * (t * 8 + z) +
                                        (side ? -d / 2 : d / 2));
            }
        }
    }
    return AF_GAP;
}

static uint8_t af_ppu_hdr[8];
static unsigned af_ppu_pos;
static uint32_t af_ppu_addr;
static bool af_ppu_lvl;                 /* the INT1 line */
static int af_ppu_edges;                /* edges still to come */
static QEMUTimer *af_ppu_tm;

bool pentax_afppu_selected(void)
{
    return pentax_body->af_ppu && pentax_d0 &&
           !(PENTAX_GPIO(0xD0002020) & 1);
}

void pentax_afppu_cs(void)
{
    af_ppu_pos = 0;
}

bool pentax_afppu_line(void)
{
    return af_ppu_lvl;
}

static void af_ppu_set(bool l)
{
    bool old = af_ppu_lvl;

    af_ppu_lvl = l;
    pentax_exiu_input(PENTAX_EXIU_AFPPU, old, l);
}

static void af_ppu_edge(void *opaque)
{
    af_ppu_set(!af_ppu_lvl);
    if (--af_ppu_edges > 0) {
        timer_mod(af_ppu_tm,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + AF_PPU_AD_NS);
    }
}

uint8_t pentax_afppu_xfer(uint8_t out)
{
    uint32_t a;
    uint8_t v = 0;

    if (af_ppu_pos < 8) {
        af_ppu_hdr[af_ppu_pos++] = out;
        af_ppu_addr = ldl_le_p(af_ppu_hdr + 2);
        return 0;
    }
    a = af_ppu_addr++;
    af_ppu_pos++;
    if (!af_ppu_hdr[0]) {                               /* a write */
        if (a == 0x100010 && (out & 1)) {             /* AD start */
            if (!af_ppu_tm) {
                af_ppu_tm = timer_new_ns(QEMU_CLOCK_VIRTUAL, af_ppu_edge,
                                         NULL);
            }
            af_ppu_set(false);
            af_ppu_edges = 2;
            timer_mod(af_ppu_tm,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + AF_PPU_AD_NS);
            pentax_af_motor();
            af_img = af_pos;
            af_log_read(af_kp_phase(106), 1);
        }
        return 0;
    }
    if ((a >= 0x110000 && a < 0x112370) || (a >= 0x128000 && a < 0x129260)) {
        int l = a >= 0x128000;
        uint16_t px = af_pixel_kp(l, (a - (l ? 0x128000 : 0x110000)) / 2);

        v = a & 1 ? px >> 8 : px;
    }
    return v;
}
