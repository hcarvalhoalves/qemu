/*
 * PENTAX core: sensor mock, sensor-raw readout, B2Y development,
 * LV picture, AE/AWB statistics, PPU link.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/error-report.h"
#include "system/cpu-timers.h"
#include "pentax.h"

char *pentax_sraw_path;
uint8_t *pentax_sraw;                   /* sensor-raw frame, u16 LE */
gsize pentax_sraw_len;
/*
 * ponytail: also the "a frame was copied" flag for the B2Y develop (0 =
 * none; a frame at guest address 0 would not count) and never reset. A
 * per-frame flag when a stale frame shows up.
 */
uint32_t pentax_sraw_at;                /* where the last copied frame went */
/*
 * and the last four (Pixel Shift reads four frames, then its RAW encodes
 * each; ponytail: 4 = Pixel Shift's count, the most any capture reads)
 */
uint32_t pentax_sraw_frames[4];

/* ---- Image sensor (mock): frame clock and the LV picture -----------------
 * No sensor, AFE, PRO or B2Y is modelled; one virtual-clock timer stands in
 * for the whole capture front end while the firmware has enabled the VD
 * interrupt (VHDINTENB 0x2004002C & 0x1111):
 *  phase 0 (VD): VHDINTFLG 0x20040030 |= 0x1111 (W1C) -> GIC 0x41, event
 *    0x80000001 (listener FUN_405a8b2c takes any bit; CaptureBayer
 *    FUN_40384604 needs bit 4). B2YFLAG 0x20060004[3:0] reads 0xF (idle).
 *  phase 1 (+5 ms, end of frame): if the IZA LV job runs (IZACTL1 bit 0),
 *    INTIZ1 |= INTEN1 & 0x44, INTIZ0 |= 1; YINTF 0x20061084 |= 0x80
 *    (W1C) -> GIC 0x51 (YINTE 0x20061080 & 0xFEF1), LV flag 0x8000000.
 *    Then B2YFLAG reads 0 (running) up to the next VD if YRTRG 0x20061100
 *    bit 0 is set (FUN_405a877c).
 *  Each LV pass (FUN_405b8bd8) wakes on the VD, spins (FUN_405aa384) for
 *  B2Y idle, takes the frame end, spins for B2Y running, then clears the
 *  VD event and sleeps on it. B2Y used to run from the VD to the frame
 *  end: the running spin only ended at the next VD, whose event the loop
 *  then cleared, so every pass took two frames (7 fps, "FRAME DROP 1 2"
 *  each pass; KP "Frame Drop by Process 1 2") and B spun most of the time.
 *  Stops at a VD when VHDINTENB is 0 (the firmware clears it between
 *    frames) and resumes on the same frame grid when it is set again.
 *  A frame is 67 ms, or a still's readout frame (pentax_vd_period).
 * The picture goes in at the IZA LV job's start (IZACTL1 bit 15, set from the
 * job's first parameter byte by FUN_40636740; playback jobs leave it 0):
 * its port 1 as NV12 (Y [0x20080264] pitch [0x20080250], CbCr [0x20080268]
 * pitch [0x20080254], size [0x20080260]). Port 1 is the Vram the firmware
 * flips right after the start (FUN_4066cc68), so the OSD lands on top.
 * The GUI waits for 8 frames of FUN_405b8bd8 before the first flip.
 * The picture is developed from the sensor-raw frame (pentax_lv_picture);
 * a still's readout copies that frame to the guest, B2Y develops it
 * (pentax_develop) and the JPEG encoder reads the guest's planes.
 * ponytail: picture enters at the IZA LV output; free-running ~15 fps VD (no
 * HD 0x42, no exposure timing); B2Y/YW buffers stay garbage, so peaking
 * sees nothing (AE/AWB get PWCH6 statistics, see pentax_aeawb; the LV
 * histogram is the IZA Monitor's, display.c). Upgrade: tie the period to
 * the PRO SG / sensor mode.
 * Capture units, on their own one-shot 100 ms after the start (a still's
 * memory passes run with VHDINTENB 0, so they cannot wait for a VD; and
 * the readout must end after its VD and after the PPU OB read, which
 * CaptureWorkerService event 0x30c0006 starts with a 30 ms sleep, else
 * CaptureBayerService.cpp:2795 asserts m_PpuObReadComp):
 *  - PRO write unit PWCHn (n 0-6, 0x20044900 + n * 0x100): TRG low bits
 *    01 latch a start (the firmware writes 00 again before the end, lr
 *    0x405f08f0); done = INTFLG +0x14 bit 0 (W1C), summary 0x2004001C bit
 *    6+n, IRQ when & INTENB +0x10 & 0x111. PWCH0 = event 0x80000013,
 *    PWCH6 = 0x80000019 (ProPipeService flag 0x10).
 *  - OBD0/1: FLG 0x20040708/808 bit 0 (W1C) |= ENB +0x704/804 bit 0 with
 *    any unit end, summary 0x20040018 0x10/0x20 (event 0x80000007).
 *  - B2Y development: YRTRG 0x20061100 = 01 latches; done = YINTF |= 1 |
 *    (YWCTL 0x20061204 & 7) << 4 | 0x80 (ColorProcessPipe flag 0xC000).
 *  All on GIC 0x40 (ISR FUN_4060ef60) except B2Y on 0x51.
 *  - The two high-ISO NR engines (K-1 II ISO 3200+, k1hang/iso), each
 *    awaited with no timeout (0xFFFFFFFF) and, unmodelled, the shot hung:
 *    IO_ELA noise extraction 0x20062000 before development (High-ISO NR
 *    not Off): ELATRG +0x110 = 1 (FUN_403017d4), done = ELAINTF +0x104
 *    (W1C, bit 1 set), IRQ when & ELAINTE +0x100 & 0x32, GIC 0x43 (ISR
 *    FUN_4060ee74, event 0x80000031). SPR "Suppre" Y/C suppression
 *    0x200A0000 after it (any NR setting): SPRTRG +4 = 1 (FUN_402aa0e8),
 *    done = SPRICF +0xC bit 0 (W1C), IRQ & SPRICE +8, GIC 0x4F (ISR
 *    FUN_4060e8c8, event 0x80000030).
 * ponytail: every started unit "finishes" 100 ms later and moves no
 * pixels, except the PWCH0/1 still readout, which writes the sensor-raw
 * frame (pentax_sraw_readout), and a B2Y pass fed by PRCH0, which develops
 * it into YW0/YW1 at its end (pentax_develop). PRCH is only latched
 * (PRCH0 TRG +0x5600 = xx01), SDC/OBL/OBT, NRD and AF units are not
 * modelled; add one when a wait at 0x4067ba20 names it. ELA and SPR compute
 * nothing either: no noise is extracted or suppressed (SPR works in place,
 * read = write address, so the picture is just not denoised; ELA's output
 * buffers keep stale memory). Which ELAINTF bit (0x02/0x10/0x20) is "done"
 * is a guess: the ISR takes any.
 */
static uint32_t pentax_vd, pentax_yintf;
static bool pentax_b2y_busy;
static bool pentax_vd_phase;
static QEMUTimer *pentax_vd_t;
static int64_t pentax_vd_t0;    /* the last VD: origin of the frame grid */

static int64_t pentax_vd_period(void);

/*
 * The last grid point at or before now. Timers re-armed from now (+ 67 ms)
 * drift by each callback's lateness: under -icount about 10 us a frame,
 * a different amount for each clock, which walked the AE VSYNC across the
 * VD frame (see the AE sensor below).
 */
static int64_t pentax_vd_grid(void)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    return now - (now - pentax_vd_t0) % pentax_vd_period();
}

static uint32_t pentax_pw[7], pentax_obd[2], pentax_pw_pend;
/*
 * K-1 II Pixel Shift Resolution reads four still frames through PWCH0
 * with one TRG start (FACT, MMIO log: TRG 0x20044900 = 1 once, never
 * written 0 between the frames; for frames 2-4 the firmware only writes
 * the next buffer to PWSA, FUN_40385cb4, and CaptureBayer FUN_40389180
 * clears its unit flags, waits for a VD, sleeps 30 ms, starts the PPU OB
 * read and only then sets the readout config that Perform FUN_403853c4
 * reads at the unit end: an end before that is the
 * CaptureBayerService.cpp:2792-2794 asserts and the data abort at
 * 0x403855D4). So a still-size readout leaves PWCHn running
 * (pentax_pw_still): it makes no end of its own at a frame end, and a
 * PWSA write re-arms it (pentax_pw_rearm): the next VD takes the next
 * frame into the new buffer and the unit ends 100 ms after that VD, as
 * after a TRG start (INF: the buffer as latched at the VD, as the AE
 * sensor's PWCH0 below). TRG written anything but 1 stops it.
 * Only while reload timer ch3 runs as Pixel Shift's VD generator
 * (pentax_ps, see pentax_sensor_wr); other stills keep their unit end.
 * ponytail: every frame is the same sensor-raw frame (no sub-pixel shift).
 */
static uint32_t pentax_pw_still, pentax_pw_rearm;
static bool pentax_ps;
static uint32_t pentax_ch3_reload;
static bool pentax_b2y_pend;
static int64_t pentax_due[8];             /* end time: PWCH0-6, [7] = B2Y */
static QEMUTimer *pentax_unit_t;
/* high-ISO NR engines: [0] IO_ELA, [1] SPR (see above) */
static const struct {
    hwaddr trg, flg, ena;
    uint32_t mask, done;
    int irq;
} pentax_nr[2] = {
    {0x20062110, 0x20062104, 0x20062100, 0x32, 0x02, 0x43},
    {0x200A0004, 0x200A000C, 0x200A0008, 0x01, 0x01, 0x4F},
};
static uint32_t pentax_nrf[2];
static QEMUTimer *pentax_nr_t[2];

static uint32_t pentax_afd_flg;         /* AFINTFLG, contrast AF */

static void pentax_sensor_update(void)
{
    uint32_t pro = 0;
    int i;

    for (i = 0; i < 7; i++) {
        pro |= pentax_pw[i] & PENTAX_W20(0x20044910 + i * 0x100) & 0x111;
    }
    for (i = 0; i < 2; i++) {
        pro |= pentax_obd[i] & PENTAX_W20(0x20040704 + i * 0x100) & 1;
    }
    pro |= pentax_afd_flg & PENTAX_W20(0x20042010) & 1;
    qemu_set_irq(pentax_irq(0x40), pro != 0);
    qemu_set_irq(pentax_irq(0x41), pentax_vd & PENTAX_W20(0x2004002C) & 0x1111);
    qemu_set_irq(pentax_irq(0x51),
                 pentax_yintf & PENTAX_W20(0x20061080) & 0xFEF1);
    for (i = 0; i < 2; i++) {
        qemu_set_irq(pentax_irq(pentax_nr[i].irq), pentax_nrf[i] &
                     PENTAX_W20(pentax_nr[i].ena) & pentax_nr[i].mask);
    }
}

static void pentax_nr_done(void *opaque)
{
    int i = (intptr_t)opaque;

    pentax_nrf[i] |= pentax_nr[i].done;
    pentax_sensor_update();
}

/* ---- CIS register link and exposure ------------------------------------
 * The body's PentaxCis names the link the firmware writes the sensor's
 * registers over and the exposure registers (FACT, expo/exp traces):
 * frames of 2 + abytes bytes {op, register MSB first, value} land in a
 * register file. The sensor-raw frame is scaled by the exposure they
 * program, relative to the raw's own (sensor-raw-exposure T:ISO:F, default
 * 1/125 s ISO 100 F8), i.e. the scene's light is the raw's times scene-ev:
 *  LV: t = (SVR x VMAX + VMAX - (SHR x shr_mul - shr_sub)) x LT (VMAX and
 *    LT of the readout mode the CIS is in: PentaxCis.modes), the inverse
 *    of the firmware's debug conversion (FUN_4062d798); times the
 *    analog gain 4095 / (4095 - code) and the PRO digital gains (u16 Gr
 *    0x20041308 x 0x20040F08 / 0x100 each; the firmware writes them every
 *    LV frame, 0 counts as 1x before that); times (F_raw / F)^2, F the
 *    lens's aperture from sub-MCU command 7 (pentax_lens_fnum, io.c; none
 *    yet = F_raw): the set Av in M and P, open during LV AF, where the
 *    firmware takes the open aperture off the exposure itself.
 *  stills: the gains at the readout, times t / T_raw x (F_raw / F)^2 with
 *    t the time the shutter was open (pentax_shutter_us, drive.c: the
 *    curtain magnets the drive task releases, timed on reload timer ch0;
 *    skipped with board ID 0 on the KP) and the lens's aperture (the
 *    still's stop-down, command 7 mode 0); SHR is at its minimum.
 *  latch: LV takes the sensor's registers (SHR, SVR, analog gain, mode)
 *    as latched at the VD before the last one, so a value written after a
 *    frame end shows one picture later than at once (INF: the real part
 *    latches 1-2 frames late). The AE settles as fast, then steps SHR
 *    by 1-2 lines (0.1-0.3%) every few frames. The PRO gains and stills
 *    take the registers as written.
 * ponytail: the lens is where the firmware believes, at once; one gain for
 * all four CFA sites (the firmware writes them equal); the PPU's below-1x
 * gain (register 0x9A) is not modelled.
 */
double pentax_sraw_t = 1.0 / 125, pentax_sraw_iso = 100, pentax_sraw_f = 8;
uint32_t pentax_sraw_black = 64;        /* the file's black (DNG BlackLevel) */

/*
 * The raw's T (us) and F (x 100) as the firmware's 1/8-EV codes give them,
 * from the nominal 1/3-EV value (1/125 s = Tv 7 = 7812 us, F6.3 = Av 5 1/3
 * = 6.44), so an equal setting gives k = 1 within the shutter's timing
 * (1/125 s opens 7804-7821 us, drive.c).
 * ponytail: half-stop values (1/90, F6.7) snap to the third-stop grid.
 */
static void pentax_sraw_ref(uint32_t *t_us, uint32_t *f_c)
{
    *t_us = lrint(1e6 * exp2(-lrint(8 * round(3 * -log2(pentax_sraw_t)) / 3)
                             / 8.0));
    *f_c = lrint(100 * exp2(lrint(8 * round(6 * log2(pentax_sraw_f)) / 3)
                            / 16.0));
}

static uint8_t pentax_cis_reg[0x1000];
unsigned pentax_cis_mode_n;         /* CIS readout mode changes so far */
static uint8_t pentax_cis_lat[2][0x1000];   /* at the last VD, the one before */
static bool pentax_cis_latched;
static uint8_t pentax_cis_buf[8];
static unsigned pentax_cis_bits;
static bool pentax_cis_ce = true, pentax_cis_clk;

static void pentax_cis_frame(const uint8_t *b, unsigned n)
{
    const PentaxCis *c = &pentax_body->cis;
    unsigned r;

    if (n != 2u + c->abytes || b[0] != c->op) {
        return;
    }
    r = c->abytes == 2 ? b[1] << 8 | b[2] : b[1];
    if (r < sizeof(pentax_cis_reg)) {
        if (r == c->mode_reg && pentax_cis_reg[r] != b[n - 1]) {
            qemu_log("pentax: cis mode %02x\n", b[n - 1]);
            pentax_cis_mode_n++;
        }
        pentax_cis_reg[r] = b[n - 1];
    }
}

/* A write to the link: GPIO ports or the SPI unit's byte count. */
static void pentax_cis_wr(hwaddr pa, uint64_t val)
{
    const PentaxCis *c = &pentax_body->cis;

    if (c->bus == PENTAX_CIS_GPIO &&
        ((pa & ~3ULL) == c->ce || (pa & ~3ULL) == c->clk)) {
        bool ce = PENTAX_GPIO(c->ce) >> c->ce_bit & 1;
        bool clk = PENTAX_GPIO(c->clk) >> c->clk_bit & 1;

        if (!ce && pentax_cis_ce) {                     /* CE fell: start */
            pentax_cis_bits = 0;
            memset(pentax_cis_buf, 0, sizeof(pentax_cis_buf));
        } else if (ce && !pentax_cis_ce && !(pentax_cis_bits & 7)) {
            pentax_cis_frame(pentax_cis_buf, pentax_cis_bits / 8);
        } else if (!ce && clk && !pentax_cis_clk &&
                   pentax_cis_bits < 8 * sizeof(pentax_cis_buf)) {
            pentax_cis_buf[pentax_cis_bits / 8] |=
                (PENTAX_GPIO(c->clk) >> c->dat_bit & 1) << pentax_cis_bits % 8;
            pentax_cis_bits++;
        }
        pentax_cis_ce = ce;
        pentax_cis_clk = clk;
    } else if (c->bus == PENTAX_CIS_SPI && pa == 0xD0005018 &&
               (PENTAX_GPIO(0xD0005000) >> c->ce_bit & 1)) {
        uint8_t b[8];
        unsigned n = val & 0x1F, i;

        for (i = 0; i < MIN(n, sizeof(b)); i++) {     /* +4.., MSB first */
            b[i] = PENTAX_GPIO(0xD0005004 + i / 4 * 4) >> (24 - 8 * (i % 4));
        }
        pentax_cis_frame(b, n);
    }
}

static unsigned pentax_cis_field(const uint8_t *reg, const PentaxCisField *f)
{
    return reg[f->lo] | (reg[f->hi] & ((1u << f->hbits) - 1)) << 8;
}

/* the VD: the sensor latches its registers (LV uses them a frame later) */
static void pentax_cis_vd(void)
{
    memcpy(pentax_cis_lat[1], pentax_cis_latched ? pentax_cis_lat[0] :
           pentax_cis_reg, sizeof(pentax_cis_reg));
    memcpy(pentax_cis_lat[0], pentax_cis_reg, sizeof(pentax_cis_reg));
    pentax_cis_latched = true;
}

/* the readout mode the registers select (PentaxCis.modes), or NULL */
static const PentaxCisMode *pentax_cis_mode(const uint8_t *reg)
{
    const PentaxCis *c = &pentax_body->cis;

    for (unsigned i = 0; i < c->nmodes; i++) {
        const PentaxCisMode *m = &c->modes[i];

        if (reg[c->mode_reg] == m->val &&
            (!m->reg2 || reg[m->reg2] == m->val2)) {
            return m;
        }
    }
    return NULL;
}

/*
 * The frame the last VD started: its readout mode's VMAX x LT
 * (PentaxCis.modes), at least the board's 67 ms LV pacing (the real LV
 * frames are shorter, KP 16.7 ms), except in the contrast AF readout
 * (5 ms on both bodies), whose frames are the AF's samples: at 67 ms
 * the scan moved 270 pulses a frame and B's hill detector never saw a
 * peak. A still's readout frame is longer
 * (KP mode 0, 85.4 ms) and starts when the PRO starts taking it
 * (LVDSTRG 0x20040200 = 1, after the exposure, with the capture units;
 * INF), so its VD marks the readout's end. CaptureBayer waits for that
 * VD after PermitMirrorDown and then has CoreCommunication send image A
 * 0x73 0x0a; at the next 67 ms LV tick instead it could land within 7
 * ms before the drive's sequence end 0x71 0 (mirror down, about 50 ms
 * after PermitMirrorDown), while A's CpuCom task served 0x73 0x0a with
 * the message buffer busy (+0x1EF, FUN_400B1CE4), and A lost 0x71 0.
 */
static int64_t pentax_vd_period(void)
{
    const uint8_t *reg = pentax_cis_latched ? pentax_cis_lat[0] :
                         pentax_cis_reg;
    const PentaxCisMode *m = pentax_cis_mode(reg);
    int64_t p = m ? (int64_t)m->vmax * m->lt_ns : 0;

    return m && m->af ? p : MAX(p, 67 * SCALE_MS);
}

/* analog gain in the registers reg x the digital gain PRO applies now */
static double pentax_cis_gain(const uint8_t *reg)
{
    double g = 4095.0 / (4095 - MIN(pentax_cis_field(reg,
                                                     &pentax_body->cis.gain),
                                    4094));

    return g * (PENTAX_W20(0x20041308) & 0xFFFF ?: 0x100) / 256 *
           (PENTAX_W20(0x20040F08) & 0xFFFF ?: 0x100) / 256;
}

/* LV: the light the sensor gets now relative to the raw's, times scene-ev */
static double pentax_lv_k(void)
{
    static int64_t ll;
    static double lg;
    static uint32_t lf;
    const PentaxCis *c = &pentax_body->cis;
    int64_t vmax = c->vmax, l;
    const uint8_t *reg = pentax_cis_latched ? pentax_cis_lat[1] :
                         pentax_cis_reg;
    double k = pentax_ev_q12 / 4096.0, g = pentax_cis_gain(reg);
    double lt = c->lt_ns;
    uint32_t t_us, f_c, f = pentax_lens_fnum();
    const PentaxCisMode *m;

    if (c->bus == PENTAX_CIS_NONE) {
        return k;
    }
    m = pentax_cis_mode(reg);                       /* zoom, AF: its timing */
    if (m) {
        vmax = m->vmax;
        lt = m->lt_ns;
    }
    l = pentax_cis_field(reg, &c->svr) * vmax + vmax -
        ((int64_t)pentax_cis_field(reg, &c->shr) * c->shr_mul - c->shr_sub);
    l = MAX(l, 1);
    pentax_sraw_ref(&t_us, &f_c);
    k *= l * lt * 1e-3 * g / (t_us * pentax_sraw_iso / 100);
    if (f) {
        k *= pow((double)f_c / f, 2);
    }
    if (l != ll || g != lg || f != lf) {
        qemu_log("pentax: cis lines %" PRId64 " gain %.3f F %.2f: %.4g of "
                 "the raw\n", l, g,
                 (f ?: f_c) / 100.0, k);
        ll = l;
        lg = g;
        lf = f;
    }
    return k;
}

/*
 * sensor-raw: the readout. A PWCHn TRG (0x20044900 + n * 0x100 = xx01, n 0
 * or 1) writes the frame of trim unit s = PWS +4 (0x20044100 + s * 0x100):
 * PTRMVW +0x58 lines of PTRMHW +0x5C u16 samples, from sensor line PTRMVS
 * +0x50, to PWSA +0x1C at pitch PWLSIZE +0x20 (MMIO logs, FACT):
 *  K-1 II still: PWCH0 only, 4950 x 7392 from line 106 at 0xA9BC5440, pitch
 *    14784 = one line: the DNG's stored frame;
 *  KP still: PWCH0 (trim 0, line 119) and PWCH1 (trim 1, line 118), each
 *    2030 x 6112, pitch 24448 = two lines, PWCH0 one line below PWCH1: the
 *    two make one 6112 x 4060 frame, which the DNG encode reads from
 *    PWCH1's address (HSIZE 6112, VSIZE 4060, MSA 0x6FAA1440).
 * So a readout of pitch k lines is every k-th line of a frame k times as
 * tall, starting at frame line PTRMVS mod k (INF: true for both bodies' still
 * readouts, the K-1 II's k = 1). It gets those rows of the file when that
 * frame is the file's size; others are only logged, except the K-1 II
 * viewfinder AE sensor's (pitch 0x260, see the AE sensor below), skipped. pentax_sraw_at = the frame's line 0. Samples scale by k =
 * 2^scene-ev x gain / (ISO_raw / 100) x t / T_raw x (F_raw / F)^2 (gain at
 * the readout, see the CIS above; t the shutter's open time, F the lens's):
 * (v - 64) x k + black, clipped to 0..16382 - black, black = the trim
 * unit's +0x0C (FACT, K-1 II: 0x40 at ISO 400, 0x400 at ISO 6400, as the
 * DNGs' BlackLevel, which rises from 64 above ISO 800; their WhiteLevel is
 * 16382 - BlackLevel; the frame is rebased to 64 at load).
 * ponytail: the whole frame lands at the start, the same frame every shot; a
 * per-shot list when a test needs it.
 */
/*
 * A still's k over the raw's own exposure: 2^scene-ev x gain / (ISO_raw /
 * 100) x t / T_raw x (F_raw / F)^2.
 */
static double pentax_still_k(void)
{
    double e = pentax_ev_q12 / 4096.0 * pentax_cis_gain(pentax_cis_reg) /
               (pentax_sraw_iso / 100);
    uint32_t t_us, f_c;

    pentax_sraw_ref(&t_us, &f_c);
    if (pentax_shutter_us) {
        e *= (double)pentax_shutter_us / t_us;
    }
    if (pentax_lens_fnum()) {
        e *= pow((double)f_c / pentax_lens_fnum(), 2);
    }
    return e;
}

/*
 * LV zoom: the part of the picture the IZA LV job shows (pentax_lv_window),
 * as fractions u0, v0, du, dv of its width and height.
 */
static double pentax_lv_win[4] = {0, 0, 1, 1};

static bool pentax_lv_zoomed(void)
{
    return pentax_lv_win[2] < 1 || pentax_lv_win[3] < 1;
}

static bool pentax_sraw_readout(int n)
{
    uint32_t s = PENTAX_W20(0x20044904 + n * 0x100);
    uint32_t t = 0x20044100 + (s & 1) * 0x100;      /* s > 1 refused below */
    uint32_t w = PENTAX_W20(t + 0x5C), h = PENTAX_W20(t + 0x58), y;
    /* ponytail: PWSA taken 8-byte aligned (inferred, low bits never seen) */
    uint32_t a = PENTAX_W20(0x2004491C + n * 0x100) & ~7;
    uint32_t p = PENTAX_W20(0x20044920 + n * 0x100);
    uint32_t k = w && w <= 0x8000 ? p / (w * 2) : 0;
    uint32_t ph = k ? PENTAX_W20(t + 0x50) % k : 0;
    int bl = PENTAX_W20(t + 0x0C) & 0x3FFF ?: 64;
    double e = pentax_still_k();
    g_autofree uint16_t *lut = NULL, *row = NULL;

    if (pentax_body->ae_afe_spi && p == 0x260) {
        return false;   /* the viewfinder AE sensor's PWCH0/1 frames (below) */
    }
    if (s > 1 || !k || p % (w * 2) ||
        (uint64_t)w * h * k * 2 != pentax_sraw_len) {
        qemu_log("pentax: sensor-raw: readout %ux%u pitch %u is not the "
                 "file's size, not copied\n", w, h, p);
        return false;
    }
    if (e != 1 || bl != 64) {
        lut = g_new(uint16_t, 0x4000);
        row = g_new(uint16_t, w);
        for (y = 0; y < 0x4000; y++) {
            lut[y] = cpu_to_le16(MIN(MAX(lrint(((int)y - 64) * e) + bl, 0),
                                     16382 - bl));
        }
    }
    cpu_disable_ticks();    /* host copy time is not guest time: the */
    for (y = 0; y < h; y++) {   /* readout's 100 ms must outlast the OB read */
        const uint8_t *src = pentax_sraw + ((size_t)y * k + ph) * w * 2;
        uint32_t x;

        if (lut) {
            for (x = 0; x < w; x++) {
                row[x] = lut[MIN(lduw_le_p(src + x * 2), 0x3FFF)];
            }
            src = (const uint8_t *)row;
        }
        PENTAX_WR(a + (hwaddr)y * p, src, w * 2);
    }
    cpu_enable_ticks();
    qemu_log("pentax: sensor-raw readout -> 0x%08x pitch %u %ux%u line %u "
             "x %.3f black %d (t %u us, F %.2f, gain %.3f)\n", a, p,
             w, h, ph, e, bl, pentax_shutter_us, pentax_lens_fnum() / 100.0,
             pentax_cis_gain(pentax_cis_reg));
    pentax_sraw_at = a - ph * w * 2;
    memmove(pentax_sraw_frames + 1, pentax_sraw_frames,
            sizeof(pentax_sraw_frames) - sizeof(pentax_sraw_frames[0]));
    pentax_sraw_frames[0] = pentax_sraw_at;
    return true;
}

/*
 * sensor-raw: B2Y development of a still from memory (K-1 II MMIO logs and
 * register snapshots; FACT = seen, INF = inferred). It runs at the B2Y end
 * when a frame was copied, DINSEL 0x20061094 bit 0 = 1 (input = the PRO
 * stream) and PRCH0 0x20045600 was started since the last unit end, which
 * the firmware does 1 ms after YRTRG (FACT). The firmware programs the
 * next strip only after the YW flags (FACT, FUN_4029dac4), so the
 * registers are read here.
 *  PRO read: PRCH0 PRSA +0x1C = even lines, PRCH1 = odd lines, the line
 *    pitch = their difference = PRLSIZE +0x20 / 2 (FACT, checked), PRHSIZE
 *    +0x28 bytes per line, 2 x PRVSIZE +0x24 lines, u16 samples; read unit
 *    0 M2PBSFT 0x20045018 [3:0] right shift (2: 14 -> 12 bit, INF);
 *    PZSFTA2 0x20041A04, 11-bit signed, added (-16 = black 64 >> 2, INF).
 *  Window: PDIHSTA/PDIVSTA 0x20061138/3C, PDIHSIZ/PDIVSIZ 0x20061140/44
 *    (K-1 II: 14/134, 3776|3720 x 4922 = the DNG crop origin; KP: one
 *    strip, 60/44, 6022 x 4016 in the frame; FACT).
 *  WB: WBGARR 0x2006004C R [10:0], B [26:16]; WBGAGR +0x50 Gr lo, Gb hi;
 *    256 = 1.0 (Tungsten raises B, FACT), clip WBLV +0x54/+0x58 (INF).
 *    CFA: YRIMGSEL 0x20061104 [17:16] = colour at stream (0,0), 0 R, 2 Gr,
 *    3 Gb, 1 B (FACT mapping FUN_4027e6a0; INF meaning).
 *  CC (CCCTL +0x80 bit 0): CC1-CC5 +0xA0.. nine 12-bit signed, low half
 *    first, row-major, /256, RGB -> RGB (FACT layout, INF use), clip 12-bit.
 *  Tone: gain = u16 at 0x24120800 [Y >> 2] / 0x1000, Y = the TCYC +0x810
 *    byte weights / 256 of the 12-bit RGB (FACT: flat 0x1000 by default,
 *    Shadow Correction Low writes 0x17D4 at 0 falling to 0x1000 at 130;
 *    INF: index scale and that it multiplies RGB before the gamma).
 *  Gamma: 256 x u8 at 0x24123500/3600/3700 for R/G/B (INF order: the four
 *    tables are identical in every dump), index x >> 4, linear in between.
 *  YCbCr: YC1-YC5 +0x840.. nine 9-bit signed /256 (BT.601 full range,
 *    FACT), +128 on chroma (INF).
 *  YW0 (YWCTL bit 0): window rows 0..PDIVSIZ-1, columns skip..skip+width
 *    of YW0HTRM 0x200613A0 (lo, hi & 0x1FC0) when YW0MD bit 14 is set;
 *    4:2:2 semi-planar at YW0A00/A10, pitches YW0DEF0/1 (FACT; window
 *    (0,0) = output (0,0) is INF, it makes both strips join exactly).
 *  YW1 (bit 1): box average, ratios YW1HRSZ/VRSZ 0x20061358/5C [31:16] in
 *    1/1024 (INF: 7360/720, 4912/480), TRMH 0x20061368 width hi, start lo
 *    (the KP never writes it: width 0 = (PDIHSIZ - 1) x 1024 / HRSZ, INF,
 *    720 there); rows = (PDIVSIZ - 1) x 1024 / VRSZ (INF: gives the 480
 *    the preview encode reads, KP 481; the C plane is 704 lines below Y,
 *    so no overlap).
 * ponytail: bilinear demosaic (ADIP ignored); no ELF NR, edge enhancement
 * (EE1 0x20060900 / EE2 0x20060980, enable bit 0 each; gain curves 0x80 x
 * u16 at 0x24124C00 / 0x24125400, scaled by the Sharpness setting, FACT:
 * FUN_4022f97c), luma NR, colour LPF (0x20060BA0 bit 0), chroma suppress
 * (the SPR engine, in place), multi-axis colour (identity, FACT),
 * deknee or the gamma fine-step tables
 * 0x24122400..; YW0/YW1 4:2:2 only, YW2 not written. Add a stage when a
 * setting visibly needs it. Strips wider than 8192 or windows outside the
 * PRCH area are not developed (logged).
 */
static bool pentax_prch_pend;

/* The per-pixel B2Y stage after WB and demosaic: CC, tone, gamma, YCbCr */
typedef struct {
    int m[9], yc[9];
    uint32_t tc;
    const uint8_t *lut, *tone;
} PentaxB2y;

static void pentax_b2y_regs(PentaxB2y *b)
{
    int k;

    for (k = 0; k < 9; k++) {
        uint32_t ccw = PENTAX_W20(0x200600A0 + k / 2 * 4) >> (k & 1) * 16;
        uint32_t ycw = PENTAX_W20(0x20060840 + k / 2 * 4) >> (k & 1) * 16;

        b->m[k] = PENTAX_W20(0x20060080) & 1 ? sextract32(ccw, 0, 12)
                                            : (k % 4 ? 0 : 256);
        b->yc[k] = sextract32(ycw, 0, 9);
    }
    b->tc = PENTAX_W20(0x20060810);
    b->lut = pentax_w20 + 0x4123500;
    b->tone = pentax_w20 + 0x4120800;
}

static void pentax_b2y_px(const PentaxB2y *b, const int *rgb, uint8_t *out)
{
    const int *m = b->m, *yc = b->yc;
    uint32_t tc = b->tc;
    int o[3], c, i, tg;

    for (c = 0; c < 3; c++) {
        o[c] = MIN(MAX((m[3 * c] * rgb[0] + m[3 * c + 1] * rgb[1] +
                        m[3 * c + 2] * rgb[2]) >> 8, 0), 0xFFF);
    }
    tg = ((tc & 0xFF) * o[0] + (tc >> 8 & 0xFF) * o[1] +
          (tc >> 16 & 0xFF) * o[2]) >> 10;                      /* Y >> 2 */
    tg = lduw_le_p(b->tone + 2 * MIN(tg, 1023));
    for (c = 0; c < 3; c++) {
        const uint8_t *t = b->lut + 0x100 * c;
        int v = MIN(o[c] * tg >> 12, 0xFFF);

        i = v >> 4;
        o[c] = t[i] + ((t[MIN(i + 1, 255)] - t[i]) * (v & 15) + 8) / 16;
    }
    for (c = 0; c < 3; c++) {
        int v = (yc[3 * c] * o[0] + yc[3 * c + 1] * o[1] +
                 yc[3 * c + 2] * o[2] + 128) >> 8;

        out[c] = MIN(MAX(v + (c ? 128 : 0), 0), 255);
    }
}

/* Rows [y0, y1) of pentax_develop's demosaic and B2Y pass (one thread) */
typedef struct {
    const PentaxB2y *b;
    const uint16_t *in;
    uint8_t *ycc;
    uint32_t ww, hx, vy;        /* width, window origin + CFA phase */
    uint32_t y0, y1;
} PentaxDevRows;

static gpointer pentax_develop_rows(gpointer opaque)
{
    const PentaxDevRows *d = opaque;
    uint32_t ww = d->ww, x, y;
    int c, i, j;

    for (y = d->y0; y < d->y1; y++) {
        for (x = 0; x < ww; x++) {
            int acc[3] = {0}, n[3] = {0}, rgb[3];

            for (j = 0; j < 3; j++) {
                for (i = 0; i < 3; i++) {
                    int s = ((d->vy + y + j - 1) & 1) * 2 +
                            ((d->hx + x + i - 1) & 1);
                    int kw = (i == 1 ? 2 : 1) * (j == 1 ? 2 : 1);

                    c = s == 0 ? 0 : s == 3 ? 2 : 1;
                    acc[c] += kw * d->in[(size_t)(y + j) * (ww + 2) + x + i];
                    n[c] += kw;
                }
            }
            for (c = 0; c < 3; c++) {
                rgb[c] = acc[c] / n[c];
            }
            pentax_b2y_px(d->b, rgb, d->ycc + ((size_t)y * ww + x) * 3);
        }
    }
    return NULL;
}

static bool pentax_develop(void)
{
    uint32_t sa = PENTAX_W20(0x2004561C), p = PENTAX_W20(0x20045620) / 2;
    uint32_t pw = PENTAX_W20(0x20045628) / 2, pl = PENTAX_W20(0x20045624) * 2;
    uint32_t hs = PENTAX_W20(0x20061138) & 0x1FFF;
    uint32_t vs = PENTAX_W20(0x2006113C) & 0x1FFF;
    uint32_t ww = PENTAX_W20(0x20061140) & 0x1FFF;
    uint32_t wh = PENTAX_W20(0x20061144) & 0x1FFF;
    uint32_t ctl = PENTAX_W20(0x20061204), sh = PENTAX_W20(0x20045018) & 0xF;
    /*
     * PZSFTA2, the offset after the ELF filter: minus the readout's black
     * >> 2 (FACT: -16 at ISO 400, -256 at ISO 6400 with the trim black
     * 0x40 / 0x400, see the readout).
     */
    int ofs = sextract32(PENTAX_W20(0x20041A04), 0, 11);
    int c, x, y, i;
    uint32_t um = 0x811C9DC5;
    uint32_t cs = PENTAX_W20(0x20061104) >> 16 & 3, xo = cs == 1 || cs == 2;
    uint32_t yo = cs == 1 || cs == 3, wbr = PENTAX_W20(0x2006004C);
    uint32_t wbg = PENTAX_W20(0x20060050), lv0 = PENTAX_W20(0x20060054);
    uint32_t lv1 = PENTAX_W20(0x20060058);
    /* gain and clip per CFA site, index (y & 1) * 2 + (x & 1) of RGGB */
    int gain[4] = {wbr & 0x7FF, wbg & 0x7FF, wbg >> 16 & 0x7FF,
                   wbr >> 16 & 0x7FF};
    int clip[4] = {lv0 & 0xFFF, lv1 & 0xFFF, lv1 >> 16 & 0xFFF,
                   lv0 >> 16 & 0xFFF};
    PentaxB2y b;
    PentaxDevRows job[8];                   /* rows split over host cores */
    GThread *th[8];
    unsigned nt;
    g_autofree uint16_t *in = NULL;
    g_autofree uint8_t *line = NULL, *ycc = NULL, *yl = NULL, *cl = NULL;

    if (sa + p != PENTAX_W20(0x2004571C) || hs + ww > pw || vs + wh > pl ||
        ww < 2 || wh < 2 || pw > 8192) {
        qemu_log("pentax: sensor-raw: B2Y window %ux%u+%u+%u outside PRCH "
                 "%ux%u, not developed\n", ww, wh, hs, vs, pw, pl);
        return false;
    }
    pentax_b2y_regs(&b);
    /* window + 1-pixel border (edge-replicated), 12-bit, WB applied */
    in = g_new(uint16_t, (size_t)(ww + 2) * (wh + 2));
    line = g_malloc(pw * 2);
    for (y = 0; y < wh + 2; y++) {
        int ry = (int)(vs + y) - 1;    /* border: mirror by 2 = same CFA site */
        uint32_t sy = ry < 0 ? ry + 2 : ry >= (int)pl ? ry - 2 : ry;

        PENTAX_RD(sa + (hwaddr)sy * p, line, pw * 2);
        for (x = 0; x < ww + 2; x++) {
            int rx = (int)(hs + x) - 1;
            uint32_t sx = rx < 0 ? rx + 2 : rx >= (int)pw ? rx - 2 : rx;
            int s = ((sy + yo) & 1) * 2 + ((sx + xo) & 1);
            int v = MIN(MAX((lduw_le_p(line + sx * 2) >> sh) + ofs, 0), 0xFFF);

            in[(size_t)y * (ww + 2) + x] = MIN(v * gain[s] >> 8, clip[s]);
        }
    }
    /* bilinear demosaic, CC, gamma, YCbCr: the window at full size */
    ycc = g_malloc((size_t)ww * wh * 3);
    nt = MIN(MAX(g_get_num_processors(), 1), ARRAY_SIZE(job));
    for (i = 0; i < nt; i++) {
        job[i] = (PentaxDevRows){&b, in, ycc, ww, hs + xo, vs + yo,
                                 wh * i / nt, wh * (i + 1) / nt};
        th[i] = g_thread_new("pentax-develop", pentax_develop_rows, &job[i]);
    }
    for (i = 0; i < nt; i++) {
        g_thread_join(th[i]);
    }
    /*
     * set.sh waits on this line; EE/CLPF: the unmodelled stages' controls.
     * UNMOD: FNV-1a of every unmodelled stage's registers (NR, edge, curves,
     * colour LPF, CSY: 0x20060880..0x20060BDF, names from B's dump) and the
     * edge tables (0x24124800..0x241255FF), so a patch or setting that only
     * reaches them still shows as a change here.
     */
    for (i = 0x60880; i < 0x60BE0; i++) {
        um = (um ^ pentax_w20[i]) * 0x01000193;
    }
    for (i = 0x4124800; i < 0x4125600; i++) {
        um = (um ^ pentax_w20[i]) * 0x01000193;
    }
    qemu_log("pentax: sensor-raw: develop %ux%u+%u+%u YWCTL %x "
             "EE %x/%x CLPF %x PZSFTA2 %d WB %x/%x OFS %x/%x LV %x/%x "
             "UNMOD %08x\n",
             ww, wh, hs, vs, ctl,
             PENTAX_W20(0x20060900), PENTAX_W20(0x20060980),
             PENTAX_W20(0x20060BA0), ofs, wbr, wbg, PENTAX_W20(0x20060040),
             PENTAX_W20(0x20060044), lv0, lv1, um);
    yl = g_malloc(8192);
    cl = g_malloc(8192);
    if (ctl & 1) {                                              /* YW0 */
        bool trm = PENTAX_W20(0x20061208) & 0x4000;
        uint32_t t = PENTAX_W20(0x200613A0), skip = trm ? t & 0x1FC0 : 0;
        uint32_t w = MIN(trm ? t >> 16 & 0x1FC0 : ww, ww - MIN(skip, ww));

        for (y = 0; y < wh && w; y++) {
            const uint8_t *r = ycc + ((size_t)y * ww + skip) * 3;

            for (x = 0; x < w; x++) {
                yl[x] = r[3 * x];
                cl[x] = (r[3 * (x & ~1) + 1 + (x & 1)] +
                         r[3 * MIN(x | 1, w - 1) + 1 + (x & 1)] + 1) / 2;
            }
            PENTAX_WR(PENTAX_W20(0x20061240) +
                      (hwaddr)y * PENTAX_W20(0x20061280), yl, w);
            PENTAX_WR(PENTAX_W20(0x20061250) +
                      (hwaddr)y * PENTAX_W20(0x20061284), cl, w & ~1);
        }
    }
    if (ctl & 2) {                                              /* YW1 */
        uint32_t hr = MAX(PENTAX_W20(0x20061358) >> 16, 1024);
        uint32_t vr = MAX(PENTAX_W20(0x2006135C) >> 16, 1024);
        uint32_t t = PENTAX_W20(0x20061368), st = MIN(t & 0xFFFF, ww);
        uint32_t w = MIN(t >> 16, 8192), h = (wh - 1) * 1024 / vr;

        if (!w) {       /* INF: KP, one strip, TRMH never written: untrimmed */
            w = MIN((ww - 1) * 1024 / hr, 8192);
        }

        for (y = 0; y < h; y++) {
            uint32_t y0 = y * vr / 1024, y1 = MIN((y + 1) * vr / 1024, wh);
            int px[3] = {0};

            for (x = 0; x < w; x++) {
                uint32_t x0 = (x + st) * hr / 1024;
                uint32_t x1 = MIN((x + st + 1) * hr / 1024, ww);
                uint32_t sum[3] = {0}, cnt = 0, u, v;

                for (v = y0; v < y1 && x0 < x1; v++) {
                    for (u = x0; u < x1; u++, cnt++) {
                        for (c = 0; c < 3; c++) {
                            sum[c] += ycc[((size_t)v * ww + u) * 3 + c];
                        }
                    }
                }
                for (c = 0; c < 3; c++) {
                    px[c] = cnt ? sum[c] / cnt : px[c];
                }
                yl[x] = px[0];
                cl[x] = px[1 + (x & 1)];  /* ponytail: Cb even, Cr odd */
            }
            PENTAX_WR(PENTAX_W20(0x200612C0) +
                      (hwaddr)y * PENTAX_W20(0x20061300), yl, w);
            PENTAX_WR(PENTAX_W20(0x200612D0) +
                      (hwaddr)y * PENTAX_W20(0x20061304), cl, w & ~1);
        }
    }
    return true;
}

/*
 * LV picture, at the IZA LV job start (IZACTL1 0x20080004 bit 15): port 1
 * (Y +0x264, C +0x268, pitches +0x250/+0x254, size +0x260) gets the
 * frame NV12. The firmware programs WB, CC, tone and gamma every frame
 * before YRTRG, which comes before this job (FACT, inv/lvset), so the
 * frame is developed here from sensor-raw with those registers
 * (pentax_b2y_px): each output
 * pixel box-averages the RGGB quads of its cell of the still's picture area,
 * 14 -> 12 bit and black -16 as the still (file facts, the LV PRO
 * registers are not read), times the programmed exposure over the raw's
 * (pentax_lv_k), then WBGARR/WBGAGR and WBLV per site, G = (Gr + Gb) / 2.
 * ponytail: no sensor-direct B2Y, YW0 or IZA resize model, no 3H/5V
 * readout; develop into YW0 and resize in the
 * IZA if a test needs the real path.
 */
/*
 * The stored frame of each known raw format (the file's size identifies
 * it) and the still's picture area in it (even origin, R at even sites;
 * FACT from the stills' B2Y window PDIHSTA/PDIVSTA in frame lines, and the
 * JPEG size). K-1 II: 14,134 in a PRCH read that starts 106 lines above
 * the frame = the DNG crop 14,28. KP: 60,44 (window 6022x4016, the JPEG
 * 6016x4000; the camera's own JPEG matches the raw there, not at the DNG
 * crop 6,16). ponytail: a table, as the LV path has no still registers.
 * It is a table of file formats, not of the machine's body: any body's raw
 * develops on any machine (inv/lvset feeds the K-1 II raw to the KP), and
 * an unknown size is refused at load. Add a new body's frame here.
 */
typedef struct {
    int w, h, x0, y0, cw, ch;
} PentaxRawGeo;
static const PentaxRawGeo pentax_raw_geos[] = {
    {7392, 4950, 14, 28, 7360, 4912},       /* K-1 II */
    {6112, 4060, 60, 44, 6016, 4000},       /* KP */
};
static const PentaxRawGeo *pentax_geo;  /* the sensor-raw frame's */
int pentax_ev_q12 = 4096;               /* scene-ev: 2^ev in 1/4096 */

/*
 * Mean black-free 12-bit RGGB (q[0..3]) of cell (cx, cy) of an nx x ny grid
 * on the picture area, every step-th pixel pair, times k (pentax_lv_k).
 * The means before k depend only on the grid and the (read-only) raw, so
 * each grid is averaged once and kept (one per step: 2 the LV picture, 8
 * the AE/AWB grid, 16 the AE sensor); every LV frame used to re-read the
 * 73 MB.
 */
static void pentax_raw_cell(int cx, int nx, int cy, int ny, int step,
                            double k, int *q)
{
    static struct {
        int nx, ny, step, win[4];
        uint16_t *v;
    } rc[3];
    const PentaxRawGeo *g = pentax_geo;
    int c = step == 2 ? 0 : step == 8 ? 1 : 2, s;
    /* the LV picture (step 2) takes the zoom window, in quads */
    int win[4] = {0, 0, g->cw / 2, g->ch / 2};
    const uint16_t *v;

    if (step == 2 && pentax_lv_zoomed()) {
        for (s = 0; s < 4; s++) {
            win[s] = lrint(pentax_lv_win[s] * (s & 1 ? g->ch : g->cw) / 2);
        }
        /* the matrix is guest data: keep the window inside the frame */
        win[0] = MIN(MAX(win[0], 0), g->cw / 2 - 1);
        win[1] = MIN(MAX(win[1], 0), g->ch / 2 - 1);
        win[2] = MAX(MIN(win[2], g->cw / 2 - win[0]), 1);
        win[3] = MAX(MIN(win[3], g->ch / 2 - win[1]), 1);
    }
    if (rc[c].nx != nx || rc[c].ny != ny || rc[c].step != step ||
        memcmp(rc[c].win, win, sizeof(win))) {
        int x, y;

        g_free(rc[c].v);
        rc[c].v = g_new(uint16_t, (size_t)nx * ny * 4);
        rc[c].nx = nx;
        rc[c].ny = ny;
        rc[c].step = step;
        memcpy(rc[c].win, win, sizeof(win));
        for (y = 0; y < ny; y++) {
            for (x = 0; x < nx; x++) {
                int x0 = g->x0 + (win[0] + x * win[2] / nx) * 2;
                int x1 = g->x0 + (win[0] + (x + 1) * win[2] / nx) * 2;
                int y0 = g->y0 + (win[1] + y * win[3] / ny) * 2;
                int y1 = g->y0 + (win[1] + (y + 1) * win[3] / ny) * 2;
                uint16_t *o = rc[c].v + ((size_t)y * nx + x) * 4;
                int64_t sum[4] = {0};
                int n = 0, i, j;

                x1 = MAX(x1, x0 + 2);       /* zoomed past 1:1: one quad */
                y1 = MAX(y1, y0 + 2);

                for (j = y0; j < y1; j += step) {
                    const uint8_t *r = pentax_sraw +
                                       ((size_t)j * g->w + x0) * 2;

                    for (i = 0; i < x1 - x0; i += step, n++) {
                        for (s = 0; s < 4; s++) {
                            sum[s] += lduw_le_p(r + (s >> 1) * g->w * 2 +
                                                (i + (s & 1)) * 2);
                        }
                    }
                }
                for (s = 0; s < 4; s++) {
                    o[s] = MIN(MAX((sum[s] / MAX(n, 1) >> 2) - 16, 0), 0xFFF);
                }
            }
        }
    }
    v = rc[c].v + ((size_t)cy * nx + cx) * 4;
    for (s = 0; s < 4; s++) {
        q[s] = MIN(lrint(v[s] * k), 0xFFF);
    }
}

static void pentax_lv_row(int y, int w, int h, uint8_t *ycc)
{
    static PentaxB2y b;
    static double k;
    uint32_t wbr = PENTAX_W20(0x2006004C), wbg = PENTAX_W20(0x20060050);
    uint32_t lv0 = PENTAX_W20(0x20060054), lv1 = PENTAX_W20(0x20060058);
    int gain[4] = {wbr & 0x7FF, wbg & 0x7FF, wbg >> 16 & 0x7FF,
                   wbr >> 16 & 0x7FF};
    int clip[4] = {lv0 & 0xFFF, lv1 & 0xFFF, lv1 >> 16 & 0xFFF,
                   lv0 >> 16 & 0xFFF};
    int x, s;

    if (!y) {
        pentax_b2y_regs(&b);
        k = pentax_lv_k();
    }
    for (x = 0; x < w; x++) {
        int q[4], rgb[3];

        pentax_raw_cell(x, w, y, h, 2, k, q);
        for (s = 0; s < 4; s++) {
            q[s] = MIN(q[s] * gain[s] >> 8, clip[s]);
        }
        rgb[0] = q[0];
        rgb[1] = (q[1] + q[2]) / 2;
        rgb[2] = q[3];
        pentax_b2y_px(&b, rgb, ycc + 3 * x);
    }
}

/*
 * The LV frame from sensor-raw is a pure function of the picture size, the
 * B2Y registers and tables, the exposure factor and WB gains and clips:
 * keep the last frame and develop again only when one of them changes
 * (most LV frames, once AE settles).
 */
static void pentax_lv_raw_row(int y, int w, int h, uint8_t *ycc)
{
    static struct {
        int w, h, m[9], yc[9];
        uint32_t tc, wb[4];
        double k, win[4];
        uint8_t tone[2048], lut[0x300];
    } key, nk;
    static uint8_t *frame;

    if (!y) {
        PentaxB2y b;
        int i;

        memset(&nk, 0, sizeof(nk));
        pentax_b2y_regs(&b);
        nk.w = w;
        nk.h = h;
        memcpy(nk.m, b.m, sizeof(nk.m));
        memcpy(nk.yc, b.yc, sizeof(nk.yc));
        nk.tc = b.tc;
        for (i = 0; i < 4; i++) {
            nk.wb[i] = PENTAX_W20(0x2006004C + 4 * i);
        }
        nk.k = pentax_lv_k();
        memcpy(nk.win, pentax_lv_win, sizeof(nk.win));
        memcpy(nk.tone, b.tone, sizeof(nk.tone));
        memcpy(nk.lut, b.lut, sizeof(nk.lut));
        if (!frame || memcmp(&nk, &key, sizeof(key))) {
            key = nk;
            g_free(frame);
            frame = g_malloc((size_t)w * h * 3);
            for (i = 0; i < h; i++) {
                pentax_lv_row(i, w, h, frame + (size_t)i * w * 3);
            }
        }
    }
    memcpy(ycc, frame + (size_t)y * w * 3, w * 3);
}

/*
 * LV zoom (FACT, K-1 II and KP traces): the IZA LV job is an AFFINE pass
 * (slot 5, matrix as in playback's rotate, display.c) from the B2Y frame
 * in port 0 to the 720x480 port 1: sx = m0 + m2 x, sy = m1 + m5 y. LV:
 * m0 = m1 = 0, m2 x 720 and m5 x 480 = the B2Y window PDIHSIZ x PDIVSIZ
 * 0x20061140/44 (K-1 II 2444x978, a 1/3 H x 1/5 V readout; KP 2000x800).
 * OK magnifies: the sensor changes readout mode (K-1 II and KP x2/x4:
 * 1/3 x 1/3, 2444x1630 / 2000x1334, the whole picture) and the matrix
 * picks the centre (m2 = m5), the 4-way pad moves m0/m1. KP x8/x16: a
 * 1:1 band of 6000x1200 lines; K-1 II x8, x10, x16: 7332x950, 950, 900.
 * So the window is (m0, m1) + (m2, m5) x port 1 in the B2Y window; its
 * lines cover the picture height times band = PDIVSIZ / PDIHSIZ x m2 / m5
 * x 3:2 (the matrix keeps the picture's aspect, so the vertical
 * subsampling is m2 / m5 times the horizontal). A 1:1 band starts at the
 * sensor line in CIS registers band_reg (K-1 II 8/9, KP 0x0A/0x0B; the
 * count follows, 950 / 1200): a vertical pan moves m1 within the band and,
 * past its edge, the band (K-1 II: start + m1 stays the same line). The
 * picture's top is line band_top (INF: the first zoom's band is centred,
 * K-1 II 2014 for 950 of 4888 lines, KP 1442 for 1200 of 4000).
 * ponytail: the picture is 3:2; within 1% of the whole picture is the
 * whole picture, as LV's matrix maps to 2443 of 2444 columns.
 */
static void pentax_lv_window(void)
{
    const PentaxCis *c = &pentax_body->cis;
    uint32_t l = PENTAX_IZA(0x80C + 0x20 * 5), s1 = PENTAX_IZA(0x260), t[21];
    double ph = PENTAX_W20(0x20061140) & 0x3FFF;
    double pv = PENTAX_W20(0x20061144) & 0x3FFF;
    double *z = pentax_lv_win, m[6], band;
    int32_t r[6];
    int i;

    z[0] = z[1] = 0;
    z[2] = z[3] = 1;
    if (!l || !ph || !pv) {
        return;
    }
    PENTAX_RD(l, t, sizeof(t));
    PENTAX_RD(le32_to_cpu(t[20]), r, sizeof(r));
    for (i = 0; i < 6; i++) {
        m[i] = (int32_t)le32_to_cpu(r[i]) / 65536.0;
    }
    if (m[3] || m[4] || m[2] <= 0 || m[5] <= 0) {
        return;                                 /* not a crop */
    }
    band = MIN(pv / ph * m[2] / m[5] * 1.5, 1);
    z[0] = m[0] / ph;
    z[1] = (1 - band) / 2 + band * m[1] / pv;
    if (band < 1 && c->band_reg) {
        z[1] = (pentax_cis_reg[c->band_reg] |
                pentax_cis_reg[c->band_reg + 1] << 8) - c->band_top + m[1];
        z[1] *= 1.5 / ph;
    }
    z[2] = m[2] * (s1 & 0xFFFF) / ph;
    z[3] = band * m[5] * (s1 >> 16 & 0x3FFF) / pv;
    if (fabs(z[0]) < 0.01 && fabs(z[1]) < 0.01 && z[2] > 0.99 &&
        z[3] > 0.99) {
        z[0] = z[1] = 0;
        z[2] = z[3] = 1;
    }
}

/* pentax_lv_raw_row()'s YCbCr as semi-planar: Y at ya, Cb,Cr pairs at ca (4:2:0) */
static void pentax_put_ycc(hwaddr ya, uint32_t yp, hwaddr ca, uint32_t cp,
                           int w, int h)
{
    int x, y;
    g_autofree uint8_t *ycc = NULL, *yl = NULL, *cl = NULL;

    if (!w || w > 8192 || !h) {
        return;
    }
    ycc = g_malloc(w * 3);
    yl = g_malloc(w);
    cl = g_malloc(w);
    for (y = 0; y < h; y++) {
        pentax_lv_raw_row(y, w, h, ycc);
        for (x = 0; x < w; x++) {
            yl[x] = ycc[3 * x];
            cl[x] = ycc[3 * (x & ~1) + 1 + (x & 1)];    /* Cb, Cr pairs */
        }
        PENTAX_WR(ya + (hwaddr)y * yp, yl, w);
        if (!(y & 1)) {
            PENTAX_WR(ca + (hwaddr)(y / 2) * cp, cl, w & ~1);
        }
    }
}

/*
 * The job's output window: slot 12's list words 7/8 = x1 << 16 | x0,
 * y1 << 16 | y0 after the 0x110A0020 header (as the resize's slot 29,
 * display.c). LV: the whole 720x480 Vram; movie: 684x384 at 18, 48, the
 * 16:9 frame (FACT, KP list dumps).
 */
void pentax_lv_picture(void)
{
    uint32_t sz = PENTAX_IZA(0x260), l = PENTAX_IZA(0x80C + 0x20 * 12), t[9];
    uint32_t x0 = 0, y0 = 0;

    if (l) {
        PENTAX_RD(l, t, sizeof(t));
        if (le32_to_cpu(t[6]) == 0x110A0020) {
            x0 = le32_to_cpu(t[7]) & 0x1FFE;
            y0 = le32_to_cpu(t[8]) & 0x1FFE;
        }
    }
    pentax_lv_window();
    cpu_disable_ticks();                /* host time is not guest time */
    pentax_put_ycc(PENTAX_IZA(0x264) + y0 * PENTAX_IZA(0x250) + x0,
                   PENTAX_IZA(0x250),
                   PENTAX_IZA(0x268) + y0 / 2 * PENTAX_IZA(0x254) + x0,
                   PENTAX_IZA(0x254), sz & 0xFFFF, sz >> 16 & 0x3FFF);
    cpu_enable_ticks();
}

/*
 * AE/AWB statistics unit 0x20044000 into PRO write unit PWCH6 (FACT: the
 * firmware's reader FUN_403c2884 / KP FUN_4057e72c, stats/static, rt):
 *  grid: origin AEV +8 / AEH +0xC (lines / pixels), block AEVW +0x10 /
 *    AEHW +0x14, counts AEVBC +0x18 / AEHBC +0x1C [6:0]; valid windows
 *    AECW +0x20 (Y) and AWBCW +0x24 (colour), V [8:0], H [25:16] (INF:
 *    from the block origin; the firmware always programs them = block).
 *  output at PWSA 0x20044F1C, per block row: u32 Ysum[AEHBC], then
 *    AEHBC x {u32 N, Rsum, Gsum, Bsum}, sums over 2x2 RGGB quads of
 *    12-bit samples, G = (Gr + Gb + 1) >> 1, Y = (AEYK* +0x28..+0x34 .
 *    R Gr Gb B + 128) >> 8, N = colour quads.
 *  source PWCH6 +4 bit 0 (FACT: 1 in capture, 0 in LV): 1 = memory via
 *    PRCH0/PRCH1 (even / odd lines at PRSA +0x1C, stride PRLSIZE +0x20,
 *    PRHSIZE +0x28 bytes, >> M2PBSFT), black included (the firmware
 *    subtracts 16 x N); reproduces the DNG's own MakerNote 0x0405
 *    statistics in 4096/4096 blocks (stats/static an4.py). 0 = the sensor,
 *    black-free (INF: the LV descriptor's offsets are 0).
 * Written at the PWCH6 end and, in LV, at every VD while TRG bit 0 is set
 * (FACT: the KP, and the K-1 II once LV stops restarting, start it once
 * and only move PWSA every frame).
 * ponytail: the sensor source is the sensor-raw picture-area cell per block
 * (pentax_raw_geos; the grid's own offsets and the 3H/5V readout are ignored:
 * the LV picture shows the whole area too), every 4th quad, times the block's
 * quad count, scaled by the programmed exposure like the picture
 * (pentax_lv_k), so LV AE closes its loop. The colour limits
 * +0x38..+0x70 are not decoded (the firmware sets 0..0xFF: every quad
 * passes).
 */

static void pentax_aeawb_quad(const int *q, const int *wy, int ny, int nc,
                              uint32_t *y, uint32_t *c)
{
    *y += ny * ((wy[0] * q[0] + wy[1] * q[1] + wy[2] * q[2] +
                 wy[3] * q[3] + 128) >> 8);
    c[0] += nc;
    c[1] += nc * q[0];
    c[2] += nc * ((q[1] + q[2] + 1) >> 1);
    c[3] += nc * q[3];
}

static void pentax_aeawb(void)
{
    static uint32_t row[127 * 5];
    uint32_t dst = PENTAX_W20(0x20044F1C) & ~7, ae = PENTAX_W20(0x20044020);
    uint32_t awb = PENTAX_W20(0x20044024);
    int v0 = PENTAX_W20(0x20044008) & 0x3FFF;
    int h0 = PENTAX_W20(0x2004400C) & 0x3FFF;
    int vw = PENTAX_W20(0x20044010) & 0x1FF;
    int hw = PENTAX_W20(0x20044014) & 0x3FF;
    int nv = PENTAX_W20(0x20044018) & 0x7F, nh = PENTAX_W20(0x2004401C) & 0x7F;
    int aev = MIN(ae & 0x1FF, vw) / 2, aeh = MIN(ae >> 16 & 0x3FF, hw) / 2;
    int awv = MIN(awb & 0x1FF, vw) / 2, awh = MIN(awb >> 16 & 0x3FF, hw) / 2;
    int wy[4], bx, by, i, j, s;
    bool mem = PENTAX_W20(0x20044F04) & 1;
    double k = mem ? 0 : pentax_lv_k();
    uint32_t pa0 = PENTAX_W20(0x2004561C), pa1 = PENTAX_W20(0x2004571C);
    uint32_t pl = PENTAX_W20(0x20045620);
    uint32_t pw = MIN(PENTAX_W20(0x20045628) & 0xFFFFFF, 0x10000) / 2;
    int sh = PENTAX_W20(0x20045018) & 0xF;
    g_autofree uint16_t *l0 = mem ? g_new(uint16_t, pw) : NULL;
    g_autofree uint16_t *l1 = mem ? g_new(uint16_t, pw) : NULL;

    if (!dst || !nv || !nh || !vw || !hw) {
        return;
    }
    for (s = 0; s < 4; s++) {
        wy[s] = PENTAX_W20(0x20044028 + 4 * s) & 0x1FF;
    }
    cpu_disable_ticks();                /* host time is not guest time */
    for (by = 0; by < nv; by++) {
        memset(row, 0, nh * 20);
        if (mem) {
            for (j = 0; j < MAX(aev, awv); j++) {
                uint32_t k = (v0 + by * vw) / 2 + j;    /* line pair */

                PENTAX_RD(pa0 + (hwaddr)k * pl, l0, pw * 2);
                PENTAX_RD(pa1 + (hwaddr)k * pl, l1, pw * 2);
                for (bx = 0; bx < nh; bx++) {
                    for (i = 0; i < MAX(aeh, awh); i++) {
                        int x = h0 + bx * hw + 2 * i, q[4];

                        if (x + 1 >= pw) {
                            break;
                        }
                        q[0] = le16_to_cpu(l0[x]) >> sh;
                        q[1] = le16_to_cpu(l0[x + 1]) >> sh;
                        q[2] = le16_to_cpu(l1[x]) >> sh;
                        q[3] = le16_to_cpu(l1[x + 1]) >> sh;
                        pentax_aeawb_quad(q, wy, j < aev && i < aeh,
                                          j < awv && i < awh, &row[bx],
                                          &row[nh + 4 * bx]);
                    }
                }
            }
        } else {
            for (bx = 0; bx < nh; bx++) {
                int q[4];

                pentax_raw_cell(bx, nh, by, nv, 8, k, q);
                pentax_aeawb_quad(q, wy, aev * aeh, awv * awh, &row[bx],
                                  &row[nh + 4 * bx]);
            }
        }
        PENTAX_WR(dst + (hwaddr)by * nh * 20, row, nh * 20);
    }
    cpu_enable_ticks();
}

/* ---- AE (metering) sensor -----------------------------------------------
 * The K-1 II meters through the viewfinder with its own AE sensor (FACT,
 * Ghidra and traces of AeSensorService "ASS"):
 *  - AFE registers: 6-byte frames {register u16 LE, value u32 LE} on the
 *    SPI unit 0xD0005000 (FUN_4052EA5C -> FUN_4090D9A4, select +0 bit 30,
 *    count +0x18). Per frame: 0x10 [4:0] readout mode (index of 7 x
 *    flicker + m in the table at 0x40A3CB13, FUN_4052EE58), 0x11 [31:8]
 *    start line and 0x13 [9:0] whole periods (long integration), 0x12
 *    [21:8] shutter clocks with bit 0 (short), 0x31 gain: [13:12] CDS step
 *    (x 2^-1/2, 1, 2^1/2, 2 for 1, 0, 2, 3) and [10:0] in 0.0342 dB steps
 *    (FUN_40584280 / FUN_4089772C: code = log10(p / 0x2000) x 20 / 0.0342,
 *    traced). Readout modes m 0-3 are worth 1, 4, 8, 40 x (the split in
 *    FUN_404BA284), whose tables (0x40A4B2B0, 0x40A4B370) give line time,
 *    frame period and shutter offset; pentax_aes_exposure inverts it.
 *  - VSYNC: EXIU ch 0x18, GIC 0xD4 (ISR FUN_40583384, frame counter
 *    +0x94F4); the standby cycle FUN_405872E0 steps on it, the metering
 *    loop FUN_40586BF0 runs only with it, and FUN_40581CE8 waits up to 1 s
 *    for one ("[ASS] AFE VSYNC ERROR"). Without it P showed no Tv/Av and a
 *    viewfinder P still never released.
 *  - Frames: PRO write units PWCH0/1 (trim units 0/1: 152 samples, PWLSIZE
 *    0x260 = two lines, PWCH1 one line after PWCH0), started once (TRG
 *    xx01) and then one frame per VD into four rotating buffers; the
 *    service waits for both ends (events 0x80000013/14 -> flag 0x10,
 *    FUN_405835D4) with a 1 s timeout ("WaitForProcess() NG PATTERN:0x10").
 *    Per frame it writes the AFE batch, then the PWCH0/1 addresses and the
 *    trim height: 10 lines per unit in mode m 3, 50 / 100 / 402 in m 2 / 1
 *    / 0 (brighter scenes). The wave-detect type (FUN_406E4A98, geometry
 *    table at 0x40A4EBF8: 120 samples x 720 / 180 / 90 / 18 lines for types
 *    0-3) reads from line y0 = lines / 10 (descriptor +0x10) on: type 3
 *    (FUN_406E3568) 2x2 cells from column 18, 30 cells, columns 138-149 as
 *    the black level; types 0-2 (FUN_406E3E20) also subtract the dark rows
 *    above y0 per column, so image there zeroed every cell (P crept
 *    instead of metering in bright light). The cells go through
 *    FUN_406E2200 (per-cell gain) to FUN_404BAC98 (log grid) and
 *    FUN_404B826C, whose result (+0x13C, 0x100 per EV of signal) the loop
 *    drives to +0x140 (0xE00). Its exposure belief per frame (state +0x24
 *    type, +0x2C gain x 8190, +0x30 integration in us, times the type's
 *    1 / 4 / 8 / 40 at 0x40A4B390) matched the inverted registers.
 *  - The metering loop (FUN_40586BF0) takes a frame end (flag 0x10) and
 *    skips ("SKIP ExcuteWaveDetectExposure") or cancels ("CANCEL", in
 *    FUN_40585694) the frame when a VSYNC came since its start: the next
 *    frame's registers would miss their VSYNC. So the VSYNC must not
 *    follow the frame end closely (F: with the VSYNC 1.2 ms after it,
 *    every frame cancelled and Space took no still).
 * Model: the AE VSYNC runs on the VD's frame grid (the KP's on the
 * sensor's own frame, pentax_aes_period) once the AFE got its
 * first register, at the VD (frame start), 5 ms before the frame end (INF:
 * the readout; mode 0's 402 lines take 5.4 ms); at each VD frame end
 * free-running PWCH0/1 get the frame:
 * sample = 64 + light x 4 x exposure x PENTAX_AES_K, light the 12-bit
 * black-free scene RGGB at that cell of a 69 x (image lines / 2) grid,
 * rotated as the firmware reads it (x -> scene row, y -> scene column from
 * the right), of the sensor-raw picture, as shot at sensor-raw-exposure,
 * times scene-ev; the
 * first lines / 10 lines and columns 138 and up are black. The exposure
 * uses the registers latched when PWCH0 is re-armed (the batch is complete
 * then; the board's VD could fall inside a batch and mix two frames').
 * ponytail: CFA R G / G B, 14 bits (the trims clip at 0x3FFF), black 64,
 * the register meanings and the latch point are INF, the period is the
 * board's VD (INF: the firmware's long integration counts periods of
 * 40 / 33.4 ms, 50 / 60 Hz, so the real sensor runs at that rate).
 * Readout modes m 0-3 are worth the firmware's 1, 4, 8, 40 (FACT: the
 * split FUN_404BA284 divides the gain by them, and the wave detection
 * normalises every type to the same 4 x mean per cell), times 2.07,
 * the mode-0 calibration kept from the earlier fit. The old fitted
 * 2.07 / 5.38 / 8.44 made each step from a dim mode to mode 0 meter
 * up to 1 EV too bright. PENTAX_AES_K is the calibration knob: P at
 * scene-ev 0 meters the as-shot EV (fitted on a host JPEG scene,
 * scene.jpg, given 1/125 F8 ISO 100, EV 13: P gave 1/400 F8 ISO 200 at
 * 0.1).
 */
#define PENTAX_AES_K 0.066
static uint32_t pentax_aes_reg[0x80], pentax_aes_lat[0x80];
static QEMUTimer *pentax_aes_t;

static void pentax_aewd_frame(void);
static uint8_t pentax_ppu_reg[0x40000];   /* PPU registers, byte addressed */

/*
 * KP: does the PPU's AE wave detection run on this AE frame, so that its end
 * raises EXIU INT0? FACT (KP 1.31 image B): AeSensorService counts INT0 at
 * +0x981C (FUN_40664ED8). After a still its exposure FUN_4066A0C0 zeroes the
 * count, enables the AEWD (0x2400 = 0x31, at the first AE VSYNC), waits one
 * more VSYNC, queues 0x2410 = 0x0D (bit 0, [3:1] = 6; FUN_409DE89C, its only
 * writer of 6), waits r9 = request +0x18 INT0s (0 in every run) and 3 more
 * VSYNCs, reads the result and wants the count to be r9 + 2, else "[AeSenSer]
 * Exposure Timing Error" and the result is dropped (0x4066A30C). The queued
 * write goes out at the next INT0 (PPU event class 0x10; FUN_409DEA04 holds
 * class 0x10 transmits while r9 INT0s are counted). So the count is r9 + 2
 * if no INT0 comes while 0x2400 bit 0 is clear and none after 0x2410 = 0x0D
 * (INF: the AEWD off, and 0x0D its hold setting). The board pulsed INT0 at
 * every AE VSYNC: 5 for r9 0, at every P / Av / Tv viewfinder still.
 */
static bool pentax_aewd_on(void)
{
    return (pentax_ppu_reg[0x2400] & 1) &&
           (pentax_ppu_reg[0x2410] & 0xF) != 0xD;
}

/*
 * The KP's AE sensor frame (PentaxBody.ae_ppu_wd), or 0 to stay on the VD
 * grid. FACT (K-1 II FUN_4052EE58 / FUN_4052ED40 / FUN_404BA284; the KP
 * has the same tables at 0x40A9B339 / 0x40A9F884): AFE register 0x10 [4:0]
 * is an index into a list of readout modes n = 7 x group + m (group 0
 * short integrations, 1 and 2 the 50 / 60 Hz flicker groups; n 35-44 are
 * special modes, e.g. 39 for a still and 36 for the restart, with no
 * frame time in the table), and each m's record holds the group's frame
 * time: 40.0 ms (group 1), 33.4 ms (2) and 1.7-5.5 ms (0). The KP meters
 * in index 0 (n 0) and 4 (n 7), runs a still in 0x10 (n 39) and stops in
 * 0x15 (n 36). After a still its AeSensorService (FUN_4066A4DC) waits
 * five VSYNCs while CaptureBayer holds the lock the drive's mirror-down
 * event waits on; on the VD grid (85.4 ms, then 67 ms) that took 334 ms
 * and the drive's 190 ms sequence limit ran out in P, Av and Tv
 * ("SEQUENCE TIMEOUT", "S250 DriveError!!(1)").
 * ponytail: each group's period in whole 0.1 ms, group 0 held to
 * PENTAX_AES_MIN_US and n 35-44 given 33.4 ms; all calibration, not the
 * sensor's. Group 0's real 1.7-5.5 ms frames are more work than B and A
 * keep up with under -icount (P released up to 0.7 s later; 8-12 ms gave
 * "DPU Com Timeout" at LV entry); 16.7 and 33.4 ms there stopped every
 * metered release; n 35-44 on the VD grid brought the SEQUENCE TIMEOUT
 * back. LV entry's "DPU Com Timeout" (CaptureP's 100 ms wait for a PPU
 * reply, FUN_406D1770) depends on this grid's phase at the 0.1 ms level:
 * the table's 40.004 ms for n 7 gave it at 7 of 8 entry times, 40.000 at
 * none (INF: a race on the PPU link; not traced). The AE pair PWCH0/1's
 * frames stay on the VD grid. The K-1 II stays on the VD grid: its AE
 * frames come through PWCH0/1 there, and its metering is calibrated on
 * it.
 */
#define PENTAX_AES_MIN_US 20000

/* register 0x10 [4:0], an index into the list at 0x40A3CB13 (KP 0x40A9B339) */
static int pentax_aes_n(uint32_t r10)
{
    static const uint8_t num[23] = {0, 1, 2, 3, 7, 8, 9, 10, 14, 15, 16, 17,
                                    5, 6, 37, 38, 39, 40, 42, 43, 35, 36, 44};

    r10 &= 0x1F;
    return r10 < ARRAY_SIZE(num) ? num[r10] : 0;
}

static int64_t pentax_aes_period(void)
{
    static const uint32_t us[3] = { PENTAX_AES_MIN_US, 40000, 33400 };
    int n = pentax_aes_n(pentax_aes_reg[0x10]);

    if (!pentax_body->ae_ppu_wd) {
        return 0;
    }
    return us[n < 21 ? n / 7 : 2] * (int64_t)SCALE_US;
}

static void pentax_aes_vsync(void *opaque)
{
    static int64_t due;                 /* this VSYNC's time, own period */
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t p = pentax_aes_period();

    if (pentax_body->ae_ppu_wd && pentax_aes_lat[0x31] && pentax_aewd_on()) {
        pentax_aewd_frame();            /* the frame that just ended */
        pentax_exiu_pulse(PENTAX_EXIU_INT0);
    }
    pentax_exiu_pulse(PENTAX_EXIU_AE);
    if (!p) {
        due = 0;
        timer_mod(pentax_aes_t, pentax_vd_grid() + pentax_vd_period());
        return;
    }
    due = (due && due <= now && now - due < p ? due : now) + p;
    timer_mod(pentax_aes_t, due);
}

static void pentax_aes_wr(hwaddr pa, uint64_t val)
{
    uint8_t b[6];
    unsigned i, r;

    if (pa == 0x2004491C) {             /* PWCH0 re-armed: batch complete */
        memcpy(pentax_aes_lat, pentax_aes_reg, sizeof(pentax_aes_lat));
    }
    if (!pentax_body->ae_afe_spi || pa != 0xD0005018 || (val & 0x1F) != 6 ||
        !(PENTAX_GPIO(0xD0005000) >> 30 & 1)) {
        return;
    }
    for (i = 0; i < 6; i++) {                         /* +4.., MSB first */
        b[i] = PENTAX_GPIO(0xD0005004 + i / 4 * 4) >> (24 - 8 * (i % 4));
    }
    r = b[0] | b[1] << 8;
    if (r < ARRAY_SIZE(pentax_aes_reg)) {
        pentax_aes_reg[r] = ldl_le_p(b + 2);
    }
    if (pentax_body->ae_ppu_wd && r == 0x31) {     /* KP: batch complete */
        memcpy(pentax_aes_lat, pentax_aes_reg, sizeof(pentax_aes_lat));
    }
    if (!pentax_aes_t) {
        pentax_aes_t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_aes_vsync,
                                    NULL);
        pentax_aes_vsync(NULL);
    }
}

/*
 * The exposure the AE sensor's registers set, relative: integration (s) x
 * readout-mode sensitivity x AFE gain, the inverse of the firmware's split
 * (FUN_404BA284, tables at 0x40A4B2B0 / 0x40A4B370 / 0x40A3CB13).
 */
static int pentax_aes_num(void)     /* 7 x flicker + readout mode m */
{
    int n = pentax_aes_n(pentax_aes_lat[0x10]);

    return n < 21 ? n : 0;
}

static double pentax_aes_exposure(void)
{
    static const uint32_t line_ns[4] = {13370, 21370, 32037, 117370};
    static const uint32_t t0_ns[4] = {7667, 15667, 26333, 111667};
    static const uint32_t per_us[3][4] = {      /* flicker 0, 1, 2 */
        {5468, 2244, 1762, 1761},
        {40004, 40005, 40014, 40023},
        {33413, 33402, 33415, 33451},
    };
    static const double sens[4] = {2.07, 8.28, 16.56, 82.8};  /* 1/4/8/40 */
    static const double cds[4] = {1, M_SQRT1_2, M_SQRT2, 2};
    const uint32_t *r = pentax_aes_lat;
    uint32_t r12 = r[0x12], r31 = r[0x31];
    int n = pentax_aes_num(), m = MIN(n % 7, 3);
    int fl = MIN(n / 7, 2);
    double t;

    if (r12 & 1) {              /* electronic shutter, 27 MHz clocks */
        t = ((t0_ns[m] * 1000 + 0x4856) / 0x90AD + 0x17 -
             (int)(r12 >> 8 & 0x3FFF)) * 37.037e-9;
    } else {                    /* whole periods less a start line */
        int lp = (per_us[fl][m] * 1000 + line_ns[m] / 2) / line_ns[m];

        t = ((double)lp * ((r[0x13] & 0x3FF) + 1) -
             (int)(r[0x11] >> 8 & 0xFF1FFF) - 2) *
            line_ns[m] * 1e-9 + t0_ns[m] * 1e-9;
    }
    return MAX(t, 60 * 37.037e-9) * sens[m] * cds[r31 >> 12 & 3] *
           pow(10, (r31 & 0x7FF) * 0.0342 / 20);
}

/* scene light (12-bit) to AE-sensor signal (14-bit, black-free) */
static double pentax_aes_k(void)
{
    return 4.0 * pentax_aes_exposure() * PENTAX_AES_K * pentax_ev_q12 / 4096 *
           pentax_sraw_f * pentax_sraw_f /
           (pentax_sraw_t * pentax_sraw_iso / 100);
}

static void pentax_aes_frame(void)
{
    static int lin[69][512][4];         /* scene RGGB per cell */
    uint32_t a[2];
    uint16_t line[512];
    int w = 0, h = 0, pl = 0, n, j, x;
    double k;

    for (n = 0; n < 2; n++) {
        int s = PENTAX_W20(0x20044904 + n * 0x100) & 7;

        if ((PENTAX_W20(0x20044900 + n * 0x100) & 3) != 1 ||
            pentax_pw_pend >> n & 1) {
            return;                         /* not the free-running pair */
        }
        a[n] = PENTAX_W20(0x2004491C + n * 0x100);
        w = PENTAX_W20(0x2004415C + s * 0x100) & 0x3FFF;
        h = PENTAX_W20(0x20044158 + s * 0x100) & 0x3FFF;
        pl = PENTAX_W20(0x20044920 + n * 0x100);
    }
    if (!pentax_body->ae_afe_spi || w < 140 || w > ARRAY_SIZE(line) ||
        !h || h > 512 || pl != 4 * w || MAX(a[0], a[1]) - MIN(a[0], a[1]) !=
        2 * w) {
        return;
    }
    k = pentax_aes_k();
    cpu_disable_ticks();                /* host time is not guest time */
    for (x = 0; x < 69; x++) {          /* scene row x, column y (of h) */
        for (j = 0; j < h; j++) {
            pentax_raw_cell(j, h, x, 69, 16, 1, lin[x][j]);
        }
    }
    for (n = 0; n < 2; n++) {
        for (j = 0; j < h; j++) {
            int y = 2 * j + (a[n] > MIN(a[0], a[1]));   /* frame line */
            int ys = (y - h / 5) * 2 * h / (2 * h - h / 5);  /* image line */

            for (x = 0; x < w; x++) {
                double v = x < 138 && ys >= 0 ?
                    lin[x / 2][h - 1 - ys / 2][(ys & 1) * 2 + (x & 1)] * k : 0;

                line[x] = cpu_to_le16(64 + lrint(MIN(v, 0x3FFF - 64)));
            }
            PENTAX_WR(a[n] + (hwaddr)j * pl, line, w * 2);
        }
    }
    cpu_enable_ticks();
}

/*
 * KP (PentaxBody.ae_ppu_wd): the AE sensor's wave detection runs in the
 * PPU, not in software on PWCH0/1 frames as on the K-1 II (FACT, Ghidra and
 * traces of B). Per metering frame AeSensorService (metering loop
 * FUN_40668a30) queues a PPU read (FUN_40668774: header 01 01 00 00 02 00
 * 00 00, register 0x20000, flags 0xB10 = sent on event class 0x10 with a
 * reply event) of +0x9BBC bytes (0x2E0C; +0x9BC0 for type 3) into its
 * frame buffer. The PPU driver (FUN_407061b0) sends class-0x10 requests on
 * GIC 0xB3, EXIU ch 7 ("pcExtIntPortInt0"), which AeSensorService also
 * counts (FUN_40664ed8). The reply reaches AeSensorPPUControlService's
 * driver 0x13A (FUN_409fe148) as event 0x120B001 -> flag 0x4000, which
 * FUN_40667334 polls with no timeout. WaveCorrect (FUN_409dbf38) reads the
 * result: a 12-byte header, then four planes (R, Gr, Gb, B: INF) of rows
 * of 32 u16, 30 picture cells and two black cells, into a 45 x 30 grid.
 * The 30 picture cells land at AEMeteringSegments rows R = (cell + 4) mod 32,
 * i.e. the picture starts at buffer cell 28 and wraps (28..31, 0..25); the
 * two black cells are 26 and 27 (subtracted for type 1). (FACT: a ramp probe,
 * cell C -> value (C+1), gave output rows 0-3 from cells 28-31 and row 4 from
 * cell 0.) Rows per plane by type: 0 and 1: 45, one
 * per grid row; 2: 46 (rows 1-22 -> grid 2k - 1, rows 23-45 -> 2(k - 23));
 * 3: 10 (rows 1-4 -> grid 10k - 5.., rows 5-9 -> 10(k - 5).., 5 grid rows
 * each); row 0 of types 2 and 3 is not read.
 * Model: at each AE VSYNC (after the first batch) the board fills that
 * buffer from the frame just ended and raises INT0; a PPU read of register
 * 0x20000 returns it. Cell = the K-1 II model's black-free signal
 * (pentax_aes_k: the same AFE, its register set-up traced identical) times
 * PentaxBody.aewd_k, clipped to 0xFFFF; the type taken as the latched
 * readout mode m, the registers latched at the batch's last write (0x31;
 * the KP never re-arms PWCH0). The 30 picture cells are written at buffer
 * cells (c + 28) mod 32 so they reach AEMeteringSegments rows 0..29 in scene
 * order (before this the fill started at cell 0, so rows 2-3 fell on the
 * empty black cells 30/31 and the vertical axis was rotated by 4).
 * ponytail: the 0x24xx window registers are not decoded (30 x 45 cells over
 * the whole scene, one scene pixel per cell), the two black cells 0, the
 * header 0; the grid orientation (cell column = scene row, grid row = scene
 * column from the right, as the K-1 II's sensor) is INF. A shot's
 * AEMeteringSegments plane 0 then correlates positively with the scene (id
 * orientation), as a real KP's does (measured against KP DNGs read in place).
 */
static uint8_t pentax_aewd[12 + 4 * 46 * 64];

static void pentax_aewd_frame(void)
{
    static const uint8_t rows[4] = {45, 45, 46, 10}, fld[4] = {0, 0, 23, 5};
    static const uint8_t rep[4] = {1, 1, 1, 5};
    int t = MIN(pentax_aes_num() % 7, 3), c, r, p, q[4];
    double k = pentax_aes_k() * pentax_body->aewd_k;

    memset(pentax_aewd, 0, sizeof(pentax_aewd));
    cpu_disable_ticks();                /* host time is not guest time */
    for (c = 0; c < 30; c++) {          /* cell column = scene row */
        for (r = fld[t] ? 1 : 0; r < rows[t]; r++) {
            int o = (!fld[t] ? r : r < fld[t] ? 2 * r - 1 : 2 * (r - fld[t])) *
                    rep[t] + rep[t] / 2;     /* grid row, the run's centre */

            pentax_raw_cell(44 - o, 45, c, 30, 16, 1, q);
            for (p = 0; p < 4; p++) {
                stw_le_p(pentax_aewd + 12 +
                         (p * rows[t] + r) * 64 + (c + 28) % 32 * 2,
                         MIN(lrint(q[p] * k), 0xFFFF));
            }
        }
    }
    cpu_enable_ticks();
}

/*
 * A unit end that comes more than 5 ms late is moved to 10 ms from now:
 * the virtual clock jumped over the guest (with icount off, a descheduled
 * vCPU thread), and the guest must first run what came due in the jump
 * (seen: a 55 ms late LV unit end with QEMU stopped 120 ms, under -icount's
 * sleep before its warps stopped at the next deadline; icount-common.c).
 * INF: the cause of the KP's m_PpuObReadComp assertion under host load
 * (CaptureBayerService.cpp:3171, no file): a readout end in the same jump
 * as CaptureWorkerService's 30 ms sleep, before that task reads the PPU's
 * OB (register 0x50, FUN_405dff78); not reproduced. Under -icount a unit
 * now always ends on time, so this never fires there.
 * ponytail: a fixed grace; a real dependency (the end after the OB read)
 * if 10 ms of guest time ever is not enough.
 */
#define PENTAX_UNIT_LATE (5 * SCALE_MS)
#define PENTAX_UNIT_GRACE (10 * SCALE_MS)

static void pentax_unit_done(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), next = INT64_MAX;
    uint32_t done = 0;
    bool b2y;
    int i;

    for (i = 0; i < 8; i++) {
        if (now - pentax_due[i] > PENTAX_UNIT_LATE &&
            (i < 7 ? pentax_pw_pend >> i & 1 : pentax_b2y_pend)) {
            qemu_log("pentax: unit %d ends %" PRId64
                     " ms late, moved\n", i,
                     (now - pentax_due[i]) / SCALE_MS);
            pentax_due[i] = now + PENTAX_UNIT_GRACE;
        }
    }
    for (i = 0; i < 7; i++) {
        if (pentax_pw_pend >> i & 1 && pentax_due[i] <= now) {
            done |= 1u << i;
        } else if (pentax_pw_pend >> i & 1) {
            next = MIN(next, pentax_due[i]);
        }
        pentax_pw[i] |= done >> i & 1;
    }
    b2y = pentax_b2y_pend && pentax_due[7] <= now;
    if (pentax_b2y_pend && !b2y) {
        next = MIN(next, pentax_due[7]);
    }
    for (i = 0; i < 2; i++) {
        pentax_obd[i] |= PENTAX_W20(0x20040704 + i * 0x100) & 1;
    }
    if (b2y) {
        pentax_yintf |= 1 | (PENTAX_W20(0x20061204) & 7) << 4 | 0x80;
        /* ponytail: a refused develop (logged) leaves YW0/YW1 stale */
        if (pentax_sraw_at && pentax_prch_pend &&
            (PENTAX_W20(0x20061094) & 1)) {
            cpu_disable_ticks();        /* host time is not guest time */
            pentax_develop();
            cpu_enable_ticks();
        }
    }
    if (done & 0x40) {
        pentax_aeawb();
    }
    pentax_pw_pend &= ~done;
    if (b2y) {
        pentax_b2y_pend = pentax_prch_pend = false;
    }
    if (next != INT64_MAX) {
        timer_mod(pentax_unit_t, next);
    }
    pentax_sensor_update();
}

/*
 * A capture unit starts: it ends 100 ms later (see the top of the file).
 * PWCH0/1 also take the sensor-raw frame; a still-size one leaves the unit
 * running (pentax_pw_still) in a Pixel Shift capture.
 */
static void pentax_unit_start(int u)
{
    if (!pentax_unit_t) {
        pentax_unit_t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_unit_done,
                                     NULL);
    }
    /*
     * Each unit ends 100 ms after its own start. A start that joined a
     * pending timer let a B2Y end before its PRCH0 start (1 ms after
     * YRTRG) or a readout end early, which is the
     * CaptureBayerService.cpp:2792-2795 assert (INF: a shutter right
     * after a host develop, guest clock stopped and keys queued,
     * landed in the next strip's window and crashed there).
     */
    pentax_due[u] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100 * SCALE_MS;
    if (u == 7) {
        pentax_b2y_pend = true;
    } else {
        if (u < 2 && pentax_sraw_readout(u) && pentax_ps) {
            pentax_pw_still |= 1u << u;
        }
        pentax_pw_pend |= 1u << u;
    }
    timer_mod_anticipate_ns(pentax_unit_t, pentax_due[u]);
}

static void pentax_ahip_frame(void *opaque);

/*
 * Contrast AF detect unit (CProAfDetectUnit) 0x20042000, live view's
 * contrast AF (FACT, K-1 II B: driver FUN_403e4780 / FUN_403e546c, the
 * LV MMIO log, ContrastAfService FUN_404d6cd0, PRO ISR FUN_4060ef60):
 *  AFTRG +0 [1:0] = 1 runs it; AFINTENB +0x10 / AFINTFLG +0x14 bit 0
 *  (written 1 to clear), summary 0x20040018 & 0x50000, GIC 0x40, event
 *  0x8000000F; frame AFGV / AFGH / AFGVW / AFGHW +0x1C..+0x28 (LV: 4,
 *  10, 376, 2444); 35 windows at +0x400 + n x 0x80 (V start +0xC, H
 *  start +0x10, V size +0x14, H size +0x18; LV: a 7 x 5 grid of 286 x
 *  58). ContrastAfService takes each window's +0x28, +0x34 and +0x1C,
 *  each >> 2, as its contrast (m_ardwContrastAfData), V contrast
 *  (...DataV) and Y (...DataY), per frame with the lens pulse count.
 * ponytail: at each LV frame end the unit measures the IZA LV picture
 * (the window's share of it): sum |dY| along rows (+0x28), down columns
 * (+0x34) and of Y (+0x1C), scaled to the frame's pixel count and the
 * contrast times AFD_GAIN / (1 + (defocus / AFD_BLUR)^2), defocus = lens
 * - scene-focus in AF pulses; the picture itself stays sharp. INF: which
 * of the summary's two bits is AF (0x10000 here), the units of the results
 * and the filters; AFD_BLUR and AFD_GAIN are the calibration knobs.
 * B's hill detector (FUN_406e75e8, FACT) takes each window's contrast c,
 * Y and size S through a noise model (FUN_406e7458): (c / S - 0.068 x
 * about sqrt(Y / S)) / (Y / S) must rise above its thresholds, so the
 * colour bars' plain |dY| sums (in focus c / S = 1.9 against a floor of
 * 0.73 at Y / S = 128) stayed below them. AFD_GAIN 16 puts the bars'
 * peak at about 0.23; a textured raw reads far more.
 */
#define AFD_BLUR 40.0                   /* AF pulses that halve contrast */
#define AFD_GAIN 16.0                   /* contrast per |dY| of the picture */

static void pentax_afd_frame(void)
{
    uint32_t s1 = PENTAX_IZA(0x260), w1 = s1 & 0xFFFF, h1 = s1 >> 16;
    uint32_t fv = (PENTAX_W20(0x2004201C) + PENTAX_W20(0x20042024)) & 0x3FFF;
    uint32_t fh = (PENTAX_W20(0x20042020) + PENTAX_W20(0x20042028)) & 0x3FFF;
    g_autofree uint8_t *r = NULL;
    double d, f, k;
    int n;

    if ((PENTAX_W20(0x20042000) & 3) != 1 || !w1 || !h1 ||
        w1 > 8192 || h1 > 8192 || !fv || !fh) {
        return;
    }
    d = (pentax_af_lens() - pentax_af_focus) / AFD_BLUR;
    f = AFD_GAIN / (1 + d * d);
    k = (double)fv * fh / ((double)w1 * h1);
    r = g_malloc(w1 * 2);
    for (n = 0; n < 35; n++) {
        hwaddr a = 0x20042400 + n * 0x80;
        uint32_t v0 = PENTAX_W20(a + 0xC) & 0x3FFF;
        uint32_t h0 = PENTAX_W20(a + 0x10) & 0x3FFF;
        uint32_t x0 = MIN(h0 * w1 / fh, w1 - 2), y0 = MIN(v0 * h1 / fv, h1 - 2);
        uint32_t x1 = MIN((h0 + (PENTAX_W20(a + 0x18) & 0x3FFF)) * w1 / fh,
                          w1 - 1);
        uint32_t y1 = MIN((v0 + (PENTAX_W20(a + 0x14) & 0x7FF)) * h1 / fv,
                          h1 - 1);
        uint64_t ys = 0, ch = 0, cv = 0;
        uint32_t x, y;

        for (y = y0; y < y1; y++) {
            PENTAX_RD(PENTAX_IZA(0x264) + (hwaddr)y * PENTAX_IZA(0x250), r, w1);
            PENTAX_RD(PENTAX_IZA(0x264) + (hwaddr)(y + 1) * PENTAX_IZA(0x250),
                      r + w1, w1);
            for (x = x0; x < x1; x++) {
                ys += r[x];
                ch += abs(r[x + 1] - r[x]);
                cv += abs(r[w1 + x] - r[x]);
            }
        }
        stl_le_p(pentax_w20 + (a + 0x1C - 0x20000000), MIN(ys * k, UINT32_MAX));
        stl_le_p(pentax_w20 + (a + 0x28 - 0x20000000),
                 MIN(ch * k * f, UINT32_MAX));
        stl_le_p(pentax_w20 + (a + 0x34 - 0x20000000),
                 MIN(cv * k * f, UINT32_MAX));
    }
    pentax_afd_flg = 1;
}

static void pentax_vd_tick(void *opaque)
{
    pentax_b2y_busy = false;
    if (!pentax_vd_phase && !(PENTAX_W20(0x2004002C) & 0x1111)) {
        return;                                 /* VD off: timer stops */
    }
    if (PENTAX_W20(0x2004002C) & 0x1111) {
        if (!pentax_vd_phase) {
            pentax_vd_t0 = pentax_vd_grid();     /* this VD, on time */
            pentax_vd |= 0x1111;
            pentax_cis_vd();
            for (int n = 0; n < 2; n++) {         /* next still frame */
                if (pentax_pw_rearm >> n & 1) {
                    pentax_pw_rearm &= ~(1u << n);
                    pentax_unit_start(n);
                }
            }
        } else {
            pentax_iza_lv_frame();
            pentax_afd_frame();
            pentax_ahip_frame(NULL);
            pentax_yintf |= 0x80;
            if (PENTAX_W20(0x20044F00) & 1) {     /* LV: PWCH6 runs free */
                pentax_aeawb();
                pentax_pw[6] |= 1;                /* a frame's stats done */
            }
            pentax_aes_frame();
            for (int n = 0; n < 6; n++) {         /* free-running PWCHn */
                if ((PENTAX_W20(0x20044900 + n * 0x100) & 3) == 1 &&
                    !((pentax_pw_pend | pentax_pw_still) >> n & 1)) {
                    pentax_pw[n] |= 1;
                }
            }
            if (pentax_body->lv_exiu_pulse) {
                pentax_exiu_pulse(PENTAX_EXIU_PPU);
            }
            pentax_b2y_busy = PENTAX_W20(0x20061100) & 1;
        }
        pentax_sensor_update();
    }
    pentax_vd_phase = !pentax_vd_phase;
    timer_mod(pentax_vd_t, pentax_vd_grid() +
              (pentax_vd_phase ? MIN(5 * SCALE_MS, pentax_vd_period() / 2) :
               pentax_vd_period()));
}

/* ---- PPU link (mock): MFS ch4 SPI + HDMAC1 0x2C030000, GIC 0x98 ----------
 * FUN_405cd318 arms HDMAC1 ch1 (CONFA 0x2C030020, EB bit 31) for the reply,
 * then ch2, the chip select, marks the queue entry in flight (status 4) and
 * last sets ch4 SCR TXE|RXE (FUN_405d8410, 0x405d8418). The frame ends there:
 * CONFA[15:0] + 1 zero bytes go to the ch1 destination (+0xC), EB clears on
 * ch1 and ch2, CONFB (+4) SS = 5 (done) and GIC 0x98 rises (B table
 * 0x41011880[0x98] = 0x40219f54 -> FUN_405cd77c -> status 8 -> 0x1200001 to
 * the waiter FUN_4051a43c). A completion before status 4 leaves the entry
 * stuck (PPU_*_REG TIMEOUT, 1 s each). A CONFB write sets IRQ = SS != 0.
 * The PPU keeps a register file: writes are stored and read back, under
 * the body's PentaxBody.ppu replies and the KP's AE wave detection.
 * ponytail: no register has a side effect (status bits, write-1-to-clear,
 * start bits that self-clear); add one to PentaxBody.ppu when a status
 * read starts to matter. Its 0xDA line (EXIU ch 30) is only pulsed at the
 * KP's LV frame ends (PentaxBody.lv_exiu_pulse).
 */
static uint8_t *pentax_ppu_ch;            /* HDMAC1 ch1 CONFA, io-2c window */

/*
 * A request is a header (8 bytes: 00 00 = write, 01 01 = read, then the
 * register address LE and 00 00; KP FUN_405c29e0) and its data: a write
 * sends both in one transfer, a read sends the header alone and then a
 * data phase whose reply is the value. The driver splits a request into
 * transfers of at most 0x80 bytes (FUN_405cd318, FUN_405cd670); a
 * continuation re-arms only the counts, so ch2's source still points
 * past the last transfer, while a new request programs it afresh.
 * The HDMAC advances ch1's destination and ch2's source by each transfer
 * (inferred): a read's reply is copied from rxbuf + 8 (FUN_405c1d74 at
 * 0x405c1de8).
 */
static uint32_t pentax_ppu_next;          /* ch2 source after the last one */
static uint32_t pentax_ppu_rd;            /* register of the last read */
static uint32_t pentax_ppu_cur;           /* next register of the request */
static bool pentax_ppu_wr;                /* the request is a write */

static void pentax_ppu_done(void)
{
    uint8_t *c = pentax_ppu_ch;
    uint32_t n = (ldl_le_p(c) & 0xFFFF) + 1, src = ldl_le_p(c + 0x18);
    g_autofree uint8_t *tx = g_malloc0(n);
    g_autofree uint8_t *z = g_malloc0(n);
    uint32_t off = 0, cur;
    int i;

    PENTAX_RD(src, tx, n);
    if (src != pentax_ppu_next && n >= 8) {         /* a new request */
        pentax_ppu_wr = !tx[0];
        pentax_ppu_cur = ldl_le_p(tx + 2);
        if (!pentax_ppu_wr) {
            pentax_ppu_rd = pentax_ppu_cur;
        }
        off = 8;
    }
    cur = pentax_ppu_cur;
    if (pentax_ppu_wr) {
        for (i = off; i < n; i++, cur++) {
            if (cur < sizeof(pentax_ppu_reg)) {
                pentax_ppu_reg[cur] = tx[i];
            }
        }
    } else if (!off) {                              /* a read's data phase */
        uint32_t a = pentax_ppu_rd;

        for (i = 0; i < n; i++) {
            z[i] = cur + i < sizeof(pentax_ppu_reg) ?
                   pentax_ppu_reg[cur + i] : 0;
        }
        if (pentax_body->ae_ppu_wd && a == 0x20000) {
            uint32_t o = MIN(cur - a, sizeof(pentax_aewd));

            memset(z, 0, n);
            memcpy(z, pentax_aewd + o, MIN(n, sizeof(pentax_aewd) - o));
        }
        for (i = 0; i < pentax_body->nppu && cur == a; i++) {
            const PentaxPpuReply *r = &pentax_body->ppu[i];

            if (r->reg == a && n >= r->nmin && n <= r->nmax) {
                memset(z, 0, n);
                memcpy(z, r->data, MIN(r->len, n));
                break;
            }
        }
        cur += n;
    }
    pentax_ppu_cur = cur;
    PENTAX_WR(ldl_le_p(c + 0xC), z, n);
    stl_le_p(c + 0xC, ldl_le_p(c + 0xC) + n);       /* addresses advance */
    stl_le_p(c + 0x18, pentax_ppu_next = src + n);
    for (i = 0; i < 0x20; i += 0x10) {
        stl_le_p(c + i, ldl_le_p(c + i) & 0x7FFFFFFF);
        stl_le_p(c + i + 4, (ldl_le_p(c + i + 4) & ~0x70000u) | 0x50000);
    }
    qemu_set_irq(pentax_irq(0x98), 1);
}

/* MFS ch4 TXE|RXE (soc.c): the PPU SPI frame ends, if HDMAC1 ch1 is armed */
void pentax_ppu_txrx(void)
{
    if (pentax_ppu_ch && (ldl_le_p(pentax_ppu_ch) & 0x80000000)) {
        pentax_ppu_done();
    }
}

/*
 * AHIP 0x24140000 (AhipDriver, image B; FACT from its ISR FUN_402ef920
 * and the start functions): three engines, each started by writing bit 0
 * of its control register, ending with a status bit in +0x418 (& enable
 * +0x410, W1C at +0x414) on GIC 0x50, which ImageInterruptService posts
 * as event 0x80000049 without reading a register (FUN_4060e8bc); the
 * AHIP listener (FUN_404495ec) runs the ISR on that event:
 *  +0x200 capture (FUN_402f1204): the next live-view frame, reduced to
 *    the +0x210 size (W | H << 16, 320x208), Y at [+0x458] -> 0x100000;
 *  +0x010 search (the ISR's tail starts it on a captured frame) -> 0x20000,
 *    which hands the frame to the waiting FaceDetectionService (flag 8,
 *    FUN_4028d544); the frame's +0x2C = [+0x58] + [+0x5C] and its list
 *    at [+0x470] (0x2000 bytes) go to the AHFD library (FUN_405a11fc).
 *    Its search windows +0x1C-0x30, scale steps +0x1C00 and the table RAM
 *    +0x2000-0xAA7F the driver loads (a boosted cascade of 4 detectors,
 *    100 Haar + 60 MCT weaks each, ARCHITECTURE.md) make it the
 *    face-candidate detector (INF);
 *  +0x100 block search (FUN_402f002c, MovieShakeReductionService
 *    FUN_404188f8: up to 5 windows with a search range at +0x10C + 0x28 n)
 *    -> 0x80000 (results +0x11C + 0x28 n) and 0x40000 (a list at
 *    [+0x46C]).
 * Unmodelled, the capture never ended and the FD task only woke with an
 * error when LV stopped: [FDS] FD ERROR! (-6).
 * The search's candidate list (FACT, the AHFD library's reader
 * FUN_40594c54): count = +0x58 + +0x5C, at [+0x470], 8 bytes each:
 *  word 0: bits 0-19 score (0 = dropped), bits 24-29 pose (index into
 *          the library's (roll, yaw) table 0x40D21A8C; 0 = upright,
 *          frontal);
 *  word 1: bits 0-7 scale (index into the scale steps the driver
 *          programs at +0x1C00, two u16 per word, high half first, count
 *          +0x0C bits 0-7; 1024 = 1x), bits 8-17 centre x, bits 20-29
 *          centre y, in the captured frame's pixels.
 * The library takes a face of side 1 + step x 21 / 1024 (its window
 * [ctx+0x10C] = 22) and drops one that leaves the frame.
 * ponytail: the capture ends at the next frame end, or 33 ms after its
 * start if that comes first, and copies the Y of the last LV picture (the
 * Vram, so zoomed when LV is; the camera takes the B2Y frame),
 * box-filtered; the other engines end 2 ms after their start.
 * The 33 ms bound: stopping FD (FUN_40449c60) sets its stop flag and
 * waits 40 ms for an interrupt that finds the capture and search idle,
 * which a camera's LV frame (33 ms or less, INF) always gives; the
 * board's frame is 67 ms, so the wait often timed out and
 * the FD task woke with [FDS] FD ERROR! (-6). An early end takes the
 * same picture again (one more search per frame, about 10 ms of host
 * time). Upgrade: frames at the readout mode's own rate.
 */
static uint32_t pentax_ahip_st, pentax_ahip_go, pentax_ahip_nfd;
static bool pentax_ahip_cap;
static QEMUTimer *pentax_ahip_t, *pentax_ahip_ct;
static uint8_t *pentax_ahip_y;          /* the last captured Y */
static uint32_t pentax_ahip_yw, pentax_ahip_yh;
float pentax_faces[PENTAX_MAX_FACES][4];
int pentax_nfaces;

/* a candidate list entry: score, pose (0 upright, frontal), scale, centre */
static void pentax_ahip_put(uint32_t score, int pose, int k, uint32_t cx,
                            uint32_t cy)
{
    uint32_t e[2] = {
        cpu_to_le32(MIN(MAX(score, 1), 0xFFFFF) | pose << 24),
        cpu_to_le32(k | MIN(cx, 1023) << 8 | MIN(cy, 1023) << 20),
    };

    PENTAX_WR(PENTAX_W20(0x24140470) + pentax_ahip_nfd * 8, e, 8);
    pentax_ahip_nfd++;
}

static uint32_t pentax_ahip_step(int k)
{
    return PENTAX_W20(0x24141C00 + k / 2 * 4) >> (k & 1 ? 0 : 16) & 0xFFFF;
}

/*
 * The detector (no scene-faces): the AHFD library's own frontal classifier,
 * stage 0, slid over the captured Y at every programmed scale step. FACT
 * (FUN_40597FEC, the weak functions; table 0x40D2121C): the stage is 100
 * weak learners of 16 bytes {s32 cumulative threshold, u8 type, x, y, w, h
 * (in its 22 x 22 window), shift, u32 -> 64 s16 votes}; each sums integral
 * image corners into a feature value v, bin = clamp((v * 484 / sigma >>
 * shift) / 32 + 32, 0, 63) (the library's area / sigma at [ctx+0x15C] and
 * [ctx+0x160] = 0x400, traced), and the window is rejected as soon as the
 * running sum of votes drops below a threshold. Corners per type
 * {coefficient, row in H, in H/2, column in W, in W/2} from (x, y), out of
 * the weak functions: 9-13 two- and three-rectangle and checkerboard
 * features, 17 and 18 two rectangles, 19-22 four.
 * ponytail: stage 0 only (the 60 MCT weaks of stage 1 and the brightness
 * LUT are left to the library's own check), five poses (upright frontal,
 * roll +-30, yaw +-45; not roll 60-180 nor yaw 90), the whole frame
 * (not the +0x1C-0x30 windows), a stride of 1/16 of the side
 * (at least 2, its phase alternating per search), at most 256 windows
 * passing and 32 candidates, at most PENTAX_FD_NS steps (the firmware
 * programs 23, about 10 ms of host time per search at 320 x 208; the cost
 * is steps x windows x 100 weaks, all inside the MMIO write). The engine's
 * own tables (+0x2000-0xAA7F, a smaller binarised cascade) are not used.
 * Upgrade: model the engine (ARCHITECTURE.md, AHIP).
 */
static const int8_t pentax_fd_terms[11][16][5] = {
    { {1, -1, 0, -1, 0}, {-1, 0, 0, -1, 0}, {2, 0, 0, 0, 0},
      {-2, -1, 0, 0, 0}, {1, -1, 0, 1, 0}, {-1, 0, 0, 1, 0} },      /* 9 */
    { {1, -1, 0, -1, 0}, {-1, -1, 0, 0, 0}, {2, 0, 0, 0, 0},
      {-2, 0, 0, -1, 0}, {1, 1, 0, -1, 0}, {-1, 1, 0, 0, 0} },      /* 10 */
    { {1, -1, 0, -1, 0}, {-1, 0, 0, -1, 0}, {3, 0, 0, 0, 0},
      {-3, -1, 0, 0, 0}, {-3, 0, 0, 1, 0}, {3, -1, 0, 1, 0},
      {1, 0, 0, 2, 0}, {-1, -1, 0, 2, 0} },                         /* 11 */
    { {1, -1, 0, -1, 0}, {-1, -1, 0, 0, 0}, {3, 0, 0, 0, 0},
      {-3, 0, 0, -1, 0}, {-3, 1, 0, 0, 0}, {3, 1, 0, -1, 0},
      {1, 2, 0, 0, 0}, {-1, 2, 0, -1, 0} },                         /* 12 */
    { {1, -1, 0, -1, 0}, {-2, -1, 0, 0, 0}, {-2, 1, 0, 0, 0},
      {-2, 0, 0, -1, 0}, {4, 0, 0, 0, 0}, {-2, 0, 0, 1, 0},
      {1, -1, 0, 1, 0}, {1, 1, 0, -1, 0}, {1, 1, 0, 1, 0} },        /* 13 */
    { {1, 0, 1, 0, 0}, {-1, 0, -1, 0, 0}, {-1, 0, 1, -1, 0},
      {1, 0, -1, -1, 0}, {-1, -1, 0, 0, -1}, {-1, 0, 0, 0, 1},
      {1, -1, 0, 0, 1}, {1, 0, 0, 0, -1} },                         /* 17 */
    { {1, -1, 0, -1, 0}, {1, 0, 0, 0, 0}, {-1, -1, 0, 0, 0},
      {-1, 0, 0, -1, 0}, {-1, 0, 1, 0, 1}, {1, 0, -1, 0, 1},
      {1, 0, 1, 0, -1}, {-1, 0, -1, 0, -1} },                       /* 18 */
    { {1, 0, 1, 0, 0}, {-1, 0, -1, 0, 0}, {-1, 0, 1, -1, 0},
      {1, 0, -1, -1, 0}, {1, 0, 1, 0, -1}, {1, 1, 1, 0, 1},
      {-1, 0, 1, 0, 1}, {-1, 1, 1, 0, -1}, {-1, 0, 0, 0, 1},
      {1, -1, 0, 0, 1}, {1, 0, 0, 0, -1}, {-1, -1, 0, 0, -1},
      {-1, 0, 0, 0, 0}, {-1, 1, 0, 1, 0}, {1, 0, 0, 1, 0},
      {1, 1, 0, 0, 0} },                                            /* 19 */
    { {1, 0, 1, 0, 0}, {-1, 0, -1, 0, 0}, {-1, 0, 1, -1, 0},
      {1, 0, -1, -1, 0}, {1, 1, 0, 1, 0}, {-1, 0, 0, 1, 0},
      {-1, 1, 0, 0, 0}, {1, 0, 0, 0, 0}, {-1, 0, 0, 0, 1},
      {1, -1, 0, 0, 1}, {1, 0, 0, 0, -1}, {-1, -1, 0, 0, -1},
      {-1, 0, 1, 1, 1}, {1, 0, -1, 1, 1}, {1, 0, 1, 0, 1},
      {-1, 0, -1, 0, 1} },                                          /* 20 */
    { {1, 0, 0, -1, 0}, {1, 1, 0, 0, 0}, {-1, 0, 0, 0, 0},
      {-1, 1, 0, -1, 0}, {1, 0, 0, 0, 1}, {-1, -1, 0, 0, 1},
      {-1, 0, 0, 0, -1}, {1, -1, 0, 0, -1}, {-1, 0, -1, 0, 0},
      {-1, 0, 1, 1, 0}, {1, 0, -1, 1, 0}, {1, 0, 1, 0, 0},
      {-1, 1, 1, 0, 1}, {1, 0, 1, 0, 1}, {1, 1, 1, 0, -1},
      {-1, 0, 1, 0, -1} },                                          /* 21 */
    { {1, 0, -1, -1, 0}, {1, 0, 1, 0, 0}, {-1, 0, -1, 0, 0},
      {-1, 0, 1, -1, 0}, {1, 0, 0, 1, 0}, {-1, -1, 0, 1, 0},
      {-1, 0, 0, 0, 0}, {1, -1, 0, 0, 0}, {-1, 0, 1, 1, 1},
      {1, 0, -1, 1, 1}, {1, 0, 1, 0, 1}, {-1, 0, -1, 0, 1},
      {-1, 1, 0, 0, 1}, {1, 0, 0, 0, 1}, {1, 1, 0, 0, -1},
      {-1, 0, 0, 0, -1} },                                          /* 22 */
};

typedef struct {
    int32_t thr;
    uint8_t t, x, y, w, h, sh;
    int16_t votes[64];
} PentaxFdWeak;

typedef struct {
    int32_t score;
    int k, x, y, side, pose;
} PentaxFdCand;

static int pentax_fd_cmp(const void *a, const void *b)
{
    return ((const PentaxFdCand *)b)->score - ((const PentaxFdCand *)a)->score;
}

#define PENTAX_FD_NW 100
#define PENTAX_FD_NC 256
#define PENTAX_FD_NS 32

/* a stage list {weaks, count, stride}: its Haar weaks, 0 if not one */
static int pentax_fd_load(uint32_t addr, PentaxFdWeak *wk)
{
    uint32_t sl[3];
    int i, j, nw;

    PENTAX_RD(addr, sl, sizeof(sl));
    nw = le32_to_cpu(sl[1]);
    if (!addr || nw < 1 || nw > PENTAX_FD_NW || le32_to_cpu(sl[2]) != 16) {
        return 0;
    }
    for (i = 0; i < nw; i++) {
        uint8_t r[16];
        uint32_t vp;

        PENTAX_RD(le32_to_cpu(sl[0]) + i * 16, r, 16);
        wk[i].thr = ldl_le_p(r);
        wk[i].t = r[4];
        wk[i].x = r[5];
        wk[i].y = r[6];
        wk[i].w = r[7];
        wk[i].h = r[8];
        wk[i].sh = MIN(r[9], 31);
        vp = ldl_le_p(r + 12);
        if (wk[i].t < 9 || (wk[i].t > 13 && wk[i].t < 17) || wk[i].t > 22) {
            return 0;                               /* not a Haar stage */
        }
        PENTAX_RD(vp, wk[i].votes, sizeof(wk[i].votes));
        for (j = 0; j < 64; j++) {
            wk[i].votes[j] = le16_to_cpu(wk[i].votes[j]);
        }
    }
    return nw;
}

/* One scale of a scan: window side and step, each weak's corners */
typedef struct {
    int64_t st, side;
    int d, o;
    int off[PENTAX_FD_NW][16];
    int8_t cf[PENTAX_FD_NW][16];
} PentaxFdStep;

/* Rows [r0, r1) of a scan's (scale, window row) list; one thread */
typedef struct {
    const int64_t *ii, *i2;
    const PentaxFdWeak *wk;
    const PentaxFdStep *sp;
    const int *rk, *ry;             /* row i: scale sp[rk[i]], top ry[i] */
    uint32_t w, h;
    int nw, pose, r0, r1, n;
    double cs, sn;
    bool mir;
    PentaxFdCand c[PENTAX_FD_NC];
} PentaxFdRows;

static gpointer pentax_fd_rows(gpointer opaque)
{
    PentaxFdRows *r = opaque;
    uint32_t w = r->w, h = r->h, x, y;
    int ri, i, j;

    for (ri = r->r0; ri < r->r1; ri++) {
        const PentaxFdStep *p = &r->sp[r->rk[ri]];
        int64_t st = p->st, side = p->side;

        y = r->ry[ri];
        for (x = p->o; x + side <= w; x += p->d) {
            const int64_t *b = r->ii + y * (w + 1) + x;
            const int64_t *b2 = r->i2 + y * (w + 1) + x;
            int64_t e = side * (w + 1) + side, n = side * side;
            int64_t s1 = b[e] - b[side] - b[e - side] + b[0];
            int64_t s2 = b2[e] - b2[side] - b2[e - side] + b2[0];
            double sd = sqrt(MAX(s2 * n - s1 * s1, 0)) / n;
            int64_t n9 = 484 / MAX(sd, 1), sum = 0;
            double u, v;
            int cx, cy;

            for (i = 0; sd >= 4 && i < r->nw; i++) {
                int64_t fv = 0;

                for (j = 0; j < 16 && p->cf[i][j]; j++) {
                    fv += p->cf[i][j] * b[p->off[i][j]];
                }
                fv = (fv * 1048576 / (st * st) * n9) >> r->wk[i].sh;
                sum += r->wk[i].votes[MIN(MAX((fv >> 5) + 32, 0), 63)];
                if (sum < r->wk[i].thr) {
                    break;
                }
            }
            if (sd < 4 || i < r->nw) {
                continue;
            }
            u = x + side / 2 - w / 2.0;
            v = y + side / 2 - h / 2.0;
            cx = lround(w / 2.0 + u * r->cs - v * r->sn);
            cy = lround(h / 2.0 + u * r->sn + v * r->cs);
            if (r->mir) {
                cx = w - cx;
            }
            if (cx < side / 2 || cy < side / 2 || cx + side / 2 > w ||
                cy + side / 2 > h) {
                continue;               /* the library drops it */
            }
            if (r->n >= PENTAX_FD_NC) {
                return NULL;            /* the caller keeps the first NC */
            }
            r->c[r->n++] = (PentaxFdCand){ sum, p - r->sp, cx, cy, side,
                                           r->pose };
        }
    }
    return NULL;
}

/*
 * One pass of a stage over img (w x h, the captured Y turned by roll
 * degrees about its centre, mirrored first if mir); the windows that pass
 * go to c[] with the pose, their centres turned back into the captured
 * frame (the library turns a track's square by its roll the same way,
 * FUN_4059840C: source = centre + R(roll) (u, v), y down). The window rows
 * are split over the host's cores (up to 8) and the candidates joined in
 * scan order (scale, row, column), so c[] is as a single pass would fill it.
 */
static void pentax_fd_scan(const uint8_t *img, uint32_t w, uint32_t h,
                           const PentaxFdWeak *wk, int nw, uint32_t nsteps,
                           int o2, int pose, double roll, bool mir,
                           PentaxFdCand *c, int *nc)
{
    g_autofree int64_t *ii = g_new0(int64_t, (w + 1) * (h + 1) * 2);
    g_autofree PentaxFdStep *sp = g_new(PentaxFdStep, PENTAX_FD_NS);
    g_autofree int *rk = g_new(int, PENTAX_FD_NS * (h + 1));
    g_autofree int *ry = g_new(int, PENTAX_FD_NS * (h + 1));
    g_autofree int64_t *cost = g_new(int64_t, PENTAX_FD_NS * (h + 1) + 1);
    g_autofree PentaxFdRows *job = g_new(PentaxFdRows, 8);
    GThread *th[8];
    int64_t *i2 = ii + (w + 1) * (h + 1);
    uint32_t x, y;
    int i, j, k, nr = 0, nt, r0;

    for (y = 0; y < h; y++) {                       /* integral images */
        for (x = 0; x < w; x++) {
            int64_t p = img[y * w + x], o = (y + 1) * (w + 1) + x + 1;

            ii[o] = p + ii[o - 1] + ii[o - w - 1] - ii[o - w - 2];
            i2[o] = p * p + i2[o - 1] + i2[o - w - 1] - i2[o - w - 2];
        }
    }
    cost[0] = 0;
    for (k = 0; k < MIN(nsteps, PENTAX_FD_NS); k++) {
        PentaxFdStep *p = &sp[k];
        int64_t st = pentax_ahip_step(k), side = 1 + st * 21 / 1024;

        if (!st || side > MIN(w, h)) {
            continue;
        }
        p->st = st;
        p->side = side;
        p->d = MAX(2, side / 16);
        p->o = o2 ? p->d / 2 : 0;
        for (i = 0; i < nw; i++) {          /* corner offsets at this step */
            const int8_t (*tm)[5] = pentax_fd_terms[wk[i].t - (wk[i].t > 13 ?
                                                               12 : 9)];
            int sc[6] = {
                wk[i].h * st >> 10, (wk[i].h >> 1) * st >> 10,
                wk[i].w * st >> 10, (wk[i].w >> 1) * st >> 10,
                wk[i].x * st >> 10, wk[i].y * st >> 10,
            };

            for (j = 0; j < 16; j++) {
                int r = sc[5] + tm[j][1] * sc[0] + tm[j][2] * sc[1];
                int q = sc[4] + tm[j][3] * sc[2] + tm[j][4] * sc[3];

                p->cf[i][j] = tm[j][0];
                p->off[i][j] = MIN(MAX(r, 0), side) * (w + 1) +
                               MIN(MAX(q, 0), side);
            }
        }
        for (y = p->o; y + side <= h; y += p->d) {
            rk[nr] = k;
            ry[nr] = y;
            cost[nr + 1] = cost[nr] + (w - side - p->o) / p->d + 1;
            nr++;
        }
    }
    /* contiguous row ranges of about equal window counts */
    nt = MIN(MAX(g_get_num_processors(), 1), 8);
    for (i = 0, r0 = 0; i < nt; i++) {
        int r1 = r0;

        while (r1 < nr && cost[r1] < cost[nr] * (i + 1) / nt) {
            r1++;
        }
        if (i == nt - 1) {
            r1 = nr;
        }
        job[i] = (PentaxFdRows){ ii, i2, wk, sp, rk, ry, w, h, nw, pose,
                                 r0, r1, 0, cos(roll * M_PI / 180),
                                 sin(roll * M_PI / 180), mir };
        th[i] = g_thread_new("pentax-fd", pentax_fd_rows, &job[i]);
        r0 = r1;
    }
    for (i = 0; i < nt; i++) {
        g_thread_join(th[i]);
        for (j = 0; j < job[i].n && *nc < PENTAX_FD_NC; j++) {
            c[(*nc)++] = job[i].c[j];
        }
    }
}

/*
 * Every search: the frontal stage upright (pose 0); and one more pose in
 * turn, from the pose table 0x40D21A8C: roll +30 (index 9) and -30 (8),
 * the yaw 45 classifier (FUN_40598288: +45 (16) as stored, -45 (17) with
 * its weaks mirrored, so here on the mirrored Y).
 * ponytail: one extra pose per search (2x the frontal pass's cost, about
 * 20 ms of host time), so a tilted or turned face gets a candidate every
 * fourth search; all five per search if the library's tracks need more.
 */
/*
 * A search is a function of the Y, its size, the step count, the scale
 * steps at 0x24141C00, the two stages' weaks and phase & 7 alone. A still
 * scene (the colour bars, a DNG) gives the same Y frame after frame, so
 * keep each phase's last candidates and reuse them while all of that is
 * unchanged.
 */
typedef struct {
    uint8_t *y;
    uint32_t w, h, nsteps;
    uint16_t st[PENTAX_FD_NS];
    int nw[2];
    PentaxFdWeak wk[2][PENTAX_FD_NW];
    PentaxFdCand c[PENTAX_FD_NC];
    int nc;
} PentaxFdMemo;

static void pentax_ahip_detect(uint32_t nsteps)
{
    static const struct { int pose, cls; double roll; bool mir; } ps[4] = {
        { 9, 0, 30, false }, { 8, 0, -30, false },
        { 16, 1, 0, false }, { 17, 1, 0, true },
    };
    static PentaxFdMemo memo[8];
    uint32_t w = pentax_ahip_yw, h = pentax_ahip_yh, x, y;
    g_autofree PentaxFdWeak *wk = g_new0(PentaxFdWeak, PENTAX_FD_NW);
    g_autofree PentaxFdWeak *wk2 = g_new0(PentaxFdWeak, PENTAX_FD_NW);
    g_autofree uint8_t *t = NULL;
    static PentaxFdCand c[PENTAX_FD_NC];
    static unsigned phase;
    int nc = 0, i, j, nw, nw2, e = phase & 3;
    double cs = cos(ps[e].roll * M_PI / 180), sn = sin(ps[e].roll * M_PI / 180);
    PentaxFdMemo *fm = &memo[phase & 7];
    uint16_t st[PENTAX_FD_NS];
    uint32_t ns = MIN(nsteps, PENTAX_FD_NS);  /* the steps the scan reads */

    nw = w ? pentax_fd_load(pentax_body->fd_stages[0], wk) : 0;
    if (!nw) {
        return;
    }
    nw2 = pentax_fd_load(pentax_body->fd_stages[ps[e].cls], wk2);
    for (i = 0; i < ns; i++) {
        st[i] = pentax_ahip_step(i);
    }
    if (fm->y && fm->w == w && fm->h == h && fm->nsteps == nsteps &&
        !memcmp(fm->st, st, ns * sizeof(st[0])) &&
        fm->nw[0] == nw && fm->nw[1] == nw2 &&
        !memcmp(fm->wk[0], wk, nw * sizeof(*wk)) &&
        !memcmp(fm->wk[1], wk2, nw2 * sizeof(*wk2)) &&
        !memcmp(fm->y, pentax_ahip_y, w * h)) {
        nc = fm->nc;
        memcpy(c, fm->c, nc * sizeof(c[0]));
        goto found;
    }
    pentax_fd_scan(pentax_ahip_y, w, h, wk, nw, nsteps, phase & 1, 0, 0,
                   false, c, &nc);
    t = g_malloc(w * h + 1);
    for (y = 0; y < h; y++) {           /* the Y as the extra pose sees it */
        for (x = 0; x < w; x++) {
            double u = x - w / 2.0, v = y - h / 2.0;
            long sx = lround(w / 2.0 + u * cs - v * sn);
            long sy = lround(h / 2.0 + u * sn + v * cs);

            if (ps[e].mir) {
                sx = w - 1 - x;
            }
            t[y * w + x] = sx < 0 || sy < 0 || sx >= w || sy >= h ? 0x80 :
                           pentax_ahip_y[sy * w + sx];
        }
    }
    if (nw2) {
        pentax_fd_scan(t, w, h, wk2, nw2, nsteps, phase >> 2 & 1, ps[e].pose,
                       ps[e].roll, ps[e].mir, c, &nc);
    }
    fm->y = g_realloc(fm->y, w * h);
    memcpy(fm->y, pentax_ahip_y, w * h);
    fm->w = w;
    fm->h = h;
    fm->nsteps = nsteps;
    memcpy(fm->st, st, ns * sizeof(st[0]));
    fm->nw[0] = nw;
    fm->nw[1] = nw2;
    memcpy(fm->wk[0], wk, nw * sizeof(*wk));
    memcpy(fm->wk[1], wk2, nw2 * sizeof(*wk2));
    memcpy(fm->c, c, nc * sizeof(c[0]));
    fm->nc = nc;
found:
    phase++;
    /* best first, one per face: the library clusters overlapping ones */
    qsort(c, nc, sizeof(c[0]), pentax_fd_cmp);
    for (i = 0; i < nc && pentax_ahip_nfd < 32; i++) {
        for (j = 0; j < i; j++) {
            int ox = MIN(c[i].x + c[i].side / 2, c[j].x + c[j].side / 2) -
                     MAX(c[i].x - c[i].side / 2, c[j].x - c[j].side / 2);
            int oy = MIN(c[i].y + c[i].side / 2, c[j].y + c[j].side / 2) -
                     MAX(c[i].y - c[i].side / 2, c[j].y - c[j].side / 2);
            int m = MIN(c[i].side, c[j].side);

            if (c[j].side && ox > 0 && oy > 0 && ox * oy * 10 >= m * m * 3) {
                c[i].side = 0;                      /* dropped */
                break;
            }
        }
        if (c[i].side) {
            pentax_ahip_put(c[i].score, c[i].pose, c[i].k, c[i].x, c[i].y);
        }
    }
}

/*
 * Search start: the scene-faces rectangles if any (test input: one
 * candidate each, at the nearest scale), else the detector's candidates.
 */
static void pentax_ahip_search(void)
{
    uint32_t s = PENTAX_W20(0x24140210), w = s & 0xFFFF, h = s >> 16;
    uint32_t n = PENTAX_W20(0x2414000C) & 0xFF;
    int i, k, best;

    pentax_ahip_nfd = 0;
    if (!pentax_nfaces) {
        pentax_ahip_detect(n);
        return;
    }
    for (i = 0; i < pentax_nfaces && n; i++) {
        float *f = pentax_faces[i];
        double side = (f[2] * w + f[3] * h) / 2, d, bd = 1e9;

        for (best = 0, k = 0; k < n; k++) {
            d = fabs(1 + pentax_ahip_step(k) * 21 / 1024.0 - side);
            if (d < bd) {
                bd = d;
                best = k;
            }
        }
        pentax_ahip_put(0x80000, 0, best, (f[0] + f[2] / 2) * w,
                        (f[1] + f[3] / 2) * h);
    }
}

static void pentax_ahip_update(void)
{
    qemu_set_irq(pentax_irq(0x50),
                 pentax_ahip_st & PENTAX_W20(0x24140410));
}

static void pentax_ahip_done(void *opaque)
{
    pentax_ahip_st |= pentax_ahip_go;
    pentax_ahip_go = 0;
    pentax_ahip_update();
}

/*
 * LV frame end: a started capture takes this frame. Besides the Y it
 * writes three 256-bin u32 histograms at [+0x448] (FACT: the library's
 * FUN_40596a04 takes 1% / 50% / 99% points of the first and the 1-99%
 * ranges of the other two, over [+0x220] = (W / 2) x (H / 2 - 1)
 * pixels; a dark median or bright one switches its classifier, flat
 * second and third ones switch the luma gate off). INF: Y, Cb, Cr of
 * the half-size frame. Without them the median read 255 and the library
 * took its backlit classifier, which rejects every face.
 * ponytail: the 160 x 104 planes after the Y and at [+0x450] / [+0x454]
 * are not written (the library never read them in our traces).
 */
static void pentax_ahip_frame(void *opaque)
{
    uint32_t s = PENTAX_W20(0x24140210), w = s & 0xFFFF, h = s >> 16;
    uint32_t s1 = PENTAX_IZA(0x260), w1 = s1 & 0xFFFF, h1 = s1 >> 16;
    g_autofree uint8_t *in = NULL, *cin = NULL, *out = NULL;
    g_autofree uint32_t *hist = g_new0(uint32_t, 3 * 256), *sum = NULL;
    uint32_t x, y, sx, sy, n;

    if (!pentax_ahip_cap) {
        return;
    }
    in = g_malloc(w1 ?: 1);
    cin = g_malloc0(w1 + 1);                   /* CbCr pairs, odd w1 */
    sum = g_new(uint32_t, w1 ?: 1);
    out = g_malloc(w ?: 1);
    pentax_ahip_yw = pentax_ahip_yh = 0;
    if (w1 >= w && h1 >= h && w <= 1024 && h <= 1024 && w1 <= 8192) {
        pentax_ahip_y = g_realloc(pentax_ahip_y, w * h);
        pentax_ahip_yw = w;
        pentax_ahip_yh = h;
    }
    for (y = 0; w1 >= w && h1 >= h && w <= 4096 && w1 <= 8192 && y < h; y++) {
        uint32_t sy0 = y * h1 / h, sy1 = (y + 1) * h1 / h;

        memset(sum, 0, w1 * 4);                 /* box filter */
        for (sy = sy0; sy < sy1; sy++) {
            PENTAX_RD(PENTAX_IZA(0x264) + (hwaddr)sy * PENTAX_IZA(0x250),
                      in, w1);
            for (x = 0; x < w1; x++) {
                sum[x] += in[x];
            }
        }
        PENTAX_RD(PENTAX_IZA(0x268) + (hwaddr)(sy0 / 2) * PENTAX_IZA(0x254),
                  cin, w1);                     /* NV12: a CbCr row per 2 */
        for (x = 0; x < w; x++) {
            uint32_t sx0 = x * w1 / w, sx1 = (x + 1) * w1 / w, t = 0;

            for (sx = sx0; sx < sx1; sx++) {
                t += sum[sx];
            }
            n = (sx1 - sx0) * (sy1 - sy0);
            out[x] = (t + n / 2) / n;
            if (!(x & 1) && !(y & 1) && y / 2 + 1 < h / 2) {   /* half size */
                hist[out[x]]++;
                hist[256 + cin[sx0 & ~1]]++;
                hist[512 + cin[sx0 | 1]]++;
            }
        }
        PENTAX_WR(PENTAX_W20(0x24140458) + (hwaddr)y * w, out, w);
        if (pentax_ahip_yw) {
            memcpy(pentax_ahip_y + y * w, out, w);
        }
    }
    for (x = 0; x < 3 * 256; x++) {
        hist[x] = cpu_to_le32(hist[x]);
    }
    PENTAX_WR(PENTAX_W20(0x24140448), hist, 3 * 256 * 4);
    pentax_ahip_cap = false;
    timer_del(pentax_ahip_ct);
    pentax_ahip_st |= 0x100000;
    pentax_ahip_update();
}

static void pentax_ahip_wr(hwaddr pa, uint64_t val)
{
    static const struct {
        hwaddr ctl;
        uint32_t done;
    } eng[] = {
        { 0x24140010, 0x20000 }, { 0x24140100, 0xC0000 },
    };
    int i;

    if (pa == 0x24140200 && (val & 1) && !pentax_ahip_cap) {
        if (!pentax_ahip_ct) {
            pentax_ahip_ct = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                          pentax_ahip_frame, NULL);
        }
        pentax_ahip_cap = true;
        timer_mod(pentax_ahip_ct,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33 * SCALE_MS);
    }
    for (i = 0; i < ARRAY_SIZE(eng); i++) {
        if (pa == eng[i].ctl && (val & 1)) {
            if (!pentax_ahip_t) {
                pentax_ahip_t = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                             pentax_ahip_done, NULL);
            }
            pentax_ahip_go |= eng[i].done;
            if (i == 0) {
                pentax_ahip_search();
            }
            timer_mod(pentax_ahip_t,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 2 * SCALE_MS);
        }
    }
    if (pa == 0x24140414) {
        pentax_ahip_st &= ~val;
    }
    if (pa == 0x24140410 || pa == 0x24140414) {
        pentax_ahip_update();
    }
}

/* Register-file window hooks (machine.c). */
uint32_t pentax_sensor_rd(hwaddr pa, uint32_t val)
{
    int i;

    if (pa >= 0x20044914 && pa <= 0x20044F14 && (pa & 0xFF) == 0x14) {
        val = pentax_pw[(pa - 0x20044914) >> 8];
    } else if (pa == 0x20040708 || pa == 0x20040808) {
        val = pentax_obd[pa == 0x20040808];
    } else if (pa == 0x20040018) {
        val = (pentax_obd[0] ? 0x10 : 0) | (pentax_obd[1] ? 0x20 : 0) |
              (pentax_afd_flg ? 0x10000 : 0);
    } else if (pa == 0x20042014) {
        val = pentax_afd_flg;
    } else if (pa == 0x2004001C) {
        for (val = 0, i = 0; i < 7; i++) {
            val |= pentax_pw[i] ? 0x40u << i : 0;
        }
    }
    for (i = 0; i < 2; i++) {
        if (pa == pentax_nr[i].flg) {
            val = pentax_nrf[i];
        }
    }
    if (pa == 0x24140058) {
        val = pentax_ahip_nfd;
    } else if (pa == 0x2414005C) {
        val = 0;
    } else if (pa == 0x24140418) {
        val = pentax_ahip_st;
    } else if (pa == 0x20040030) {
        val = pentax_vd;
    } else if (pa == 0x20061084) {
        val = pentax_yintf;
    } else if (pa == 0x20060004) {
        val = (val & ~0xFu) | (pentax_b2y_busy ? 0 : 0xF);
    }
    return val;
}

void pentax_sensor_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val)
{
    intptr_t i;

    pentax_cis_wr(pa, val);
    pentax_aes_wr(pa, val);
    pentax_ahip_wr(pa, val);
    if (pa == 0x20042014 || pa == 0x20042010) {
        pentax_afd_flg &= pa == 0x20042014 ? ~val : ~0u;
        pentax_sensor_update();
    }
    for (i = 0; i < 2; i++) {
        if (pa == pentax_nr[i].trg && (val & 1)) {      /* ends in 100 ms */
            if (!pentax_nr_t[i]) {
                pentax_nr_t[i] = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                              pentax_nr_done, (void *)i);
            }
            timer_mod(pentax_nr_t[i],
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100 * SCALE_MS);
        } else if (pa == pentax_nr[i].flg) {
            pentax_nrf[i] &= ~val;
            pentax_sensor_update();
        }
    }
    if (pa == 0x20040200 && (val & 1) && pentax_vd_t &&
        pentax_vd_period() > 67 * SCALE_MS) {
        /* a still's readout frame starts: its VD ends it (above) */
        pentax_vd_t0 = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        pentax_vd_phase = false;
        timer_del(pentax_vd_t);
        if (PENTAX_W20(0x2004002C) & 0x1111) {
            timer_mod(pentax_vd_t, pentax_vd_t0 + pentax_vd_period());
        }
    }
    if (pa == 0x20040030 || pa == 0x20061084 || pa == 0x2004002C ||
        pa == 0x20061080) {
        if (pa == 0x20040030) {
            pentax_vd &= ~val;
        } else if (pa == 0x20061084) {
            pentax_yintf &= ~val;
        }
        if (!pentax_vd_t) {
            pentax_vd_t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_vd_tick,
                                       NULL);
            pentax_vd_t0 = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            pentax_vd_tick(NULL);
        } else if (!timer_pending(pentax_vd_t) &&
                   (PENTAX_W20(0x2004002C) & 0x1111)) {
            timer_mod(pentax_vd_t, pentax_vd_grid() + pentax_vd_period());
        }
        pentax_sensor_update();
    }
    if ((pa == 0x20044900 || pa == 0x20044A00) && (val & 3) != 1) {
        pentax_pw_still &= ~(1u << (pa == 0x20044A00));     /* stopped */
        pentax_pw_rearm &= pentax_pw_still;
    } else if ((pa == 0x2004491C || pa == 0x20044A1C) &&
               (pentax_pw_still >> (pa == 0x20044A1C) & 1)) {
        pentax_pw_rearm |= 1u << (pa == 0x20044A1C);        /* next frame */
    }
    /*
     * Reload timer ch3 (0x2C011030 control, +0xC reload) counting HDs as
     * Pixel Shift's VD generator: its first frame starts it (FUN_40469850:
     * +8 = 9, +0xC = 0x191B, control 0xCBF; FACT, traces) and then waits
     * 10 ms for a VD (FUN_40385A04, else "VD Wait TIME OUT"); for frames
     * 2-4 it is 0xCBC. Other captures use ch3 too (FACT, MMIO logs): the
     * viewfinder still 0xCAF with reload 0, the K-1 II LV still 0xCBF
     * with 0x2BD-0x9BC, the KP still 0xC97 with 0xFFFFFFFF. A full-frame
     * reload (pentax_ps; ponytail: 0x1000-0xFFFF HDs, Pixel Shift's is
     * the only one seen) tells Pixel Shift apart, so the others keep
     * their timing. Its VD comes at the start (INF), so the frame grid
     * restarts there.
     * ponytail: the grid keeps the board's period afterwards, not the
     * generator's 6438 HDs of 42.15 us (271 ms, the firmware's own sums).
     */
    if (pa == 0x2C01103C) {
        pentax_ch3_reload = val;
    } else if (pa == 0x2C011030) {
        pentax_ps = (val & 0xC10) == 0xC10 && pentax_ch3_reload >= 0x1000 &&
                    pentax_ch3_reload <= 0xFFFF;
        if (pentax_ps && (val & 3) == 3 && pentax_vd_t &&
            (PENTAX_W20(0x2004002C) & 0x1111)) {
            timer_del(pentax_vd_t);
            pentax_vd_t0 = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            pentax_vd_phase = false;
            pentax_vd_tick(NULL);
        }
    }
    if ((pa >= 0x20044900 && pa <= 0x20044F00 && !(pa & 0xFF) &&
         (val & 3) == 1) || (pa == 0x20061100 && (val & 3) == 1)) {
        int u = pa == 0x20061100 ? 7 : (pa - 0x20044900) >> 8;

        pentax_unit_start(u);
    } else if (pa == 0x20045600 && (val & 3) == 1) {
        pentax_prch_pend = true;        /* PRCH0 start: B2Y input from memory */
    } else if (pa >= 0x20044914 && pa <= 0x20044F14 && (pa & 0xFF) == 0x14) {
        pentax_pw[(pa - 0x20044914) >> 8] &= ~val;
        pentax_sensor_update();
    } else if (pa == 0x20040708 || pa == 0x20040808) {
        pentax_obd[pa == 0x20040808] &= ~val;
        pentax_sensor_update();
    }
    if (pa == 0x2C030020 && (val & 0x80000000)) {
        pentax_ppu_ch = w->mem + addr;
    } else if (pa == 0x2C030024) {
        qemu_set_irq(pentax_irq(0x98), ldl_le_p(w->mem + addr) >> 16 & 7);
    }
}

/*
 * No sensor-raw: 75% colour bars (white, yellow, cyan, green, magenta, red,
 * blue, black) across the picture area as a frame of the body's raw format,
 * at 0.75^2.2 of white in linear light, R / 2.1 and B / 1.5 (a daylight
 * camera neutral, INF from the K-1 II raw) so Daylight WB shows them
 * neutral; black 64, white 16318 as the DNGs. "Off" is 0.23%, not 0: the
 * KP's AE-sensor metering did not follow scene-ev with a black bar of
 * exactly 0 (INF: its log grid; 0.23% is the old JPEG bars' black, 16/255).
 * ponytail: still bars, no moving block: the LV develop caches the raw.
 */
static void pentax_bars(const PentaxRawGeo *g)
{
    static const double div[4] = {2.1, 1, 1, 1.5};
    uint16_t *f = g_new(uint16_t, (size_t)g->w * g->h);
    int x, y;

    for (y = 0; y < 2; y++) {
        for (x = 0; x < g->w; x++) {
            int s = y * 2 + (x & 1), b = MIN(MAX(x - g->x0, 0) * 8 / g->cw, 7);
            bool on = s == 0 ? !(b & 2) : s == 3 ? !(b & 1) : !(b & 4);

            f[y * g->w + x] = cpu_to_le16(64 + lrint(16254 *
                                                     (on ? 0.531 : 0.0023) /
                                                     div[s]));
        }
    }
    for (y = 2; y < g->h; y++) {
        memcpy(f + (size_t)y * g->w, f + (y & 1) * g->w, g->w * 2);
    }
    pentax_sraw = (uint8_t *)f;
    pentax_sraw_len = (gsize)g->w * g->h * 2;
}

/* sensor-raw (or the bars) (machine init) */
void pentax_sensor_load(void)
{
    size_t i;

    if (pentax_sraw_path &&
        !g_file_get_contents(pentax_sraw_path, (gchar **)&pentax_sraw,
                             &pentax_sraw_len, NULL)) {
        error_report("pentax: cannot read sensor-raw %s", pentax_sraw_path);
        exit(1);
    }
    for (i = 0; i < ARRAY_SIZE(pentax_raw_geos); i++) {
        const PentaxRawGeo *g = &pentax_raw_geos[i];

        if (pentax_sraw ? pentax_sraw_len == (gsize)g->w * g->h * 2 :
            g->w == pentax_body->raw_w && g->h == pentax_body->raw_h) {
            pentax_geo = g;
        }
    }
    if (!pentax_geo) {
        error_report("pentax: sensor-raw %s: %zu bytes is no known raw frame",
                     pentax_sraw_path ?: "(colour bars)", pentax_sraw_len);
        exit(1);
    }
    if (!pentax_sraw) {
        pentax_bars(pentax_geo);
    } else if (pentax_sraw_black != 64) {
        /*
         * Every stage takes the frame's black as 64, the DNG BlackLevel up
         * to ISO 800; the camera stores 128..1024 above it (FACT: K-1 II
         * ISO 5000 1024). Left in, the AE metered the extra black as light
         * (dark pictures) and WB gained it (magenta), so the frame is
         * rebased to black 64 once here.
         */
        uint16_t *f = (uint16_t *)pentax_sraw;

        for (i = 0; i < pentax_sraw_len / 2; i++) {
            f[i] = cpu_to_le16(MAX((int)le16_to_cpu(f[i]) -
                                   (int)pentax_sraw_black, 0) + 64);
        }
    }
}
