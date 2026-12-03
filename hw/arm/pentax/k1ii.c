/*
 * PENTAX K-1 Mark II (fw 2.51) on the shared PENTAX core: -M pentax-k1ii.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "pentax.h"

/*
 * Keys (A's key scan FUN_400be97c, location table 0x40A51D44): row 0 bit 0
 * OK (common), 1-4 left/right/up/down, 5 INFO, 6 MENU; row 1 bit 0 LV,
 * bit 2 sw_afmode, the AF/MF lever (switch id 8, location table: bitmap
 * byte 1 bit 2; idle 0 = AF, rows idle {FF, FB, FF, FF}; J toggles it, set:
 * the status screen shows MF and a half-press drives no AF;
 * A's debug command FUN_400c0208 "emulate AFMode switch" sets id 8);
 * row 1 bit 1 the still/movie lever (id 0xC = bitmap byte 1 bit 7, set by
 * A's "emulate Movie switch" FUN_400c0290; V toggles it, set: movie live
 * view); row 1 bit 5 sw_afmdsel, the AF mode button (id 10, bitmap byte 1
 * bit 5; F, as on the KP), bit 4 sw_raw (id 9, byte 1 bit 4; R), bit 3
 * sw_lock (id 11), row 0 bit 7 sw_afareasel (id 7) (ids: the order of
 * the sw_* names at 0x4041AFBC, which puts sw_afmode at 8 and sw_movie at
 * 0xC; bits: A's scan, row 1 -> byte 1 at 0x400BEB8C..0x400BEBE0; F held
 * and the front dial set AF.C, R set RAW+); row 2 bit 4 erase; reg 1 bit 2
 * ISO. H = the GPS button, sw_gps 0x31: SwitchInfo byte 12 bit 6
 * (location table), which A FUN_400bf2dc copies from CpuSwitch byte 0, so
 * sub-MCU byte 0 bit 6 (active low; A's "emulate GPS switch" FUN_400c1410
 * sets id 0x31).
 * Mode dial: DPU row 2 bits 0-3 (valid 1-3, 5-15, FUN_4041b7c8). A's
 * "emulate Mode Dial" (FUN_400be1d0) names the codes, the KP's set: P 1,
 * Sv 5, Tv 7, Av 6, TAv 14, M 15 (the boot code), B 13, USER1-5 2, 10, 11,
 * 9, 8, and Green 3 (no K-1 II position); the one code left, 12, is X.
 * Keys 1-9, 0: P, Sv, Tv, Av, TAv, M, B, X, USER1, USER2.
 */
static const PentaxKey k1ii_keys[] = {
    { Q_KEY_CODE_LEFT,        PK_ROW0, 0x02 },
    { Q_KEY_CODE_RIGHT,       PK_ROW0, 0x04 },
    { Q_KEY_CODE_UP,          PK_ROW0, 0x08 },
    { Q_KEY_CODE_DOWN,        PK_ROW0, 0x10 },
    { Q_KEY_CODE_I,           PK_ROW0, 0x20 },  /* INFO */
    { Q_KEY_CODE_M,           PK_ROW0, 0x40 },  /* MENU */
    { Q_KEY_CODE_L,           PK_ROW1, 0x01 },  /* LV */
    { Q_KEY_CODE_BACKSPACE,   PK_ROW2, 0x10 },  /* erase */
    { Q_KEY_CODE_DELETE,      PK_ROW2, 0x10 },
    { Q_KEY_CODE_O,           PK_REG1, 0x04 },  /* ISO */
    { Q_KEY_CODE_F,           PK_ROW1, 0x20 },  /* sw_afmdsel */
    { Q_KEY_CODE_R,           PK_ROW1, 0x10 },  /* sw_raw */
    { Q_KEY_CODE_J,           PK_ROW1, 0x04, true },    /* AF/MF lever */
    { Q_KEY_CODE_V,           PK_ROW1, 0x02, true },    /* still/movie */
    { Q_KEY_CODE_H,           PK_MCUSW0, 0x40 },        /* GPS */
};

static const uint8_t k1ii_md[10] = { 10, 1, 5, 7, 6, 14, 15, 13, 12, 2 };

static const PentaxDial k1ii_dials[] = {
    { 2, 0, 0x0F, k1ii_md, 10, 0, 0, 0 },      /* mode dial: digits */
};

/* CpuInformation lengths: see pentax_mcu_info (io.c). */
static const PentaxMcuReply k1ii_mcu[] = {
    { 0x40, 3 }, { 0x41, 4 }, { 0x47, 4 }, { 0x4E, 11 }, { 0x51, 39 },
    { 0x58, 2 }, { 0x5E, 39 }, { 0x5F, 26 }, { 0x72, 1 }, { 0x73, 1 },
    { 0x74, 1 }, { 0x7E, 5 }, { 0x7F, 1 },
};

/*
 * PPU_ISP_REG register 0x50 (FUN_403242c8): optical-black levels R, Gr,
 * Gb, B, u32 x 0x100 (FUN_404f2770 fields 8-14, FUN_405ad50c / 0x100) in
 * a 32-byte data phase. Zeros were "AbnormalObB2 0" and an LV restart
 * every frame (FUN_405ad5c0 -> FUN_405b28ec), which reset the LV 3A.
 * ponytail: 0x205 = the level the firmware expects
 * (LiveViewService+0xF568..F56E), not a measured sensor OB.
 */
static const PentaxPpuReply k1ii_ppu[] = {
    { 0x50, 32, 32, 16, { 0, 5, 2, 0, 0, 5, 2, 0, 0, 5, 2, 0, 0, 5, 2, 0 } },
};

/*
 * Readout modes (the sensor wrapper's table, one {HMAX, VMAX} record per
 * mode, FUN_40469a80): LV is mode 11 (640, 1404), LV zoom mode 5 (640,
 * 2808, twice the frame); the firmware writes CIS register 0 = 0x84 for
 * LV and 0x64 for zoom x2 / x4 (FACT, traces). Movie LV (1080 30p) is
 * mode 5 and 0x64 too (FACT, the table's current mode in RAM). x8-x16
 * write 0x44 (reg 1 = 1, a 1:1 band, sensor.c): its timing is not
 * measured, so its exposure takes LV's. LV contrast AF also writes 0x64,
 * with register 0x2D = 0x02 where zoom writes 0x08, and is mode 21 (640,
 * 421, 5.0 ms; FACT, the mode byte +0x9C in a RAM dump during the AF).
 */
static const PentaxCisMode k1ii_cis_modes[] = {
    { 0x64, 421, 11881, .reg2 = 0x2D, .val2 = 0x02, .af = true },
    { 0x64, 2808, 11881 },
};

static const PentaxBody k1ii_body = {
    .entry = 0x40200000,
    .keys_idle = { 0xFF, 0xFB, 0xFF, 0xFF },
    .keys = k1ii_keys, .nkeys = ARRAY_SIZE(k1ii_keys),
    .dials = k1ii_dials, .ndials = ARRAY_SIZE(k1ii_dials),
    .mcu = k1ii_mcu, .nmcu = ARRAY_SIZE(k1ii_mcu),
    .ppu = k1ii_ppu, .nppu = ARRAY_SIZE(k1ii_ppu),
    .sric = true,
    .sd2 = true,
    .x_contact = true,
    .gps = true,
    .seg_lcd = true,
    /*
     * Timer ch4 (IRQ 0x84): ReleaseDriveService's 100 us drive tick
     * (FUN_4035d790: ctrl 0x1002, reload 27 x 100 - 1; listener
     * FUN_40577a34 posts drive flag 1), which runs the mirror and
     * charge motors (drive.c). It runs only while the task drives.
     */
    .tmr_irqs = 1u << 4,
    .drive = 1,
    .image_len = 0x2000000,             /* 2.51 (FACT) */
    /*
     * No other timer IRQs, SRIC CS driven high by the port init (lr 0x4021abcc)
     * before any ch2 traffic, no LV EXIU pulse; the JPEG rate passes also
     * ask for 1/8 sizes, but its rate control was verified with full-size
     * counts.
     */
    /*
     * CIS: FUN_405024f0 sends {02, reg, val} when a value changed, which
     * FUN_4046a030 bit-bangs (ports 0x9E CE = 0xD000203C bit 7, 0x71 CLK
     * = 0xD0002028 bit 2, 0x72 DATA = bit 3). SHR regs 6/7 = AE lines + 1,
     * SVR regs 2/3, gain regs 0x22/0x23 (0x24-0x29 the same for Gr/Gb/B),
     * G = 4095 / (4095 - code) (FUN_405042b0; ISO 400 still = 0xBFF).
     * LV VMAX 1404 = FT 16680 us / LT 11881 ns, the sensor wrapper's
     * getters (vtable 0x40DD30E0 +0x1C/+0x20). FACT from traces (expo/exp);
     * other modes: k1ii_cis_modes.
     */
    .cis = { PENTAX_CIS_GPIO, 0xD000203C, 0xD0002028, 7, 2, 3, 0x02, 1,
             { 6, 7, 6 }, { 2, 3, 4 }, { 0x22, 0x23, 4 }, 1, 1, 1404, 11881,
             0, k1ii_cis_modes, ARRAY_SIZE(k1ii_cis_modes), 8, 45 },
    /* the viewfinder AE sensor's AFE takes the SPI unit (sensor.c) */
    .ae_afe_spi = true,
    .raw_w = 7392, .raw_h = 4950,
    .fd_stages = { 0x40D56740, 0x40D62390 },
    /*
     * A's ThermistorAdService (FUN_400229CC: 8 conversions of ADC unit 0
     * ch 3) turns it into 8 x kelvin (FUN_40022C8C: B 4034, R/R0 = 0.75 x
     * ad / (1024 - ad)); 585 = 25 C (the MakerNote's CameraTemperature
     * reads 25). Read as 0 it was 400 C (its value for ad < 1), and the
     * AF's temperature correction (FUN_40079D60) took that for real.
     */
    .thermistor = 585,
};

static void k1ii_init(MachineState *machine)
{
    pentax_init(machine, &k1ii_body);
}

static void k1ii_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "PENTAX K-1 Mark II 2.51 (Milbeaut PRIME IV, Cortex-A9 MPCore)";
    mc->init = k1ii_init;
}

static const TypeInfo k1ii_type = {
    .name = MACHINE_TYPE_NAME("pentax-k1ii"),
    .parent = TYPE_PENTAX_MACHINE,
    .class_init = k1ii_class_init,
};

static void k1ii_register_types(void)
{
    type_register_static(&k1ii_type);
}
type_init(k1ii_register_types)
