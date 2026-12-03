/*
 * PENTAX KP (fw 1.31) on the shared PENTAX core: -M pentax-kp.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "pentax.h"

/*
 * Keys: A's key scan is FUN_400d2d3c (FUN_400d2600 only on board revision
 * >= 2, [0x40200824] & 0xf, FUN_400d33c8); switch ids and bitmap bits are
 * the KP's own (names FUN_4037486c, locations 0x40106994). Rows (verified
 * at the status screen and in the menus): row 0 bit 0 OK, 1 INFO, 2 MENU;
 * row 1 bits 0-3 left/right/up/down, bit 4 sw_afmdsel; row 2 bits 0-2
 * function dial, bit 3 sw_raw (Fx1, RAW+), bit 4 sw_flpop, bit 5 sw_live,
 * bit 6 sw_movie, bit 7 sw_erase (Fx2 when shooting: Electronic Level);
 * row 3 bits 4-7 mode dial, bits 0-3 setting dial. Reg 1: bit 3 xvavset
 * (EV), bit 5 green as on the K-1 II, but bit 2 is the KP's USB cable
 * (byte 4 bit 4, debounced), so O (K-1 II ISO) is not mapped. All rows
 * idle 0xFF (no active-high bit).
 * L = sw_live, a toggle (each release flips the line; releases, unlike
 * key-downs, are never autorepeated by ui/kbd-state.c): the KP GUI keeps
 * live view only while the line reads pressed (held L: mode 2, then the
 * LV screen mode 3 about 3 s later; release: mode 1 and LV stops,
 * FUN_4049e924 -> FUN_406cd348), so a momentary press entered and left
 * LV. Inferred: the firmware treats it as a level; ponytail: no "held"
 * state for L. V = sw_movie (row 2 bit 6), the same kind of toggle: set,
 * the GUI enters movie live view (modes 2, 3); again, back to stills.
 * Row 1 bit 5 is sw_afmode, the AF/MF lever: J toggles it (set: the status
 * screen shows MF and a half-press drives no AF). From board ID 2
 * (a production KP reads 0x0F) A's scan FUN_400d2600 takes sw_raw,
 * sw_afmdsel and sw_afmode from row 0 bits 3, 4, 5 (bitmap byte 1 bits 4,
 * 5, 2; the scan below ID 2 from row 2 bit 3, row 1 bits 4, 5) and
 * sw_flpop from PD.0 only, so R, F and J move there. Reg 1 bits 0/1
 * (ids 0x15/0x19) reach the bitmap but not the GUI's translator table
 * 0x40D976C4, not mapped.
 */
static const PentaxKey kp_keys[] = {
    { Q_KEY_CODE_I,           PK_ROW0, 0x02 },  /* INFO */
    { Q_KEY_CODE_M,           PK_ROW0, 0x04 },  /* MENU */
    { Q_KEY_CODE_LEFT,        PK_ROW1, 0x01 },
    { Q_KEY_CODE_RIGHT,       PK_ROW1, 0x02 },
    { Q_KEY_CODE_UP,          PK_ROW1, 0x04 },
    { Q_KEY_CODE_DOWN,        PK_ROW1, 0x08 },
    { Q_KEY_CODE_BACKSPACE,   PK_ROW2, 0x80 },  /* erase / Fx2 */
    { Q_KEY_CODE_DELETE,      PK_ROW2, 0x80 },
    { Q_KEY_CODE_R,           PK_ROW2, 0x08, false, PK_REV01 }, /* sw_raw */
    { Q_KEY_CODE_R,           PK_ROW0, 0x08, false, PK_REV2 },
    { Q_KEY_CODE_F,           PK_ROW1, 0x10, false, PK_REV01 }, /* afmdsel */
    { Q_KEY_CODE_F,           PK_ROW0, 0x10, false, PK_REV2 },
    { Q_KEY_CODE_X,           PK_ROW2, 0x10, false, PK_REV01 }, /* sw_flpop */
    { Q_KEY_CODE_X,           PK_GP,   0x04 },  /* the same, PD.0 (io.c) */
    { Q_KEY_CODE_L,           PK_ROW2, 0x20, true },    /* sw_live */
    { Q_KEY_CODE_J,           PK_ROW1, 0x20, true, PK_REV01 },  /* AF/MF */
    { Q_KEY_CODE_J,           PK_ROW0, 0x20, true, PK_REV2 },
    { Q_KEY_CODE_V,           PK_ROW2, 0x40, true },    /* sw_movie */
};

/*
 * Dials (A FUN_400d2d3c), Gray codes; names verified on screen, the
 * cyclic position order is inferred from one-bit steps. Mode dial: row 3
 * high nibble, 3 AUTO, 1 P, 5 Sv, 7 Tv, 6 Av, 14 TAv, 15 M (idle), 12 B
 * (13 reads as 12), 8 USER5, 9 USER4, 11 USER3, 10 USER2, 2 USER1; 0 and
 * 4 change nothing. Keys 1-9, 0 = AUTO P Sv Tv Av TAv M B U1 U2 and
 * Shift+3-5 = U3 U4 U5 (kp_md is indexed by the digit, +10 with Shift).
 * Function dial: row 2 bits 0-2 (6 reads as 7),
 * 4 C1, 5 C2, 1 C3, 0 CH/CL, 2 HDR, 3 AE, 7 "--" (idle); ';' / '\'' step
 * it. Setting dial: row 3 low nibble, 14 detents (FUN_400d252c); '-' /
 * '=' step it (bitmap byte 10 = +1 / -1).
 */
static const uint8_t kp_md[16] = { 10, 3, 1, 5, 7, 6, 14, 15, 12, 2,
                                   0xFF, 0xFF, 0xFF, 11, 9, 8 };
static const uint8_t kp_fd[7] = { 4, 5, 1, 0, 2, 3, 7 };
static const uint8_t kp_sd[14] = { 0xF, 0xD, 9, 0xB, 3, 1, 5, 7, 6, 2,
                                   0xA, 8, 0xC, 0xE };

static const PentaxDial kp_dials[] = {
    { 3, 4, 0xF0, kp_md, 16, 0, 0, 0 },        /* mode dial: digits */
    { 2, 0, 0x07, kp_fd, 7, 6, Q_KEY_CODE_SEMICOLON, Q_KEY_CODE_APOSTROPHE },
    { 3, 0, 0x0F, kp_sd, 14, 0, Q_KEY_CODE_MINUS, Q_KEY_CODE_EQUAL },
};

/*
 * CpuInformation lengths (KP tables 0x40aa83fc / 0x40aa80a8, items
 * 0x40aa8478): 0x41 is 5 bytes, 0x4E 10, new 0x53 (2) and 0x75 (0).
 * Byte 4 (item 16) is the cable switch / microphone jack (machine option
 * jack): A FUN_400d376c turns 1/2/3 into SwitchInfo byte 16 = ~1/~5/~3,
 * B's switch ids 0x1b (plug in), 0x3e (cable switch) and 0x3d (microphone)
 * (bits 0/2/1, active low). With 2 or 3 the status screen shows a cable
 * switch or microphone icon; 1 shows nothing. Bytes 0-1 have the
 * K-1 II items, so the same {FF, FE} reply. With K-1 II lengths the KP
 * dropped the frames: "cpu startup step 1 error!!!" and
 * TriggerShutDown(3) (door open).
 */
static const PentaxMcuReply kp_mcu[] = {
    { 0x40, 3 }, { 0x41, 5 }, { 0x47, 4 }, { 0x4E, 10 }, { 0x51, 39 },
    { 0x53, 2 }, { 0x58, 2 }, { 0x5E, 39 }, { 0x5F, 26 }, { 0x72, 1 },
    { 0x73, 1 }, { 0x74, 1 }, { 0x7E, 5 }, { 0x7F, 1 },
};

/*
 * The LV start (FUN_40673c10) polls PPU register 0x1108 (a 2- or 4-byte
 * data phase) for SLVS-EC training complete (bit 1, FUN_4098abc0) and
 * standby-in complete (bit 0, FUN_4098ac4c); with zeros it printed
 * "TRAINING COMPLETE NG" 20 times per try and gave up ("SLVS-EC Training
 * Retry NG"). ponytail: those two bits read set (the K-1 II has no SLVS-EC
 * link).
 */
static const PentaxPpuReply kp_ppu[] = {
    { 0x1108, 1, 4, 1, { 3 } },
};

/*
 * Readout modes (records {HMAX, 100, 1, VMAX, ...}, FACT from LV memory):
 * LV mode 10 (758, 1586); zoom x2 / x4 mode 12 (758, 3174); x8 / x16
 * mode 13 (1620, 1482: a band of full-resolution lines), LT = HMAX x LV's
 * 10511 / 758 ns. The firmware writes CIS register 0 = 0x24, 0x1C, 0x0C.
 * Movie LV (1080 30p) is mode 6 (758, 3174) with 0x1C, zoom's timing.
 * Stills: CIS register 0 = 0x04 for the readout (0x05 after it), and the
 * sensor object (vtable 0x40E2024C; mode byte +0x80, record pointers
 * +0x14, getters 0x409F9FC0..) is in mode 0 outside LV: (1500, 4108), an
 * 85.4 ms frame (FACT, RAM dump at the status screen; INF that 0x04 is
 * mode 0, as modes 0-3 share the record). Its frame times the still's VD.
 * LV contrast AF writes 0x2C and is mode 17 (540, 666): 5.0 ms at LT =
 * HMAX x 10511 / 758 ns (FACT, RAM dump during the AF; INF the LT).
 */
static const PentaxCisMode kp_cis_modes[] = {
    { 0x1C, 3174, 10511 }, { 0x0C, 1482, 22464 }, { 0x04, 4108, 20800 },
    { 0x2C, 666, 7488, .af = true },
};

static const PentaxBody kp_body = {
    .entry = 0x40300000,                /* its image A is 3 MB */
    .keys_idle = { 0xFF, 0xFF, 0xFF, 0xFF },
    .keys = kp_keys, .nkeys = ARRAY_SIZE(kp_keys),
    .dials = kp_dials, .ndials = ARRAY_SIZE(kp_dials),
    .mcu = kp_mcu, .nmcu = ARRAY_SIZE(kp_mcu),
    .ppu = kp_ppu, .nppu = ARRAY_SIZE(kp_ppu),
    /*
     * Timer ch3: the LV start (FUN_40673c10 at 0x40673ce8 -> FUN_409fb8d4,
     * then FUN_409fb8e4) loads it with a 120 us one-shot (FUN_40534b84:
     * ctrl 0x1002, reload +8, RELD 0x10 off, INTE 0x8, TRG 0x1) and waits
     * with no timeout for flag 2, which the IRQ 0x83 listener FUN_409fabc8
     * sets (0x83 = the timer object's irq field +0x2c, ch3; ISR vtable
     * +0x3c, FUN_4053496c). With every channel live, A's 1 ms tick (ch1,
     * reload 0x6977, ctrl 0x1e, ISR writes from 0x400ce1f8) and its ch7/ch8
     * one-shots started too and the KP booted ~13x slower in firmware time
     * (StartupMode at 5.3 s, was 0.38 s); the K-1 II has never had timer
     * IRQs and its verified runs depend on that. Widen when a firmware
     * wait needs another channel.
     * Ch4 is ReleaseDriveService's 1 ms drive tick (reload 0x6977, ISR
     * FUN_40370840 for IRQ 0x84, timer object +0x74) and ch0 its curtain
     * timer (IRQ 0x80, +0x60), which run the mirror motor (drive.c).
     */
    .tmr_irqs = 1u << 0 | 1u << 3 | 1u << 4,
    .drive = 2,
    .image_len = 0x12FFFE8,             /* 1.11, 1.30 and 1.31 (FACT) */
    /*
     * The port init (lr 0x40313acc) writes the SRIC CS 0 and the SRIC
     * driver raises it (lr 0x4036596c) only after the MCU start-up
     * frames, which then got no reply ("cpu startup step 1 error", door
     * read open). ponytail: the line counts as high until B first drives
     * it high (a pull-up, inferred); exact wiring unknown.
     */
    .sric_cs_pullup = true,
    .sric = true,               /* the K-1 II's boot protocol and pins */
    /*
     * EXIU ch 30 (GIC 0xDA): its handler FUN_40989710 (r1 == 0xda) posts
     * 0x5025001 to LiveViewService, which sets flag 8 (FUN_406708ec,
     * 0x40670c50); the LV frame step FUN_406773c8 waits for it (1 s) and
     * without it printed "[LVS] WaitForProcess() NG PATTERN:0x00000008"
     * and restarted the sensor every second. ponytail: one pulse per VD.
     */
    .lv_exiu_pulse = true,
    /*
     * The JPEG rate passes of a large picture ask for 1/8 and 1/4 of the
     * input at +0x1C x +0x18 (JpegPipe FUN_403b2a9c multiplies the count
     * by 64 / 16); with full-size counts the KP took a sensor-raw main
     * picture for 64 times its size and re-encoded it at the coarsest
     * quantization.
     */
    .jpeg_rate_size = true,
    /*
     * The viewfinder AE sensor: the same AFE as the K-1 II's (the same
     * register set-up on the SPI unit, traced), its VSYNC on EXIU ch 0x18,
     * but the wave detection in the PPU (sensor.c, pentax_aewd_frame).
     * AeSensorService only runs with a non-zero board ID (k1hle BID).
     */
    .ae_afe_spi = true,
    .ae_ppu_wd = true,
    .af_ppu = true,             /* the AF readout (af.c) */
    .af_enc_near_up = true,     /* the AF motor's encoder (af.c) */
    /*
     * ponytail: fitted, the calibration knob: P at scene-ev 0 meters the
     * as-shot EV (scene.jpg: EV 13, P 1/320 F7.1 ISO 200).
     */
    .aewd_k = 8.5,
    .raw_w = 6112, .raw_h = 4060,
    .fd_stages = { 0x40DD6C44, 0x40DE2894 },
    /*
     * KP A converts the same channel with fixed-point arithmetic
     * (FUN_400422F0, its ThermistorAdService); 423 = 25 C (585 gave 41 C
     * in the MakerNote, as the conversion predicts).
     */
    .thermistor = 423,
    .board_id = 0x0F,           /* a production body (io.c) */
    /*
     * CIS: FUN_40606bac sends {81, reg >> 8, reg, val} through the SPI unit
     * (FUN_409fa850, select +0 bit 30). SHR regs 7/8 = AE lines / 2
     * (FUN_40607b94), frames reg 3 (1 at the one traced long step; a high
     * byte not seen), APGC regs 0x1D/0x1E (0x1F/0x20 the same, FUN_40608188,
     * max 0xF80), G = 4095 / (4095 - code) (exact on 4 traced changes). LV
     * VMAX 1586 = FT 16670 us / LT 10511 ns. FACT (expo/exp), default LV
     * mode; zoom from the mode table above.
     */
    .cis = { PENTAX_CIS_SPI, 0, 0, 30, 0, 0, 0x81, 2,
             { 7, 8, 6 }, { 3, 0, 0 }, { 0x1D, 0x1E, 4 }, 2, 0, 1586, 10511,
             0, kp_cis_modes, ARRAY_SIZE(kp_cis_modes), 0x0A, 42 },
};

static void kp_init(MachineState *machine)
{
    pentax_init(machine, &kp_body);
}

static void kp_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "PENTAX KP 1.31 (Milbeaut PRIME IV, Cortex-A9 MPCore)";
    mc->init = kp_init;
}

static const TypeInfo kp_type = {
    .name = MACHINE_TYPE_NAME("pentax-kp"),
    .parent = TYPE_PENTAX_MACHINE,
    .class_init = kp_class_init,
};

static void kp_register_types(void)
{
    type_register_static(&kp_type);
}
type_init(kp_register_types)
