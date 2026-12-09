/*
 * PENTAX core: body sub-MCU link, EXIU, GPIO inputs, A's DPU IO expander,
 * host keyboard -> body buttons and dials.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <math.h>
#include "hw/core/sysbus.h"
#include "hw/core/cpu.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "system/runstate.h"
#include "system/system.h"
#include "qemu/timer.h"
#include "qapi/util.h"
#include "ui/input.h"
#include "pentax.h"

/* ---- body sub-MCU ("cpu") -----------------------------------------------
 * A separate always-on MCU (its firmware is the 128 KB block at 0x7E0200 of
 * the update file) talks to image B only: CpuHandshakeService (GPIO
 * request/ack) and CpuCommunication (MFS ch2 CSIO + two handshake GPIOs;
 * strings m_pcPortMshs/m_pcExtIntPortSshs exist only in B). It owns the card
 * door, SD detect and a few switches, and pushes them as CpuInformation.
 *
 * Pins (GPIO PDR = 0xD0002000 + 4 * port), found by dumping the DDIM port
 * objects (+0x10 PDR ptr, +0x24 mask) at FUN_406712fc / FUN_406712d0 /
 * FUN_40671328 / FUN_40671344 (verified):
 *  Mtos 0xD000202C bit6 B out, CpuHandshakeService +0x1c (set at 0x40369e54)
 *  Stom 0xD0002018 bit3 B in,  CpuHandshakeService +0x24 (poll 0x40369e24)
 *  Mshs 0xD000202C bit5 B out, CpuCommunication +0x1c (0x40292788/0x40292c24)
 *  Sshs 0xD000203C bit0 B in,  CpuCommunication +0x20 = EXIU ch 0x11, GIC
 *       0xBD (poll 0x4029244c; vtbl 0x40292174 / FUN_402f39b8 on IRQ 0xBD)
 *  SRIC chip select 0xD000201C bit6, active low (FUN_4026608c drops it
 *       around SRIC frames): the shake-reduction IC shares MFS ch2 (Sio 0xF6,
 *       FUN_40291edc / FUN_40265518), so the MCU drives MISO only while it
 *       is high.
 * Handshake (FUN_40369e60): Mtos high, wait <= 200 ms for Stom high
 * (FUN_40369de4), Mtos low, wait for Stom low (FUN_40369d68): Stom echoes
 * Mtos (verified to give "cpu handshake result : 0").
 * Frames (block mode, size 16 = DAT_40a529d8[1]; FUN_402926f0): B fills the
 * FIFO, sets RIE, Mshs high, waits for RX done (IRQ 0xA6), checks
 * [cmd][seg][13 data][8-bit sum of bytes 0-14] (FUN_402925b4/FUN_4029256c),
 * waits Sshs low (FUN_40292410), later drops Mshs (FUN_40292c0c). RX is full
 * duplex: every transfer returns one MCU frame, reassembled by FUN_4025c900
 * with per-cmd lengths from 0x40a52a5a.. and dispatched by cmd.
 * The MCU asks to be polled with Sshs high while Mshs is low: EXIU rising
 * edge -> FUN_4046e7ac (CpuSendMessageService, needs Sshs high) -> event 1
 * -> FUN_403ab320 sends a cmd-0 frame that clocks the MCU frame out.
 * Startup (FUN_40253f08): after the handshake B waits 100 ms each for
 * CpuInformation types 4/2/1 (events 0xa0005/0xa0003/0xa0002, FUN_40253d90)
 * without requesting them (no TX in that window, verified), so the MCU
 * pushes them when the handshake ends. Requests (FUN_4032c0e4, table
 * 0x40a52d9c) are cmd-only frames answered with the same cmd.
 * B's own commands 0x01 (8 bytes, DspStateToCpuService), 0x05 (5) and 0x06
 * (64 bytes, five segments, CpuSilcdControlInformationService, the
 * viewfinder's superimposed AF points, see pentax_si_rx) are not answered:
 * B's RX table (0x40a52a7a) gives an MCU frame of these cmds length 0, and
 * B's handler for one re-sends its data (0x06: FUN_40259d94 -> FUN_403ad3d0
 * offers it to listeners, else sends the 64-byte buffer again), so it is the
 * MCU asking for B's state, not an ack. Answering each with that frame
 * (verified) made B re-send all three at every 130 ms CpuComm slot; 0x06's
 * five segments filled the slot, the LV aperture commands (0x07) waited
 * about 1 s each and an LV still never started. Unanswered, B sends 0x01 at
 * a state change and 0x06 eight times in a boot plus LV.
 * ponytail: instant MCU; byte mode (block size 1, FUN_402926f0 first branch)
 * is not modelled (B picks 16-byte blocks before the handshake).
 *
 * Firmware update (the sub-MCU's own flash; FACT from B, KP 1.31 0x405F840C
 * / K-1 II FUN_405174e4, sender KP 0x405F617C / FUN_405152f4, traced):
 *  1. CpuInstruction 0x7F FirmwareUpdateRequest, frame [7F 00 k ...],
 *     k = 2 user update, 1 factory modes, 0 none (FUN_4051589c,
 *     FUN_402dc430; B waits 2 s for the 0x7F reply).
 *  2. "prepare ui": Mtos high, wait Stom high, 100 ms, Mtos low, wait Stom
 *     low; then `udpating cpu fw...`, the Sshs interrupt is disabled
 *     (FUN_40292c70) and B sleeps 500 ms.
 *  3. Blocks 0..127 of the decoded 0x20000-byte image: Mtos high + wait
 *     Stom high ("process block"); then up to 3 tries of four Mshs
 *     transactions, each: write DR, wait Sshs high (100 ms, else status
 *     1), Mshs high, wait the byte or the DMA (status 3 / 8), wait Sshs
 *     low (status 2), Mshs low (CpuCom FUN_4029298c / FUN_40292b40):
 *       [blockno] (reply ignored), the 1 KiB block by HDMAC1 (soc.c,
 *       0x401 bytes go out), [00] -> 0xF0 = verified (anything else is
 *       only logged: `verifiy cmd com : receive cmd %02x`), [00] -> the
 *       8-bit sum, compared with B's sum of its 1 KiB. A mismatch pulses
 *       Mtos2 (0xD000202C bit 7) and waits for Stom2 (EXIU ch 0x16) to
 *       follow ("notify error", no timeout) and retries; Mtos low + wait
 *       Stom low end the block. Any retry makes the whole step fail.
 *  4. No end command: after block 127 B sleeps 1 s and flashes the DSP.
 * The model (INF where B cannot tell: the real boot loader is not in the
 * image): after k != 0 the "prepare ui" Mtos fall enters the boot loader (no
 * start-up frames pushed, as the handshake's Mtos fall would); while Mtos is
 * high it holds Sshs high when ready (low while Mshs is high); the 2nd
 * transaction's first 1024 bytes are the block (extra DMA bytes dropped),
 * written to a modelled 128 KiB flash at its end; verify answers 0xF0 when a
 * whole block in range was written; the sum is read back from that flash. A
 * pulse on Mtos2 restarts the block and is logged (B logs no retry, yet
 * any one fails its step). Stom2 follows Mtos2 through the
 * aperture ack (pentax_ap_start: it rises with bit 7 and drops at a read 2
 * ms later). The window of block 127 ending (Mtos low) leaves the boot
 * loader: the MCU runs the new image and talks frames again (no new start-up
 * push).
 * The flash persists in mcu-flash.bin next to the NAND image
 * (pentax_mcu_flash_path): read at power-on when it holds 128 KiB (logged
 * with its sha256), written at the update's end. No file: the flash reads
 * zeros, as before. ponytail: the model does not run the image, so a
 * patched sub-MCU image survives a restart (the file, the boot line's
 * sha256) without changing the MCU's replies.
 */
#define PENTAX_MCU_Q 32
#define PENTAX_MCU_FLASH 0x20000
static struct {
    uint8_t q[PENTAX_MCU_Q][16];      /* frames waiting to be clocked out */
    unsigned qh, qn, pos;
    uint8_t rx[16];                 /* frame being received from B */
    bool sshs;
    /* boot loader (firmware update) */
    bool fwup_req, fwup;
    unsigned step, n, blk, nblk;    /* transaction, bytes, block, written */
    unsigned nretry;                /* Mtos2 pulses: any one fails B's step */
    uint8_t blkbuf[1024];
    uint8_t flash[PENTAX_MCU_FLASH];
} pentax_mcu;

/* EXIU 0xFFF6F000 (B ExternalInterruptDriver.cpp, 0x402c1a44..0x402c1cc4):
 * +0 EIMASK (1 = masked), +8 EIREQSTA, +0xC EIRAWREQSTA, +0x10 EIREQCLR
 * (write 1 clears; B ORs the read value in, so it reads 0), +0x14 EILVL
 * (1 = high/rising), +0x18 EIEDG (1 = edge). ch n -> GIC 0xAC + n (n < 20),
 * 0xBC + n (n >= 24: ch 0x18 -> 0xD4, ch 30 -> 0xDA; 20-23 not seen).
 * Reset: all masked (likely; B and A only ever clear the bits they use,
 * 0x402c1bcc / 0x40017934). ponytail: only ch 0x11 (Sshs) and the pulsed
 * ch 0x18 (AE-sensor VSYNC, sensor.c), ch 30 (the sensor-side "process
 * done" line at each LV frame end on the bodies that wait for it,
 * PentaxBody.lv_exiu_pulse) and ch 7 (the KP's PPU INT0, AE wave detection
 * done, PentaxBody.ae_ppu_wd) have a wire, and ch 0x10 (the AF motor's
 * encoder edges, af.c; A polls its raw bit, and unmasks it for GIC 0xBC in
 * the drives where AfMotor counts each pulse) and ch 0x1C (the KP's PPU
 * INT1, AF AD end, af.c).
 */
#define PENTAX_EXIU_SSHS 0x11
#define PENTAX_EXIU_RSHS 0                /* SRIC Rshs, GIC 0xAC */
static uint32_t pentax_exiu[8] = { 0xFFFFFFFF }, pentax_exiu_raw;

static void pentax_exiu_update(void)
{
    static const uint8_t ch[] = { PENTAX_EXIU_SSHS, PENTAX_EXIU_RSHS,
                                  PENTAX_EXIU_AE,
                                  PENTAX_EXIU_PPU, PENTAX_EXIU_INT0,
                                  PENTAX_EXIU_AFM, PENTAX_EXIU_AFPPU };

    for (int i = 0; i < ARRAY_SIZE(ch); i++) {
        qemu_set_irq(pentax_irq(ch[i] < 20 ? 0xAC + ch[i] : 0xBC + ch[i]),
                     (pentax_exiu_raw & ~pentax_exiu[0]) >> ch[i] & 1);
    }
}

/* an edge on EXIU channel ch (latched until EIREQCLR) */
void pentax_exiu_pulse(int ch)
{
    pentax_exiu_raw |= 1u << ch;
    pentax_exiu_update();
}

/* a wired input on EXIU channel ch changed (or re-armed: old == new) */
void pentax_exiu_input(int ch, bool old, bool new)
{
    uint32_t b = 1u << ch;
    bool hi = pentax_exiu[0x14 / 4] & b;

    if (pentax_exiu[0x18 / 4] & b ? old != new && new == hi : new == hi) {
        pentax_exiu_raw |= b;
    }
    pentax_exiu_update();
}

static uint64_t pentax_exiu_read(void *opaque, hwaddr addr, unsigned size)
{
    switch (addr) {
    case 0x08:
        return pentax_exiu_raw & ~pentax_exiu[0];
    case 0x0C:
        return pentax_exiu_raw;
    case 0x10:
        return 0;
    }
    return pentax_exiu[addr / 4];
}

static void pentax_exiu_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    if (addr == 0x10) {
        pentax_exiu_raw &= ~val;
        /* level re-arms */
        pentax_exiu_input(PENTAX_EXIU_SSHS, pentax_mcu.sshs, pentax_mcu.sshs);
        if (pentax_body->sric) {
            bool rshs = PENTAX_GPIO(0xD000202C) & 4;   /* Mrhs echo */

            pentax_exiu_input(PENTAX_EXIU_RSHS, rshs, rshs);
        }
        if (pentax_body->af_ppu) {
            bool l = pentax_afppu_line();

            pentax_exiu_input(PENTAX_EXIU_AFPPU, l, l);
        }
    } else if (addr != 0x08 && addr != 0x0C) {
        pentax_exiu[addr / 4] = val;
    }
    pentax_exiu_update();
}

static const MemoryRegionOps pentax_exiu_ops = {
    .read = pentax_exiu_read,
    .write = pentax_exiu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void pentax_mcu_sshs(bool v)
{
    bool old = pentax_mcu.sshs;

    pentax_mcu.sshs = v;
    pentax_exiu_input(PENTAX_EXIU_SSHS, old, v);
}

static void pentax_mcu_send(uint8_t cmd, const uint8_t *d, unsigned len)
{
    unsigned seg, i;

    for (seg = 0; seg == 0 || seg * 13 < len; seg++) {
        uint8_t *f;

        if (pentax_mcu.qn == PENTAX_MCU_Q) {
            return;
        }
        f = pentax_mcu.q[(pentax_mcu.qh + pentax_mcu.qn++) % PENTAX_MCU_Q];
        memset(f, 0, 16);
        f[0] = cmd;
        f[1] = seg;
        for (i = 0; i < 13 && seg * 13 + i < len; i++) {
            f[2 + i] = d[seg * 13 + i];
        }
        for (i = 0; i < 15; i++) {
            f[15] += f[i];
        }
    }
}

/*
 * CpuInformation replies; lengths from the request/reply table 0x40a52dbc
 * (= RX length table 0x40a52a8a/0x40a52a9a).
 *  0x41 CpuSwitchInformation, 4 bytes, items @0x40a52e0c (active low):
 *       byte0 bit7 = card door (id 6; B FUN_40688708 IsCardDoorOpen = 0;
 *       echoed via 0x416022C0 (FUN_405f710c) and A FUN_400bf2dc into
 *       SwitchInfo byte 12 = sw_door 0x32, which FUN_406d8b1c turns into
 *       TriggerShutDown(3) at 0x404b4914 when 0); other bits = released.
 *       byte1 bits 4/6 = SD1/SD2 detect (ids 10/12, FUN_40253e7c sends
 *       !id as 0xE2/0xE3 card-detect): 1 = no card. Bits 5/7 = SD1/SD2
 *       write-protect (ids 11/13, sent as-is): 1 = locked (verified: with
 *       bit 5 set the status screen showed the card with a key and 0
 *       shots). pentax_init clears bits 4 and 5 when -drive if=sd gives a
 *       card (QEMU refuses read-only SD drives), bits 6 and 7 for index=1
 *       (SD2, K-1 II; see pentax_sd_switch).
 *       byte1 bits 0/2/3 = A's power ids 0x3ec/0x3ea/0x3eb (A FUN_400976b4
 *       reads them from the 0x416022C0 echo). A FUN_4008ed70 selects power
 *       source 4 when 0x3ec == 0 and 2/3 (battery, needs the battery ADC;
 *       an all-released byte gave "ChangePowerSource 2", "BatteryNG!!!!!!",
 *       TriggerShutDown(2) at 0x404b4568) otherwise: bit0 = 0 = DC input
 *       plugged (likely: source 4 is also what A picks at 1591 ms before
 *       any MCU data, "StartUpBc :BattInfo 0,1 F4,11"); bits 2/3 = 1 = no
 *       body/grip battery (likely).
 *       byte2 = dial delta (A stores it negated), byte3 = 0.
 *  0x58 PowerOn, 2 bytes, items @0x40a52e8c: all 0 = power on factor 0,
 *       dsp off factor 0, no SD valid, no interval (likely: cold start).
 *  0x4E Version (11), 0x40 State (3), 0x47 aperture (4), 0x51 (39): zeros.
 *  0x5E built-in GPS information (39; B CpuInfoService slot +0x64, notify
 *       0xA0006 -> BuiltInGpsInformationService FUN_403aa6ec and
 *       GpsInformationService FUN_4063c56c): byte 0 = page 0..3; page 0
 *       is decoded at pentax_gps_page0, which pushes it (K-1 II).
 *  0x5F GPS log record (26; slot +0x6C, notify 0xA0007 ->
 *       BuiltInGpsManagementService FUN_40247918): u16 index (0xFFFF = end
 *       of log) + 24-byte record into an 8000-entry log.
 *  0x7E GpsControl return (5): B CpuInstructionService FUN_402dc10c sends
 *       instruction 0x7E (4 bytes: 0 = power 0/1/2, 2/7 = read 4 bytes,
 *       4, 5 = read 2) and waits 2 s for this reply.
 *  All zero when asked (0x5E is pushed unasked by the GPS model; the log
 *  is empty).
 * Which commands are answered and with how many bytes is per body
 * (PentaxBody.mcu; the K-1 II lengths are the ones above).
 */
uint8_t pentax_mcu_sw[5] = { 0xFF, 0xFE, 0x00, 0x00, 0x00 };

static void pentax_mcu_info(uint8_t cmd)
{
    static const uint8_t zero[39];
    const PentaxMcuReply *tab = pentax_body->mcu;
    int i;

    for (i = 0; i < pentax_body->nmcu; i++) {
        if (tab[i].cmd == cmd) {
            pentax_mcu_send(cmd, cmd == 0x41 ? pentax_mcu_sw : zero,
                            tab[i].len);
        }
    }
}

/*
 * Built-in GPS (K-1 II, PentaxBody.gps). FACT (image B 2.51 decompile):
 *  - The GPS button (sw_gps 0x31, FUN_406b3b34) and the GPS menu set the
 *    capture-data GPS users 0x2f1 (FUN_4064e954, bit 0 = the button) and
 *    send GpsControl 0x7E sub-command 0 with the power (0 off, 1 or 2 on;
 *    FUN_4063e7a8 -> FUN_405fa1dc -> FUN_402dc10c).
 *  - B learns the module's state only from 0x5E: GpsInformationService
 *    (FUN_4063c56c, notify 0xA0006) copies page byte 0 = 0..3 into its
 *    0xA1-byte record (FUN_4063be8c; field table 0x40A509FC, getter
 *    FUN_4063cb10). Page 0, multi-byte fields big-endian:
 *      1  bit 0 = GPS on (id 0x7F; the button toggles !this, FUN_4063eb00)
 *      2  bits 7-6 status (id 0x61: 2 = 2D, 3 = 3D fix; Exif GPSStatus A,
 *         else V), bits 5-0 satellites (id 0x62)
 *      3  latitude  (ids 0/1: bit 31 = S, else deg * 1e6 + min * 1e4)
 *      7  longitude (ids 3/4: bit 31 = W, same units)
 *      11 track (id 9, u16, deg * 100)
 *      13 altitude (ids 6/7: bit 31 = below sea level, m * 100)
 *      17 UTC time (id 0xB, hh * 1e7 + mm * 1e5 + ss * 1e3)
 *      21 date (id 0xC, dd * 1e6 + mm * 1e4 + yyyy)
 *      26 speed (id 0xA, u32, km/h * 100)
 *    (units: the Exif writer FUN_40484990, FUN_40484dc4 ...).
 *  - A fix is taken only after the time advanced by 1 s on 3 page-0
 *    updates in a row (FUN_4063c298), so the module sends page 0 at 1 Hz.
 * INF: the module pushes 0x5E unasked while on (B never requests it).
 * ponytail: page 0 only (pages 1-3, the 0x5F log and the compass stay
 * zero); the time is 2018-01-01 (the RTC's reset date) plus virtual
 * seconds, so a run with keys= replays exactly.
 */
double pentax_gps_pos[3];               /* gps=LAT:LON[:ALT] */
bool pentax_gps_fix;
static struct {
    bool on;
    QEMUTimer *t;
} pentax_gps;
/*
 * The first page after a power-on. INF: any delay past B's GpsControl
 * exchange works; the real module's start-up time is not known.
 */
#define PENTAX_GPS_FIRST_MS 100

static void pentax_put32(uint8_t *p, uint32_t v)
{
    p[0] = v >> 24;
    p[1] = v >> 16;
    p[2] = v >> 8;
    p[3] = v;
}

static uint32_t pentax_gps_dm(double v)
{
    double a = fabs(v);
    uint32_t d = a, m = lrint((a - d) * 60e4);

    if (m >= 600000) {                  /* rounded up to the next degree */
        d++;
        m -= 600000;
    }
    return (v < 0) << 31 | (d * 1000000 + m);
}

static void pentax_gps_page0(void)
{
    uint8_t p[39] = { 0 };
    int64_t s = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / NANOSECONDS_PER_SECOND;
    unsigned t = s % 86400;

    p[1] = pentax_gps.on;
    if (pentax_gps.on && pentax_gps_fix) {
        p[2] = 3 << 6 | 8;              /* 3D fix, 8 satellites */
        pentax_put32(p + 3, pentax_gps_dm(pentax_gps_pos[0]));
        pentax_put32(p + 7, pentax_gps_dm(pentax_gps_pos[1]));
        pentax_put32(p + 13, (pentax_gps_pos[2] < 0) << 31 |
                     (uint32_t)lrint(fabs(pentax_gps_pos[2]) * 100));
    } else if (pentax_gps.on) {
        p[2] = 1 << 6;                  /* searching */
    }
    pentax_put32(p + 17, t / 3600 * 10000000 + t / 60 % 60 * 100000 +
                 t % 60 * 1000);
    /* ponytail: runs last less than a month */
    pentax_put32(p + 21, (1 + s / 86400) * 1000000 + 1 * 10000 + 2018);
    pentax_mcu_send(0x5E, p, sizeof(p));
    if (!(PENTAX_GPIO(0xD000202C) & 0x20)) {
        pentax_mcu_sshs(true);          /* poll me (Mshs low: not busy) */
    }
}

static void pentax_gps_tick(void *opaque)
{
    pentax_gps_page0();
    if (pentax_gps.on) {
        timer_mod(pentax_gps.t, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
    }
}

/* GpsControl: rx[2] sub-command, rx[3..5] its arguments */
static void pentax_gps_control(const uint8_t *rx)
{
    if (!pentax_body->gps || rx[2] != 0) {
        return;
    }
    qemu_log("pentax-gps: %.3f s power %u\n",
             qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, rx[3]);
    if (pentax_gps.on == !!rx[3]) {
        /*
         * Off and staying off: silent. On and staying on (B re-sends power
         * 1 whenever its GPS users change): keep the 1 s cadence, as an
         * early page with the same second would restart B's 3-update fix
         * check (FUN_4063c298).
         */
        return;
    }
    pentax_gps.on = rx[3] != 0;
    if (!pentax_gps.t) {
        pentax_gps.t = timer_new_ms(QEMU_CLOCK_VIRTUAL, pentax_gps_tick, NULL);
    }
    timer_del(pentax_gps.t);
    /*
     * B (FUN_405fa1dc) sets GpsInformationService's accept flag (+0x29)
     * only after this exchange, and FUN_4063c56c wipes every page it
     * decodes while the flag is clear: a page sent with the 0x7E return
     * was lost, so the module read as off and a press soon after the
     * power-on asked for on again (or did nothing). Power off clears B's
     * record itself (FUN_4063be70), so the module just goes quiet.
     */
    if (pentax_gps.on) {
        timer_mod(pentax_gps.t, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                  PENTAX_GPS_FIRST_MS);
    }
}

/*
 * Sub-MCU 0x06, CpuSilcdControlInformationService (K-1 II): the in-finder
 * superimpose LCD (B's factory names the service m_pcCpuSiService in
 * SilcdTest.cpp; its "SUPERIMPOSE ALL ON" test FUN_40510a64 sends through
 * it). FACT (B's pattern builder FUN_4091368c, bit masks of GuiModeTool
 * FUN_40608f7c: point i = bit 26 - i for i < 27, 27 = the second word's
 * bit 0, 28-32 = bits 31-27): each of the 33 AF points owns two bits of
 * bytes 4-12 (table below, byte << 8 | mask); the builder sets both. F
 * (settings diffs, keys= scripts): Tv, Av, ISO, EV and the mode dial leave
 * the payload unchanged; a half-press in M sets the odd-numbered bit of every
 * point (bytes 4-12 4A AA AA AA AA EA AA AB AA) and its end clears them.
 * Bytes 0-3, byte 4 bits 5-7, byte 9 bit 6, byte 11 bits 0-1 and bytes
 * 13-14 (idle 00 08 00 80 40 .. 40 .. 03 .. 80 08) are not traced; bytes
 * 15-63 stayed 0. The KP's B sent no 0x06 in the same runs.
 * Each new payload logs a pentax-si: line, one character per point in this
 * order: '.' off, 'o' the odd bit (the half-press one), 'x' the even bit,
 * '#' both.
 */
static const uint16_t pentax_si_point[33] = {
    0x618, 0x706, 0x801, 0xA30, 0xB0C, 0x660, 0x718, 0x806, 0xAC0, 0xB30,
    0x501, 0x760, 0x818, 0x903, 0xBC0, 0x506, 0x601, 0x860, 0x90C, 0xA03,
    0x518, 0x606, 0x701, 0x930, 0xA0C, 0x418, 0xC03, 0x560, 0xCC0, 0x401,
    0xC30, 0x406, 0xC0C,
};

static void pentax_si_rx(const uint8_t *f)
{
    static uint8_t d[65], last[64];
    char pts[34];
    int i;

    if (f[1] > 4) {
        return;
    }
    memcpy(d + f[1] * 13, f + 2, 13);
    if (f[1] != 4 || !memcmp(d, last, 64)) {
        return;
    }
    memcpy(last, d, 64);
    for (i = 0; i < 33; i++) {
        unsigned b = pentax_si_point[i] >> 8, m = pentax_si_point[i] & 0xFF;
        /* mask 1: a split pair, bit 0 here and bit 7 of the next byte */
        bool odd = m == 1 ? d[b + 1] & 0x80 : d[b] & m & 0xAA;
        bool even = d[b] & m & 0x55;

        pts[i] = odd && even ? '#' : odd ? 'o' : even ? 'x' : '.';
    }
    pts[33] = 0;
    qemu_log("pentax-si: %.3f s AF points %s bytes %02x%02x%02x%02x %02x %02x "
             "%02x %02x%02x\n", qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9,
             pts, d[0], d[1], d[2], d[3], d[4] & 0xE0, d[9] & 0x40,
             d[11] & 0x03, d[13], d[14]);
}

/* A boot loader byte: the reply is clocked out as B's byte comes in */
static uint8_t pentax_mcu_fwup_xfer(uint8_t out)
{
    unsigned i;
    uint8_t sum = 0;

    switch (pentax_mcu.step) {
    case 0:                                     /* block number */
        pentax_mcu.blk = out;
        return 0;
    case 1:                                     /* block data */
        if (pentax_mcu.n < sizeof(pentax_mcu.blkbuf)) {
            pentax_mcu.blkbuf[pentax_mcu.n] = out;
        }
        pentax_mcu.n++;
        return 0;
    case 2:                                     /* verify */
        return pentax_mcu.n >= sizeof(pentax_mcu.blkbuf) &&
               pentax_mcu.blk * 1024 < PENTAX_MCU_FLASH ? 0xF0 : 0;
    case 3:                                     /* checksum */
        for (i = 0; i < 1024 && pentax_mcu.blk * 1024 < PENTAX_MCU_FLASH;
             i++) {
            sum += pentax_mcu.flash[pentax_mcu.blk * 1024 + i];
        }
        return sum;
    }
    return 0;
}

/* Mshs fell: a boot loader transaction ended */
static void pentax_mcu_fwup_end(void)
{
    if (pentax_mcu.step == 1 && pentax_mcu.n >= 1024 &&
        pentax_mcu.blk * 1024 < PENTAX_MCU_FLASH) {
        memcpy(pentax_mcu.flash + pentax_mcu.blk * 1024, pentax_mcu.blkbuf,
               1024);
        pentax_mcu.nblk++;
    }
    if (pentax_mcu.pos) {
        pentax_mcu.step++;
    }
    pentax_mcu.pos = 0;
}

/* mcu-flash.bin in the NAND image's directory, or NULL without one */
static char *pentax_mcu_flash_path(void)
{
    g_autofree char *d = NULL;

    if (!pentax_nand_path) {
        return NULL;
    }
    d = g_path_get_dirname(pentax_nand_path);
    return g_build_filename(d, "mcu-flash.bin", NULL);
}

/* Mtos fell after block 127: the boot loader is done */
static void pentax_mcu_fwup_done(void)
{
    g_autofree char *h = g_compute_checksum_for_data(G_CHECKSUM_SHA256,
                                                     pentax_mcu.flash,
                                                     PENTAX_MCU_FLASH);
    g_autofree char *f = pentax_mcu_flash_path();
    g_autoptr(GError) err = NULL;

    qemu_log("pentax-mcu: %.3f s firmware update done, %u blocks written, "
             "%u retries, flash sha256 %s\n",
             qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, pentax_mcu.nblk,
             pentax_mcu.nretry, h);
    if (f && !g_file_set_contents(f, (const char *)pentax_mcu.flash,
                                  PENTAX_MCU_FLASH, &err)) {
        warn_report("pentax: sub-MCU flash not saved: %s", err->message);
    }
    pentax_mcu.fwup = false;
}

/* power-on: the flash a previous run's update left, if any */
static void pentax_mcu_flash_load(void)
{
    g_autofree char *f = pentax_mcu_flash_path();
    g_autofree char *buf = NULL, *h = NULL;
    gsize n;

    if (!f || !g_file_get_contents(f, &buf, &n, NULL)) {
        return;
    }
    if (n != PENTAX_MCU_FLASH) {
        warn_report("pentax: %s is %zu bytes, not %u: ignored", f,
                    (size_t)n, PENTAX_MCU_FLASH);
        return;
    }
    memcpy(pentax_mcu.flash, buf, n);
    h = g_compute_checksum_for_data(G_CHECKSUM_SHA256, pentax_mcu.flash, n);
    qemu_log("pentax-mcu: flash from %s, sha256 %s\n", f, h);
}

/* One CSIO byte on MFS ch2 while the SRIC is deselected. */
uint8_t pentax_mcu_xfer(uint8_t out)
{
    unsigned p = pentax_mcu.pos;
    uint8_t in = 0;

    if (pentax_mcu.fwup) {
        pentax_mcu.pos++;
        return pentax_mcu_fwup_xfer(out);
    }
    if (p < 16) {
        pentax_mcu.rx[p] = out;
        if (pentax_mcu.qn) {
            in = pentax_mcu.q[pentax_mcu.qh][p];
        }
        pentax_mcu.pos++;
    }
    return in;
}

/*
 * MCU drives MISO while the SRIC chip select is high; on some bodies the
 * line counts as high until B first drives it high
 * (PentaxBody.sric_cs_pullup).
 */
static bool pentax_sric_cs_seen;

bool pentax_mcu_selected(void)
{
    return pentax_d0 && (PENTAX_GPIO(0xD000201C) & 0x40 ||
                         (pentax_body->sric_cs_pullup &&
                          !pentax_sric_cs_seen));
}

/*
 * Shake-reduction IC (SRIC, "SAMBA-Z"), K-1 II; the KP's (A:\KB581s.bin)
 * boots on the same pins and protocol (verified: "SRIC Boot Finish").
 * B's SricCommunication (Create at 0x40265518) shares MFS ch2 with the MCU.
 * Pins (port objects dumped as for the MCU; ext-int id = EXIU ch):
 *  Scs   0xD000201C bit6 out, active low around each frame
 *  Mrhs  0xD000202C bit2 out, Rshs 0xD0002010 bit0 in (EXIU ch 0, GIC 0xAC)
 *  Srdyo 0xD0002000 bit6 in (EXIU ch 0x1f), low = ready for the next byte
 *  Mtor  0xD000202C bit3 out, Rtom 0xD0002028 bit6 in (EXIU ch 0x12):
 *        SricHandshakeService FUN_402777d8 raises Mtor, waits for Rtom high,
 *        drops it, waits for Rtom low (200 ms each): Rtom echoes Mtor.
 * Boot (SricBootService FUN_402672b8, "SRIC Boot Start", A:\kb597s.bin):
 * 5-byte commands [cmd][3 args][0xA0], one Scs frame each, answered full
 * duplex with [' '][cmd][2 data][0] (FUN_402669d8; "BOOT COM ERROR"
 * otherwise). 0xE3 address, 0xE4 size, then 0xE1 and one Scs frame of
 * data (FUN_402661d4, 4 bytes per Srdyo wait); 0x66 / 0x67 return the
 * uploaded data's sum of big-endian 32-bit words, low / high half, LSB
 * first (FUN_40266cb4 compares with the file header +0xC; the sum matches
 * all three blocks of 2.51's file, verified offline). 0xE2 (last) starts
 * the program: from then on B's frames are 16 bytes ([cmd][14][byte sum],
 * DAT_40a52b24[1]) with Mrhs / Rshs as a request / acknowledge pair
 * (FUN_40265e40), and the In frame 'Y' with no data is what B's
 * communication step FUN_403ac4f0 takes as nothing to report.
 * In frames carry [cmd][seg][13 data][byte sum], like B's; a record of more
 * than 13 bytes comes in segments, which B joins per cmd (FUN_4036a238)
 * and hands to SricInformationService (slot 0x40, FUN_4032d7dc: 'B' gyro
 * filter 9 bytes, 'N' version 24, 'Y' shake reduction 26; table
 * 0x40a53870). B drops an In 'Y' unless its own frame was 0x02
 * (FUN_403ac4f0), so the 'Y' record rides on B's DspState frames.
 * What the model answers (static, K-1 II image B):
 *  - 0x42 / 0x4E / 0x59 with no data are B's requests for the 'B' / 'N' /
 *    'Y' records (RequestInformation FUN_4032d688, table 0x40a53864); B
 *    waits 200 ms for 'B' at power-off (FUN_406d9f40, "sr gyro data
 *    request timeout") and stores it as settings 0xF..0x11
 *    (FUN_406df980). The 'B' record is the one B's set-up handed over at
 *    power-on (0x1F item 0x0F, FUN_4036b408: settings 0xF / 0x10 as
 *    big-endian u32, 0x11), sent back as it came.
 *  - 0x02 is B's 24-byte DspState (two segments; fields table
 *    0x40a5347c); its byte 6 bit 0 (field 0x1A) asks for the centre
 *    drive, and the 'Y' record's byte 9 bit 4 (field 0x18, table
 *    0x40a538a0) reports it: B sets the field and polls the report for
 *    1 s (FUN_402dca5c, FUN_405fc988, "sric center drive timeout!").
 *    The report follows the field from the next DspState on (INF).
 *  - 'N' goes out unprompted once (below).
 * Every other frame (SR mode 0x2B, 0x22 / 0x2D / 0x2E, the AA filter
 * simulation's SetSrLpfItem 0x75, centre drive 0x76, set-up 0x1F, ...)
 * is taken and logged (`pentax-sric:`, DspState when it changes), not
 * acted on.
 * ponytail: the SRIC boots once per power-on and moves nothing: the 'Y'
 * record is zero but for the centre-drive bit (no shake data, no
 * horizon), the 'N' version and date are unknown ('0' digits).
 */
static struct {
    bool cs, upload, run;   /* frame open, data frame next, program runs */
    unsigned pos;
    uint8_t cmd;
    uint32_t word, sum;
    uint8_t out[16];        /* run: B's frame */
    uint8_t icmd, ilen, iseg, isum; /* run: In record in flight, its sum */
    const uint8_t *idata;
    bool ver;               /* 'N' sent unprompted */
    uint8_t gyro[9];        /* 'B': the filter record B handed over */
    uint8_t sr[26];         /* 'Y': shake-reduction record */
    uint8_t sr_seg;         /* its segment on the next DspState frame */
    uint8_t sr_sent[26];    /* 'Y' as B last got it */
    bool sr_cut;            /* a 'Y' cut by another record: send again */
    uint8_t dsp[24];        /* B's last DspState */
    bool dsp_new;           /* changed, not logged yet */
} pentax_sric;

/*
 * The 'N' version record (SricInformationService, 24 bytes, GetInformation
 * FUN_4032dbb0): +0 two u16 / one u32, +4 u32 (item 3, the third value of
 * MakerNote tag 0x241), +8 year as four ASCII digits, +12 a packed byte,
 * +13..+22 month, day, hour, minute, second as two ASCII digits each, +23
 * low nibble. ponytail: the real values (the SRIC program's version and
 * date) are unknown; all '0' digits format to "0000:00:00 00:00:00", which
 * fits the tag writer's 20-byte buffer (zeros overflowed it).
 */
static const uint8_t pentax_sric_ver[24] = {
    [8] = '0', '0', '0', '0', 0, '0', '0', '0', '0', '0', '0', '0', '0',
    '0', '0',
};

static void pentax_sric_send(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    pentax_sric.icmd = cmd;
    pentax_sric.idata = data;
    pentax_sric.ilen = len;
    pentax_sric.iseg = 0;
}

/*
 * The 'Y' record goes out (two DspState frames) only when it differs from
 * what B last got. Sent on every DspState frame, B's handlers ran for each
 * one, and a K-1 II live view still never released (vf-lv-vf).
 * ponytail: INF when the real SRIC sends 'Y'; on change keeps B's flows.
 */
static bool pentax_sric_y_due(void)
{
    return pentax_sric.sr_seg || pentax_sric.sr_cut ||
           memcmp(pentax_sric.sr, pentax_sric.sr_sent, sizeof(pentax_sric.sr));
}

/* In byte p of a run frame, B's byte 0..p already in out[] */
static uint8_t pentax_sric_in(unsigned p)
{
    uint8_t cmd = pentax_sric.icmd, seg = pentax_sric.iseg;
    const uint8_t *data = pentax_sric.idata;
    unsigned len = pentax_sric.ilen, i;

    if (!cmd && pentax_sric.out[0] == 0x02 && pentax_sric_y_due()) {
        cmd = 'Y';                          /* rides on B's DspState */
        seg = pentax_sric.sr_seg;
        data = pentax_sric.sr;
        len = sizeof(pentax_sric.sr);
    }
    if (!cmd) {
        return p == 0 ? 'Y' : 0;            /* nothing to report */
    }
    i = seg * 13 + p - 2;
    return p == 0 ? cmd : p == 1 ? seg : i < len ? data[i] : 0;
}

uint8_t pentax_sric_xfer(uint8_t out)
{
    unsigned p = pentax_sric.pos++;

    if (!pentax_body->sric || !pentax_sric.cs) {
        return 0;
    }
    if (pentax_sric.upload) {
        pentax_sric.word = pentax_sric.word << 8 | out;
        if (p % 4 == 3) {
            pentax_sric.sum += pentax_sric.word;
        }
        return 0;
    }
    if (pentax_sric.run) {
        uint8_t in;

        if (p >= 16) {
            return 0;
        }
        pentax_sric.out[p] = out;
        if (p == 15) {
            return pentax_sric.isum;
        }
        in = pentax_sric_in(p);
        pentax_sric.isum = (p ? pentax_sric.isum : 0) + in;
        return in;
    }
    switch (p) {
    case 0:
        pentax_sric.cmd = out;
        return ' ';
    case 1:
        return pentax_sric.cmd;
    case 2:
    case 3:
        return pentax_sric.cmd == 0x66 ? pentax_sric.sum >> (8 * (p - 2)) :
               pentax_sric.cmd == 0x67 ? pentax_sric.sum >> (8 * p) : 0;
    }
    return 0;
}

/* B's run frame out[] is complete: act on it, pick the next In record */
static void pentax_sric_frame(void)
{
    const uint8_t *o = pentax_sric.out;
    double t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9;
    unsigned i;

    /*
     * B joins segments in order and drops a record cut by another one
     * ("Packet SRIC CMD Error!"), so 'Y' restarts at 0 after any other.
     */
    if (pentax_sric.icmd) {
        pentax_sric.sr_cut |= pentax_sric.sr_seg;
        pentax_sric.sr_seg = 0;
        if (++pentax_sric.iseg * 13 >= pentax_sric.ilen) {
            pentax_sric.icmd = 0;           /* record sent */
        }
    } else if (o[0] == 0x02 && pentax_sric_y_due()) {
        pentax_sric.sr_seg ^= 1;
        if (pentax_sric.sr_seg) {
            pentax_sric.sr_cut = false;
            memcpy(pentax_sric.sr_sent, pentax_sric.sr, sizeof(pentax_sric.sr));
        }
    }
    if (o[0] == 0x02 && o[1] < 2) {
        unsigned n = o[1] ? 11 : 13;

        if (memcmp(pentax_sric.dsp + o[1] * 13, o + 2, n)) {
            memcpy(pentax_sric.dsp + o[1] * 13, o + 2, n);
            pentax_sric.dsp_new = true;
        }
        if (o[1] && pentax_sric.dsp_new) {
            pentax_sric.dsp_new = false;
            qemu_log("pentax-sric: %.3f s DspState", t);
            for (i = 0; i < sizeof(pentax_sric.dsp); i++) {
                qemu_log(" %02x", pentax_sric.dsp[i]);
            }
            qemu_log("\n");
        }
        pentax_sric.sr[9] = (pentax_sric.sr[9] & ~0x10) |
                            (pentax_sric.dsp[6] & 1) << 4;  /* centre */
        return;
    }
    qemu_log("pentax-sric: %.3f s out", t);
    for (i = 0; i < 15; i++) {
        qemu_log(" %02x", o[i]);
    }
    qemu_log("\n");
    if (o[0] == 0x1F && o[1] == 0 && o[2] == 0x0F) {
        memcpy(pentax_sric.gyro, o + 3, sizeof(pentax_sric.gyro));
    } else if (o[0] == 'B') {
        pentax_sric_send('B', pentax_sric.gyro, sizeof(pentax_sric.gyro));
    } else if (o[0] == 'N') {
        pentax_sric_send('N', pentax_sric_ver, sizeof(pentax_sric_ver));
    } else if (o[0] == 'Y') {
        pentax_sric_send('Y', pentax_sric.sr, sizeof(pentax_sric.sr));
    }
}

/* Scs (0xD000201C bit6, active low) after a write */
static void pentax_sric_scs(bool low)
{
    if (low == pentax_sric.cs) {
        return;
    }
    pentax_sric.cs = low;
    if (low) {
        pentax_sric.pos = 0;
        pentax_sric.cmd = 0;
    } else if (pentax_sric.upload) {
        pentax_sric.upload = false;
    } else if (pentax_sric.cmd == 0xE1) {
        pentax_sric.upload = true;
        pentax_sric.sum = 0;
    } else if (pentax_sric.cmd == 0xE2) {
        pentax_sric.run = true;
    } else if (pentax_sric.run && pentax_sric.pos >= 16) {
        pentax_sric_frame();
        /*
         * The version record goes out from the frame after B's first
         * status poll (cmd 0x02, after its set-up frames 0x04 / 0x1F and,
         * on the K-1 II, 0x76), one segment per frame. INF: when a real
         * SRIC sends it is not known; the record sent with the first set-up
         * frame instead (K-1 II) cost B a 200 ms retry.
         */
        if (!pentax_sric.ver && pentax_sric.out[0] == 0x02 &&
            !pentax_sric.icmd) {
            pentax_sric.ver = true;
            pentax_sric_send('N', pentax_sric_ver, sizeof(pentax_sric_ver));
        }
    }
}

/* B's GPIO outputs changed: old/new = 0xD000202C before/after the write. */
static int64_t pentax_ap_t;           /* aperture ack start (0xD0002038 b7) */
static CPUState *pentax_ap_cpu;       /* the core that asked (B) */

static void pentax_ap_start(void)
{
    pentax_ap_t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    pentax_ap_cpu = current_cpu;
}

/*
 * The lens on the mount (lens= option). FACT, static (K-1 II image A,
 * LensService FUN_4009D0EC, FUN_4009C628, FUN_4009CBEC) and lens= runs:
 * DPU reg 0x19 bit 3 clear (no ROM) makes kind 4 (C != 1), the A lens;
 * with a ROM, ROM[0] & 0xF8 and ROM[15] & 7 must each have two bits set,
 * ROM[0] & 7 = 0 is a plain ROM (kind 8; else 0x28, a KAF2 lens CPU, not
 * modelled) and ROM[7] bit 5 adds bytes 0x13-0x1F (kind 0x18: the lens ID
 * is ROM[0x13], series 4 in the MakerNote's LensType). ROM[8] is the focal
 * length, (v >> 2) x 5 << 2 x (v & 3) in 1/8 mm (A FUN_400A34A8, B
 * FUN_403F6AB8); B reads 0 mm for every code below 0x40 (under 10 mm),
 * whatever v & 3 (F: lens-focal 5, 8 and 9, codes 0x20 0x34 0x38, gave
 * Exif FocalLength 0; 10 mm, 0x40, gave 10), and the code tops out at
 * 0xFF, 2520 mm. For an F ROM (kind 8) ROM[8] is also the
 * lens ID key (table at 0x400FF524: 0x51 the F 50mm F1.4). Without a ROM
 * the focal length is the menu's input one (35 mm by default) and C gives
 * the open and minimum aperture: 0x10 F1.4 / F22, 0x04 F2.4 / F45, 0x00
 * F1.2 (MakerNote AEMaxAperture / AEMinAperture, command 7's value).
 *  - f50: the firmware's own test vector FUN_4009DC90, an F 50mm F1.4.
 *  - a: an A lens at A, C = 0x10 (F1.4, F22); MF only, focal length from
 *    the menu. Command 7 value = Av8 - 8 (F8 0x28).
 *  - da: a DA-style zoom: the f50 ROM with ROM[7] bit 5, 0xFF at 0x10-0x12
 *    as the f50 stream gives, ID 0x50 (INF: chosen, no entry in A's
 *    special-lens tables, exiftool "Unknown (4 80)"), ROM[8] from
 *    lens-focal (settable at run time; B sees it at the next detection).
 *  - kaf2: a KAF2 lens-CPU zoom (ROM[0] & 7 = 1: kind 0x28, below), the
 *    da's ROM; the lens CPU's 0x33 reply carries ROM[8] from lens-focal.
 * ponytail: the da keeps the vector's aperture bytes (F1.4-F22 at every
 * focal length); a real zoom's open aperture follows the zoom.
 */
static const PentaxLens pentax_lenses[] = {
    { "f50", 0x10, 8, 2, 16, false, {
        0x18, 0xD4, 0x2D, 0xB5, 0x86, 0x03, 0x4F, 0x41,
        0x51, 0x28, 0x89, 0x3C, 0x01, 0x11, 0xA6, 0xFB } },
    { "a", 0x10, 8, 0, 0, false },
    { "da", 0x10, 8, 2, 32, true, {
        0x18, 0xD4, 0x2D, 0xB5, 0x86, 0x03, 0x4F, 0x61,
        0x00, 0x28, 0x89, 0x3C, 0x01, 0x11, 0xA6, 0xFB,
        0xFF, 0xFF, 0xFF, 0x50 } },
    { "kaf2", 0x10, 8, 2, 32, true, {
        0x19, 0xD4, 0x2D, 0xB5, 0x86, 0x03, 0x4F, 0x61,
        0x00, 0x28, 0x89, 0x3C, 0x01, 0x11, 0xA6, 0xFB,
        0xFF, 0xFF, 0xFF, 0x50 }, true },
};
static const PentaxLens *pentax_lens = &pentax_lenses[0];
uint32_t pentax_lens_focal = 35;        /* lens-focal, mm (da) */
#define PENTAX_LENS_C (pentax_lens->c)

const char *pentax_lens_name(void)
{
    return pentax_lens->name;
}

bool pentax_lens_select(const char *name)
{
    for (unsigned i = 0; i < ARRAY_SIZE(pentax_lenses); i++) {
        if (!strcmp(name, pentax_lenses[i].name)) {
            pentax_lens = &pentax_lenses[i];
            return true;
        }
    }
    return false;
}

/* ROM byte i; ROM[8] of a zoom is its focal length code (see above) */
static uint8_t pentax_lens_rom(unsigned i)
{
    unsigned e = MIN(pentax_lens_focal, 2520) * 8;  /* no *8 wrap */

    if (i >= pentax_lens->rom_len) {
        return 0xFF;
    }
    if (i != 8 || !pentax_lens->zoom) {
        return pentax_lens->rom[i];
    }
    for (unsigned k = 0; k < 4; k++) {
        unsigned q = 5 << 2 * k, n = (e + q / 2) / q;

        if (n < 64) {
            return n << 2 | k;
        }
    }
    return 0xFF;
}

/*
 * Sub-MCU command 7 is B's SendApertureControlInfo(value, mode)
 * (FUN_405fe714, K-1 II), the body's aperture lever drive: frame byte 2 is
 * the value, byte 3 the mode. A lens whose LensInfo item 0x13 is set
 * (FUN_402768f0) gets the aperture over the lens link instead
 * (FUN_4027693c), never command 7. Logged on each change.
 * The value is the stop-down from the lens's open aperture in 1/8 EV, and
 * 0xFF opens it (LV start, AF, after a still; FUN_4057fd08 turns a value
 * of 0 into 0xFF). FACT, both bodies, M-mode Av steps in LV against the LV
 * AE's lens Av (CurrentAv8, K-1 II LV AE object +0xBE0, next to MinAv8
 * +0xBDC, the open aperture): with the F1.4 ROM lens (MinAv8 8) value =
 * Av8 - 8 - 2 (F8 0x26, F11 0x2E, F5.6 0x1E, F14.7 0x34; the still's
 * stop-down too). Every mode sets the lever (2 LV, 9 LV entry, 0
 * the still, 5 after it with 0). INF: the 2 is the ROM lens's correction
 * (where B takes it from is not traced).
 * ponytail: the lens is at the value at once (no blade travel time).
 */
static int pentax_lens_av8 = -1;        /* 8 x Av the lens is at; -1 unset */

static void pentax_lens_aperture(const uint8_t *rx)
{
    static uint16_t last = 0xFFFF;
    uint16_t v = rx[2] << 8 | rx[3];
    pentax_lens_av8 = pentax_lens->av8 + (rx[2] == 0xFF ? 0 :
                                          pentax_lens->corr + rx[2]);
    if (v != last) {
        last = v;
        qemu_log("pentax-lens: %.3f s aperture value %02x mode %u: F%.2f\n",
                 qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, rx[2], rx[3],
                 exp2(pentax_lens_av8 / 16.0));
    }
}

/* the f-number x 100 the lens is at, 0 before the first command 7 */
uint32_t pentax_lens_fnum(void)
{
    return pentax_lens_av8 < 0 ? 0 : lrint(100 * exp2(pentax_lens_av8 / 16.0));
}

static void pentax_mcu_gpio(uint32_t old, uint32_t new)
{
    if (pentax_mcu.fwup) {
        if ((~old & new) & 0xC0) {      /* Mtos: next block; Mtos2: retry */
            pentax_mcu.step = pentax_mcu.n = pentax_mcu.pos = 0;
        }
        if ((~old & new) & 0x80) {
            /* B logs nothing here, but a retry fails its sub-MCU step */
            pentax_mcu.nretry++;
            qemu_log("pentax-mcu: %.3f s firmware update block %u retry "
                     "(Mtos2)\n",
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9,
                     pentax_mcu.blk);
        }
        if ((~old & new) & 0x20) {      /* Mshs rose: busy */
            pentax_mcu_sshs(false);
        }
        if ((old & ~new) & 0x20) {
            pentax_mcu_fwup_end();
        }
        if ((old & ~new) & 0x40 && pentax_mcu.blk == 127 &&
            pentax_mcu.step >= 4) {
            pentax_mcu_fwup_done();
        }
        /* ready for the next transaction while the block window is open */
        pentax_mcu_sshs(pentax_mcu.fwup && (new & 0x60) == 0x40);
        return;
    }
    if ((old & ~new) & 0x40 && pentax_mcu.fwup_req) {
        /* "prepare ui" after the request: the boot loader takes over */
        pentax_mcu.fwup_req = false;
        pentax_mcu.fwup = true;
        pentax_mcu.nblk = pentax_mcu.blk = pentax_mcu.nretry = 0;
        pentax_mcu_sshs(false);
        return;
    }
    if ((old & ~new) & 0x40) {          /* Mtos fell: handshake done */
        pentax_mcu_info(0x58);
        pentax_mcu_info(0x4E);
        pentax_mcu_info(0x41);
    }
    if ((~old & new) & 0x20) {          /* Mshs rose: busy with a frame */
        pentax_mcu_sshs(false);
    }
    if ((old & ~new) & 0x20) {          /* Mshs fell: frame done */
        if (pentax_mcu.pos == 16) {
            if (pentax_mcu.qn) {
                pentax_mcu.qh = (pentax_mcu.qh + 1) % PENTAX_MCU_Q;
                pentax_mcu.qn--;
            }
            pentax_mcu_info(pentax_mcu.rx[0]);
            if (pentax_mcu.rx[0] == 0x7E) {
                pentax_gps_control(pentax_mcu.rx);
            }
            if (pentax_mcu.rx[0] == 0x06 && pentax_body->seg_lcd) {
                pentax_si_rx(pentax_mcu.rx);
            }
            if (pentax_mcu.rx[0] == 0x7F && pentax_mcu.rx[2]) {
                /* FirmwareUpdateRequest: into the boot loader */
                qemu_log("pentax-mcu: %.3f s firmware update request %u\n",
                         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9,
                         pentax_mcu.rx[2]);
                pentax_mcu.fwup_req = true;
            }
            if (pentax_mcu.rx[0] == 0x07) {
                /*
                 * Aperture command 7 also starts the 0xD0002038 b7 ack.
                 * In LV the drive leaves its request line (0xD000202C
                 * b7) high, so from the second drive on the ack saw no
                 * edge. KP: FUN_40358cb0 raises port 0x7e only when it
                 * is low and nothing clears it (the clear FUN_40358e00
                 * runs only with +0xaf set): "LiveviewApertureControl
                 * Error 2" and blank exposure values. K-1 II (once LV
                 * runs its AE, stats/impl): FUN_4057fb8c's second drive
                 * (cmd 07 00 12 02) waited forever, so no 0x0040000b ->
                 * 0x0401000d, the LV 3A hold (LiveViewService+0xEAC4)
                 * never cleared and LV could not be left.
                 */
                pentax_ap_start();
                pentax_lens_aperture(pentax_mcu.rx);
            }
        }
        pentax_mcu.pos = 0;
    }
    if (!(new & 0x20)) {
        pentax_mcu_sshs(pentax_mcu.qn != 0);  /* poll me */
    }
}

/*
 * Shutter/AF levels the host keyboard drives (pentax_kbd_event), 1 = released.
 * Power block 0xD0004008 (B FUN_4036080c: bit4..0 = ids 0..4; A FUN_4001fe44
 * reads bit0 as sw_main, bit1 as sw_sws half-press), active-low: main on.
 * A SwitchService reads SwR at GPIO 0xD0002000 bit5 and AF start at
 * 0xD0002034 bit1 (FUN_400149ec, active-low; RAM-like 0 read as pressed).
 * Host Q toggles the main switch (bit 0): off runs the firmware shutdown,
 * which saves settings to NAND. ponytail: no power-on after it (quit and
 * boot again); the other power-block bits stay released.
 */
/*
 * AF hardware (always modelled).
 * FACT (K-1 II 2.51 image A, decompile and traces):
 *  - M100 (the viewfinder phase-detection AF sensor) on MFS ch3 CSIO, chip
 *    select GPIO 0xD0002044 bit1 low (FUN_4007d3d0 / FUN_4007d8c8). A
 *    register write is one 2-byte frame [~reg][~val] (FUN_4007d4b0, both
 *    bytes inverted); a read sends the frame, then clocks 5 or 14 bytes
 *    (reg 9 bit 5 / bit 6, FUN_4007c940 / FUN_4007ca8c).
 *  - Presence (FUN_4003fcc4): with the pull-up on, 0xD0002044 bit2 (the
 *    M100's SP output, AfDriver port 0x7B) reads 0. The link test
 *    (FUN_4007cb04) then sets and clears reg 0xFE bit0 and reg 0xFD bit0
 *    and wants 0xD0002014 bit4 (port 0x26) and that SP line to follow.
 *  - Lens: LensService (lens/LENS.md) reads contacts C from DPU reg 0x19
 *    (bits 0-2 = C bits 4-6, bit 4 = C bit 0, bit 3 = ROM present), reg 1
 *    bit 0 (C bit 2, while reg 0x11 bit 0) and GPIO 0xD0002038 bit5 (C bit
 *    1), then clocks the ROM out of MFS ch0 after DPU reg 0x18 bit 4 (RES)
 *    falls, while bit 7 (session) is set and bit 2 (body drives DATA) is
 *    clear. The ROM is the firmware's own built-in vector FUN_4009dc90 (an F
 *    50mm F1.4: ROM[0] & 7 = 0 and ROM[7] bit 5 clear, so kind 8, a
 *    screw-drive AF lens; the status screen then shows AF.S and the 33-point
 *    area instead of MF). C = 0x10: aperture ring at A, F22 minimum, 8
 *    stops (F1.4) by exiftool's decoding (INF). That is lens=f50, the
 *    default; the other lenses are in pentax_lenses.
 *  - A's 1 ms AF tick: timer ch1, GIC 0x81 (pentax_tmr_*, soc.c), started
 *    after "M100 Communication OK"; without it the AF engine never runs.
 *  - The line-sensor readout and the body AF motor are in af.c.
 * ponytail: the M100 is a register file (reads return 0).
 */
static uint8_t pentax_m100_reg[256], pentax_m100_cmd;
static unsigned pentax_m100_pos, pentax_lens_pos;

/*
 * KAF2 lens CPU (PentaxLens.kaf2) on the ROM's lines. FACT, K-1 II image A
 * (LensKaf2 FUN_4009F440, transport FUN_4009F174 / FUN_4009EFDC /
 * FUN_4009EDBC) and lens=kaf2 runs on both bodies: a ROM with ROM[0] & 7
 * != 0 is kind 0x28; detection then sends 0xC8 (FUN_4009FA5C). DPU reg
 * 0x18 bit 2 set = the body drives DATA (sends), clear = it reads: the ROM
 * streams after RES (bit 4) falls with 0xEB, a command byte goes out with
 * 0xED (0xEF for 0xC8) and its reply comes back with 0xE9. After each
 * command and each reply A waits (3 ticks) for a busy pulse on GPIO
 * 0xD0002008 bit 2: high, low, high (4 = timeout, the lens is dropped to
 * kind 4). Replies, copied into A's ROM image (FUN_4009DB1C): 0x31
 * ROM[0..7], 0x32 ROM[8..15], 0x33 ROM[0..15] (the periodic check: the
 * zoom), 0x38 ROM[0x14], 0x39 ROM[0x15..0x18], 0x3A ROM[0x1B..0x1E],
 * 0x3B ROM[0x1F], 0x64 ROM[0x19..0x1A], 0x6C ROM[4..6]; 0x6D one byte to
 * LensService +0xB, the lens ID (Exif LensType = (6, ID); 8 and >= 0xC
 * take other paths in FUN_4009C424); 0x60 one byte whose bit 6 makes it
 * an AF lens (LensDataBuilder FUN_400A251C); 0x61-0x63 one byte; 0x65,
 * 0x6A, 0x6B need LensKaf2 +6 bit 7, which only an SDM lens's 0x8205
 * sets, so this lens never gets them.
 * INF (chosen): ID 0x0B (no exiftool entry: "Unknown (6 11)"), 0 for the
 * bytes not listed.
 */
static uint8_t pentax_kaf2_cmd, pentax_kaf2_tx[16], pentax_kaf2_ptx;
static bool pentax_kaf2_got;                /* a command, reply not read */
static int64_t pentax_kaf2_t = INT64_MIN / 2;   /* last byte */

static const struct { uint8_t cmd, off, n; } pentax_kaf2_rom[] = {
    { 0x31, 0, 8 }, { 0x32, 8, 8 }, { 0x33, 0, 16 }, { 0x38, 0x14, 1 },
    { 0x39, 0x15, 4 }, { 0x3A, 0x1B, 4 }, { 0x3B, 0x1F, 1 },
    { 0x64, 0x19, 2 }, { 0x6C, 4, 3 },
};

static void pentax_kaf2_reply(uint8_t c)
{
    static unsigned long seen[256 / BITS_PER_LONG];

    memset(pentax_kaf2_tx, 0, sizeof(pentax_kaf2_tx));
    pentax_kaf2_ptx = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(pentax_kaf2_rom); i++) {
        if (pentax_kaf2_rom[i].cmd == c) {
            for (unsigned k = 0; k < pentax_kaf2_rom[i].n; k++) {
                pentax_kaf2_tx[k] = pentax_lens_rom(pentax_kaf2_rom[i].off + k);
            }
        }
    }
    pentax_kaf2_tx[0] = c == 0x6D ? 0x0B : c == 0x60 ? 0x40 : pentax_kaf2_tx[0];
    if (!test_and_set_bit(c, seen)) {
        qemu_log("pentax-lens: %.3f s lens CPU command %02x\n",
                 qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, c);
    }
}

/* one byte with DPU reg 0x18 = s on the KAF2 link */
static uint8_t pentax_kaf2_xfer(uint8_t s, uint8_t out)
{
    pentax_kaf2_t = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (s & 4) {
        if (!pentax_kaf2_got) {
            pentax_kaf2_cmd = out;      /* 0x90-0x9F: data follows */
        }
        pentax_kaf2_got = true;
        return 0xFF;
    }
    if (pentax_kaf2_got) {
        pentax_kaf2_got = false;
        pentax_kaf2_reply(pentax_kaf2_cmd);
    }
    return pentax_kaf2_ptx < sizeof(pentax_kaf2_tx) ?
           pentax_kaf2_tx[pentax_kaf2_ptx++] : 0;
}

/*
 * The busy line, GPIO 0xD0002008 bit 2.
 * ponytail: A starts polling 3 to 70 us after the byte (traced), so the
 * pulse repeats, 10 us low every 20 us for 2 ms; a real lens pulses once.
 */
static bool pentax_kaf2_busy(void)
{
    int64_t dt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - pentax_kaf2_t;

    return dt < 2 * SCALE_MS && dt % 20000 >= 10000;
}
bool pentax_m100_selected(void)
{
    return pentax_d0 && !(PENTAX_GPIO(0xD0002044) & 2);
}

uint8_t pentax_m100_xfer(uint8_t out)
{
    if (pentax_m100_pos++ == 0) {
        pentax_m100_cmd = ~out;
    } else if (pentax_m100_pos == 2) {
        pentax_m100_reg[pentax_m100_cmd] = ~out;
    }
    return 0;
}

static uint8_t pentax_pwr = 0x1E;
static uint8_t pentax_gpkeys = 7;     /* bit0 SwR, 1 AF start, 2 PD.0 */

/*
 * KP board ID (BoardVer, B FUN_408F66DC): straps PB4 PB3 PA1 PA0 =
 * 0xD000202C b4/b3, 0xD0002028 b1/b0 = ID bits 3..0, read once as inputs
 * with pull-ups. A production KP reads 0x0F (Development Menu7 "BOARD VER
 * 0x0F", fact from sinu0/pentax-kp-fw, facts only). From ID 2 B also reads
 * P9.1 (0xD0002024 b1), the card door, high = closed; P0.5 (SwR), PD.1
 * (AF start) and P9.1 all low would start the SD Writer. The mirror and
 * shutter switches P3.7 / P6.2 read 0 at rest (RAM-like). PD.0
 * (0xD0002034 b0) is the flash pop-up switch, active low (sinu0, facts
 * only): from ID 2 B's switch sw_flpop (id 16) follows it instead of DPU
 * row 2 bit 4, and while it reads 0 (flash up, not charged) ReleaseCheck
 * FUN_4045EB5C never released (traced). The X key drives both. Each pin is
 * driven only while its DDR (+0x100) bit is clear (input). 0 = not driven
 * (the K-1 II; a KP with board-id=0 reads 0, the firmware's ID-0 paths).
 */
uint8_t pentax_board_id = 0xFF;       /* machine board-id; 0xFF = body's */

static uint32_t pentax_strap(hwaddr pa, uint32_t word, uint32_t mask,
                             uint32_t val)
{
    mask &= ~PENTAX_GPIO(pa + 0x100);
    return (word & ~mask) | (val & mask);
}

static uint32_t pentax_gpio_in(hwaddr pa, uint32_t word)
{
    uint32_t p0b = PENTAX_GPIO(0xD000202C);

    if (pentax_board_id) {
        if (pa == 0xD000202C) {
            word = pentax_strap(pa, word, 0x18, (pentax_board_id >> 2) << 3);
        } else if (pa == 0xD0002028) {
            word = pentax_strap(pa, word, 0x03, pentax_board_id);
        } else if (pa == 0xD0002024) {
            /* the card door, high = closed: sub-MCU CpuSwitch byte 0 bit 7 */
            word = pentax_strap(pa, word, 0x02, pentax_mcu_sw[0] >> 6 & 2);
        } else if (pa == 0xD0002034) {
            word = pentax_strap(pa, word, 0x01, pentax_gpkeys >> 2);
        }
    }
    if (pa == 0xD0002000) {
        word = (word & ~0x20u) | (pentax_gpkeys & 1 ? 0x20 : 0);  /* SwR */
        if (pentax_body->af_ppu) {
            word = (word & ~0x10u) | (pentax_afppu_line() ? 0x10 : 0);
        }
    } else if (pa == 0xD0002034) {
        word = (word & ~2u) | (pentax_gpkeys & 2);             /* AF start */
    } else if (pa == 0xD0002010 && pentax_body->sric) {
        word = (word & ~1u) | (p0b & 4 ? 1 : 0);            /* Rshs */
    } else if (pa == 0xD0002018) {
        word = (word & ~8u) | (p0b & 0x40 ? 8 : 0);         /* Stom */
    } else if (pa == 0xD000203C) {
        word = (word & ~1u) | pentax_mcu.sshs;                 /* Sshs */
    } else if (pa == 0xD0002044) {
        /*
         * A FUN_4003fcc4 @0x4003fce8: bit 2 set = M100 SP pull-up missing
         * ("M100 No Connect"), so A starts its forced 1 ms timer and hands
         * the AF block to B (FUN_40037874); else LV's AF lock FUN_4024cb44
         * spins. Here: the M100's SP line (above).
         */
        word = (word & ~4u) | (pentax_m100_reg[0xFD] & 1 ? 4 : 0);
    } else if (pa == 0xD0002014) {
        word = (word & ~0x10u) | (pentax_m100_reg[0xFE] & 1 ? 0x10 : 0);
    } else if (pa == 0xD0002028) {
        if (pentax_body->sric) {
            word = (word & ~0x40u) | (p0b & 8 ? 0x40 : 0);      /* Rtom */
        }
        /*
         * SRIC / sensor ready (m_pcPortSric, port id 0x76), else asserts at
         * LiveViewService.cpp:3208 / CaptureBayerService.cpp:2109.
         * ponytail: constant ready; follow a sensor-streaming state if
         * capture timing ever depends on it.
         */
        word |= 0x80;
    } else if (pa == 0xD0002038) {
        /*
         * Aperture drive ack: FUN_4057fb8c sets 0xD000202C b7, then waits
         * (no timeout, 1 ms polls) for this bit high, then low
         * (0x4057fbe8-0x4057fc18). High from the request until the first
         * read at least 2 ms later by the core that wrote the request, so a
         * late poll cannot miss the pulse. Other readers see it but do not
         * end it: A's DPU chip-select RMW of this port (FUN_400149c4, key
         * scan) used to, while B's 1 ms poll slept 15 ms under host load,
         * and B then polled at 0x4057fbf8 forever (K-1 II LV freeze, ~5%
         * of LV sessions, k1hang/lv).
         * ponytail: the sub-MCU acks every aperture drive; no aperture
         * position. Upgrade with the sub-MCU command model.
         */
        word &= ~0x80u;
        if (pentax_ap_t) {
            word |= 0x80;
            if (current_cpu == pentax_ap_cpu &&
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - pentax_ap_t >=
                2 * SCALE_MS) {
                pentax_ap_t = 0;
            }
        }
        word = (word & ~0x20u) | (PENTAX_LENS_C & 2 ? 0x20 : 0);
    } else if (pa == 0xD0002008 && pentax_lens->kaf2) {
        word = (word & ~4u) | (pentax_kaf2_busy() ? 0 : 4);
    }
    return pentax_drive_gpio(pa, word);
}

/* ---- A's "DPU" power/IO expander on MFS ch1 CSIO, CS = GPIO 0xD0002038 bit2
 * (DPU object +0x5c, dumped at 0x4000bd9c). A DpuDriver.cpp: GetReg
 * FUN_4000c0b8 sends [reg] then a dummy byte and keeps the reply (0x4000c118);
 * SetReg FUN_4000c154 sends [reg | 0x80][val]. Regs 0..0x1B.
 *  reg 0: key-matrix columns of the row selected in reg 7 bits 2-5
 *         (FUN_400bf3c4 / FUN_400bf564), active-low -> switch bitmap bytes 0-2
 *         (ok/left/right/up/down/info/live, afareasel/afmode/raw/afmdsel/lock/
 *         movie, md/erase) in A's key scan FUN_400be97c.
 *  reg 1: active-low levels, bit6 -> byte4 bit4 = sw_usb (USB cable; 0 made
 *         B pick StartupMode USB), bit5 sw_green, bits 0-4 sw_iso/xvavset/
 *         aelock/0x14/preview (FUN_400be97c).
 *  Rows are one-hot active-high in reg 7 bits 2-5 (FUN_400bf3c4 re-reads reg 7,
 *  so every other register reads back what was written).
 * Reset state: PentaxBody.keys_idle (all keys released), no USB cable;
 * pentax_kbd_event drives them.
 */
static unsigned pentax_dpu_pos;
static uint8_t pentax_dpu_cmd, pentax_dpu_regs[0x20];
static uint8_t pentax_keys[4], pentax_reg1 = 0xFF;

/* MFS ch0 CSIO byte: the lens ROM stream (see AF hardware) */
uint8_t pentax_lens_xfer(uint8_t out)
{
    uint8_t s = pentax_dpu_regs[0x18];

    /*
     * Outside a lens session ch0 also carries A's external-flash (AfLight)
     * traffic (FUN_400a8f2c, GIC 0x1B). FACT: with 0xFF there the flash
     * looks present, AfLight waits 1 s per AF cycle (EX_LIGHT_COM_ERROR) and
     * its handler, interrupting a lens ROM read on the same channel, spun
     * for ever on RDRF; with 0 (no flash) neither happens. INF: an empty
     * hot shoe reads 0.
     * Reg 0x18 bits 0-2 are the lens lines' mode (FACT, A's setters
     * FUN_4000D9A8 .. FUN_4000DB40: 3 the ROM stream, 7 the wake-up, 5
     * send, 1 receive; FUN_4000DB00 clears all three): with a lens CPU A
     * keeps the session (bit 7) between commands at 0xE8, and its flash
     * traffic then runs with bits 0-2 clear (F: the same 8-byte bursts
     * the f50 runs make at 0x00). INF: bits 0-2 clear, ch0 is off the lens
     * lines. F: the ROM stream there set B's StrobeInformationService
     * item 6 (INF: a flash present, not ready), so CaptureBayer's ready
     * query 0x80018 failed: no meter in the half-press, no release.
     */
    if (pentax_lens->kaf2 && (s & 0x81) == 0x81 && (s & 6) != 2) {
        return pentax_kaf2_xfer(s, out);    /* 0xED / 0xEF / 0xE9 */
    }
    if ((s & 0x84) != 0x80 || !(s & 3)) {
        return 0;
    }
    return pentax_lens_rom(pentax_lens_pos++);
}

/*
 * ---- A's segment LCD (K-1 II, PentaxBody.seg_lcd) -------------------------
 * StatusLcdDriver (FUN_400205cc) bit-bangs a CCB-style serial LCD driver:
 * data GPIO 0xD0002034 bit 7, clock bit 6 (sampled on the rising edge, LSB
 * first), CE = DPU reg 4 bit 2. With CE low it sends the address 0x41, then
 * with CE high one 72-bit frame (7 segment bytes, a 0, a trailer whose bits
 * 6-7 = 0, 2, 1, 3 name the frame 0-3); CE falling latches it. The image
 * (27 bytes at driver +0x10, a copy of StatusLcdDisplay's +8 by
 * FUN_400c86c0) goes to the frames in order (FUN_4002099c): bytes 0-6 frame
 * 0, 7-13 frame 1, 14-20 frame 2 (byte 20's low nibble), the rest frame 3
 * shifted by a nibble. Only bytes 0-15 are the picture (FUN_400c8670 clears
 * them; 16-26 are the object's next fields, a counter among them, so frames
 * 2-3 change about 8 times a second).
 * Segment map (FACT, A's setters FUN_400c8144 / FUN_400c836c / FUN_400c82f4
 * / FUN_400c8444 and fonts 0x40111AC2..0x40111B45; field use F, settings
 * diffs in M and P): a digit is one byte, a = 0x20 (0x02 in bytes 0-1),
 * other bits per font, one bit of each byte kept for an icon:
 *   bytes 0-3: ISO (100, 200, 400), or EV compensation while E is held
 *     (byte 1 the sign: 0x0D with +0.3 / +0.7, INF '+'), or after a still
 *     the recordable-images count (F: 10 then 11 on a 256 MiB card, 45
 *     then 46 on 1 GiB; INF: A's FUN_400c2790 -> FUN_400c4804, slot 1's
 *     or slot 2's count from B's bytes 0x384..0x38B, until the next
 *     half-press); byte 3 bit 2 the decimal point; byte 2 bit 2 on while
 *     ISO or E is held; byte 4 bits 3 and 0 leading 1s (FUN_400c45e4)
 *   bytes 5-7: Tv's denominator (125, 160, 200, 500); byte 7 bit 5 a
 *     leading 1 (0x720)
 *   bytes 9-10: Av (80, 90, 10, 63 = F8.0 F9.0 F10 F6.3); byte 10 bit 1
 *     the decimal point
 *   bytes 11-12: the exposure scale (tables 0x40111B55..0x40111B85)
 *   byte 13 bit 7: in focus (AfAccessor FUN_40029AE0; StatusLcdDisplay's
 *     copy, 0x0D80 at 0x40111BE0); bit 6 blinks (about every 270 ms)
 * Icon ids (byte << 8 | mask) are the u16 table 0x40111B94..0x40111BEE.
 * The in-focus bit logs its own pentax-vf: line at the frame that changes
 * it (F: on with the AF beep, off when the half-press ends). A change of
 * bytes 0-15 other than byte 13 bits 6-7 logs a decoded line at the end of
 * A's burst (frame 3, or the next burst's first frame: A sends the changed
 * frames in order), or at exit if still pending, stamped when logged.
 * ponytail: a log line, no picture; icon names not traced (raw bytes).
 */
static uint8_t pentax_lcd_in[9], pentax_lcd_fr[4][9];
static unsigned pentax_lcd_n, pentax_lcd_f = 4;  /* bits in, last frame */
static uint32_t pentax_lcd_gpio;
static bool pentax_lcd_dirty;                   /* a frame since the log */

/* The segment patterns of 0-9 per digit byte (A's fonts) and the kept bit */
static const struct {
    uint8_t font[10], keep;
} pentax_lcd_digit[16] = {
#define F_ISO_HI { 0xF5, 0x90, 0x7C, 0xF8, 0x99, 0xE9, 0xED, 0xB1, 0xFD, 0xF9 }
#define F_ISO_LO { 0xFA, 0x90, 0x79, 0xF1, 0x93, 0xE3, 0xEB, 0xB2, 0xFB, 0xF3 }
#define F_TV     { 0x5F, 0x50, 0xC7, 0xD6, 0xD8, 0x9E, 0x9F, 0x5C, 0xDF, 0xDE }
#define F_AV     { 0x7D, 0x50, 0xE5, 0xF4, 0xD8, 0xBC, 0xBD, 0x5C, 0xFD, 0xFC }
    [0] = { F_ISO_HI, 0x02 }, [1] = { F_ISO_HI, 0x02 },
    [2] = { F_ISO_LO, 0x04 }, [3] = { F_ISO_LO, 0x04 },
    [5] = { F_TV, 0x20 }, [6] = { F_TV, 0x20 }, [7] = { F_TV, 0x20 },
    [9] = { F_AV, 0x02 }, [10] = { F_AV, 0x02 },
};

static char pentax_lcd_char(int i, uint8_t b)
{
    uint8_t v = b & ~pentax_lcd_digit[i].keep;
    int d;

    for (d = 0; d < 10; d++) {
        if (v == pentax_lcd_digit[i].font[d]) {
            return '0' + d;
        }
    }
    return !v ? ' ' : i == 1 && v == 0x0D ? '+' : '?';
}

/* the image after a burst of frames (sent in frame order) */
static void pentax_lcd_log(void)
{
    static uint8_t last[16];
    uint8_t im[16];
    char iso[8], tv[5], av[5];
    char *p;
    int i;

    if (!pentax_lcd_dirty) {
        return;
    }
    pentax_lcd_dirty = false;
    memcpy(im, pentax_lcd_fr[0], 7);
    memcpy(im + 7, pentax_lcd_fr[1], 7);
    memcpy(im + 14, pentax_lcd_fr[2], 2);
    last[13] = (last[13] & 0x3F) | (im[13] & 0xC0);  /* own line, blink */
    if (!memcmp(im, last, 16)) {
        return;
    }
    memcpy(last, im, 16);
    p = iso;
    *p++ = im[4] & 0x08 ? '1' : ' ';
    *p++ = im[4] & 0x01 ? '1' : ' ';
    for (i = 0; i < 4; i++) {
        *p++ = pentax_lcd_char(i, im[i]);
        if (i == 2 && im[3] & 0x04) {
            *p++ = '.';
        }
    }
    *p = 0;
    tv[0] = im[7] & 0x20 ? '1' : ' ';
    for (i = 0; i < 3; i++) {
        tv[1 + i] = pentax_lcd_char(5 + i, im[5 + i]);
    }
    tv[4] = 0;
    p = av;
    *p++ = pentax_lcd_char(9, im[9]);
    if (im[10] & 0x02) {
        *p++ = '.';
    }
    *p++ = pentax_lcd_char(10, im[10]);
    *p = 0;
    qemu_log("pentax-vf: %.3f s Tv [%s] Av [%s] ISO/EV/left [%s] scale "
             "%02x%02x bytes %02x%02x%02x%02x%02x %02x%02x%02x%02x %02x "
             "%02x%02x%02x\n",
             qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, tv, av, iso,
             im[11], im[12], im[0], im[1], im[2], im[3], im[4], im[5], im[6],
             im[7], im[8], im[10], im[13], im[14], im[15]);
}

static void pentax_lcd_clk(uint32_t v)
{
    if (~pentax_lcd_gpio & v & 0x40 && pentax_lcd_n < 72) {
        pentax_lcd_in[pentax_lcd_n / 8] |= (v >> 7 & 1) << (pentax_lcd_n % 8);
        pentax_lcd_n++;
    }
    pentax_lcd_gpio = v;
}

static void pentax_lcd_exit(Notifier *n, void *data)
{
    pentax_lcd_log();
}

static void pentax_lcd_ce(bool rise)
{
    static Notifier at_exit = { .notify = pentax_lcd_exit };
    static bool hooked;
    unsigned dd = pentax_lcd_in[8] >> 6, f = (dd & 1) << 1 | dd >> 1;

    if (!rise && pentax_lcd_n == 72 &&
        memcmp(pentax_lcd_fr[f], pentax_lcd_in, 9)) {
        if (!hooked) {
            qemu_add_exit_notifier(&at_exit);
            hooked = true;
        }
        if (f <= pentax_lcd_f) {
            pentax_lcd_log();           /* a new burst: the last one's end */
        }
        if (f == 1 && (pentax_lcd_fr[1][6] ^ pentax_lcd_in[6]) & 0x80) {
            qemu_log("pentax-vf: %.3f s in focus %s\n",
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9,
                     pentax_lcd_in[6] & 0x80 ? "on" : "off");
        }
        memcpy(pentax_lcd_fr[f], pentax_lcd_in, 9);
        pentax_lcd_f = f;
        pentax_lcd_dirty = true;
        if (f == 3) {
            pentax_lcd_log();           /* the burst's last frame */
        }
    }
    memset(pentax_lcd_in, 0, sizeof(pentax_lcd_in));
    pentax_lcd_n = 0;
}

uint8_t pentax_dpu_xfer(uint8_t out)
{
    unsigned r = pentax_dpu_cmd & 0x1f;

    if (pentax_dpu_pos++ == 0) {
        pentax_dpu_cmd = out;
        return 0;
    }
    if (pentax_dpu_cmd & 0x80) {
        if (r == 0x18 && pentax_dpu_regs[r] & ~out & 0x10) {
            pentax_lens_pos = 0;                /* RES falls */
        }
        if (r == 0x18 && ~pentax_dpu_regs[r] & out & 4) {
            pentax_kaf2_got = false;            /* a command starts */
        }
        if (r == 4 && pentax_body->seg_lcd &&
            (pentax_dpu_regs[r] ^ out) & 0x04) {
            pentax_lcd_ce(out & 0x04);
        }
        pentax_dpu_regs[r] = out;
        return 0;
    }
    if (r == 0x19) {
        return (pentax_dpu_regs[r] & 0xE0) | (pentax_lens->rom_len ? 8 : 0) |
               (PENTAX_LENS_C >> 4 & 7) |
               (PENTAX_LENS_C & 1) << 4;
    }
    if (r == 1 && pentax_dpu_regs[0x11] & 1) {
        return (pentax_reg1 & ~1) | (PENTAX_LENS_C >> 2 & 1);
    }
    if (r == 0) {
        unsigned row = (pentax_dpu_regs[7] >> 2) & 0xF;

        return row ? pentax_keys[ctz32(row)] : 0xFF;
    }
    return r == 1 ? pentax_reg1 : pentax_dpu_regs[r];
}

/* ---- Host keyboard -> camera inputs ---------------------------------------
 * Row/bit ids from A's key scan FUN_400be97c and location table 0x40A51D44.
 * E-dials: A reads the UDC counts 0x2C014040 (front) / 0x2C014080 (rear)
 * (FUN_4001d5e0, low 16 bits, 2 counts per detent, FUN_400bfc60) and, when
 * non-zero, writes reload +4 = 0 and CCR +0x14 bit6 (FUN_400c21c4); either
 * clears the count here. +2 on the front channel gives fd = -1.
 * Keys are level-only (no repeat: B's GUI makes repeat/long press); the
 * key queue (below) holds each level >= 150 ms, A scans about every 42 ms.
 * Playback (sw_disp 0x2f) is a sub-MCU switch: CpuSwitch byte 0 bit 2
 * (location table 0x40A51D44: SwitchInfo byte 12 mask 0x04, via B
 * FUN_405f710c and A FUN_400bf2dc);
 * each change pushes a 0x41 frame (so does the K-1 II's GPS button, bit 6).
 * Not wired: the light switch (sw_light 0x30, bit 5).
 */
static int16_t pentax_udc[2];

/*
 * Keys every body shares; PentaxBody.keys adds the body's own (DPU rows,
 * reg 1 bits) and PentaxBody.dials its rotary dials. No qcode appears in
 * both tables with the same byte.
 * S (half press) and Space (full press: half + SwR) use the same wires
 * on both bodies (KP: traced into A's bitmap, byte 5; the capture runs).
 */
static const PentaxKey pentax_kmap[] = {
    { Q_KEY_CODE_RET,         PK_ROW0,   0x01 },    /* OK */
    { Q_KEY_CODE_E,           PK_REG1,   0x08 },    /* EV (xvavset) */
    { Q_KEY_CODE_G,           PK_REG1,   0x20 },    /* green */
    { Q_KEY_CODE_S,           PK_PWR,    0x02 },    /* shutter half */
    /* ponytail: S and Space share the half bit; releasing either releases it */
    { Q_KEY_CODE_SPC,         PK_PWR,    0x02 },    /* full = half + SwR */
    { Q_KEY_CODE_SPC,         PK_GP,     0x01 },
    { Q_KEY_CODE_A,           PK_GP,     0x02 },    /* AF button */
    { Q_KEY_CODE_P,           PK_MCUSW0, 0x04 },    /* Playback */
    { Q_KEY_CODE_D,           PK_MCUSW0, 0x80, true },  /* card door */
    { Q_KEY_CODE_Q,           PK_PWR,    0x01, true },  /* main sw */
};

static uint8_t pentax_dial_pos[4];
static bool pentax_shift;         /* Shift+digit d: digit dial position 10+d */

static void pentax_key(const PentaxKey *k, int q, bool down)
{
    uint8_t *const dst[] = {
        [PK_ROW0] = &pentax_keys[0], [PK_ROW1] = &pentax_keys[1],
        [PK_ROW2] = &pentax_keys[2], [PK_ROW3] = &pentax_keys[3],
        [PK_REG1] = &pentax_reg1, [PK_PWR] = &pentax_pwr,
        [PK_GP] = &pentax_gpkeys, [PK_MCUSW0] = &pentax_mcu_sw[0],
    };
    uint8_t *p = dst[k->dst];

    if (k->qcode != q ||
        (k->rev && (pentax_board_id >= 2) != (k->rev == PK_REV2))) {
        return;
    }
    if (k->toggle) {
        *p ^= down ? 0 : k->mask;
    } else {
        *p = down ? *p & ~k->mask : *p | k->mask;
    }
}

/* Step or set dial n on a key-down; false if q is not one of its keys. */
static bool pentax_dial(int n, int q, int dig)
{
    const PentaxDial *d = &pentax_body->dials[n];
    uint8_t *pos = &pentax_dial_pos[n], *row = &pentax_keys[d->row];

    if (d->dec ? q != d->inc && q != d->dec
               : dig < 0 || dig >= d->n || d->codes[dig] == 0xFF) {
        return false;
    }
    *pos = d->dec ? (*pos + (q == d->inc ? 1 : d->n - 1)) % d->n : dig;
    *row = (*row & ~d->mask) | d->codes[*pos] << d->shift;
    return true;
}

static FILE *pentax_keys_log;     /* keys-log, below */
static bool pentax_ks_running(void);

static void pentax_key_apply(int q, bool down)
{
    uint8_t sw0 = pentax_mcu_sw[0];
    int i, dig = q == Q_KEY_CODE_0 ? 0 :
                 q >= Q_KEY_CODE_1 && q <= Q_KEY_CODE_9 ? q - Q_KEY_CODE_1 + 1
                                                        : -1;

    if (q == Q_KEY_CODE_SHIFT || q == Q_KEY_CODE_SHIFT_R) {
        pentax_shift = down;
    }
    if (dig >= 0 && pentax_shift) {
        dig += 10;
    }
    for (i = 0; i < ARRAY_SIZE(pentax_kmap); i++) {
        pentax_key(&pentax_kmap[i], q, down);
    }
    for (i = 0; i < pentax_body->nkeys; i++) {
        pentax_key(&pentax_body->keys[i], q, down);
    }
    if (pentax_mcu_sw[0] != sw0) {  /* sub-MCU switch: push a CpuSwitch frame */
        pentax_mcu_info(0x41);
        if (!(PENTAX_GPIO(0xD000202C) & 0x20)) {
            pentax_mcu_sshs(true);                /* poll me */
        }
    }
    if (!down) {
        return;
    }
    if (q == Q_KEY_CODE_BRACKET_LEFT || q == Q_KEY_CODE_BRACKET_RIGHT) {
        pentax_udc[0] += q == Q_KEY_CODE_BRACKET_LEFT ? 2 : -2; /* fd -1/+1 */
    } else if (q == Q_KEY_CODE_COMMA || q == Q_KEY_CODE_DOT) {
        pentax_udc[1] += q == Q_KEY_CODE_COMMA ? 2 : -2;        /* rd -1/+1 */
    } else {
        i = 0;
        while (i < pentax_body->ndials && !pentax_dial(i, q, dig)) {
            i++;
        }
    }
}

/*
 * Key queue. A scans the keys about every 42 ms, and B's GUI, running on
 * an emulated core slower than the real one, drops a press that comes while
 * it still draws the previous one (K-1 II menu, 7 Right taps: 40 ms down /
 * 40 ms up moved 2 tabs, 200/200 moved 6, 150 down / 300 up or 250/250 all
 * 7). So events go through a FIFO, and the board applies each one only once
 * the previous change of that key has stood PENTAX_KEY_HOLD and the last
 * key-down of any key PENTAX_KEY_GAP, both in virtual time (keys= runs stay
 * deterministic). Repeated downs (host autorepeat) and ups of a released
 * key are dropped.
 * ponytail: fixed times, so fast taps lag (about 2 a second); wait on the
 * GUI having taken the key if that ever matters.
 */
#define PENTAX_KEY_HOLD (150 * SCALE_MS)
#define PENTAX_KEY_GAP  (500 * SCALE_MS)

static uint16_t pentax_kq[256];             /* qcode << 1 | down */
static unsigned pentax_kq_rd, pentax_kq_wr;
static int64_t pentax_kq_ready[Q_KEY_CODE__MAX], pentax_kq_next_down;
static bool pentax_kq_down[Q_KEY_CODE__MAX];   /* as queued */
static QEMUTimer *pentax_kq_t;

static void pentax_kq_pump(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    while (pentax_kq_rd != pentax_kq_wr) {
        uint16_t e = pentax_kq[pentax_kq_rd % ARRAY_SIZE(pentax_kq)];
        int64_t t = pentax_kq_ready[e >> 1];

        if (e & 1) {
            t = MAX(t, pentax_kq_next_down);
        }
        if (now < t) {
            timer_mod(pentax_kq_t, t);
            return;
        }
        pentax_kq_ready[e >> 1] = now + PENTAX_KEY_HOLD;
        if (e & 1) {
            pentax_kq_next_down = now + PENTAX_KEY_GAP;
        }
        pentax_kq_rd++;
        pentax_key_apply(e >> 1, e & 1);
    }
}

static void pentax_kbd_event(DeviceState *dev, QemuConsole *src,
                             InputEvent *evt)
{
    int q = qemu_input_key_value_to_qcode(evt->u.key.data->key);
    bool down = evt->u.key.data->down;

    /*
     * While a keys= script runs, window keys (src set; the script's have
     * none) would land at a host-timed virtual time: drop them.
     */
    if (src && pentax_ks_running()) {
        warn_report_once("pentax: keys: window keys ignored until the "
                         "keys= script ends");
        return;
    }
    if (pentax_keys_log) {
        fprintf(pentax_keys_log, "%.6f %s %s\n",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e6,
                QKeyCode_str(q), down ? "down" : "up");
        fflush(pentax_keys_log);
    }
    /*
     * N / B move the subject (scene-focus) nearer / farther, 50 AF pulses
     * (10 with Shift), at once and never through to the camera's keys.
     */
    if (q == Q_KEY_CODE_N || q == Q_KEY_CODE_B) {
        if (down) {
            int s = pentax_kq_down[Q_KEY_CODE_SHIFT] ||
                    pentax_kq_down[Q_KEY_CODE_SHIFT_R] ? 10 : 50;
            int f = (int)pentax_af_focus + (q == Q_KEY_CODE_N ? s : -s);

            pentax_af_focus = MIN(MAX(f, 0), 1200);
            info_report("pentax: scene-focus %u (%s)", pentax_af_focus,
                        q == Q_KEY_CODE_N ? "nearer" : "farther");
        }
        return;
    }
    if (pentax_kq_down[q] == down ||
        pentax_kq_wr - pentax_kq_rd == ARRAY_SIZE(pentax_kq)) {
        return;
    }
    pentax_kq_down[q] = down;
    pentax_kq[pentax_kq_wr++ % ARRAY_SIZE(pentax_kq)] = q << 1 | down;
    pentax_kq_pump(NULL);
}

static const QemuInputHandler pentax_kbd = {
    .name  = "pentax buttons",
    .mask  = INPUT_EVENT_MASK_KEY,
    .event = pentax_kbd_event,
};

/* Register-file window hooks (machine.c). */
uint32_t pentax_io_rd(PentaxWin *w, hwaddr pa, unsigned size, uint32_t val)
{
    if (pa == 0x2C014040 || pa == 0x2C014080) {
        val = (uint16_t)pentax_udc[pa == 0x2C014080];
    }
    if (pa == 0xD0004008) {
        val = pentax_pwr;
    }
    if (pa >= 0xD0002000 && pa < 0xD0002100) {
        hwaddr al = pa & ~3ULL;
        uint32_t word = pentax_gpio_in(al, ldl_le_p(w->mem + (al - w->base)));

        val = extract32(word, 8 * (pa & 3), MIN(size * 8, 32 - 8 * (pa & 3)));
    }
    return val;
}

/* p0b, cs0: GPIO 0xD000202C, 0xD0002038 before the write */
void pentax_io_wr(hwaddr pa, uint64_t val, uint32_t p0b, uint32_t cs0)
{
    if (pa == 0x2C014044 || pa == 0x2C014084 ||
        ((pa == 0x2C014054 || pa == 0x2C014094) && (val & 0x40))) {
        pentax_udc[pa >= 0x2C014080] = 0;   /* UDC reload / count clear */
    }
    if ((pa & ~3ULL) == 0xD0002020) {
        static uint32_t last = 1;

        if (last & ~PENTAX_GPIO(0xD0002020) & 1) {
            pentax_afppu_cs();          /* A's PPU chip select falls */
        }
        last = PENTAX_GPIO(0xD0002020);
    }
    if ((pa & ~3ULL) == 0xD0002038 &&
        ((cs0 ^ PENTAX_GPIO(0xD0002038)) & 0x04)) {
        pentax_dpu_pos = 0;             /* DPU chip select edge */
    }
    if (pa == 0xD0002034 && pentax_body->seg_lcd) {
        pentax_lcd_clk(val);
    }
    if ((pa & ~3ULL) == 0xD0002044) {
        pentax_m100_pos = 0;            /* M100 chip select */
    }
    if ((pa & ~3ULL) == 0xD0002028 && pentax_body->sd2) {
        pentax_sd_switch(PENTAX_GPIO(0xD0002028) >> 1 & 1);
    }
    if ((pa & ~3ULL) == 0xD000201C) {
        pentax_sric_cs_seen |= PENTAX_GPIO(0xD000201C) & 0x40;
        pentax_sric_scs(!(PENTAX_GPIO(0xD000201C) & 0x40));
    }
    if ((pa & ~3ULL) == 0xD000202C) {
        if (~p0b & PENTAX_GPIO(0xD000202C) & 0x80) {
            pentax_ap_start();
        }
        pentax_mcu_gpio(p0b, PENTAX_GPIO(0xD000202C));
        if (pentax_body->sric) {
            pentax_exiu_input(PENTAX_EXIU_RSHS, p0b & 4,
                              PENTAX_GPIO(0xD000202C) & 4);   /* Rshs */
        }
    }
}

void pentax_io_init(void)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);
    int i;

    assert(pentax_body->ndials <= ARRAY_SIZE(pentax_dial_pos));
    for (i = 0; i < pentax_body->nmcu; i++) {
        assert(pentax_body->mcu[i].len <= (pentax_body->mcu[i].cmd == 0x41 ?
               sizeof(pentax_mcu_sw) : 39));
    }
    memcpy(pentax_keys, pentax_body->keys_idle, sizeof(pentax_keys));
    pentax_mcu_flash_load();
    for (i = 0; i < pentax_body->ndials; i++) {
        pentax_dial_pos[i] = pentax_body->dials[i].start;
    }
    memory_region_init_io(mr, NULL, &pentax_exiu_ops, NULL, "k1ii-exiu", 0x20);
    memory_region_add_subregion(get_system_memory(), 0xFFF6F000, mr);
}

/*
 * keys=FILE: key events on the virtual clock, so a run with keys is as
 * deterministic as the clock (icount with sleep=off: exactly). Lines:
 *   MS KEY [down|up]  KEY a QKeyCode name (as QMP send-key); without
 *                     down/up the key is held 100 ms
 *   MS quit [STATUS]  end the run (QEMU exits with STATUS, default 0)
 *   wait MS TEXT      wait, at most MS, for a console line holding TEXT
 * MS is virtual milliseconds from power-on, or after a wait from the moment
 * its line came (a leading '+' reads well there). A wait starts once every
 * line before it has fired; on its timeout the run ends with status 3.
 * Window keys are dropped until the last line has fired.
 * keys-log writes every key the board gets (window, QMP, this script) in
 * the same format, plus "# MS wait TEXT" comments, so a live run's log
 * replays it. stop-on=TEXT[;TEXT...] ends the run on a console line
 * holding any TEXT. Both only watch the console (UART ch5) host-side.
 */
#define PK_QUIT (-1)
#define PK_WAIT (-2)

typedef struct {
    int64_t ns;                 /* from the segment's start; wait: timeout */
    int seg, seq, q, line;      /* q: QKeyCode, PK_QUIT or PK_WAIT */
    int down;                   /* key: down; quit: status */
    char *text;                 /* wait */
} PentaxKeyEv;

char *pentax_keys_path, *pentax_keys_log_path, *pentax_stop_on;
static GArray *pentax_ks;
static guint pentax_ks_next;
static QEMUTimer *pentax_ks_t;
static int64_t pentax_ks_base;          /* the segment's start */
static PentaxKeyEv *pentax_ks_wait;     /* waiting on its text */
static char **pentax_stop_texts;           /* stop-on, split */

static bool pentax_ks_running(void)
{
    return pentax_ks && pentax_ks_next < pentax_ks->len;
}

static gint pentax_ks_cmp(gconstpointer a, gconstpointer b)
{
    const PentaxKeyEv *x = a, *y = b;

    return x->seg != y->seg ? x->seg - y->seg :
           x->q == PK_WAIT ? 1 : y->q == PK_WAIT ? -1 :     /* ends its seg */
           x->ns != y->ns ? (x->ns < y->ns ? -1 : 1) : x->seq - y->seq;
}

static void pentax_ks_add(int seg, int64_t ns, int q, int down)
{
    PentaxKeyEv e = { ns, seg, pentax_ks->len, q, 0, down, NULL };

    g_array_append_val(pentax_ks, e);
}

static void pentax_quit(int status)
{
    if (pentax_keys_log) {
        fprintf(pentax_keys_log, "%.6f quit %d\n",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e6, status);
        fflush(pentax_keys_log);
    }
    pentax_ks_next = pentax_ks ? pentax_ks->len : 0;
    pentax_ks_wait = NULL;
    qemu_system_shutdown_request_with_code(SHUTDOWN_CAUSE_HOST_UI, status);
}

static void pentax_ks_fire(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    while (pentax_ks_next < pentax_ks->len) {
        PentaxKeyEv *e = &g_array_index(pentax_ks, PentaxKeyEv,
                                        pentax_ks_next);

        if (e->q == PK_WAIT) {
            if (!pentax_ks_wait) {
                pentax_ks_wait = e;
                timer_mod(pentax_ks_t, now + e->ns);
            } else {
                error_report("pentax: keys: %s:%d: no \"%s\" in %g ms",
                             pentax_keys_path, e->line, e->text, e->ns / 1e6);
                pentax_quit(3);
            }
            return;
        }
        if (pentax_ks_base + e->ns > now) {
            timer_mod(pentax_ks_t, pentax_ks_base + e->ns);
            return;
        }
        pentax_ks_next++;
        if (e->q == PK_QUIT) {
            pentax_quit(e->down);
            return;
        }
        qemu_input_event_send_key_qcode(NULL, e->q, e->down);
    }
}

/* Each console (UART ch5) byte the firmware writes; matches whole lines. */
void pentax_console_byte(uint8_t b)
{
    static char line[1024];
    static unsigned n;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    char **t;

    if (b != '\n' && b != '\r') {
        if (n < sizeof(line) - 1) {
            line[n++] = b ? b : ' ';
        }
        return;
    }
    line[n] = 0;
    n = 0;
    if (pentax_ks_wait && strstr(line, pentax_ks_wait->text)) {
        if (pentax_keys_log) {
            fprintf(pentax_keys_log, "# %.6f wait %s\n", now / 1e6,
                    pentax_ks_wait->text);
            fflush(pentax_keys_log);
        }
        pentax_ks_wait = NULL;
        pentax_ks_next++;
        pentax_ks_base = now;
        timer_mod(pentax_ks_t, now);    /* not from inside the UART write */
    }
    for (t = pentax_stop_texts; t && *t; t++) {
        if (**t && strstr(line, *t)) {
            info_report("pentax: stop-on \"%s\" at %.3f ms", *t, now / 1e6);
            pentax_quit(0);
            g_strfreev(pentax_stop_texts);
            pentax_stop_texts = NULL;
            break;
        }
    }
}

static G_NORETURN void pentax_ks_bad(const char *path, int line)
{
    error_report("pentax: keys: %s:%d: want MS KEY [down|up], MS quit "
                 "[STATUS] or wait MS TEXT", path, line);
    exit(1);
}

static void pentax_ks_load(const char *path)
{
    g_autofree char *buf = NULL;
    g_auto(GStrv) lines = NULL;
    GError *err = NULL;
    int i, seg = 0;

    if (!g_file_get_contents(path, &buf, NULL, &err)) {
        error_report("pentax: keys: %s", err->message);
        exit(1);
    }
    pentax_ks = g_array_new(false, false, sizeof(PentaxKeyEv));
    lines = g_strsplit(buf, "\n", 0);
    for (i = 0; lines[i]; i++) {
        char key[32], dir[8] = "", *l = g_strstrip(lines[i]);
        double ms;
        int n, q, end = 0;

        if (!*l || *l == '#') {
            continue;
        }
        if (g_str_has_prefix(l, "wait") && g_ascii_isspace(l[4])) {
            PentaxKeyEv e = { 0, seg++, pentax_ks->len, PK_WAIT, i + 1 };

            if (sscanf(l + 4, "%lf %n", &ms, &end) != 1 || !end ||
                !(ms >= 0) || !l[4 + end]) {
                pentax_ks_bad(path, i + 1);
            }
            e.ns = ms * 1e6;
            e.text = g_strdup(l + 4 + end);
            g_array_append_val(pentax_ks, e);
            continue;
        }
        n = sscanf(l, "%lf %31s %7s", &ms, key, dir);
        if (n >= 2 && !strcmp(key, "quit")) {
            int st = 0;

            if (!(ms >= 0) || (n == 3 && qemu_strtoi(dir, NULL, 10, &st))) {
                pentax_ks_bad(path, i + 1);
            }
            pentax_ks_add(seg, ms * 1e6, PK_QUIT, st);
            continue;
        }
        q = n >= 2 ? qapi_enum_parse(&QKeyCode_lookup, key, -1, NULL) : -1;
        if (q < 0 || !(ms >= 0) ||
            (n == 3 && strcmp(dir, "down") && strcmp(dir, "up"))) {
            pentax_ks_bad(path, i + 1);
        }
        if (n == 3) {
            pentax_ks_add(seg, ms * 1e6, q, !strcmp(dir, "down"));
        } else {
            pentax_ks_add(seg, ms * 1e6, q, true);
            pentax_ks_add(seg, (ms + 100) * 1e6, q, false);
        }
    }
    g_array_sort(pentax_ks, pentax_ks_cmp);
    pentax_ks_t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_ks_fire, NULL);
    timer_mod(pentax_ks_t, 0);
}

void pentax_kbd_init(void)
{
    if (pentax_keys_log_path) {
        pentax_keys_log = fopen(pentax_keys_log_path, "w");
        if (!pentax_keys_log) {
            error_report("pentax: keys-log: cannot write %s",
                         pentax_keys_log_path);
            exit(1);
        }
    }
    pentax_kq_t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_kq_pump, NULL);
    if (pentax_keys_path) {
        pentax_ks_load(pentax_keys_path);
    }
    if (pentax_stop_on) {
        pentax_stop_texts = g_strsplit(pentax_stop_on, ";", 0);
    }
    qemu_input_handler_activate(qemu_input_handler_register(NULL,
                                                            &pentax_kbd));
}
