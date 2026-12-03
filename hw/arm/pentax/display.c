/*
 * PENTAX core: TransRect (XCH) engine, LCD controller and scan-out, IZA.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "ui/console.h"
#include "ui/vgafont.h"
#include "pentax.h"

/* ---- TransRect "XCH" 2D engine 0x200D0000, GIC 0x5A ----------------------
 * B CTransRectDriver (dump FUN_402ff9d8): XCHICE +4 / XCHICF +8 (mask 0x11,
 * bit0 = ch0, bit4 = ch1, W1C, ISR FUN_4060e6bc), XTRG ch0 +0xC / ch1 +0x50
 * (FillRect FUN_402ff788 writes 1 to start, FUN_402ff974 writes 0).
 * The UI start (UiService FUN_40618e18 -> FUN_4066d94c -> FillRect) waits
 * for this completion with no timeout. Channel registers (ch1 = ch0 + 0x44):
 * XMD +0x18, XFDT +0x1C (fill byte), XGHW +0x30 (destination pitch), XDVW
 * +0x34 (lines), XDHW +0x38 (bytes per line), XDA +0x40 (destination).
 * Every operation from boot to the menu is XMD 7 = fill with XFDT 0 on the
 * 8 bpp GUI canvases (720 x 480, mmio log of the plan's run v3). Playback
 * uses XMD 6 = copy (XSA +0x3C, source pitch XSHW +0x2C) for the Y and the
 * CbCr plane of a decoded image (XVEN/XHEN 0xFF000000 with XCYC 0x808).
 * The capture review (ViewLastImage FUN_408d35a4 -> FUN_408d33fc) turns
 * the 720x480 4:2:2 preview into 4:2:0: XMD 6 for Y, then XMD 1 for CbCr
 * with XDVW = 240 and +0x24 = 0xAAAAAAAA (+0x28 = 0xFFFFFFFF, XCYC 0):
 * XMD 1 copies only the source lines whose bit is set in +0x24.
 * ponytail: completes at once; XMD 7 and 6 are performed with every line
 * and pixel enabled (the XVEN/XHEN masks are ignored); XMD 1 honours the
 * +0x24 line mask with a 32-line cycle, MSB = line 0 (inferred; only
 * 0xAAAAAAAA seen); XMD 3 (ch0) is the histogram below; other modes are
 * logged (guest_errors) and complete without touching memory.
 */
static uint32_t pentax_xch_icf;

static void pentax_xch_update(void)
{
    qemu_set_irq(pentax_irq(0x5A),
                 pentax_xch_icf & PENTAX_W20(0x200D0004) & 0x11);
}

/*
 * XMD 3, ch0: histogram of an 8-bit plane (playback histogram views,
 * TransRectPipeService FUN_402a5f44; GetRgbHistogramLastImage). Lines y <
 * XDVW whose XVEN bit (MSB = line 0, cycle XCYC [4:0]) is set, of XSHW bytes
 * from XSA; in each, bytes whose XHEN bit (cycle XCYC [12:8]) is set, at
 * most XDHW of them (INF: the RGB views have 1920-byte lines, XDHW 640 and
 * one of R/G/B enabled per 3 bytes); a cycle of 0 is 32. Bins: 256 u32 at
 * 0x200D0400; +0x44 [7:0] = the peak bin, which the firmware reads as its
 * normaliser (FUN_402ff8d8). FACT: register writes and readers, hist/.
 */
static void pentax_xch_hist(hwaddr r)
{
    uint32_t cyc = PENTAX_W20(r + 0x20), ven = PENTAX_W20(r + 0x24);
    uint32_t hen = PENTAX_W20(r + 0x28), sp = PENTAX_W20(r + 0x2C);
    uint32_t hc = cyc >> 8 & 0x1F ?: 32, vc = cyc & 0x1F ?: 32, n, x, y;
    uint32_t bins[256] = { 0 }, pk = 0;
    g_autofree uint8_t *line = NULL;

    if (sp > 0x10000) {
        return;
    }
    line = g_malloc(sp + 1);
    for (y = 0; y < MIN(PENTAX_W20(r + 0x34), 0x4000); y++) {
        if (!(ven >> (31 - y % vc) & 1)) {
            continue;
        }
        PENTAX_RD(PENTAX_W20(r + 0x3C) + (hwaddr)y * sp, line, sp);
        for (x = n = 0; x < sp && n < PENTAX_W20(r + 0x38); x++) {
            if (hen >> (31 - x % hc) & 1) {
                bins[line[x]]++;
                n++;
            }
        }
    }
    for (x = 0; x < 256; x++) {
        pk = bins[x] > bins[pk] ? x : pk;
        stl_le_p(pentax_w20 + 0xD0400 + 4 * x, bins[x]);
    }
    stl_le_p(pentax_w20 + 0xD0044, (PENTAX_W20(0x200D0044) & ~0xFFu) | pk);
}

static void pentax_xch_run(hwaddr r)
{
    uint32_t md = PENTAX_W20(r + 0x18), w = PENTAX_W20(r + 0x38), y, sy = 0;
    uint32_t ven = md == 1 ? PENTAX_W20(r + 0x24) : ~0u;
    g_autofree uint8_t *line = NULL;

    if (md == 3 && r == 0x200D0000) {
        pentax_xch_hist(r);
        return;
    }
    if (md != 7 && md != 6 && md != 1) {
        qemu_log_mask(LOG_GUEST_ERROR, "k1ii: XCH 0x%" HWADDR_PRIx
                      " mode %u not modelled\n", r, md);
        return;
    }
    line = g_malloc(w);
    memset(line, PENTAX_W20(r + 0x1C), w);
    for (y = 0; y < PENTAX_W20(r + 0x34); y++) {
        while (ven && !(ven >> (31 - sy % 32) & 1)) {
            sy++;                               /* XMD 1: skip masked lines */
        }
        if (md != 7) {
            PENTAX_RD(PENTAX_W20(r + 0x3C) + sy++ * PENTAX_W20(r + 0x2C),
                      line, w);
        }
        PENTAX_WR(PENTAX_W20(r + 0x40) + y * PENTAX_W20(r + 0x30), line, w);
    }
}

/*
 * Nearest-neighbour resample of one image plane of `bpp`-byte elements
 * (1 = Y, 2 = CbCr pair) from sw x sh (pitch sp) to dw x dh (pitch dp).
 * Shared by the IZA model. ponytail: no filtering, so big downscales
 * alias; upgrade to a box filter if the picture looks too rough.
 */
static void pentax_resample(hwaddr src, uint32_t sp, int sw, int sh,
                            hwaddr dst, uint32_t dp, int dw, int dh, int bpp)
{
    g_autofree uint8_t *in = NULL, *out = NULL;
    int x, y;

    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || sp < (uint32_t)sw * bpp ||
        (uint64_t)sp * sh > 256 * MiB) {
        return;
    }
    in = g_malloc((size_t)sp * sh);
    out = g_malloc((size_t)dw * bpp);
    PENTAX_RD(src, in, (size_t)sp * sh);
    for (y = 0; y < dh; y++) {
        for (x = 0; x < dw; x++) {
            int sx = (int)((int64_t)x * sw / dw);
            int sy = (int)((int64_t)y * sh / dh);

            memcpy(out + x * bpp, in + (size_t)sy * sp + sx * bpp, bpp);
        }
        PENTAX_WR(dst + (hwaddr)y * dp, out, dw * bpp);
    }
}

/*
 * The IZA AFFINE unit on one plane, nearest neighbour: output pixel (x, y)
 * of dw x dh takes source pixel sx = m0 + m2 x + m4 y, sy = m1 + m3 x +
 * m5 y (16.16; m2-m5 are signed 24-bit: KP playback of an Orientation 3
 * JPEG programs 719, 479, 0xFF0000, 0, 0, 0xFF0000, a 180 degree turn)
 * of sw x sh. A CbCr plane (bpp 2) is pairs at half width and
 * 1 / c0 (source) or 1 / c1 (output) of the lines (2 for 4:2:0). So any
 * angle, flip or scale the firmware programs is followed.
 * ponytail: an output pixel whose source is outside the image is black
 * (INF: the hardware's out-of-range fill is not known).
 */
static void pentax_affine(hwaddr src, uint32_t sp, int sw, int sh,
                          hwaddr dst, uint32_t dp, int dw, int dh, int bpp,
                          int c0, int c1, const int32_t *m)
{
    int cw = bpp == 2 ? 2 : 1, x, y;
    g_autofree uint8_t *in = NULL, *out = NULL;

    sh /= c0;
    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 ||
        sp < (uint32_t)sw / cw * bpp || (uint64_t)sp * sh > 256 * MiB) {
        return;
    }
    in = g_malloc((size_t)sp * sh);
    out = g_malloc((size_t)dw * bpp);
    PENTAX_RD(src, in, (size_t)sp * sh);
    for (y = 0; y < dh / c1; y++) {
        for (x = 0; x < dw / cw; x++) {
            int64_t ox = x * cw, oy = y * c1;
            int sx = (m[0] + m[2] * ox + m[4] * oy) >> 16;
            int sy = ((m[1] + m[3] * ox + m[5] * oy) >> 16) / c0;

            if (sx < 0 || sx >= sw || sy < 0 || sy >= sh) {
                memset(out + x * bpp, bpp == 2 ? 0x80 : 0, bpp);
            } else {
                memcpy(out + x * bpp, in + (size_t)sy * sp + sx / cw * bpp,
                       bpp);
            }
        }
        PENTAX_WR(dst + (hwaddr)y * dp, out, dw / cw * bpp);
    }
}

/* ---- LCD output controller 0x200C5000, GIC 0x4C ------------------------
 * LCD_INTE +0x110 / LCD_INTF +0x114 (mask 0x13131, W1C by B FUN_4051229c,
 * ISR FUN_4060e960). The LCD service FUN_405ec11c spins while its frame
 * countdown (+6, decremented by FUN_405eea9c) is non-zero.
 * Bits (B FUN_4066ac50): 16 = VSYNC (frame countdown, flag 1 at +0x9dc);
 * 0/4/5 = DISP_ERROR_MAIN/OSD0/OSD1, 8/12/13 = DISP_AXI_ERROR_MAIN/OSD0/OSD1.
 * ponytail: only VSYNC, at a fixed 60 Hz, LCD channel only (HDMI ch0 at
 * 0x200C1000 has no wired IRQ). Upgrade: real panel timing, HDMI.
 */
#define PENTAX_LCD_HZ 60
static uint32_t pentax_lcd_intf;
static QEMUTimer *pentax_lcd_t;

static void pentax_lcd_update(void)
{
    qemu_set_irq(pentax_irq(0x4C),
                 pentax_lcd_intf & PENTAX_W20(0x200C5110) & 0x13131);
}

static void pentax_lcd_frame(void *opaque)
{
    pentax_lcd_intf |= 0x10000;       /* VSYNC only (bit16, FUN_4066ac50) */
    pentax_lcd_update();
    timer_mod(pentax_lcd_t, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / PENTAX_LCD_HZ);
}

/* ---- LCD scan-out to a QEMU console (720 x 480) -------------------------
 * Display channel n (0 = HDMI, 1 = LCD) at 0x200C0000 + n * 0x4000: main
 * (Vram) +0x0000, output +0x1000, OSD0 +0x2000, OSD1 +0x3000; trigger at
 * +0x100 of each (FUN_4056c388 / FUN_4056d28c write bits[1:0] = 01 to start,
 * FUN_4056c3c8 writes 10 to stop; FUN_4056c364 / FUN_4056d264 test == 3).
 * OSD areas (16): size +0x400+4i (W [15:0], H [29:16]), address +0x440+4i,
 * stride +0x4C0+4i, enable bits +0x540. Pixels are 32 bpp, bytes R,G,B,A
 * (palette pairs 0x40D181B8 / 0x40D18F18). Both OSDs are double buffered
 * (the area address flips every frame), so it is re-read on every update.
 * An OSD is drawn while its trigger reads running (bit 0; OSD0 0x200C6100 is
 * started with the first status-panel frame, lr 0x4066C998).
 * Under the OSDs, the main (Vram) layer 0x200C4200, while its trigger
 * 0x200C4100 reads running: format +0 (4 = NV12, FUN_405ece68), size +4
 * (H << 16 | W), Y +0x10 and CbCr +0x20 (double buffered, FUN_4056c718),
 * pitches +0x40 / +0x50. Both the menu background (a 4:2:0 JPEG decoded
 * semi-planar) and the playback image reach it through a CPU copy
 * (FUN_402ecf34). Colours are BT.601 full range (JFIF, as decoded; the
 * firmware's black is Y 0, CbCr 0x80, FUN_402ecd1c).
 * Highlight alert (the main input unit's level alarm, register names from
 * B's dump FUN_4056BB04; SetLevelAlarm FUN_405EE65C): +0x310 [15:0] the
 * high level (0xFFFF off; the alert on writes 0xFE00 | 0xFF for 8-bit
 * input), +0x318 bit 0 enable, +0x318 [31:16] / +0x31C [15:0] / [31:16]
 * its Y / Cb / Cr << 8 (palette entry 0x15, red), +0x328 [5:0] / [13:8]
 * the display period minus 1 in frames (LCD: 60 / 2 - 1 = 29 each). A
 * main-layer pixel above the level is drawn in that colour while the
 * period's first half runs. ponytail: which field is on and which off is
 * not known (equal here); the low alarm (+0x310 [31:16], +0x320/+0x324)
 * is enabled with the alert (+0x320 reads 0xE1000001) but its level is 0,
 * so no pixel is below it; it is not drawn.
 * ponytail: NV12 only, every area and the main layer are placed at (0,0),
 * and the plane order (osd-top) and the forced-black bit 0x200C5410 bit 0
 * (honor-force) are unverified knobs. Upgrade: area positions.
 */
#define PENTAX_LCD_W 720
#define PENTAX_LCD_H 480
static QemuConsole *pentax_con;
uint8_t pentax_osd_top = 1, pentax_honor_force;

static void pentax_lcd_main(uint32_t *fb, int pitch)
{
    uint32_t sz = PENTAX_W20(0x200C4204);
    int w = MIN(sz & 0xFFFF, PENTAX_LCD_W);
    int h = MIN(sz >> 16 & 0x3FFF, PENTAX_LCD_H);
    uint8_t yl[PENTAX_LCD_W], cl[PENTAX_LCD_W + 1];
    int x, y;

    uint32_t lv = PENTAX_W20(0x200C4310) & 0xFFFF;
    uint32_t hc = PENTAX_W20(0x200C431C), per = PENTAX_W20(0x200C4328);
    int on = (per & 0x3F) + 1, off = (per >> 8 & 0x3F) + 1;
    bool alert = (PENTAX_W20(0x200C4318) & 1) &&
                 muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                          PENTAX_LCD_HZ, NANOSECONDS_PER_SECOND) %
                 (on + off) < on;

    if (!(PENTAX_W20(0x200C4100) & 1) || PENTAX_W20(0x200C4200) != 4) {
        return;
    }
    for (y = 0; y < h; y++) {
        PENTAX_RD(PENTAX_W20(0x200C4210) + y * PENTAX_W20(0x200C4240), yl, w);
        PENTAX_RD(PENTAX_W20(0x200C4220) + y / 2 * PENTAX_W20(0x200C4250), cl,
                  (w + 1) & ~1);
        for (x = 0; x < w; x++) {
            int l = yl[x] << 16, cb = cl[x & ~1] - 128, cr = cl[x | 1] - 128;
            int r, g, b;

            if (alert && (yl[x] << 8 | 0xFF) > lv) {
                l = (PENTAX_W20(0x200C4318) >> 24) << 16;
                cb = (hc >> 8 & 0xFF) - 128;
                cr = (hc >> 24) - 128;
            }
            r = (l + 91881 * cr) >> 16;
            g = (l - 22554 * cb - 46802 * cr) >> 16;
            b = (l + 116130 * cb) >> 16;

            fb[y * pitch + x] = MIN(MAX(r, 0), 255) << 16 |
                                MIN(MAX(g, 0), 255) << 8 | MIN(MAX(b, 0), 255);
        }
    }
}

/*
 * Powered off: the firmware's last act after "Good-bye..." is writing 8 to
 * power block 0xD0004000 (K-1 II FUN at 0x4068938c, KP 0x4054f6e4), again
 * and again; it is never written otherwise. Real hardware loses power
 * there, so the board blanks the LCD and says so (QEMU's 8x16 VGA font, 2x).
 */
static bool pentax_off;

static void pentax_lcd_text(uint32_t *fb, int pitch, int y0, const char *s)
{
    int n = strlen(s), x0 = (PENTAX_LCD_W - n * 16) / 2, i, x, y;

    for (i = 0; i < n; i++) {
        for (y = 0; y < 32; y++) {
            uint8_t bits = vgafont16[(uint8_t)s[i] * 16 + y / 2];

            for (x = 0; x < 16; x++) {
                if (bits & 0x80 >> x / 2) {
                    fb[(y0 + y) * pitch + x0 + i * 16 + x] = 0xC0C0C0;
                }
            }
        }
    }
}

static void pentax_lcd_gfx_update(void *opaque)
{
    DisplaySurface *s = qemu_console_surface(pentax_con);
    uint32_t *fb = surface_data(s);
    int pitch = surface_stride(s) / 4, k, i, x, y, c;
    uint8_t line[PENTAX_LCD_W * 4];

    memset(fb, 0, surface_stride(s) * PENTAX_LCD_H);
    if (pentax_off) {
        pentax_lcd_text(fb, pitch, 200, "Camera off");
        pentax_lcd_text(fb, pitch, 248, "Close the window");
        goto done;
    }
    if (pentax_honor_force && (PENTAX_W20(0x200C5410) & 1)) {
        goto done;
    }
    pentax_lcd_main(fb, pitch);
    for (k = 0; k < 2; k++) {
        hwaddr osd = 0x200C6000 + 0x1000 * (pentax_osd_top ? k : 1 - k);

        for (i = 0; i < 16; i++) {
            uint32_t sz = PENTAX_W20(osd + 0x400 + 4 * i);
            int w = MIN(sz & 0xFFFF, PENTAX_LCD_W);
            int h = MIN((sz >> 16) & 0x3FFF, PENTAX_LCD_H);

            if (!(PENTAX_W20(osd + 0x100) & 1) ||
                !(PENTAX_W20(osd + 0x540) >> i & 1)) {
                continue;
            }
            for (y = 0; y < h; y++) {
                address_space_read(&address_space_memory,
                                   PENTAX_W20(osd + 0x440 + 4 * i) +
                                   y * PENTAX_W20(osd + 0x4C0 + 4 * i),
                                   MEMTXATTRS_UNSPECIFIED, line, w * 4);
                for (x = 0; x < w; x++) {
                    uint8_t *p = line + 4 * x, a = p[3];
                    uint32_t d = fb[y * pitch + x], o = 0;

                    for (c = 0; c < 3; c++) {   /* c = R, G, B */
                        unsigned dc = d >> (16 - 8 * c) & 0xFF;

                        o |= (p[c] * a + dc * (255 - a)) / 255 << (16 - 8 * c);
                    }
                    fb[y * pitch + x] = o;
                }
            }
        }
    }
done:
    dpy_gfx_update_full(pentax_con);
}

static const GraphicHwOps pentax_lcd_gfx_ops = {
    .gfx_update = pentax_lcd_gfx_update,
};

/* ---- IZA "MultipleImageProcess" 0x20080000, GIC 0x56 --------------------
 * B MultipleImageProcessService (FUN_40303714 start, FUN_40303a38 end):
 * IZACTL1 +4 bits[1:0] = 1 starts (FUN_406365e0); the end path waits for
 * +4 bit 2 (idle, FUN_40636618, asserts after 5 s). INTEN0 +0xC / INTIZ0
 * +0x14 (mask 5: bit 0 done, bit 2 AXI error), INTEN1 +0x10 / INTIZ1 +0x18
 * (mask 0x1F1F7F, unit ends), both W1C (ISRs FUN_4060e708 / FUN_4060e754 ->
 * events 0x80000044/45; FUN_40302b54 signals only the bits the waiter
 * asked for in its mask, so raising every enabled done bit is safe).
 * Each unit load first waits for +0x20 bit 0 (table access ready,
 * FUN_40637b5c; override table).
 * Pixel ports at +0x200 + 0x40 * n (read ports set by FUN_402e3a1c, write
 * ports by FUN_402e4e7c): +0 config (bits 8-11 pixel format: 6 = Y only,
 * 4 = CbCr), +0x10 Y pitch, +0x14 CbCr pitch, +0x20 size (H << 16 | W;
 * CbCr pairs for a CbCr port), +0x24 Y, +0x28 CbCr. Images are semi-planar
 * (Y plane + interleaved CbCr plane, as the JPEG codec writes them; the
 * +0x2C "Cr" address is unused). A unit slot at +0x800 + 0x20 * k has its
 * command list address at +0xC while loaded. Playback (mmio log) runs:
 *   affine  slots 5 + 12, port 0 -> port 1, 4:2:2 W x H -> H x W; slot 5
 *           (AFFINE) list word 20 points to a 16.16 matrix: sx = m0 + m2 x
 *           + m4 y, sy = m1 + m3 x + m5 y (Rotate 270 CW file: 719, 0, 0,
 *           1, -1, 0; Rotate 90 CW: 0, 479, 0, -1, 1, 0);
 *   fill    slots 12 + 19, write port 0 (the 736x480 4:2:0 display image);
 *   resize  slots 7 + 29, port 0 -> port 1, a Y-only (port format 6) or a
 *           CbCr (4) pass, or both (0: the capture thumbnail, 736x512 ->
 *           160x104 at y 8 of a 160x120 4:2:2 image, run IZACTL1 0x40005;
 *           format 0 writes Y and CbCr with or without sensor-raw, though
 *           only the sensor-raw encoder reads the result);
 *           slot 29 list words 7/8 = output window x1 << 16 | x0,
 *           y1 << 16 | y0 (a portrait image lands at x 200..519).
 *           A movie's PXTH thumbnail: 1920x1088 format 5 -> 640x360
 *           format 2, then JPEG-encoded as 4:2:0 (JPMODE 2), so formats 2
 *           and 5 hold half as many CbCr lines (INF; the LV Vram, format
 *           2, is written that way too).
 *           ponytail: the source is the whole port-0 size, so the
 *           thumbnail also takes the 16 pad columns and 32 lines below the
 *           720x480 preview (a thin band at its right and bottom; the real
 *           input window is in a register not decoded).
 * ponytail: those three jobs are recognised by which slot lists are
 * loaded and done on the host (pentax_affine, pentax_resample): the
 * AFFINE pass follows the whole matrix (any angle, flip or scale; only
 * +-90 degrees was seen), the fill is black
 * (Y 0, CbCr 0x80 for H/2 rows), CbCr sources are 4:2:2, and the start
 * still completes at once, raising the enabled unit ends 0x1F7F but not
 * bits 16-20 (bit 16 is ring-buffer full: LV printed _RING_BUFFER_FULL).
 * Other jobs only complete. Upgrade: a general
 * affine/scaler model from the unit command lists (CAffineUnit dump
 * FUN_402c9f70).
 */
static uint32_t pentax_iza_int[2];

static void pentax_iza_update(void)
{
    qemu_set_irq(pentax_irq(0x56),
                 (pentax_iza_int[0] & PENTAX_W20(0x2008000C) & 5) |
                 (pentax_iza_int[1] & PENTAX_W20(0x20080010) & 0x1F1F7F));
}

/*
 * Movie LV (FACT, KP and K-1 II mmio logs and list dumps): the IZA job
 * runs without bit 15 (0x40005) but is the same AFFINE pass (slot 5) from
 * a B2Y YW0 ring bank (0x20061240-0x2006124C; LV always reads bank 0, movie
 * others, INF the bank B2Y last wrote) to the Vram, so it is the sensor's
 * frame too. The B2Y window is the 16:9 band (K-1 II 2444 x 1374, KP
 * 2000 x 1126), the output 684 x 384 (pentax_lv_picture). While a movie
 * records, a resize (slots 7 + 29) from a YW0 bank also makes each H.264
 * input frame (port 1 1920 x 1088 4:2:0 into the codec's input banks,
 * K-1 II mmio log), so it is the sensor's frame as well.
 */
static bool pentax_iza_from_yw0(void)
{
    bool job = PENTAX_IZA(0x80C + 0x20 * 5) || PENTAX_IZA(0x80C + 0x20 * 7);
    int i;

    for (i = 0; job && i < 4; i++) {
        if (PENTAX_IZA(0x224) &&
            PENTAX_IZA(0x224) == PENTAX_W20(0x20061240 + 4 * i)) {
            return true;
        }
    }
    return false;
}

/*
 * A read port's CbCr lines per source line: formats 2 and 5 are 4:2:0
 * (INF). So is a 4:2:0 JPEG the codec decoded (a movie's PXTH thumbnail,
 * 640 x 360 JPMODE 0x3A): playback's CbCr resize reads it through a
 * format 4 port of 360 lines, the same port config as a still's 4:2:2
 * (FACT, KP mmio log), yet its buffer holds only 184 lines (Cr at Cb +
 * 320 x 184). ponytail: matched by the decode's CbCr address; the bit
 * the hardware takes it from is not known.
 */
static int pentax_iza_csub(int f, hwaddr cbcr)
{
    return f == 2 || f == 5 || (pentax_jpg_c420 && cbcr == pentax_jpg_c420)
           ? 2 : 1;
}

static void pentax_iza_run(void)
{
    uint32_t s0 = PENTAX_IZA(0x220), s1 = PENTAX_IZA(0x260), t[21];
    int w0 = s0 & 0xFFFF, h0 = s0 >> 16, w1 = s1 & 0xFFFF, h1 = s1 >> 16, y;

    if (PENTAX_IZA(0x80C + 0x20 * 19)) {                      /* fill */
        g_autofree uint8_t *line = g_malloc(w0 + 1);

        for (y = 0; y < h0 + h0 / 2; y++) {
            memset(line, y < h0 ? 0 : 0x80, w0);
            PENTAX_WR(y < h0 ? PENTAX_IZA(0x224) + y * PENTAX_IZA(0x210)
                           : PENTAX_IZA(0x228) + (y - h0) * PENTAX_IZA(0x214),
                    line, w0);
        }
    } else if (PENTAX_IZA(0x80C + 0x20 * 5)) {                /* affine */
        /* AFFINE command list word 20 -> matrix: sx = m0 + m2 x + m4 y ... */
        int f = PENTAX_IZA(0x200) >> 8 & 0xF, f1 = PENTAX_IZA(0x240) >> 8 & 0xF;
        int32_t m[6];
        int i;

        PENTAX_RD(PENTAX_IZA(0x80C + 0x20 * 5), t, sizeof(t));
        if (!t[20]) {
            return;
        }
        PENTAX_RD(le32_to_cpu(t[20]), m, sizeof(m));
        for (i = 0; i < 6; i++) {           /* m2-m5: 24-bit, see above */
            m[i] = i < 2 ? (int32_t)le32_to_cpu(m[i])
                         : sextract32(le32_to_cpu(m[i]), 0, 24);
        }
        pentax_affine(PENTAX_IZA(0x224), PENTAX_IZA(0x210), w0, h0,
                      PENTAX_IZA(0x264), PENTAX_IZA(0x250), w1, h1, 1, 1, 1,
                      m);
        pentax_affine(PENTAX_IZA(0x228), PENTAX_IZA(0x214), w0, h0,
                      PENTAX_IZA(0x268), PENTAX_IZA(0x254), w1, h1, 2,
                      pentax_iza_csub(f, PENTAX_IZA(0x228)),
                      f1 == 2 || f1 == 5 ? 2 : 1, m);
    } else if (PENTAX_IZA(0x80C + 0x20 * 7)) {                /* resize */
        /* scaler command list: 0x110A0020, x1 << 16 | x0, y1 << 16 | y0 */
        PENTAX_RD(PENTAX_IZA(0x80C + 0x20 * 29), t, sizeof(t));
        if (le32_to_cpu(t[6]) != 0x110A0020) {
            t[7] = t[8] = 0;
        }
        int f = PENTAX_IZA(0x200) >> 8 & 0xF, x0 = le32_to_cpu(t[7]) & 0xFFFF;
        int y0 = le32_to_cpu(t[8]) & 0xFFFF, f1 = PENTAX_IZA(0x240) >> 8 & 0xF;
        /* formats 2 and 5 are 4:2:0: half the CbCr lines (INF) */
        int c0 = pentax_iza_csub(f, PENTAX_IZA(0x228));
        int c1 = f1 == 2 || f1 == 5 ? 2 : 1;

        if (f != 4) {                           /* Y, or both */
            pentax_resample(PENTAX_IZA(0x224), PENTAX_IZA(0x210), w0, h0,
                            PENTAX_IZA(0x264) + y0 * PENTAX_IZA(0x250) + x0,
                            PENTAX_IZA(0x250), w1, h1, 1);
        }
        if (f != 6) {   /* CbCr; only a CbCr-only port counts pairs */
            pentax_resample(PENTAX_IZA(0x228), PENTAX_IZA(0x214), w0 / 2,
                            h0 / c0, PENTAX_IZA(0x268) + y0 / c1 *
                            PENTAX_IZA(0x254) + (f == 4 ? x0 * 2 : x0 & ~1),
                            PENTAX_IZA(0x254), f == 4 ? w1 : w1 / 2, h1 / c1,
                            2);
        }
    } else if (PENTAX_IZA(0xA0C) &&
               (PENTAX_IZA(0x240) >> 8 & 0xF) == 1) {   /* Csc0 -> RGB */
        /*
         * Playback's RGB histogram (FUN_402af6b0, msg 0x708001): 1DLoader0
         * + Store2 + Csc0 (slot 0x20080A00, list at +0xC), port 0 YCbCr
         * (format 0, 4:2:2) -> port 1 format 1, 3 bytes a pixel; XCH mode 3
         * then bins bytes 0/1/2 (masks 0x90/0x48/0x24000000), which the GUI
         * draws as R, G, B. The firmware's matrix (0x40AE84A4, 4.12, rows
         * G, B, R) is JFIF full range.
         */
        int c0 = (PENTAX_IZA(0x200) >> 8 & 0xF) == 2 ||
                 (PENTAX_IZA(0x200) >> 8 & 0xF) == 5 ? 2 : 1;
        g_autofree uint8_t *yr = g_malloc(w1 + 2), *cr = g_malloc(w1 + 2);
        g_autofree uint8_t *out = g_malloc(w1 * 3 + 1);
        int x;

        for (y = 0; w1 <= 8192 && y < h1; y++) {
            PENTAX_RD(PENTAX_IZA(0x224) + y * PENTAX_IZA(0x210), yr, w1);
            PENTAX_RD(PENTAX_IZA(0x228) + y / c0 * PENTAX_IZA(0x214), cr,
                      w1 & ~1);
            for (x = 0; x < w1; x++) {
                int l = yr[x] << 12, cb = cr[x & ~1] - 128;
                int cv = cr[x | 1] - 128;

                out[3 * x] = MIN(MAX((l + 5743 * cv + 2048) >> 12, 0), 255);
                out[3 * x + 1] = MIN(MAX((l - 1410 * cb - 2925 * cv + 2048)
                                         >> 12, 0), 255);
                out[3 * x + 2] = MIN(MAX((l + 7258 * cb + 2048) >> 12, 0),
                                     255);
            }
            PENTAX_WR(PENTAX_IZA(0x264) + y * PENTAX_IZA(0x250), out, w1 * 3);
        }
    }
}

/*
 * IZA Monitor unit (slot 9, list at +0x92C; MonitorUnitService
 * FUN_40307e80): histograms A/B/C, 256 x u32 at 0x24110000 + 0x400 k
 * (the MPI histogram RAM), enabled by bits 0/4/8 of list word 1. The LV
 * job loads it only with Histogram Display on, and the CPU copies A after
 * the job (FUN_402e17a8, 0x402E1F18) for the LV histogram (FACT, hist/:
 * planted bins were drawn).
 * ponytail: every enabled histogram counts every Y byte of write port 1
 * (the LV Vram); the select, tap and shift fields (list words 2-4) are
 * ignored: only the LV job's (select 0, Store2) was seen.
 */
static void pentax_iza_monitor(void)
{
    uint32_t l[2], sz = PENTAX_IZA(0x260), w = sz & 0xFFFF;
    uint32_t h = sz >> 16 & 0x3FFF;
    uint32_t bins[256] = { 0 }, en, x, y;
    g_autofree uint8_t *row = NULL;

    if (!PENTAX_IZA(0x92C) || w > 8192) {
        return;
    }
    PENTAX_RD(PENTAX_IZA(0x92C), l, sizeof(l));
    en = le32_to_cpu(l[1]) & 0x111;
    row = g_malloc(w + 1);
    for (y = 0; en && y < h; y++) {
        PENTAX_RD(PENTAX_IZA(0x264) + (hwaddr)y * PENTAX_IZA(0x250), row, w);
        for (x = 0; x < w; x++) {
            bins[row[x]]++;
        }
    }
    for (y = 0; y < 3; y++) {
        for (x = 0; en >> 4 * y & 1 && x < 256; x++) {
            stl_le_p(pentax_w20 + 0x4110000 + 0x400 * y + 4 * x, bins[x]);
        }
    }
}

/* LV frame end (sensor.c): the IZA LV job's unit ends, if it runs. */
void pentax_iza_lv_frame(void)
{
    if (PENTAX_IZA(4) & 1) {
        pentax_iza_int[1] |= PENTAX_IZA(0x10) & 0x44;
        pentax_iza_int[0] |= 1;
        pentax_iza_update();
    }
}

/* Register-file window hooks (machine.c). */
uint32_t pentax_display_rd(hwaddr pa, uint32_t val)
{
    if (pa == 0x200D0008) {
        val = pentax_xch_icf;
    }
    if (pa == 0x200C5114) {
        val = pentax_lcd_intf;
    }
    if (pa == 0x20080004) {
        val |= 4;                               /* IZA idle */
    } else if (pa == 0x20080014 || pa == 0x20080018) {
        val = pentax_iza_int[pa == 0x20080018];
    }
    return val;
}

void pentax_display_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val)
{
    if (pa == 0xD0004000 && val == 8 && !pentax_off) {
        pentax_off = true;
        info_report("pentax: camera powered off; close the window to quit");
    }
    if (pa == 0x200D0004 || pa == 0x200D0008 ||
        ((pa == 0x200D000C || pa == 0x200D0050) && (val & 1))) {
        if (pa == 0x200D0008) {
            pentax_xch_icf &= ~val;
        } else if (pa != 0x200D0004) {
            pentax_xch_run(pa - 0xC);
            pentax_xch_icf |= pa == 0x200D000C ? 0x01 : 0x10;
        }
        pentax_xch_update();
    }
    if (pa >= 0x200C0000 && pa < 0x200C8000 && (pa & 0xFFF) == 0x100 &&
        (val & 3) && (val & 3) != 3) {
        /* display trigger: start (01) reads back running (11), stop (10) 00 */
        stl_le_p(w->mem + addr, (val & ~3) | ((val & 3) == 1 ? 3 : 0));
    }
    if (pa == 0x200C5110 || pa == 0x200C5114) {
        if (pa == 0x200C5114) {
            pentax_lcd_intf &= ~val;
        }
        if (!pentax_lcd_t) {
            pentax_lcd_t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_lcd_frame,
                                        NULL);
            pentax_lcd_frame(NULL);
        }
        pentax_lcd_update();
    }
    if (pa >= 0x20080004 && pa <= 0x20080018 && pa != 0x20080008) {
        if (pa == 0x20080014 || pa == 0x20080018) {
            pentax_iza_int[pa == 0x20080018] &= ~val;
        } else if (pa == 0x20080004 && (val & 3) == 1) {
            if (val & 0x8000 || pentax_iza_from_yw0()) {
                pentax_lv_picture();        /* LV job: the sensor's frame */
            } else {
                pentax_iza_run();
            }
            pentax_iza_monitor();
            pentax_iza_int[0] |= 1;
            pentax_iza_int[1] |= PENTAX_W20(0x20080010) & 0x1F7F;
        }
        pentax_iza_update();
    }
}

void pentax_display_init(void)
{
    pentax_con = graphic_console_init(NULL, 0, &pentax_lcd_gfx_ops, NULL);
    qemu_console_resize(pentax_con, PENTAX_LCD_W, PENTAX_LCD_H);
}
