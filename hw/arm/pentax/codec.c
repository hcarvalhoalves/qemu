/*
 * PENTAX core: RAW codec and JPEG codec.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "system/cpu-timers.h"
#include "pentax.h"

/* ---- RAW codec 0x200E0000, GIC 0x54 -------------------------------------
 * RCTL1 +4 bits[1:0] = 1 starts (FUN_402853a4), bits[9:8] mode (2 = 8-bit),
 * bit 10 = decode; RINTF +0xC W1C, RINTE +0x40, mask 0x31, bit0 = done
 * (FUN_402ffb78), COND +8 & 7 = 0 normal (FUN_402854fc). MSA +0x50, MDA
 * +0x54, DSIZE +0x4C (8-bit mode byte count), DEFINIT +0x58, CODE0-E +0x80
 * (12-bit codes << 4), LEN0-E +0xA0 (FUN_402ffc1c, FUN_4030014c).
 * IconDecoder (FUN_409b93c4) waits on it with no timeout.
 * 8-bit decode (pinned offline on all 1368 A:/Icon/Icon.bin entries, see
 * qemu/rawdec_check.py): MSB-first bits; code i = diff category i (JPEG
 * style: i raw bits, top bit 0 = negative); predictor = previous output
 * byte across lines, seeded with DEFINIT. ponytail: 8-bit decode only; the
 * 12/14-bit RAW decode just completes, CCNT = DSIZE. Upgrade when playback
 * of a PEF needs it.
 * RCTL1 bit 0 is self-clearing: the firmware only ever sets it
 * (FUN_402853a4(1) at 0x40300048; its stop call at 0x40300080 is dead, as
 * FUN_402853c0 returns 0) and every other field setter is a read-modify-
 * write of +4, so without the clear each of them restarted the codec.
 * Encode (bit 10 = 0; the PEF capture writes 0x241, 0x41, 0x01, MMIO log):
 * HSIZE +0x44 x VSIZE +0x48 u16 samples, contiguous at MSA (the readout
 * buffer), Huffman-DPCM to MDA, byte count in CCNT +0x60 (bits [28:0],
 * FUN_40285bd0 via FUN_403000ac), budget CLMT +0x5C. Category codes as in
 * decode; predictor = the same-colour sample two columns left, columns
 * 0/1 the one two rows up, seeded with DEFINIT (dcraw pentax_load_raw;
 * the PEF MakerNote 0x220 table the firmware writes = CODE/LEN). Runs only
 * with sensor-raw and only on the frame pentax_sraw_readout copied (MSA and
 * HSIZE x VSIZE checked): otherwise the buffer holds no picture and the
 * encode just completes as before (CCNT = the decode count +0x4C). RCTL1
 * bits 7 and 6 (set by FUN_40285454 from cfg+0x1C and FUN_40285428 from
 * cfg+0x1F) are 1 in the DNG encode (0xC1, DEFINIT 0x2000) and 0 in the
 * PEF one: the firmware puts its own SOF3
 * header (P 14, 3696 x 4950, 2 components, predictor 1) before the stream
 * and EOI after it, so that mode is lossless-JPEG: columns 0/1 predicted
 * from the row above, 0xFF stuffed with 0x00, the last byte padded with
 * 1s. ponytail: the two bits are taken as one switch (only these two
 * values seen).
 * ponytail: no overflow status (the stream is cut at CLMT); the firmware's
 * "TRY AGAIN by flat Huffman table" retry is never asked for.
 */
static uint32_t pentax_raw_intf;

static void pentax_raw_update(void)
{
    qemu_set_irq(pentax_irq(0x54),
                 pentax_raw_intf & PENTAX_W20(0x200E0040) & 0x31);
}

static void pentax_raw_decode8(void)
{
    uint32_t n = PENTAX_W20(0x200E004C), cap = n * 4 + 16, bit = 0, i, k;
    uint8_t *in = g_malloc(cap), *out = g_malloc0(n);
    uint8_t pred = PENTAX_W20(0x200E0058);

    address_space_read(&address_space_memory, PENTAX_W20(0x200E0050),
                       MEMTXATTRS_UNSPECIFIED, in, cap);
    for (i = 0; i < n && bit + 32 < cap * 8; i++) {
        uint32_t w = (uint32_t)ldl_be_p(in + bit / 8) << (bit & 7) >> 16;
        int c, len = 0, d;

        for (c = 0; c < 15; c++) {
            uint32_t r = PENTAX_W20(0x200E0080 + c / 2 * 4) >> (c & 1) * 16;

            len = PENTAX_W20(0x200E00A0 + c / 2 * 4) >> (c & 1) * 16 & 0xF;
            if (len && (w >> (16 - len)) == (r & 0xFFF0) >> (16 - len)) {
                break;
            }
        }
        if (c == 15) {
            qemu_log_mask(LOG_GUEST_ERROR, "k1ii: rawcodec bad code at %u\n",
                          i);
            break;
        }
        bit += len;
        for (d = 0, k = 0; k < c; k++, bit++) {
            d = d << 1 | (in[bit / 8] >> (7 - (bit & 7)) & 1);
        }
        if (c && d < 1 << (c - 1)) {
            d -= (1 << c) - 1;
        }
        out[i] = pred += d;
    }
    address_space_write(&address_space_memory, PENTAX_W20(0x200E0054),
                        MEMTXATTRS_UNSPECIFIED, out, n);
    g_free(in);
    g_free(out);
}

/*
 * Only the frame the board copied is encoded: MSA must be that readout's
 * buffer and HSIZE x VSIZE its size (that also bounds the host buffers,
 * which are sized from guest registers). Anything else just completes, as
 * without sensor-raw.
 */
static void pentax_raw_encode(bool lj)
{
    uint32_t w = PENTAX_W20(0x200E0044), h = PENTAX_W20(0x200E0048), x, y;
    uint32_t cap = MIN(PENTAX_W20(0x200E005C), pentax_sraw_len * 2), o = 0;
    uint16_t vp[2][2], hp[2];
    uint64_t acc = 0;
    int nb = 0;
    g_autofree uint8_t *in = NULL, *out = NULL;

    if (PENTAX_W20(0x200E0050) != pentax_sraw_at ||
        (uint64_t)w * h * 2 != pentax_sraw_len) {
        qemu_log("pentax: sensor-raw: encode %ux%u at 0x%08x is not the "
                 "copied frame, not encoded\n", w, h, PENTAX_W20(0x200E0050));
        return;
    }
    in = g_malloc(pentax_sraw_len);
    out = g_malloc((size_t)cap + 16);
    /* ponytail: 14-bit samples and DEFINIT (clamped), so |d| < 2^14, c <= 14 */
    vp[0][0] = vp[0][1] = vp[1][0] = vp[1][1] =
        MIN(PENTAX_W20(0x200E0058), 0x3FFF);
    PENTAX_RD(pentax_sraw_at, in, pentax_sraw_len);
    for (y = 0; y < h; y++) {
        for (x = 0; x < w && o < cap; x++) {
            int v = MIN(lduw_le_p(in + ((size_t)y * w + x) * 2), 0x3FFF);
            int d = v - (x < 2 ? vp[lj ? 0 : y & 1][x] : hp[x & 1]);
            int c = d ? 32 - clz32(abs(d)) : 0;
            uint32_t len = PENTAX_W20(0x200E00A0 + c / 2 * 4) >>
                           (c & 1) * 16 & 0xF;
            uint32_t code = (PENTAX_W20(0x200E0080 + c / 2 * 4) >>
                             (c & 1) * 16 & 0xFFFF) >> (16 - len);

            if (x < 2) {
                vp[lj ? 0 : y & 1][x] = v;
            }
            hp[x & 1] = v;
            acc = acc << len | code;
            acc = acc << c | ((d < 0 ? d - 1 : d) & ((1u << c) - 1));
            for (nb += len + c; nb >= 8 && o < cap; nb -= 8) {
                out[o++] = acc >> (nb - 8);
                if (lj && out[o - 1] == 0xFF) {
                    out[o++] = 0;                       /* JPEG stuffing */
                }
            }
        }
    }
    if (nb && o < cap) {
        out[o++] = acc << (8 - nb) | (lj ? 0xFF >> nb : 0);
        if (lj && out[o - 1] == 0xFF) {
            out[o++] = 0;
        }
    }
    o = MIN(o, cap);                    /* a stuffing 0x00 may overshoot */
    PENTAX_WR(PENTAX_W20(0x200E0054), out, o);
    stl_le_p(pentax_w20 + 0xE0060, o);                            /* CCNT */
}

/* ---- JPEG codec 0x24138000, GIC 0x44 ------------------------------------
 * CJpegCodecDriver (dump FUN_40301540): JPMODE +0 [2:0] format (0 4:4:4,
 * 1 4:2:2, 2 4:2:0, FUN_4028032c) bit 3 = decode; JPCMD +4 bit 0 starts
 * (FUN_402803f4); height +0x18 / width +0x1C (FUN_402805a8); JPINTSET +0x28;
 * JPINTSTA +0x2C, cleared by writing 0 (FUN_40511c94 writes ~status); JCODA
 * +0x440 = stream address. ISR FUN_4060ede4: event 0x8000002F when JPINTSTA
 * & ((JPINTSET & 0x31F) | 0xC0000400). Service FUN_403006e4: bit 3 ends
 * AnalyzeMarker (FUN_40300fc8, enables bit 3; reply 0xE00005 with size and
 * format, which DecodeProcess FUN_40301334 then requires to match), bit 31
 * ends decode/encode (0xE00003/0xE00001). AnalyzeMarker arms a 1 s alarm
 * after the start, so completion is deferred (JpegCodecService.cpp:201).
 * A decode (JPMODE bit 3) writes semi-planar YCbCr: Y to JIMGAY +0x430
 * (pitch JIMGYGH +0x410), interleaved Cb,Cr pairs to JIMGACB +0x434 (pitch
 * JIMGCGH +0x414; one row per line for 4:2:2, every other line for 4:2:0;
 * JIMGACR +0x438 is 0 for the menu and unused), size JIMGSH +0x418 x
 * JIMGSV +0x41C; the stream is at most +0x458 x 512 bytes (FUN_403011c0).
 * An encode (JPMODE bit 3 clear; it runs with JPINTSET 0x30F, so bit 3 of
 * JPINTSET does not mean AnalyzeMarker there) writes a full JFIF of JIMGSH
 * x JIMGSV to JCODA, sampled per JPMODE[2:0], with the quantization
 * tables the firmware wrote (luma +0x100, chroma +0x140, 64 bytes each in
 * natural order, most significant byte of each word first; std tables
 * scaled), and its length to JPBYTCNT +0x20 (FUN_402805c8; 0 makes
 * JpegPipe retry). Each picture is encoded three times: two rate passes
 * (table scale 2 and 255) with JCODSV +0x458 = 0, which only count (a
 * 704x480 pass gives 178 KB, more than the preview buffer below the main
 * stream), then the final one into at most JCODSV x 512 bytes. JPBYTCNT
 * stays the full length even when that is cut: JpegPipe compares it with
 * its target and re-encodes with a lower Q ("Jpeg Encode Retry", seen for
 * busy 160x120 thumbnails); reporting the cut length made it keep a
 * truncated 8 KB thumbnail. The virtual clock is stopped while
 * libjpeg runs (a 7360x4912 pass takes 0.1-0.2 s of host time with the BQL
 * held), so the codec's guest-visible latency is only its timer.
 * ponytail: the decode runs on the host with libjpeg (no fancy
 * upsampling, so each pair is the JPEG's own chroma sample); no
 * decode-time scaling or banding (playback asks for full size).
 * Once a sensor-raw frame is in the guest (pentax_sraw_at), the encoder
 * compresses its input planes: Y at JIMGAY +0x430 (pitch +0x410), Cb,Cr
 * pairs at JIMGACB +0x434 (pitch +0x414, every other line for 4:2:0),
 * which the board's B2Y development (pentax_develop) and the XCH/IZA copies
 * of it filled: main = YW0, preview = the XCH copy of YW1, thumbnail =
 * the IZA resize of that copy. ponytail: a 4:4:4 (JPMODE 0) input is read
 * as 4:2:2 (no still uses it).
 * Without one, the encoder ignores its input planes and compresses the
 * sensor scene at the still's exposure (pentax_scene_still_row) at the
 * asked size; no Custom Image, WB or crop. It then writes that scene into
 * its input planes (pitch +0x410/+0x414, 4:2:x per JPMODE), standing in
 * for the development: the capture review (mode 4) shows the 720x480
 * preview the encoder read (0xB7475800 here, its XCH 6 copy of B2Y YW1),
 * via XCH 6/1 to 4:2:0 and a CPU copy to the Vram.
 * Without libjpeg the codec only completes.
 */
static uint32_t pentax_jpg_sta;
static QEMUTimer *pentax_jpg_t;

static void pentax_jpg_update(void)
{
    qemu_set_irq(pentax_irq(0x44), pentax_jpg_sta &
                 ((PENTAX_W20(0x24138028) & 0x31F) | 0xC0000400));
}

#ifdef CONFIG_VNC_JPEG
void pentax_jpg_error(j_common_ptr c)
{
    siglongjmp(((PentaxJerr *)c->err)->jb, 1);
}

static void pentax_jpg_decode(void)
{
    uint32_t len = MIN((uint64_t)PENTAX_W20(0x24138458) * 512, 64 * MiB);
    uint32_t w = MIN(PENTAX_W20(0x24138418), 16384), h = PENTAX_W20(0x2413841C);
    hwaddr ya = PENTAX_W20(0x24138430), ca = PENTAX_W20(0x24138434);
    uint32_t yp = PENTAX_W20(0x24138410), cp = PENTAX_W20(0x24138414), x, y;
    bool c420 = (PENTAX_W20(0x24138000) & 7) == 2;
    g_autofree uint8_t *in = g_malloc(len), *yl = g_malloc(w + 1);
    g_autofree uint8_t *cl = g_malloc(w + 1);
    struct jpeg_decompress_struct d;
    PentaxJerr e;
    JSAMPARRAY row;

    PENTAX_RD(PENTAX_W20(0x24138440), in, len);
    d.err = jpeg_std_error(&e.pub);
    e.pub.error_exit = pentax_jpg_error;
    jpeg_create_decompress(&d);
    if (sigsetjmp(e.jb, 0)) {
        qemu_log_mask(LOG_GUEST_ERROR, "k1ii: JPEG decode failed\n");
        jpeg_destroy_decompress(&d);
        return;
    }
    jpeg_mem_src(&d, in, len);
    jpeg_read_header(&d, TRUE);
    d.out_color_space = JCS_YCbCr;
    d.do_fancy_upsampling = FALSE;
    jpeg_start_decompress(&d);
    row = d.mem->alloc_sarray((j_common_ptr)&d, JPOOL_IMAGE,
                              d.output_width * 3, 1);
    while (d.output_scanline < d.output_height) {
        y = d.output_scanline;
        jpeg_read_scanlines(&d, row, 1);
        for (x = 0; x < w && x < d.output_width; x++) {
            yl[x] = row[0][3 * x];
            cl[x] = row[0][3 * (x & ~1) + 1 + (x & 1)];  /* Cb, Cr */
        }
        if (y < h) {
            PENTAX_WR(ya + y * yp, yl, x);
            if (!c420 || !(y & 1)) {
                PENTAX_WR(ca + (c420 ? y / 2 : y) * cp, cl, x & ~1);
            }
        }
    }
    jpeg_finish_decompress(&d);
    jpeg_destroy_decompress(&d);
}

static void pentax_jpg_encode(void)
{
    uint32_t w = MIN(PENTAX_W20(0x24138418), 16384);
    uint32_t h = MIN(PENTAX_W20(0x2413841C), 16384);
    uint32_t m = PENTAX_W20(0x24138000) & 7;
    uint32_t ew = PENTAX_W20(0x2413801C), eh = PENTAX_W20(0x24138018);
    g_autofree uint8_t *row = g_malloc(w * 3 + 3), *yl = g_malloc(w + 1);
    g_autofree uint8_t *cl = g_malloc(w + 1);
    JSAMPROW rp = row;
    struct jpeg_compress_struct c;
    struct jpeg_error_mgr je;
    unsigned char *out = NULL;
    unsigned long n = 0;
    unsigned int q[2][64], i, y;

    if (!w || !h) {
        return;
    }
    /*
     * Output size +0x1C x +0x18: the rate passes of a large picture ask
     * for 1/8 and 1/4 of the input; honoured only where the body says so
     * (PentaxBody.jpeg_rate_size, why: kp.c, k1ii.c). The guest's planes
     * are then sampled nearest neighbour.
     */
    if (!pentax_body->jpeg_rate_size || !ew || !eh || ew > w || eh > h) {
        ew = w;
        eh = h;
    }
    c.err = jpeg_std_error(&je);    /* sizes are clamped: cannot fail */
    jpeg_create_compress(&c);
    jpeg_mem_dest(&c, &out, &n);
    c.image_width = ew;
    c.image_height = eh;
    c.input_components = 3;
    c.in_color_space = JCS_YCbCr;
    jpeg_set_defaults(&c);
    for (i = 0; i < 128; i++) {     /* quant tables, MSB first */
        q[i / 64][i % 64] = PENTAX_W20(0x24138100 + (i & ~3)) >>
                            (24 - 8 * (i & 3)) & 0xFF;
    }
    jpeg_add_quant_table(&c, 0, q[0], 100, TRUE);
    jpeg_add_quant_table(&c, 1, q[1], 100, TRUE);
    c.comp_info[0].h_samp_factor = m ? 2 : 1;       /* 4:4:4 / 4:2:x */
    c.comp_info[0].v_samp_factor = m == 2 ? 2 : 1;  /* 4:2:0 */
    jpeg_start_compress(&c, TRUE);
    while (c.next_scanline < eh) {
        y = c.next_scanline;
        if (pentax_sraw_at) {                 /* the guest's planes */
            uint32_t sy = (uint64_t)y * h / eh;

            PENTAX_RD(PENTAX_W20(0x24138430) +
                      (hwaddr)sy * PENTAX_W20(0x24138410), yl, w);
            PENTAX_RD(PENTAX_W20(0x24138434) + (hwaddr)(m == 2 ? sy / 2 : sy) *
                      PENTAX_W20(0x24138414), cl, w & ~1);
            for (i = 0; i < ew; i++) {
                uint32_t sx = (uint64_t)i * w / ew;

                row[3 * i] = yl[sx];
                row[3 * i + 1] = cl[sx & ~1];
                row[3 * i + 2] = cl[sx | 1];
            }
        } else {
            pentax_scene_still_row(y, ew, eh, row);
        }
        jpeg_write_scanlines(&c, &rp, 1);
    }
    jpeg_finish_compress(&c);
    jpeg_destroy_compress(&c);
    if (!pentax_sraw_at) {
        pentax_put_scene(PENTAX_W20(0x24138430), PENTAX_W20(0x24138410),
                         PENTAX_W20(0x24138434), PENTAX_W20(0x24138414), w, h,
                         m == 2, pentax_scene_still_row);
    }
    /* JCODSV 0: count only */
    PENTAX_WR(PENTAX_W20(0x24138440), out,
              MIN(n, (uint64_t)PENTAX_W20(0x24138458) * 512));
    stl_le_p(pentax_w20 + 0x4138020, n);
    free(out);
}
#else
static void pentax_jpg_decode(void)
{
}

static void pentax_jpg_encode(void)
{
}
#endif

static void pentax_jpg_done(void *opaque)
{
    hwaddr a = PENTAX_W20(0x24138440) & ~7;
    uint8_t s[10];
    int i, w = 720, h = 480, f = 2;

    if (!(PENTAX_W20(0x24138000) & 8) || !(PENTAX_W20(0x24138028) & 8)) {
        cpu_disable_ticks();    /* host codec time is not guest time */
        if (PENTAX_W20(0x24138000) & 8) {
            pentax_jpg_decode();
        } else {
            pentax_jpg_encode();
        }
        cpu_enable_ticks();
        pentax_jpg_sta |= 0x80000000;
        pentax_jpg_update();
        return;
    }
    /* walk the marker segments from SOI to the first SOF0-3 */
    for (a += 2, i = 0; i < 64; i++, a += 2 + (s[2] << 8 | s[3])) {
        address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                           s, sizeof(s));
        if (s[0] != 0xFF) {
            break;
        }
        if (s[1] >= 0xC0 && s[1] <= 0xC3) {
            h = s[5] << 8 | s[6];
            w = s[7] << 8 | s[8];
            address_space_read(&address_space_memory, a + 11,
                               MEMTXATTRS_UNSPECIFIED, s, 1);
            f = s[0] == 0x11 ? 0 : s[0] == 0x21 ? 1 : s[0] == 0x22 ? 2 : 3;
            break;
        }
    }
    stl_le_p(pentax_w20 + 0x4138018, h);
    stl_le_p(pentax_w20 + 0x413801C, w);
    stl_le_p(pentax_w20 + 0x4138000, (PENTAX_W20(0x24138000) & ~7) | f);
    pentax_jpg_sta |= 8;
    pentax_jpg_update();
}

/* Register-file window hooks (machine.c). */
uint32_t pentax_codec_rd(hwaddr pa, uint32_t val)
{
    if (pa == 0x200E000C) {
        val = pentax_raw_intf;
    }
    if (pa == 0x2413802C) {
        val = pentax_jpg_sta;
    }
    return val;
}

void pentax_codec_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val)
{
    if (pa == 0x200E0004 || pa == 0x200E000C || pa == 0x200E0040) {
        if (pa == 0x200E000C) {
            pentax_raw_intf &= ~val;
        } else if (pa == 0x200E0004 && (val & 3) == 1) {
            stl_le_p(pentax_w20 + 0xE0060, PENTAX_W20(0x200E004C)); /* CCNT */
            if ((val & 0x700) == 0x600) {
                pentax_raw_decode8();
            } else if (!(val & 0x400) && pentax_sraw) {
                cpu_disable_ticks();    /* host codec time is not guest time */
                pentax_raw_encode(val & 0xC0);
                cpu_enable_ticks();
            }
            stl_le_p(pentax_w20 + 0xE0004, val & ~3);   /* start self-clears */
            pentax_raw_intf |= 1;
        }
        pentax_raw_update();
    }
    if (pa == 0x2413802C || pa == 0x24138028) {
        if (pa == 0x2413802C) {
            pentax_jpg_sta &= val;
        }
        pentax_jpg_update();
    } else if (pa == 0x24138004) {
        stl_le_p(w->mem + addr, val & 0x7FFFFFFE); /* start/reset self-clear */
    }
    if (pa == 0x24138004 && (val & 0x80000001) == 1) {
        if (!pentax_jpg_t) {
            pentax_jpg_t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_jpg_done,
                                        NULL);
        }
        /* ponytail: 2 ms per operation, after the firmware arms its alarm */
        timer_mod(pentax_jpg_t, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  2 * SCALE_MS);
    }
}
