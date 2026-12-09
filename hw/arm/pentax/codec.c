/*
 * PENTAX core: RAW codec, JPEG codec and H.264 codec.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qemu/host-utils.h"
#include "qemu/units.h"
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
 * on the frame pentax_sraw_readout copied (MSA and HSIZE x VSIZE checked):
 * otherwise the encode just completes (CCNT = the decode count +0x4C). RCTL1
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
 * Only a frame the board copied is encoded: MSA must be one of the last
 * readouts' buffers (pentax_sraw_frames: Pixel Shift's four) and HSIZE x
 * VSIZE its size (that also bounds the host buffers, which are sized from
 * guest registers). Anything else just completes, as without sensor-raw.
 */
static void pentax_raw_encode(bool lj)
{
    uint32_t w = PENTAX_W20(0x200E0044), h = PENTAX_W20(0x200E0048), x, y;
    uint32_t cap = MIN(PENTAX_W20(0x200E005C), pentax_sraw_len * 2), o = 0;
    uint16_t vp[2][2], hp[2];
    uint64_t acc = 0;
    int nb = 0;
    g_autofree uint8_t *in = NULL, *out = NULL;
    uint32_t msa = PENTAX_W20(0x200E0050);
    bool copied = false;

    for (x = 0; x < ARRAY_SIZE(pentax_sraw_frames); x++) {
        copied |= msa && msa == pentax_sraw_frames[x];
    }
    if (!copied || (uint64_t)w * h * 2 != pentax_sraw_len) {
        qemu_log("pentax: sensor-raw: encode %ux%u at 0x%08x is not the "
                 "copied frame, not encoded\n", w, h, msa);
        return;
    }
    in = g_malloc(pentax_sraw_len);
    out = g_malloc((size_t)cap + 16);
    /* ponytail: 14-bit samples and DEFINIT (clamped), so |d| < 2^14, c <= 14 */
    vp[0][0] = vp[0][1] = vp[1][0] = vp[1][1] =
        MIN(PENTAX_W20(0x200E0058), 0x3FFF);
    PENTAX_RD(msa, in, pentax_sraw_len);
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
 * The encoder compresses its input planes: Y at JIMGAY +0x430 (pitch
 * +0x410), Cb,Cr pairs at JIMGACB +0x434 (pitch +0x414, every other line
 * for 4:2:0),
 * which the board's B2Y development (pentax_develop) and the XCH/IZA copies
 * of it filled: main = YW0, preview = the XCH copy of YW1, thumbnail =
 * the IZA resize of that copy. ponytail: a 4:4:4 (JPMODE 0) input is read
 * as 4:2:2 (no still uses it).
 * Without libjpeg the codec only completes.
 */
static uint32_t pentax_jpg_sta;
static QEMUTimer *pentax_jpg_t;
hwaddr pentax_jpg_c420;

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

    pentax_jpg_c420 = c420 ? ca : 0;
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
    unsigned int q[2][64], i;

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
        uint32_t sy = (uint64_t)c.next_scanline * h / eh;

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
        jpeg_write_scanlines(&c, &rp, 1);
    }
    jpeg_finish_compress(&c);
    jpeg_destroy_compress(&c);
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

/* ---- H.264 codec 0xD0010000, its CPU's memory 0xD0018000, GIC 0xC2 ------
 * HLE of what the codec's embedded CPU does for the ARM (its microcode is
 * encrypted, so the CPU itself cannot be modelled; K-1 II addresses).
 * H264CodecDriver (FUN_402c7xxx) over the RB library (FUN_40312ac0..
 * FUN_403149ec, registers FUN_4035a138..):
 *  - Status 0xD0010034 (W1C) & enable 0xD0010044 -> GIC 0xC2 (ISR
 *    FUN_4060e588, event 0x8000004A, FUN_406fd4c0). Bits 1/2/4/8/0x100/
 *    0x200/0x400 acknowledge the request of the same value; 0x800 is the
 *    start-up; 0x1000 "stream ready" (event 0x4040005 -> MovieService flag
 *    0x400, UpdateStream FUN_404179e0) and 0x2000 "input free" (0x4040006
 *    -> flag 0x800, FreeVramInfo FUN_40416e40).
 *  - Codec memory: u16 word i at 0xD0018000 + 2i. Start-up FUN_402c7988:
 *    word 2 = 0x1F, then word 0 = 0 (its stop: word 0 = 7, then word 2 =
 *    0). Requests (RB_Int_Set_Request
 *    FUN_402f2fa0) go to word 0x28. Queues of bank indices, one per byte,
 *    high byte first, 0xFF ends, at most 6: Vraw EncReq 0x25E9/EB/ED
 *    (ARM writes, request 1), Vraw Free 0x25EF/F1/F3 (ARM reads after
 *    request 2), Vstrm EncDone 0x25F5/F7/F9 (after request 4), Vstrm Free
 *    0x25FB/FD/FF (ARM writes, request 8). Per frame the ARM sends 1 then
 *    0x2000 (encode); 0x1000 tells that it freed streams (no ack).
 *  - Bridge map (RB_Bridge_Set_MemoryMap FUN_403149ec, bus address =
 *    ARM - 0x40000000): work base 0xD0014188, stream ring 0xD0014158 /
 *    size 0xD001415C, encoder input banks 0xD00141A0, luma size +0x1A4,
 *    bank stride +0x1A8, line stride +0x1AC (1920 x 1088: 0x1FE000,
 *    0x2FD000, 0x780). Info tables in DDR, big-endian words: Vraw (in) at
 *    work + 0x40 x bank (+4 bit 24 owned, set by the ARM's Vraw_Set
 *    FUN_40313444, cleared by Vraw_Free; +8/+0xC the PTS), Vstrm (out) at
 *    work + 0xC00 + 0x60 x index (Vstrm_Get FUN_403138bc: +4 bit 24
 *    valid, bits 8-11 picture type, < 2 is a sync sample; +8..+0x14
 *    PTS/DTS; +0x24 bytes; +0x28 address - work; +0x58 NAL count) and the
 *    NAL sizes at work + 0xAE0800 + 0x40 x index.
 *  - MovieService's EditEncodeStream (FUN_404175fc) wants each frame as
 *    4-byte start codes, NAL sizes without them, and the order AUD, SPS,
 *    PPS, slice: it takes SPS/PPS out for the file header and turns the
 *    rest into length-prefixed samples.
 * The board answers each request at once and encodes each queued input
 * bank 1 ms after the 0x2000, as stream index = bank. Input: 4:2:0, the
 * CbCr pairs after the luma (the IZA resize writes it so, display.c).
 * ponytail: the encoder is a 4x4 mosaic: every macroblock I_16x16, DC
 * prediction, only the DCs (16 luma, 2 x 4 chroma: 4 x 4 luma pixels,
 * 8 x 8 chroma), CAVLC, QP 24, deblocking off, every frame an IDR.
 * Upgrade: AC coefficients (CodedBlockPatternLuma 15, the nC context).
 * Progressive only.
 *
 * Decode (movie playback, PlaybackMovService; FACT, K-1 II decompile and
 * KP mmio log): the same start-up and requests, after a memory map that
 * sets the output banks (0xD0014100 base, +0x108 stride, +0x104 luma
 * size, +0x10C line; 1920 x 1088 4:2:0) but not the encoder input
 * (0xD00141A0). Its FIFOs are one entry each, a hi/lo word pair (hi 1 =
 * an entry, 0 = empty): Vcpb DecReq 0x25F8/F9 (ARM, then requests 1 and
 * 0x2000), Vcpb Free 0x25FA/FB (request 2), Vdpb DecDone 0x25FC/FD
 * (request 4), Vdpb Free 0x25FE/FF (ARM, request 8, then 0x1000). Info
 * tables at work: Vcpb (stream in) + 0x40 x index (+0 serial, +4 bit 24
 * owned, +0xC/+0x10 PTS/DTS, +0x14 address, +0x18 bytes), Vdpb (picture
 * out) at + 0xC00 + 0x60 x bank (Vdpb_Get FUN_40313dbc: +4 bit 24 valid,
 * +0 serial, +0x40 the stream's serial, +0xC/+0x10 PTS/DTS, +0x44 bits
 * 16-31 error).
 * Each stream request (the stream at work + Vcpb +0x14, +0x18 bytes;
 * Annex B, AUD first) is decoded 1 ms after its 0x2000 into the next of
 * PENTAX_DPB banks the ARM has freed (a stall, not an error, if it holds
 * them all). ponytail: the decoder reads only the board's own mosaic
 * streams (pentax_h264_dec_frame); any other stream gives a mid-grey
 * picture. Upgrade: a real decoder for camera-made clips.
 */
#define H264_W(i) (pentax_d0 + 0x18000 + 2 * (i))
#define H264_QP 24
#define H264_FRAME_MAX (4 * MiB)    /* h264-fill's cap on one frame */

static uint32_t pentax_h264_sta;
static uint8_t pentax_h264_q[3][16], pentax_h264_n[3]; /* req, free, done */
static uint32_t pentax_h264_wp, pentax_h264_idr;
static uint32_t pentax_h264_avg;       /* the ARM's average rate, kb/s */
static QEMUTimer *pentax_h264_t;
#define PENTAX_DPB 4
static bool pentax_h264_dec;                    /* decode memory map */
static uint32_t pentax_h264_dserial, pentax_h264_dbusy; /* Vdpb banks held */

static void pentax_h264_update(void)
{
    qemu_set_irq(pentax_irq(0xC2), pentax_h264_sta &
                 PENTAX_GPIO(0xD0010044) & 0xFFFF);
}

static int pentax_h264_get(int i, uint8_t *b)
{
    int n;

    for (n = 0; n < 6; n++) {
        uint16_t w = lduw_le_p(H264_W(i + n / 2 * 2));

        b[n] = n & 1 ? w : w >> 8;
        if (b[n] == 0xFF) {
            break;
        }
    }
    return n;
}

/* Hand the ARM up to 6 queued indices; ask again (sta) for the rest. */
static void pentax_h264_put(int i, uint8_t *b, uint8_t *n, uint32_t sta)
{
    uint8_t t[6];
    int k, m = MIN(*n, 6);

    memset(t, 0xFF, sizeof(t));
    memcpy(t, b, m);
    for (k = 0; k < 3; k++) {
        stw_le_p(H264_W(i + 2 * k), t[2 * k] << 8 | t[2 * k + 1]);
    }
    *n -= m;
    memmove(b, b + m, *n);
    if (*n) {
        pentax_h264_sta |= sta;
    }
}

typedef struct {
    uint8_t *p;
    size_t n;           /* bits written */
} PentaxBits;

static void pentax_bits(PentaxBits *b, uint32_t v, int len)
{
    while (len--) {
        if (v >> len & 1) {
            b->p[b->n / 8] |= 0x80 >> (b->n & 7);
        }
        b->n++;
    }
}

static void pentax_ue(PentaxBits *b, uint32_t v)
{
    int len = 32 - clz32(v + 1);

    pentax_bits(b, 0, len - 1);
    pentax_bits(b, v + 1, len);
}

static void pentax_se(PentaxBits *b, int v)
{
    pentax_ue(b, v > 0 ? 2 * v - 1 : -2 * v);
}

/*
 * CAVLC tables (H.264 9.2): coeff_token for 0 <= nC < 2 and for chroma DC
 * ([TotalCoeff][TrailingOnes]), total_zeros (4x4 and chroma DC, by
 * TotalCoeff - 1), run_before (by min(zerosLeft, 7) - 1).
 */
static const uint8_t h264_ct_len[2][17][4] = {
    { {1}, {6, 2}, {8, 6, 3}, {9, 8, 7, 5}, {10, 9, 8, 6}, {11, 10, 9, 7},
      {13, 11, 10, 8}, {13, 13, 11, 9}, {13, 13, 13, 10}, {14, 14, 13, 11},
      {14, 14, 14, 13}, {15, 15, 14, 14}, {15, 15, 15, 14}, {16, 15, 15, 15},
      {16, 16, 16, 15}, {16, 16, 16, 16}, {16, 16, 16, 16} },
    { {2}, {6, 1}, {6, 6, 3}, {6, 7, 7, 6}, {6, 8, 8, 7} },
};
static const uint8_t h264_ct_bits[2][17][4] = {
    { {1}, {5, 1}, {7, 4, 1}, {7, 6, 5, 3}, {7, 6, 5, 3}, {7, 6, 5, 4},
      {15, 6, 5, 4}, {11, 14, 5, 4}, {8, 10, 13, 4}, {15, 14, 9, 4},
      {11, 10, 13, 12}, {15, 14, 9, 12}, {11, 10, 13, 8}, {15, 1, 9, 12},
      {11, 14, 13, 8}, {7, 10, 9, 12}, {4, 6, 5, 8} },
    { {1}, {7, 1}, {4, 6, 1}, {3, 3, 2, 5}, {2, 3, 2} },
};
static const uint8_t h264_tz_len[2][15][16] = {
    { {1, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 9},
      {3, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 6, 6, 6, 6},
      {4, 3, 3, 3, 4, 4, 3, 3, 4, 5, 5, 6, 5, 6},
      {5, 3, 4, 4, 3, 3, 3, 4, 3, 4, 5, 5, 5},
      {4, 4, 4, 3, 3, 3, 3, 3, 4, 5, 4, 5}, {6, 5, 3, 3, 3, 3, 3, 3, 4, 3, 6},
      {6, 5, 3, 3, 3, 2, 3, 4, 3, 6}, {6, 4, 5, 3, 2, 2, 3, 3, 6},
      {6, 6, 4, 2, 2, 3, 2, 5}, {5, 5, 3, 2, 2, 2, 4}, {4, 4, 3, 3, 1, 3},
      {4, 4, 2, 1, 3}, {3, 3, 1, 2}, {2, 2, 1}, {1, 1} },
    { {1, 2, 3, 3}, {1, 2, 2}, {1, 1} },
};
static const uint8_t h264_tz_bits[2][15][16] = {
    { {1, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 1},
      {7, 6, 5, 4, 3, 5, 4, 3, 2, 3, 2, 3, 2, 1, 0},
      {5, 7, 6, 5, 4, 3, 4, 3, 2, 3, 2, 1, 1, 0},
      {3, 7, 5, 4, 6, 5, 4, 3, 3, 2, 2, 1, 0},
      {5, 4, 3, 7, 6, 5, 4, 3, 2, 1, 1, 0}, {1, 1, 7, 6, 5, 4, 3, 2, 1, 1, 0},
      {1, 1, 5, 4, 3, 3, 2, 1, 1, 0}, {1, 1, 1, 3, 3, 2, 2, 1, 0},
      {1, 0, 1, 3, 2, 1, 1, 1}, {1, 0, 1, 3, 2, 1, 1}, {0, 1, 1, 2, 1, 3},
      {0, 1, 1, 1, 1}, {0, 1, 1, 1}, {0, 1, 1}, {0, 1} },
    { {1, 1, 1, 0}, {1, 1, 0}, {1, 0} },
};
static const uint8_t h264_rb_len[7][15] = {
    {1, 1}, {1, 2, 2}, {2, 2, 2, 2}, {2, 2, 2, 3, 3}, {2, 2, 3, 3, 3, 3},
    {2, 3, 3, 3, 3, 3, 3}, {3, 3, 3, 3, 3, 3, 3, 4, 5, 6, 7, 8, 9, 10, 11},
};
static const uint8_t h264_rb_bits[7][15] = {
    {1, 0}, {1, 1, 0}, {3, 2, 1, 0}, {3, 2, 1, 1, 0}, {3, 2, 3, 2, 1, 0},
    {3, 0, 1, 3, 2, 5, 4}, {7, 6, 5, 4, 3, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1},
};

/*
 * One CAVLC residual block of n coefficients in scan order: luma
 * Intra16x16DCLevel (n 16; nC is always 0, as no block has AC
 * coefficients) or chroma DC (n 4, nC -1). |c| < 2063.
 */
static void pentax_h264_block(PentaxBits *b, const int *c, int n)
{
    int lv[16], run[16], tc = 0, t1 = 0, tz = 0, sl, i, z;
    int t = n == 4;

    for (i = n - 1, z = 0; i >= 0; i--) {     /* highest frequency first */
        if (c[i]) {
            if (tc) {
                run[tc - 1] = z;
            }
            lv[tc++] = c[i];
            tz += tc > 1 ? z : 0;
            z = 0;
        } else if (tc) {
            z++;
        }
    }
    if (tc) {
        run[tc - 1] = z;
        tz += z;
    }
    while (t1 < tc && t1 < 3 && (lv[t1] == 1 || lv[t1] == -1)) {
        t1++;
    }
    pentax_bits(b, h264_ct_bits[t][tc][t1], h264_ct_len[t][tc][t1]);
    if (!tc) {
        return;
    }
    for (i = 0; i < t1; i++) {
        pentax_bits(b, lv[i] < 0, 1);
    }
    sl = tc > 10 && t1 < 3;
    for (i = t1; i < tc; i++) {
        int code = lv[i] > 0 ? 2 * lv[i] - 2 : -2 * lv[i] - 1;

        if (i == t1 && t1 < 3) {
            code -= 2;      /* the decoder adds 2 after < 3 trailing ones */
        }
        if (!sl && code < 14) {
            pentax_bits(b, 1, code + 1);
        } else if (!sl && code < 30) {
            pentax_bits(b, 1, 15);
            pentax_bits(b, code - 14, 4);
        } else if (sl && code < 15 << sl) {
            pentax_bits(b, 1, (code >> sl) + 1);
            pentax_bits(b, code, sl);
        } else {
            pentax_bits(b, 1, 16);
            pentax_bits(b, code - (sl ? 15 << sl : 30), 12);
        }
        sl = MAX(sl, 1);
        if (abs(lv[i]) > 3 << (sl - 1) && sl < 6) {
            sl++;
        }
    }
    if (tc < n) {
        pentax_bits(b, h264_tz_bits[t][tc - 1][tz], h264_tz_len[t][tc - 1][tz]);
    }
    for (i = 0, z = tz; i < tc - 1 && z > 0; i++) {
        int k = MIN(z, 7) - 1;

        pentax_bits(b, h264_rb_bits[k][run[i]], h264_rb_len[k][run[i]]);
        z -= run[i];
    }
}

/* Append one NAL: start code, header, RBSP with emulation prevention. */
static size_t pentax_h264_nal(uint8_t *o, uint8_t hdr, PentaxBits *b)
{
    size_t i, n = 5, len;
    int z = 0;

    pentax_bits(b, 1, 1);                       /* rbsp_stop_one_bit */
    len = (b->n + 7) / 8;
    stl_be_p(o, 1);
    o[4] = hdr;
    for (i = 0; i < len; i++) {
        if (z >= 2 && b->p[i] <= 3) {
            o[n++] = 3;
            z = 0;
        }
        z = b->p[i] ? 0 : z + 1;
        o[n++] = b->p[i];
    }
    memset(b->p, 0, len);
    b->n = 0;
    return n;
}

/* Mean of an n x n block of plane p (stride s, step k bytes per sample). */
static int pentax_h264_mean(const uint8_t *p, int s, int k, int n)
{
    int x, y, sum = 0;

    for (y = 0; y < n; y++) {
        for (x = 0; x < n; x++) {
            sum += p[y * s + x * k];
        }
    }
    return (sum + n * n / 2) / (n * n);
}

/* 4x4 frame zig-zag: scan index -> raster index (row * 4 + column) */
static const uint8_t h264_zigzag[16] = {
    0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15
};

/* o = H a H / div for the n x n Hadamard H (n 2 or 4), raster order. */
static void pentax_h264_hadamard(const double *a, double *o, int n, int div)
{
    static const int8_t h4[4][4] = {
        {1, 1, 1, 1}, {1, 1, -1, -1}, {1, -1, -1, 1}, {1, -1, 1, -1}
    };
    double t[16];
    int i, j, k;
#define H(i, k) (n == 4 ? h4[i][k] : (i) & (k) ? -1 : 1)

    for (i = 0; i < n; i++) {
        for (j = 0; j < n; j++) {
            t[i * n + j] = 0;
            for (k = 0; k < n; k++) {
                t[i * n + j] += H(i, k) * a[k * n + j];
            }
        }
    }
    for (i = 0; i < n; i++) {
        for (j = 0; j < n; j++) {
            o[i * n + j] = 0;
            for (k = 0; k < n; k++) {
                o[i * n + j] += t[i * n + k] * H(k, j);
            }
            o[i * n + j] /= div;
        }
    }
#undef H
}

/*
 * One macroblock (mx, my) of the mosaic into the reconstruction (w wide,
 * NV12: luma r, CbCr rc): DC prediction from it, then the DC levels lv
 * (0-15 the luma 4x4 blocks' in raster order, 16-19 Cb's and 20-23 Cr's
 * 2x2). Encoding (in = the source frame, same layout) chooses lv first;
 * decoding (in NULL) takes them as given.
 */
static void pentax_h264_mb(uint8_t *r, uint8_t *rc, int w, int mx, int my,
                           const uint8_t *in, int *lv)
{
    int sum = 0, cnt, p = 128, d, i, k, x, y;
    double f[16], cf[16];
    uint8_t *ry = r + my * 16 * w + mx * 16;

    /* luma: Intra16x16 DC prediction from the reconstruction */
    for (i = 0; i < 16; i++) {
        if (my) {
            sum += ry[i - w];
        }
        if (mx) {
            sum += ry[i * w - 1];
        }
    }
    cnt = (my ? 16 : 0) + (mx ? 16 : 0);
    if (cnt) {
        p = (sum + cnt / 2) / cnt;
    }
    /*
     * Each 4x4 block's DC: dcY = H c H (c the 4x4 levels, H the 4x4
     * Hadamard), at QP 24 adding (40 dcY + 32) >> 6 to the block's
     * pixels; c = H f H / 16 for the wanted f.
     */
    if (in) {
        for (i = 0; i < 16; i++) {
            d = pentax_h264_mean(in + (ry - r) + (i >> 2) * 4 * w +
                                 (i & 3) * 4, w, 1, 4) - p;
            f[i] = d * 64 / 40.0;
        }
        pentax_h264_hadamard(f, cf, 4, 16);
        for (i = 0; i < 16; i++) {
            lv[i] = MIN(MAX(lround(cf[i]), -2000), 2000);
        }
    }
    for (i = 0; i < 16; i++) {
        cf[i] = lv[i];
    }
    pentax_h264_hadamard(cf, f, 4, 1);
    for (i = 0; i < 16; i++) {
        d = MIN(MAX(p + ((40 * (int)f[i] + 32) >> 6), 0), 255);
        for (y = 0; y < 4; y++) {
            memset(ry + ((i >> 2) * 4 + y) * w + (i & 3) * 4, d, 4);
        }
    }
    /* chroma (Cb, Cr interleaved): each 4x4 block's DC prediction */
    for (k = 0; k < 2; k++) {
        uint8_t *rq = rc + my * 8 * w + mx * 16 + k;
        int *cl = lv + 16 + 4 * k, pb[4];

        for (i = 0; i < 4; i++) {
            int bx = i & 1, by = i >> 1, st = 0, sl = 0, j;
            bool top = my, left = mx;

            for (j = 0; j < 4; j++) {
                if (top) {
                    st += rq[(bx * 4 + j) * 2 - w];
                }
                if (left) {
                    sl += rq[(by * 4 + j) * w - 2];
                }
            }
            /* 8.3.4.1-3: block 1 prefers top, block 2 left */
            if (i == 1 && top) {
                left = false;
            } else if (i == 2 && left) {
                top = false;
            }
            pb[i] = top && left ? (st + sl + 4) >> 3 :
                    top ? (st + 2) >> 2 : left ? (sl + 2) >> 2 : 128;
            if (in) {
                d = pentax_h264_mean(in + (rq - r) + by * 4 * w + bx * 8,
                                     w, 2, 4) - pb[i];
                f[i] = d * 64 / 80.0;
            }
        }
        /* QP 24: dcC = H c H adds (80 dcC + 32) >> 6 */
        if (in) {
            pentax_h264_hadamard(f, cf, 2, 4);
            for (i = 0; i < 4; i++) {
                cl[i] = MIN(MAX(lround(cf[i]), -2000), 2000);
            }
        }
        for (i = 0; i < 4; i++) {
            cf[i] = cl[i];
        }
        pentax_h264_hadamard(cf, f, 2, 1);
        for (i = 0; i < 4; i++) {
            d = MIN(MAX(pb[i] + ((80 * (int)f[i] + 32) >> 6), 0), 255);
            for (y = 0; y < 4; y++) {
                for (x = 0; x < 4; x++) {
                    rq[((i >> 1) * 4 + y) * w + ((i & 1) * 4 + x) * 2] = d;
                }
            }
        }
    }
}

/* Encode one w x h NV12 frame into o (AUD, SPS, PPS, IDR slice); the NAL
 * sizes without start codes go to sz[4]. Returns the byte count. */
static size_t pentax_h264_frame(const uint8_t *in, int w, int h, uint8_t *o,
                                uint32_t *sz)
{
    int mw = w / 16, mh = h / 16, mx, my, i;
    uint8_t *r = g_malloc(w * h * 3 / 2);
    PentaxBits b = { g_malloc0(mw * mh * 160 + 64) };
    size_t n = 0, m;

    /* AUD (primary_pic_type I) */
    pentax_bits(&b, 0, 3);
    m = pentax_h264_nal(o, 0x09, &b);
    sz[0] = m - 4, n += m;
    /* SPS: Constrained Baseline, level 4, POC type 2 */
    pentax_bits(&b, 66, 8);
    pentax_bits(&b, 0xC0, 8);
    pentax_bits(&b, 40, 8);
    pentax_ue(&b, 0);
    pentax_ue(&b, 0);                           /* max frame_num 16 */
    pentax_ue(&b, 2);
    pentax_ue(&b, 1);
    pentax_bits(&b, 0, 1);
    pentax_ue(&b, mw - 1);
    pentax_ue(&b, mh - 1);
    pentax_bits(&b, 3, 2);                      /* frame_mbs, direct 8x8 */
    /* ponytail: 1088 lines is 1080p's padded plane (INF): crop 8 */
    pentax_bits(&b, h == 1088, 1);
    if (h == 1088) {
        pentax_ue(&b, 0);
        pentax_ue(&b, 0);
        pentax_ue(&b, 0);
        pentax_ue(&b, 4);
    }
    pentax_bits(&b, 0, 1);                      /* no VUI */
    m = pentax_h264_nal(o + n, 0x67, &b);
    sz[1] = m - 4, n += m;
    /* PPS: CAVLC, QP 24, deblocking control present */
    pentax_ue(&b, 0);
    pentax_ue(&b, 0);
    pentax_bits(&b, 0, 2);
    pentax_ue(&b, 0);
    pentax_ue(&b, 0);
    pentax_ue(&b, 0);
    pentax_bits(&b, 0, 3);
    pentax_se(&b, H264_QP - 26);
    pentax_se(&b, 0);
    pentax_se(&b, 0);
    pentax_bits(&b, 4, 3);
    m = pentax_h264_nal(o + n, 0x68, &b);
    sz[2] = m - 4, n += m;
    /* IDR slice header */
    pentax_ue(&b, 0);
    pentax_ue(&b, 7);                           /* I, all slices */
    pentax_ue(&b, 0);
    pentax_bits(&b, 0, 4);                      /* frame_num */
    pentax_ue(&b, pentax_h264_idr++ & 1);
    pentax_bits(&b, 0, 2);                      /* dec_ref_pic_marking */
    pentax_se(&b, 0);
    pentax_ue(&b, 1);                           /* deblocking off */
    for (my = 0; my < mh; my++) {
        for (mx = 0; mx < mw; mx++) {
            int lv[24], zz[16];

            pentax_h264_mb(r, r + w * h, w, mx, my, in, lv);
            for (i = 0; i < 16; i++) {
                zz[i] = lv[h264_zigzag[i]];
            }
            pentax_ue(&b, 7);                   /* I_16x16_2_1_0 */
            pentax_ue(&b, 0);                   /* chroma DC prediction */
            pentax_se(&b, 0);
            pentax_h264_block(&b, zz, 16);
            pentax_h264_block(&b, lv + 16, 4);
            pentax_h264_block(&b, lv + 20, 4);
        }
    }
    m = pentax_h264_nal(o + n, 0x65, &b);
    sz[3] = m - 4, n += m;
    g_free(b.p);
    g_free(r);
    return n;
}

/* Bit reader for the decoder; reads past the end give zeros. */
typedef struct {
    const uint8_t *p;
    size_t n, end;      /* bit position, bits held */
} PentaxBitsR;

static uint32_t pentax_rbits(PentaxBitsR *b, int len)
{
    uint32_t v = 0;

    while (len--) {
        v = v << 1 | (b->n < b->end && b->p[b->n / 8] >> (7 - (b->n & 7)) & 1);
        b->n++;
    }
    return v;
}

static int pentax_rue(PentaxBitsR *b)
{
    int z = 0;

    while (!pentax_rbits(b, 1)) {
        if (++z > 24) {
            return -1;
        }
    }
    return (1 << z) - 1 + pentax_rbits(b, z);
}

static int pentax_rse(PentaxBitsR *b)
{
    int v = pentax_rue(b);

    return v & 1 ? (v + 1) / 2 : -v / 2;
}

/* The index of the code at b in a VLC table of cnt (len, bits), or -1. */
static int pentax_rvlc(PentaxBitsR *b, const uint8_t *len,
                       const uint8_t *bits, int cnt)
{
    int i;

    for (i = 0; i < cnt; i++) {
        PentaxBitsR t = *b;

        if (len[i] && pentax_rbits(&t, len[i]) == bits[i]) {
            *b = t;
            return i;
        }
    }
    return -1;
}

/* Read one CAVLC block (9.2) as pentax_h264_block writes it, nC 0 or -1. */
static bool pentax_h264_rblock(PentaxBitsR *b, int *c, int n)
{
    int lv[16], run[16], tc, t1, tz = 0, sl, i, k, z;
    int t = n == 4;

    memset(c, 0, n * sizeof(*c));
    k = pentax_rvlc(b, &h264_ct_len[t][0][0], &h264_ct_bits[t][0][0], 68);
    tc = k / 4, t1 = k % 4;
    if (k < 0 || tc > n) {
        return false;
    }
    for (i = 0; i < t1; i++) {
        lv[i] = pentax_rbits(b, 1) ? -1 : 1;
    }
    sl = tc > 10 && t1 < 3;
    for (i = t1; i < tc; i++) {
        int pre = 0, code;

        while (!pentax_rbits(b, 1)) {
            if (++pre > 15) {
                return false;               /* only the encoder's escape */
            }
        }
        code = MIN(pre, 15) << sl;
        if (pre == 14 && !sl) {
            code += pentax_rbits(b, 4);
        } else if (pre == 15) {
            code += pentax_rbits(b, 12) + (sl ? 0 : 15);
        } else {
            code += pentax_rbits(b, sl);
        }
        if (i == t1 && t1 < 3) {
            code += 2;
        }
        lv[i] = code & 1 ? (-code - 1) >> 1 : (code + 2) >> 1;
        sl = MAX(sl, 1);
        if (abs(lv[i]) > 3 << (sl - 1) && sl < 6) {
            sl++;
        }
    }
    if (tc && tc < n) {
        tz = pentax_rvlc(b, h264_tz_len[t][tc - 1], h264_tz_bits[t][tc - 1],
                         16);
    }
    for (i = 0, z = tz; i < tc - 1; i++) {
        k = MIN(z, 7) - 1;
        run[i] = z > 0 ? pentax_rvlc(b, h264_rb_len[k], h264_rb_bits[k], 15)
                       : 0;
        if (run[i] < 0) {
            return false;
        }
        z -= run[i];
    }
    if (z < 0) {
        return false;
    }
    for (i = tc - 1, k = -1; i >= 0; i--) {
        k += (i == tc - 1 ? z : run[i]) + 1;
        if (k >= n) {
            return false;
        }
        c[k] = lv[i];
    }
    return true;
}

/*
 * Decode the IDR slice of an Annex B access unit into a w x h NV12
 * picture r. ponytail: only the board's own streams (pentax_h264_frame:
 * every macroblock I_16x16_2_1_0, QP 24, deblocking off; SPS / PPS not
 * read); false for anything else.
 */
static bool pentax_h264_dec_frame(const uint8_t *s, size_t n, uint8_t *r,
                                  int w, int h)
{
    g_autofree uint8_t *q = NULL;
    PentaxBitsR b = { 0 };
    size_t i, m = 0;
    int z = 0, mx, my, k;

    for (i = 0; i + 4 < n; i++) {
        if (!s[i] && !s[i + 1] && s[i + 2] == 1 && (s[i + 3] & 0x1F) == 5) {
            break;
        }
    }
    if (i + 4 >= n) {
        return false;
    }
    q = g_malloc(n);
    for (i += 4; i < n; i++) {          /* RBSP: drop emulation prevention */
        if (z >= 2 && s[i] < 3) {
            break;                      /* the next start code */
        }
        if (z >= 2 && s[i] == 3) {
            z = 0;
            continue;
        }
        z = s[i] ? 0 : z + 1;
        q[m++] = s[i];
    }
    b.p = q, b.end = m * 8;
    if (pentax_rue(&b) || pentax_rue(&b) % 5 != 2 || pentax_rue(&b)) {
        return false;                   /* first_mb, I slice, PPS 0 */
    }
    pentax_rbits(&b, 4);                /* frame_num */
    pentax_rue(&b);                     /* idr_pic_id */
    pentax_rbits(&b, 2);
    if (pentax_rse(&b) || pentax_rue(&b) != 1) {
        return false;                   /* QP 24, deblocking off */
    }
    for (my = 0; my < h / 16; my++) {
        for (mx = 0; mx < w / 16; mx++) {
            int lv[24], c[16];

            if (pentax_rue(&b) != 7 || pentax_rue(&b) || pentax_rse(&b) ||
                !pentax_h264_rblock(&b, c, 16) ||
                !pentax_h264_rblock(&b, lv + 16, 4) ||
                !pentax_h264_rblock(&b, lv + 20, 4) || b.n > b.end) {
                return false;
            }
            for (k = 0; k < 16; k++) {
                lv[h264_zigzag[k]] = c[k];
            }
            pentax_h264_mb(r, r + w * h, w, mx, my, NULL, lv);
        }
    }
    return true;
}

/* One-entry decode FIFO (hi/lo words at i, i + 1): hand out the head. */
static void pentax_h264_put1(int i, uint8_t *b, uint8_t *n, uint32_t sta)
{
    stw_le_p(H264_W(i), *n ? 1 : 0);
    stw_le_p(H264_W(i + 1), *n ? b[0] : 0);
    if (*n && --*n) {
        memmove(b, b + 1, *n);
        pentax_h264_sta |= sta;
    }
}

static void pentax_h264_decode(void)
{
    hwaddr work = PENTAX_GPIO(0xD0014188) + 0x40000000ULL;
    uint32_t ysz = PENTAX_GPIO(0xD0014104);
    uint32_t ls = PENTAX_GPIO(0xD001410C) & 0xFFF;
    int w = ls & ~15, h = ls ? ysz / ls & ~15 : 0, k;
    g_autofree uint8_t *pic = NULL;

    if (w < 16 || h < 16 || w > 4096 || h > 2304 || ysz != w * h) {
        qemu_log_mask(LOG_GUEST_ERROR, "pentax: h264 picture %d x %d\n",
                      w, h);
        return;
    }
    pic = g_malloc(ysz * 3 / 2);
    cpu_disable_ticks();    /* host codec time is not guest time */
    while (pentax_h264_n[0] && pentax_h264_n[1] < 16 &&
           pentax_h264_n[2] < 16) {
        uint8_t idx = pentax_h264_q[0][0], cpb[0x1C], dpb[0x60] = { 0 };
        uint32_t len;

        k = ctz32(~pentax_h264_dbusy);
        if (k >= PENTAX_DPB) {
            break;                      /* every bank held: wait for 8 */
        }
        pentax_h264_dbusy |= 1u << k;
        PENTAX_RD(work + 0x40 * idx, cpb, sizeof(cpb));
        len = MIN(ldl_be_p(cpb + 0x18), 4 * MiB);
        {
            g_autofree uint8_t *st = g_malloc(len);

            PENTAX_RD(work + ldl_be_p(cpb + 0x14), st, len);
            if (!pentax_h264_dec_frame(st, len, pic, w, h)) {
                qemu_log_mask(LOG_UNIMP, "pentax: h264 stream %u not the "
                              "board's own: grey\n", ldl_be_p(cpb));
                memset(pic, 0x80, ysz * 3 / 2);
            }
        }
        PENTAX_WR(PENTAX_GPIO(0xD0014100) + 0x40000000ULL +
                  (hwaddr)k * PENTAX_GPIO(0xD0014108), pic, ysz * 3 / 2);
        stl_be_p(dpb, pentax_h264_dserial++);
        stl_be_p(dpb + 4, 0x1000000);
        memcpy(dpb + 0xC, cpb + 0xC, 8);        /* PTS, DTS */
        memcpy(dpb + 0x40, cpb, 4);             /* the stream's serial */
        PENTAX_WR(work + 0xC00 + 0x60 * k, dpb, sizeof(dpb));
        pentax_h264_q[2][pentax_h264_n[2]++] = k;
        pentax_h264_q[1][pentax_h264_n[1]++] = idx;
        memmove(pentax_h264_q[0], pentax_h264_q[0] + 1, --pentax_h264_n[0]);
    }
    cpu_enable_ticks();
}

/*
 * h264-fill=PCT: grow each frame's slice to PCT % of the ARM's average
 * rate (W+0x2008, kb/s) over the frame's duration (its PTS step), with
 * cabac_zero_word-style 00 00 03 runs after the RBSP, which the board's
 * decoder and players ignore. For bit-rate patch tests: the mosaic is far
 * below any real rate, so the unit buffers, the card-full stop and
 * EditEncodeStream (no bounds check) only see real sizes with it.
 * ponytail: every frame gets the same share; a real GOP's I frame is
 * larger, which only matters per unit (one GOP), not per frame.
 */
uint32_t pentax_h264_fill;
static uint32_t pentax_h264_pts = UINT32_MAX;

static size_t pentax_h264_pad(uint8_t *o, size_t n, uint32_t *sz,
                              const uint8_t *vraw)
{
    /* 90 kHz PTS, its low 15 bits at Vraw +0xC bits 16-30 (FACT, log) */
    uint32_t pts = ldl_be_p(vraw + 12) >> 16;
    uint32_t d = (pts - pentax_h264_pts) & 0x7FFF;
    uint64_t want;

    if (pentax_h264_pts == UINT32_MAX || d > 9000) {
        d = 3003;                                   /* first frame: 29.97 */
    }
    pentax_h264_pts = pts;
    want = (uint64_t)pentax_h264_avg * 125 * pentax_h264_fill / 100 * d / 90000;
    want = MIN(want, H264_FRAME_MAX);
    for (; n < want; n += 3, sz[3] += 3) {
        o[n] = o[n + 1] = 0;
        o[n + 2] = 3;
    }
    return n;
}

static void pentax_h264_encode(void *opaque)
{
    hwaddr work = PENTAX_GPIO(0xD0014188) + 0x40000000ULL;
    hwaddr ring = PENTAX_GPIO(0xD0014158) + 0x40000000ULL;
    uint32_t rsize = PENTAX_GPIO(0xD001415C);
    uint32_t ls = PENTAX_GPIO(0xD00141AC) & 0xFFF, ysz = PENTAX_GPIO(0xD00141A4);
    int w = ls & ~15, h = ls ? ysz / ls & ~15 : 0, i;

    if (pentax_h264_dec) {
        pentax_h264_decode();
        pentax_h264_sta |= (pentax_h264_n[2] ? 0x1000 : 0) |
                           (pentax_h264_n[1] ? 0x2000 : 0);
        pentax_h264_update();
        return;
    }
    if (w < 16 || h < 16 || w > 4096 || h > 2304) {
        qemu_log_mask(LOG_GUEST_ERROR, "pentax: h264 frame %d x %d\n", w, h);
        return;
    }
    cpu_disable_ticks();    /* host codec time is not guest time */
    for (i = 0; i < pentax_h264_n[0]; i++) {
        uint8_t bank = pentax_h264_q[0][i], vraw[16], vs[0x60] = { 0 };
        uint8_t *in = g_malloc(w * h * 3 / 2);
        uint8_t *o = g_malloc(w * h / 256 * 240 + 4096 +
                              (pentax_h264_fill ? H264_FRAME_MAX + 3 : 0));
        uint32_t sz[4], nal[16] = { 0 };
        size_t n;
        int k;

        PENTAX_RD(PENTAX_GPIO(0xD00141A0) + 0x40000000ULL +
                  (hwaddr)bank * PENTAX_GPIO(0xD00141A8), in, w * h);
        PENTAX_RD(PENTAX_GPIO(0xD00141A0) + 0x40000000ULL +
                  (hwaddr)bank * PENTAX_GPIO(0xD00141A8) + ysz, in + w * h,
                  w * h / 2);
        n = pentax_h264_frame(in, w, h, o, sz);
        PENTAX_RD(work + 0x40 * bank, vraw, sizeof(vraw));
        if (pentax_h264_fill) {
            n = pentax_h264_pad(o, n, sz, vraw);
        }
        if (pentax_h264_wp + n + 8 > rsize) {
            pentax_h264_wp = 0;  /* never wrap a frame, the ARM can */
        }
        if (n + 8 <= rsize) {    /* else only free the input */
            PENTAX_WR(ring + pentax_h264_wp, o, n);
            memcpy(vs, vraw, 4);                /* frame number */
            stl_be_p(vs + 4, 0x1000000 | (ldl_be_p(vraw + 4) & 0x10000));
            memcpy(vs + 8, vraw + 8, 8);        /* PTS */
            memcpy(vs + 0x10, vraw + 8, 8);     /* DTS = PTS */
            stl_be_p(vs + 0x24, n);
            stl_be_p(vs + 0x28, ring + pentax_h264_wp - work);
            stl_be_p(vs + 0x58, 4);
            PENTAX_WR(work + 0xC00 + 0x60 * bank, vs, sizeof(vs));
            for (k = 0; k < 4; k++) {
                stl_be_p(&nal[k], sz[k]);
            }
            PENTAX_WR(work + 0xAE0800 + 0x40 * bank, nal, sizeof(nal));
            pentax_h264_wp = ROUND_UP(pentax_h264_wp + n, 256);
            if (pentax_h264_n[2] < 16) {
                pentax_h264_q[2][pentax_h264_n[2]++] = bank;
            }
        }
        if (pentax_h264_n[1] < 16) {
            pentax_h264_q[1][pentax_h264_n[1]++] = bank;
        }
        g_free(in);
        g_free(o);
    }
    cpu_enable_ticks();
    pentax_h264_n[0] = 0;
    pentax_h264_sta |= 0x3000;
    pentax_h264_update();
}

static void pentax_h264_cmd(uint32_t cmd)
{
    uint8_t b[6];
    int i, n;

    switch (cmd) {
    case 0x100:                     /* encode / decode set-up */
        pentax_h264_wp = pentax_h264_dserial = pentax_h264_dbusy = 0;
        if (!pentax_h264_dec) {
            hwaddr work = PENTAX_GPIO(0xD0014188) + 0x40000000ULL;
            uint8_t p[6];

            PENTAX_RD(work + 0x2004, p, sizeof(p));
            pentax_h264_avg = lduw_be_p(p + 4);
            pentax_h264_pts = UINT32_MAX;
            qemu_log("pentax-h264: encode rate mode %u peak %u avg %u "
                     "(W+0x2004/6/8)\n", lduw_be_p(p), lduw_be_p(p + 2),
                     pentax_h264_avg);
        }
        memset(pentax_h264_n, 0, sizeof(pentax_h264_n));
        break;
    case 1:                         /* Vraw EncReq: queue the banks */
        if (pentax_h264_dec) {      /* Vcpb DecReq: one stream */
            i = lduw_le_p(H264_W(0x25F9));
            if (i < 0x20 && pentax_h264_n[0] < 16) {
                pentax_h264_q[0][pentax_h264_n[0]++] = i;
            }
            break;
        }
        n = pentax_h264_get(0x25E9, b);
        for (i = 0; i < n && pentax_h264_n[0] < 16; i++) {
            if (b[i] < 0x30) {
                pentax_h264_q[0][pentax_h264_n[0]++] = b[i];
            }
        }
        break;
    case 2:
        if (pentax_h264_dec) {      /* Vcpb Free */
            pentax_h264_put1(0x25FA, pentax_h264_q[1], &pentax_h264_n[1],
                             0x2000);
            break;
        }
        pentax_h264_put(0x25EF, pentax_h264_q[1], &pentax_h264_n[1], 0x2000);
        break;
    case 4:
        if (pentax_h264_dec) {      /* Vdpb DecDone */
            pentax_h264_put1(0x25FC, pentax_h264_q[2], &pentax_h264_n[2],
                             0x1000);
            break;
        }
        pentax_h264_put(0x25F5, pentax_h264_q[2], &pentax_h264_n[2], 0x1000);
        break;
    case 8:                         /* Vstrm Free: clear their valid bit */
        if (pentax_h264_dec) {      /* Vdpb Free: one bank */
            i = lduw_le_p(H264_W(0x25FF));
            pentax_h264_dbusy &= ~(1u << MIN(i, 31));
            n = 1;
            b[0] = i;
            if (pentax_h264_n[0] && pentax_h264_t) {    /* stalled */
                timer_mod(pentax_h264_t, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                          + SCALE_MS);
            }
        } else {
            n = pentax_h264_get(0x25FB, b);
        }
        for (i = 0; i < n; i++) {
            hwaddr a = PENTAX_GPIO(0xD0014188) + 0x40000000ULL + 0xC04 +
                       0x60 * MIN(b[i], 0x2F);
            uint32_t v;

            PENTAX_RD(a, &v, 4);
            v &= ~cpu_to_be32(0x1000000);
            PENTAX_WR(a, &v, 4);
        }
        break;
    case 0x200:                     /* stop */
    case 0x400:
        break;
    case 0x2000:                    /* encode the queued banks */
        if (!pentax_h264_t) {
            pentax_h264_t = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                         pentax_h264_encode, NULL);
        }
        timer_mod(pentax_h264_t, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  SCALE_MS);
        return;
    default:                        /* 0x1000: streams freed, no ack */
        return;
    }
    pentax_h264_sta |= cmd;
    pentax_h264_update();
}

/*
 * Codec stop (FUN_406fe8a4, after request 0x200): two AXI bridge
 * handshakes on GIC 0x48 (ISR FUN_4060e9ac), each waited for with no
 * timeout. 0x2002A100 bits [1:0] = 0 (FUN_4028d0b4) is answered by flag
 * 0x2002A300 bit 16 (enable 0x2002A200, event 0x80000042); then
 * 0x20024104 = 1 (FUN_4028cddc) by 0x20024304 bit 0 (enable 0x20024204,
 * event 0x8000003A). The next codec start (FUN_406fd844; the first one
 * finds the bridge as reset left it and skips this) does 0x20024104 = 1
 * again, then 0x2002A100 = 1, answered by 0x2002A300 bit 0 (enable bit
 * 0, same event). Flags W1C. ponytail: done at once, only these values
 * (the only ones written, K-1 II mmio log).
 */
static uint32_t pentax_axi_a, pentax_axi_b;

static void pentax_axi_update(void)
{
    qemu_set_irq(pentax_irq(0x48),
                 (pentax_axi_a & PENTAX_W20(0x2002A200) & 0x10001) ||
                 (pentax_axi_b & PENTAX_W20(0x20024204) & 1));
}

/*
 * RELC 0x3A000000, GIC 0x69: the LZ77 decompressor (dd_relc.c). KP open
 * 0x4030E4D0 (clock 0x3F000040 bit 4, reset 0x3F00000C bit 4) sets +0
 * bit 0 and spins until it clears (soft reset), then INTE +0xC = 0xF.
 * The firmware update decodes the sub-MCU image with it (KP
 * LoadFirmwareForUser 0x405F8158 -> 0x409782B4; K-1 II FUN_40999FC0):
 * +0x2C = 1, +8 mode bits 0, +0x18 source, +0x20 destination, +0x1C /
 * +0x24 0, then +4 bit 0 starts (self-clearing here) and it waits up to
 * 3 s for any of event flags 7. ISR 0x4030EAD6 (K-1 II FUN_4021103A,
 * handler table 0x41011B88 + 4 x 0x69) tests INTF +0x10 & INTE: bit 2
 * -> flag 2, bit 0 -> flag 4, bit 1 (with +0x2C = 1) or bit 3 -> flag 1,
 * and clears the bit by writing 0 to it. The stream is the update file's
 * format (prime-iv/firmware/pdecomp.py): big-endian u16 block lengths,
 * 0 ends, 0xE000 = 0x6000 stored bytes; each block a 16-bit copy map
 * then literals and 2-byte back-references, ending with a u16 0.
 * The end must come later than the start: the caller starts (0x4030E60C)
 * and only then clears its flags and waits (0x4030E61C), so an end
 * raised at the start write is wiped and the wait times out (seen: the
 * update's "problem with the firmware update file" screen).
 * ponytail: the end is reported as INTF bit 1 (which bit means "done" is
 * not known: the one caller accepts any), 1 ms after the start; no error
 * status, the result registers +0x30 / +0x3C-+0x4C are left alone (read
 * but unused), output is capped at 64 MiB.
 */
static uint8_t *pentax_w3a;
static uint32_t pentax_relc_intf;
static QEMUTimer *pentax_relc_t;

#define RELC_W(o) ((uint32_t)ldl_le_p(pentax_w3a + (o)))

static void pentax_relc_update(void)
{
    qemu_set_irq(pentax_irq(0x69), pentax_relc_intf & RELC_W(0xC) & 0xF);
}

static void pentax_relc_done(void *opaque)
{
    pentax_relc_intf |= 2;
    pentax_relc_update();
}

/*
 * One block of the vendor LZ77 stream (pdecomp.py): N bytes at BLK, a
 * 16-bit copy map then literals and 2-byte back-references, ending with
 * a u16 0. Appends to OUT; false = not a well-formed block (a reference
 * before the start, offset 0, or no terminator in its place).
 */
bool pentax_lz_block(GByteArray *out, const uint8_t *blk, uint32_t n)
{
    uint32_t p = 0, map = 0, mask = 0;

    while (p + 2 < n) {
        if (!mask) {
            map = lduw_be_p(blk + p);
            p += 2;
            mask = 0x8000;
            continue;
        }
        if (map & mask) {
            uint32_t len = (blk[p] & 7) + 3, off, i, b;

            off = (blk[p] & 0xF8) << 5 | blk[p + 1];
            p += 2;
            if (len == 10) {
                do {
                    b = blk[p++];
                    len += b;
                } while (b == 0xFF && p < n);
            }
            if (!off || off > out->len) {
                return false;
            }
            for (i = 0; i < len; i++) {         /* may overlap the cursor */
                g_byte_array_append(out, out->data + out->len - off, 1);
            }
        } else {
            g_byte_array_append(out, blk + p++, 1);
        }
        mask >>= 1;
    }
    return p + 2 == n && !blk[p] && !blk[p + 1];
}

static void pentax_relc_decode(void)
{
    AddressSpace *as = &address_space_memory;
    MemTxAttrs at = MEMTXATTRS_UNSPECIFIED;
    uint32_t src = RELC_W(0x18), dst = RELC_W(0x20);
    GByteArray *out = g_byte_array_new();
    uint8_t *blk = g_malloc(0x8000), hdr[2];

    while (out->len < 64 * MiB) {
        uint32_t n;

        address_space_read(as, src, at, hdr, 2);
        src += 2;
        n = lduw_be_p(hdr);
        if (!n || (n > 0x8000 && n != 0xE000)) {
            break;                              /* end (or not a stream) */
        }
        if (n == 0xE000) {                      /* stored block */
            n = 0x6000;
            address_space_read(as, src, at, blk, n);
            g_byte_array_append(out, blk, n);
            src += n;
            continue;
        }
        address_space_read(as, src, at, blk, n);
        src += n;
        if (!pentax_lz_block(out, blk, n)) {
            break;                              /* corrupt: stop here */
        }
    }
    address_space_write(as, dst, at, out->data, out->len);
    g_byte_array_free(out, true);
    g_free(blk);
}

/* Register-file window hooks (machine.c). */
uint32_t pentax_codec_rd(hwaddr pa, uint32_t val)
{
    if (pa == 0x3A000000) {
        val &= ~1u;                             /* soft reset done */
    }
    if (pa == 0x3A000010) {
        val = pentax_relc_intf;
    }
    if (pa == 0x200E000C) {
        val = pentax_raw_intf;
    }
    if (pa == 0x2413802C) {
        val = pentax_jpg_sta;
    }
    if (pa == 0xD0010034) {
        val = pentax_h264_sta;
    }
    if (pa == 0x2002A300) {
        val = pentax_axi_a;
    }
    if (pa == 0x20024304) {
        val = pentax_axi_b;
    }
    return val;
}

void pentax_codec_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val)
{
    if (pa >= 0x3A000000 && pa < 0x3A000100) {
        pentax_w3a = w->mem + addr - (pa - 0x3A000000);
        if (pa == 0x3A000000) {
            pentax_relc_intf = 0;
            if (pentax_relc_t) {
                timer_del(pentax_relc_t);
            }
        } else if (pa == 0x3A000010) {
            pentax_relc_intf &= val;            /* a 0 bit clears */
        } else if (pa == 0x3A000004 && (val & 1)) {
            stl_le_p(pentax_w3a + 4, val & ~1u);
            pentax_relc_decode();
            if (!pentax_relc_t) {
                pentax_relc_t = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                             pentax_relc_done, NULL);
            }
            timer_mod(pentax_relc_t,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
        }
        pentax_relc_update();
    }
    if (pa == 0xD0010034) {
        pentax_h264_sta &= ~val;
    }
    if (pa == 0xD0010034 || pa == 0xD0010044) {
        pentax_h264_update();
    } else if (pa == 0xD0018000 && !val && lduw_le_p(H264_W(2)) == 0x1F) {
        pentax_h264_sta |= 0x800;               /* start-up done */
        pentax_h264_update();
    } else if (pa == 0xD0018050) {
        pentax_h264_cmd(val);
    } else if (pa == 0xD0014100 || pa == 0xD00141A0) {
        pentax_h264_dec = pa == 0xD0014100; /* only an encode sets 0x1A0 */
    }
    if (pa == 0x2002A300) {
        pentax_axi_a &= ~val;
    } else if (pa == 0x20024304) {
        pentax_axi_b &= ~val;
    } else if (pa == 0x2002A100 && (val & 3) < 2) {
        pentax_axi_a |= val & 1 ? 1 : 0x10000;
    } else if (pa == 0x20024104 && (val & 3) == 1) {
        pentax_axi_b |= 1;
    }
    if (pa == 0x2002A100 || pa == 0x2002A200 || pa == 0x2002A300 ||
        pa == 0x20024104 || pa == 0x20024204 || pa == 0x20024304) {
        pentax_axi_update();
    }
    if (pa == 0x200E0004 || pa == 0x200E000C || pa == 0x200E0040) {
        if (pa == 0x200E000C) {
            pentax_raw_intf &= ~val;
        } else if (pa == 0x200E0004 && (val & 3) == 1) {
            stl_le_p(pentax_w20 + 0xE0060, PENTAX_W20(0x200E004C)); /* CCNT */
            if ((val & 0x700) == 0x600) {
                pentax_raw_decode8();
            } else if (!(val & 0x400)) {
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
