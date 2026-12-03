/*
 * PENTAX core: Denali NAND controller and chip, DMA channel 0.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/cutils.h"
#include "hw/core/loader.h"
#include "pentax.h"

/* ---- Denali NAND controller 0x32000000 (data) / 0x32800000 (regs) -------
 * The board boots from the chip (pentax_nand_boot, below), so a run always
 * has nand-image=FILE and the chip answers (see "NAND chip" below). Only
 * blocks out of range answer as a missing chip: every command-DMA
 * descriptor completes at once with INTR TIME_OUT, which the firmware
 * already maps to the error it got after its own 30 ms timeouts.
 * B FUN_40549710 (CDMA mode, DAT_41211e09 == 0): ping-pong descriptors at
 * 0x30004A00/0x30004C00, waits <= 30 ms for status +0x20 bit15 of the slot
 * it reuses (FUN_4054ac38 presets both), builds the descriptor (+0 next,
 * +8 flash ptr, +0x10 cmd 0x2000 read / 0x2100 write, +0x18 mem ptr, +0x20
 * status = 0), then MAP10 writes 0x32000000 = 0x08000000 with data
 * 0x32000010 = 0x80, = descriptor, = 0 (go), and waits for event flags
 * 0x20008 from the ISR: bit 3 = INTR_STATUS0 TIME_OUT -> -6, 0x20000 =
 * 0x32800720 bit1 (CDMA descriptor done). ISR FUN_4054bc30 on GIC 0x66
 * (FUN_4025bb74, verified) reads 0x32800410/0x32800720/0x328007c0 and
 * writes the value back (W1C). Enables: 0x32800420 (INTR_EN0 = 0x6ffd),
 * 0x32800730 (0x7f). Measured before: 477 calls x 30 ms = ~14.3 s of boot.
 * Plain MAP10 DMA (FUN_405499fc) writes data = cmd | 0x2000, mem ptr, 0 and
 * waits for 0x80c (DMA_CMD_COMP / TIME_OUT / UNSUP_CMD) without a usable
 * timeout (it hung once the geometry was valid), same TIME_OUT answer.
 * INTR_STATUS0 bit13 (RST_COMP) always reads 1 for the reset poll
 * FUN_4054955c; it never interrupts.
 * Geometry: B FUN_4054a9c0 reads what the controller auto-detected at reset
 * (PAGES_PER_BLOCK +0x150 must be 32..256, DEVICE_MAIN_AREA_SIZE +0x170,
 * DEVICE_SPARE_AREA_SIZE +0x180; all 0 gave -8, FUN_4054ac38 then skipped
 * the CDMA setup and every access cost the 30 ms timeout). Values are a
 * generic 2 KiB-page SLC part, 64 pages/block, 2048 + 64 bytes
 * (PAGES_PER_BLOCK must be exactly 0x20/0x40/0x80/0x100, FUN_4054a9c0).
 * No dump exists; two firmware facts point to this size: FUN_4025bd00
 * reads block 0 page 0 (a whole page, FUN_4054c088) into a 0x808-byte
 * stack buffer, and the mount's last-page bad-block check is page 0x3F
 * (0x41211E12). An 8 KiB page overflows that buffer once a chip answers.
 * Without an image: ponytail: fail-fast stand-in for a missing chip, not a
 * device model: no data, no chain walk, and RST_COMP stays a constant 1.
 * It cuts B's boot from ~14 s to ~0.15 s, which also shifts the A/B
 * start-up race (A's WaitDspCoreRootFactoryStarted flips between done and
 * timeout with run speed).
 *
 * NAND chip (nand-image=FILE): 1024 blocks x 64 pages x (2048 + 64).
 * FILE is raw pages from block 0 (main then spare, 2112 bytes a page);
 * blocks past its end are erased (all 0xFF). Commands served:
 * - MAP10 0x41 / 0x42 / 0x43: transfer mode spare / main / main+spare
 *   (FUN_405496b4, address 0x08000000).
 * - MAP10 erase, data 1 at the block address (FUN_4054a46c): INTR 0x100.
 * - plain MAP10 DMA (FUN_405499fc: 0x2000 | rw << 8 | pages, mem, 0) in
 *   the current mode: INTR 0x4 (DMA_CMD_COMP). The FTL uses it for spare
 *   reads and bad-block marks (FUN_4054dc80 / FUN_4054dd24, mode 0x41).
 * - CDMA descriptor (FUN_40549710): +8 flash ptr (block << 6 | page |
 *   0x08000000), +0x10 type 0x2000 | rw << 8 | pages, +0x18 main data,
 *   +0x38 metadata, 8 bytes a page. Status +0x20 = 0x8000, 0x720 bit 1.
 * The metadata is what the FTL tags a block with (FUN_4054a0f8 writes the
 * logical block number big-endian in page 0's first two bytes; mount
 * FUN_4054a884 / FUN_4054a6fc reads it back). It is kept in the spare at
 * +0x2C, the offset the driver derives after its bad-block bytes
 * (geometry 0x412A25DC, after BBM +0x2A/+0x2B, which must stay 0xFF).
 * ponytail: no ECC (data comes back exact, status always "no error"), no
 * timing, only the first descriptor of a chain, one mode for all banks,
 * program copies instead of ANDing. FILE holds every byte inverted (XOR
 * 0xFF), so erased flash is zeros on disk and can stay a sparse hole: at
 * load FILE is extended to the whole chip (138 MB apparent) with
 * ftruncate, and an erase punches the block out again (blocks are 33 x
 * 4 KiB, so they align). Every program and erase is written through at
 * once (pwrite, no fsync), so settings survive a kill. A read-only FILE
 * keeps writes in RAM (lost at exit), with a warning. Blocks
 * out of range (the FTL reads unmapped logical blocks as physical 0xFFFF)
 * still answer TIME_OUT, as without an image.
 */
static uint8_t *pentax_w32;           /* 0x32000000 window */
static uint32_t pentax_nand_st0, pentax_nand_cdma, pentax_nand_desc;
char *pentax_nand_path;
bool pentax_nand_strict = true;

#define PENTAX_W32(a) ldl_le_p(pentax_w32 + ((a) - 0x32000000))
#define PENTAX_NAND_BLOCKS 1024
#define PENTAX_NAND_PPB    64
#define PENTAX_NAND_MAIN   2048
#define PENTAX_NAND_SPARE  64
#define PENTAX_NAND_PAGE   (PENTAX_NAND_MAIN + PENTAX_NAND_SPARE)
#define PENTAX_NAND_META   0x2C       /* metadata offset in the spare */

static uint8_t *pentax_nand_blk[PENTAX_NAND_BLOCKS];    /* NULL = erased */
static uint8_t pentax_nand_ff[PENTAX_NAND_PAGE];
static int pentax_nand_fd = -1;                       /* write-through */

static void pentax_nand_inv(uint8_t *p, size_t n)
{
    while (n--) {
        *p++ ^= 0xFF;
    }
}

/* Write page pg (p = its main + spare) through to the image file. */
static void pentax_nand_save(uint32_t pg, const uint8_t *p)
{
    uint8_t inv[PENTAX_NAND_PAGE];

    memcpy(inv, p, sizeof(inv));
    pentax_nand_inv(inv, sizeof(inv));
    if (pentax_nand_fd >= 0 &&
        pwrite(pentax_nand_fd, inv, sizeof(inv),
               (off_t)pg * PENTAX_NAND_PAGE) != PENTAX_NAND_PAGE) {
        warn_report_once("pentax: nand-image: write failed: %s",
                         strerror(errno));
    }
}

/* Deallocate [o, o + n) of the file (4 KiB aligned); false if unsupported. */
static bool pentax_nand_punch(off_t o, off_t n)
{
#if defined(F_PUNCHHOLE)
    fpunchhole_t h = { .fp_offset = o, .fp_length = n };

    return !fcntl(pentax_nand_fd, F_PUNCHHOLE, &h);
#elif defined(FALLOC_FL_PUNCH_HOLE)
    return !fallocate(pentax_nand_fd,
                      FALLOC_FL_PUNCH_HOLE | FALLOC_FL_KEEP_SIZE, o, n);
#else
    return false;
#endif
}

/* Erase block b in the file: a hole, or zeros where holes can't be punched. */
static void pentax_nand_save_erase(uint32_t b)
{
    unsigned i;

    if (pentax_nand_fd < 0 ||
        pentax_nand_punch((off_t)b * PENTAX_NAND_PPB * PENTAX_NAND_PAGE,
                          PENTAX_NAND_PPB * PENTAX_NAND_PAGE)) {
        return;
    }
    for (i = 0; i < PENTAX_NAND_PPB; i++) {
        pentax_nand_save(b * PENTAX_NAND_PPB + i, pentax_nand_ff);
    }
}

void pentax_nand_load(const char *path)
{
    g_autofree gchar *buf = NULL;
    gsize len, b, bs = PENTAX_NAND_PPB * PENTAX_NAND_PAGE;

    if (!g_file_get_contents(path, &buf, &len, NULL) || len % bs ||
        len > PENTAX_NAND_BLOCKS * bs) {
        error_report("pentax: nand-image %s: want whole blocks of %zu bytes"
                     " (at most %d)", path, bs, PENTAX_NAND_BLOCKS);
        exit(1);
    }
    memset(pentax_nand_ff, 0xFF, sizeof(pentax_nand_ff));
    pentax_nand_fd = open(path, O_RDWR);
    /*
     * Punch every all-zero (erased) 4 KiB run back into a hole. APFS fills
     * the gap before any write into a hole with allocated zeros, so a
     * fresh mknand.py image (37 MB used) or a session's writes would
     * otherwise keep growing the file. ponytail: done at load only; a
     * session's fills come back at the next boot.
     */
    for (b = 0; pentax_nand_fd >= 0 && b < len; b += 4096) {
        gsize e = b;

        while (e < len && buffer_is_zero(buf + e, MIN(4096, len - e))) {
            e += 4096;
        }
        if (e > b && !pentax_nand_punch(b, e - b)) {
            break;
        }
        b = e;
    }
    pentax_nand_inv((uint8_t *)buf, len);     /* stored inverted */
    for (b = 0; b < len / bs; b++) {
        gsize i;

        for (i = 0; i < bs && (uint8_t)buf[b * bs + i] == 0xFF; i++) {
        }
        if (i < bs) {               /* keep erased blocks unallocated */
            pentax_nand_blk[b] = g_memdup2(buf + b * bs, bs);
        }
    }
    if (pentax_nand_fd < 0) {
        warn_report("pentax: nand-image %s is not writable (%s): writes stay"
                    " in RAM", path, strerror(errno));
        return;
    }
    if (len < PENTAX_NAND_BLOCKS * bs &&      /* whole chip, as a hole */
        ftruncate(pentax_nand_fd, PENTAX_NAND_BLOCKS * bs)) {
        warn_report("pentax: nand-image %s: cannot extend: %s", path,
                    strerror(errno));
    }
}

/* ---- Boot from the NAND: a model of the pre-loader ----------------------
 * The real boot ROM / IPL that starts the camera is not in any image we
 * have (ARCHITECTURE.md, "How it boots", "The pre-loader"). FACT, the
 * layout the user update writes (B FUN_40514C98 / FUN_40898674, run on
 * this board): block 0 holds a map of 128 u16 physical block numbers at
 * main +0x1000 and a 4-entry map of logical blocks 0x3C..0x3F at +0x800;
 * logical block i (128 KiB of main data, pages in order) is update file
 * bytes 0x200 + i * 0x20000.., in physical blocks 1..0xBF; the stream
 * there is the vendor LZ77 format (pdecomp.py) whose decoded image is what
 * B and A run at 0x40000000 (both cores enter at the body's image B entry).
 * FACT, the KP's factory SD Writer (image +0, 0x400012C8 / 0x40001024):
 * block 0 is the boot block, page 0 a "FUJITSU!" header with NAND and DDR
 * parameters (written at ECC level 4; B reads it back the same way and
 * takes its ECC level from header +0x10C), page 1 (+0x800) the LUT of the
 * "sram code" (at most 4 blocks), page 2 (+0x1000) the LUT of the "sdram
 * code" (at most 128 blocks): 1024 u16 physical blocks each, 0xFFFF
 * filled; bad blocks are skipped by the writers, so the LUT is all the
 * reader needs.
 * INF (the model): the pre-loader follows page 2's LUT, decodes the stream
 * to 0x40000000 and starts the cores, as -bios plain.bin did. The stream
 * must end before logical block 0x3C: page 1 names logical 0x3C..0x3F
 * (the sram-code area; every factory stream ends far below it). A missing
 * or bad map, or a stream the decoder rejects, does not boot: an error and
 * exit 1, no fallback. So does, with nand-strict=on (the default), a stream
 * outside the factory envelope (pentax_nand_envelope, below).
 * ponytail: page 0 is not checked (an update never writes it; the factory
 * values are unknown); page 1 is only checked against page 2; a stored
 * block (0xE000) is 0x6000 bytes, as in every PRIME IV stream; no ECC.
 */
#define PENTAX_NAND_BLK (PENTAX_NAND_PPB * PENTAX_NAND_MAIN)  /* main bytes */
#define PENTAX_IMAGE_MAX (32 * MiB)

static void pentax_nand_main(uint32_t b, uint8_t *dst)
{
    unsigned pg;

    for (pg = 0; pg < PENTAX_NAND_PPB; pg++) {
        memcpy(dst + pg * PENTAX_NAND_MAIN, pentax_nand_blk[b] ?
               pentax_nand_blk[b] + pg * PENTAX_NAND_PAGE : pentax_nand_ff,
               PENTAX_NAND_MAIN);
    }
}

static G_NORETURN void pentax_nand_noboot(const char *why)
{
    error_report("pentax: NAND boot: %s; nothing booted (program the NAND "
                 "with prime-iv/emulator/nandfw.py write)", why);
    exit(1);
}

/*
 * The factory envelope (prime-iv/firmware/envelope.py; FACT, every block
 * of KP 1.11, 1.30, 1.31 and K-1 II 2.51): E2 the blocks decode to 0x8000
 * bytes, then 0x6000 each, the last to at most that and not 0, the first
 * and last being LZ blocks (stored ones sit between); E3 an LZ block is
 * shorter than 0x6000; E4 its 00 00 terminator is under a copy-map bit 1
 * and the map bits after it are 0; E5 no length-extension byte is 0; E7
 * the image is the body's length; E8 the stream is followed by zeros up
 * to logical block 0x3F (file 0x7E0200, the sub-MCU image). INF:
 * the real pre-loader accepts at least this; what else is unknown, so
 * the board refuses it (nand-strict=off boots any stream that decodes).
 */
static G_NORETURN G_GNUC_PRINTF(2, 3)
void pentax_nand_envelope(const char *rule, const char *fmt, ...)
{
    g_autofree char *why = NULL;
    va_list ap;

    va_start(ap, fmt);
    why = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    error_report("pentax: NAND boot: stream outside the factory envelope: "
                 "%s: %s; nothing booted (nand-strict=off skips the check)",
                 rule, why);
    exit(1);
}

/* E4 / E5 on a well-formed LZ block (pentax_lz_block) at offset AT. */
static void pentax_nand_tokens(const uint8_t *blk, uint32_t n, uint32_t at)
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
            bool ext = (blk[p] & 7) == 7;

            p += 2;
            while (ext && p < n) {
                if (!blk[p]) {
                    pentax_nand_envelope("E5", "extension byte 0 at +0x%x",
                                         at + 2 + p);
                }
                ext = blk[p++] == 0xFF;
            }
        } else {
            p++;
        }
        mask >>= 1;
    }
    if (!(map & mask)) {
        pentax_nand_envelope("E4", "block at +0x%x: its terminator's map bit "
                             "is 0", at);
    }
    if (map & (mask - 1)) {
        pentax_nand_envelope("E4", "block at +0x%x: map bits set after its "
                             "terminator", at);
    }
}

void pentax_nand_boot(void)
{
    g_autofree uint8_t *b0 = g_malloc(PENTAX_NAND_BLK);
    g_autofree uint8_t *st = g_malloc(128 * PENTAX_NAND_BLK);
    g_autofree char *why = NULL, *sum = NULL;
    GByteArray *out = g_byte_array_new();
    uint32_t i, p = 0, n = 0, nlz = 0, nraw = 0, last = 0;
    bool lastraw = false;
    uint16_t m[128];
    bool used[0xC0] = {};

    if (!pentax_nand_path) {
        pentax_nand_noboot("no nand-image=");
    }
    pentax_nand_main(0, b0);
    for (i = 0; i < 128; i++) {
        m[i] = lduw_le_p(b0 + 0x1000 + 2 * i);
        if (m[i] == 0xFFFF) {
            pentax_nand_noboot("no firmware map in block 0 (nothing flashed)");
        }
        if (m[i] < 1 || m[i] > 0xBF || used[m[i]]) {
            why = g_strdup_printf("bad map in block 0: logical %u -> "
                                  "physical %u", i, m[i]);
            pentax_nand_noboot(why);
        }
        used[m[i]] = true;
        pentax_nand_main(m[i], st + i * PENTAX_NAND_BLK);
    }
    for (i = 0; i < 4; i++) {
        if (lduw_le_p(b0 + 0x800 + 2 * i) != m[0x3C + i]) {
            pentax_nand_noboot("block 0's maps disagree (+0x800 and the "
                               "128-entry map at +0x1000)");
        }
    }
    while (p + 2 <= 128 * PENTAX_NAND_BLK) {
        uint32_t k = nlz + nraw, at = out->len;
        bool raw;

        n = lduw_be_p(st + p);
        p += 2;
        raw = n == 0xE000;
        if (!n || (n > 0x8000 && !raw)) {
            break;
        }
        n = raw ? 0x6000 : n;
        if (p + n > 128 * PENTAX_NAND_BLK || out->len > PENTAX_IMAGE_MAX) {
            break;
        }
        if (pentax_nand_strict && !raw && n >= 0x6000) {
            pentax_nand_envelope("E3", "block at +0x%x is 0x%x long (an LZ "
                                 "block is < 0x6000)", p - 2, n);
        }
        if (raw) {
            g_byte_array_append(out, st + p, n);
            nraw++;
        } else if (pentax_lz_block(out, st + p, n)) {
            nlz++;
        } else {
            break;
        }
        if (pentax_nand_strict) {
            if (raw && !k) {
                pentax_nand_envelope("E2", "block 0 is stored; the first "
                                     "and last are LZ blocks");
            }
            if (out->len > pentax_body->image_len) {
                pentax_nand_envelope("E7", "image already 0x%x bytes, the "
                                     "body's is 0x%x", out->len,
                                     pentax_body->image_len);
            }
            lastraw = raw;
            if (!raw) {
                pentax_nand_tokens(st + p, n, p - 2);
            }
            if (k && last != (k == 1 ? 0x8000 : 0x6000)) {
                pentax_nand_envelope("E2", "block %u decodes to 0x%x bytes, "
                                     "not 0x%x", k - 1, last,
                                     k == 1 ? 0x8000 : 0x6000);
            }
            last = out->len - at;
            if (last > (k ? 0x6000 : 0x8000)) {
                pentax_nand_envelope("E2", "block %u decodes to 0x%x bytes, "
                                     "over 0x%x", k, last,
                                     k ? 0x6000 : 0x8000);
            }
        }
        p += n;
    }
    if (n || !out->len || out->len > PENTAX_IMAGE_MAX) {
        why = g_strdup_printf("the stream does not decode (block %u at 0x%x)",
                              nlz + nraw, p - 2);
        g_byte_array_free(out, true);
        pentax_nand_noboot(why);
    }
    if (p > 0x3C * PENTAX_NAND_BLK) {
        why = g_strdup_printf("the stream ends at 0x%x, in logical block "
                              "0x3C..0x3F (the sram-code area block 0's "
                              "page 1 names)", p);
        g_byte_array_free(out, true);
        pentax_nand_noboot(why);
    }
    if (pentax_nand_strict && (!last || lastraw)) {
        pentax_nand_envelope("E2", "the last block (%u) %s", nlz + nraw - 1,
                             lastraw ? "is stored; the first and last are "
                             "LZ blocks" : "decodes to 0 bytes");
    }
    if (pentax_nand_strict && out->len != pentax_body->image_len) {
        pentax_nand_envelope("E7", "image 0x%x bytes, the body's is 0x%x",
                             out->len, pentax_body->image_len);
    }
    for (i = p; pentax_nand_strict && i < 0x3F * PENTAX_NAND_BLK; i++) {
        if (st[i]) {
            pentax_nand_envelope("E8", "byte 0x%02x at +0x%x, between the "
                                 "stream end +0x%x and logical block 0x3F "
                                 "(all zero)", st[i], i, p);
        }
    }
    sum = g_compute_checksum_for_data(G_CHECKSUM_SHA256, out->data, out->len);
    info_report("pentax: NAND boot: map in block 0 (logical 0 at physical %u), "
                "stream 0x%x bytes (%u blocks + %u stored), image 0x%x bytes "
                "sha256 %s", m[0], p, nlz, nraw, out->len, sum);
    rom_add_blob_fixed("nand-boot", out->data, out->len, 0x40000000);
    g_byte_array_free(out, true);
}

static void pentax_nand_update(void)
{
    qemu_set_irq(pentax_irq(0x66),
                 (pentax_nand_st0 & PENTAX_W32(0x32800420) & ~0x2000u) ||
                 (pentax_nand_cdma & PENTAX_W32(0x32800730)));
}

/* Page n of flash pointer ptr; NULL when out of range. */
static uint8_t *pentax_nand_page(uint32_t ptr, unsigned n, bool wr)
{
    uint32_t pg = (ptr & 0x07FFFFFF) + n, b = pg / PENTAX_NAND_PPB;

    if (b >= PENTAX_NAND_BLOCKS) {
        return NULL;
    }
    if (!pentax_nand_blk[b]) {
        if (!wr) {
            return pentax_nand_ff;
        }
        pentax_nand_blk[b] = g_malloc(PENTAX_NAND_PPB * PENTAX_NAND_PAGE);
        memset(pentax_nand_blk[b], 0xFF, PENTAX_NAND_PPB * PENTAX_NAND_PAGE);
    }
    return pentax_nand_blk[b] + (pg % PENTAX_NAND_PPB) * PENTAX_NAND_PAGE;
}

static void pentax_nand_dma(hwaddr a, uint8_t *p, unsigned len, bool wr)
{
    if (wr) {
        address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                           p, len);
    } else {
        address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                            p, len);
    }
}

/* Move pages between the chip and memory; false = no such page. */
static bool pentax_nand_xfer(uint32_t ptr, uint32_t cmd, unsigned mode,
                             hwaddr mem, hwaddr meta)
{
    bool wr = cmd & 0x100;
    unsigned i;

    for (i = 0; i < (cmd & 0xFF); i++) {
        uint8_t *p = pentax_nand_page(ptr, i, wr);

        if (!p) {
            return false;
        }
        if (mode != 0x41) {
            pentax_nand_dma(mem, p, PENTAX_NAND_MAIN, wr);
            mem += PENTAX_NAND_MAIN;
        }
        if (mode != 0x42) {
            pentax_nand_dma(mem, p + PENTAX_NAND_MAIN, PENTAX_NAND_SPARE, wr);
            mem += PENTAX_NAND_SPARE;
        }
        if (meta) {
            pentax_nand_dma(meta, p + PENTAX_NAND_MAIN + PENTAX_NAND_META, 8,
                            wr);
            meta += 8;
        }
        if (wr) {
            pentax_nand_save((ptr & 0x07FFFFFF) + i, p);
        }
    }
    return true;
}

static void pentax_nand_map10(uint32_t data)
{
    static unsigned n, mode = 0x42;
    static bool cdma;
    static uint32_t ptr, cmd;
    uint32_t addr = PENTAX_W32(0x32000000);

    if ((addr & 0x0C000000) != 0x08000000) {
        return;                     /* not a MAP10 (command) access */
    }
    if (n == 1) {
        n = 2;                      /* descriptor / memory address */
        pentax_nand_desc = data;
    } else if (data == 0x80 || (data & 0x2000)) {
        n = 1;                      /* CDMA start / DMA command word */
        cdma = data == 0x80;
        ptr = addr;
        cmd = data;
    } else if (n == 2 && data == 0) {
        bool ok = false;

        n = 0;                      /* go */
        if (cdma) {
            uint8_t d[0x40];

            address_space_read(&address_space_memory, pentax_nand_desc,
                               MEMTXATTRS_UNSPECIFIED, d, sizeof(d));
            ok = pentax_nand_path &&
                 pentax_nand_xfer(ldl_le_p(d + 8), lduw_le_p(d + 0x10), 0x42,
                                  (uint32_t)ldl_le_p(d + 0x18),
                                  (uint32_t)ldl_le_p(d + 0x38));
            stw_le_p(d + 0x20, 0x8000);
            address_space_write(&address_space_memory, pentax_nand_desc + 0x20,
                                MEMTXATTRS_UNSPECIFIED, d + 0x20, 2);
            pentax_nand_cdma |= 0x2;  /* descriptor done */
            pentax_nand_st0 |= ok ? 0 : 0x8;          /* TIME_OUT */
        } else {
            ok = pentax_nand_path &&
                 pentax_nand_xfer(ptr, cmd, mode, pentax_nand_desc, 0);
            pentax_nand_st0 |= ok ? 0x4 : 0x8;        /* DMA_CMD_COMP */
        }
        pentax_nand_update();
    } else if (pentax_nand_path && data >= 0x41 && data <= 0x43) {
        mode = data;
    } else if (pentax_nand_path && data == 1) {
        uint32_t b = (addr & 0x07FFFFFF) / PENTAX_NAND_PPB;

        if (b < PENTAX_NAND_BLOCKS) {
            g_free(pentax_nand_blk[b]);
            pentax_nand_blk[b] = NULL;
            pentax_nand_save_erase(b);
        }
        /* ERASE_COMP */
        pentax_nand_st0 |= b < PENTAX_NAND_BLOCKS ? 0x100 : 0x8;
        pentax_nand_update();
    }
}

/* ---- DMA controller 0x33000000, channel 0 (GIC 0x6C) --------------------
 * B FUN_4023a6a8 programs channel n at 0x33000000 + n * 0x30: +0x10 bytes
 * - 1, +0x14 source, +0x18 destination, +0x28 control (bit 28 start, bits
 * 0/1 interrupt enables); +0x30 low nibble = status (8 = done), cleared by
 * the ISR FUN_4023a89c (from FUN_4025bb74 on GIC 0x6C), which calls the
 * channel's callback with it. Only the NAND driver uses channel 0
 * (FUN_405490fc etc.: bounce-buffer copies of partial pages; callback
 * FUN_405490d8 turns 8 into event 0x10000000).
 * ponytail: channel 0 only, one memcpy at start, no width/burst/chaining.
 */
static void pentax_dma0_update(void)
{
    qemu_set_irq(pentax_irq(0x6C), (PENTAX_W32(0x33000030) & 0xF) &&
                                 (PENTAX_W32(0x33000028) & 3));
}

static void pentax_dma0_start(uint32_t ctrl)
{
    /* ponytail: capped at one page + spare (the driver copies partial pages) */
    uint32_t len = MIN(PENTAX_W32(0x33000010), 2047 + 64) + 1;
    g_autofree uint8_t *buf = g_malloc(len);

    address_space_read(&address_space_memory, (uint32_t)PENTAX_W32(0x33000014),
                       MEMTXATTRS_UNSPECIFIED, buf, len);
    address_space_write(&address_space_memory,
                        (uint32_t)PENTAX_W32(0x33000018),
                        MEMTXATTRS_UNSPECIFIED, buf, len);
    stl_le_p(pentax_w32 + 0x1000028, ctrl & ~0x10000000u);
    stl_le_p(pentax_w32 + 0x1000030, (PENTAX_W32(0x33000030) & ~0xFu) | 8);
    pentax_dma0_update();
}

/* Register-file window hooks (machine.c). */
void pentax_nand_win(uint8_t *mem)
{
    pentax_w32 = mem;
    stl_le_p(mem + 0x800150, PENTAX_NAND_PPB);
    stl_le_p(mem + 0x800170, PENTAX_NAND_MAIN);
    stl_le_p(mem + 0x800180, PENTAX_NAND_SPARE);
}

uint32_t pentax_nand_rd(hwaddr pa, uint32_t val)
{
    if (pa == 0x32800410) {
        val = pentax_nand_st0 | 0x2000;
    } else if (pa == 0x32800720) {
        val = pentax_nand_cdma;
    }
    return val;
}

void pentax_nand_wr(hwaddr pa, uint64_t val)
{
    if (pa == 0x32000010) {
        pentax_nand_map10(val);
    } else if (pa == 0x33000028 && (val & 0x10000000) && pentax_nand_path) {
        pentax_dma0_start(val);
    } else if (pa == 0x33000030 || pa == 0x33000028) {
        pentax_dma0_update();
    } else if (pa == 0x32800410 || pa == 0x32800720 ||
               pa == 0x32800420 || pa == 0x32800730) {
        if (pa == 0x32800410) {
            pentax_nand_st0 &= ~val;
        } else if (pa == 0x32800720) {
            pentax_nand_cdma &= ~val;
        }
        pentax_nand_update();
    }
}
