/*
 * k1hle: high-level stand-ins that let the K-1 II firmware reach its GUI on
 * the pentax board (see prime-iv/emulator/EMULATION.md). One plugin, two
 * jobs left (numbered as they were; 5a and 7):
 *
 * 1. (gone) The A: drive is a FAT volume in the NAND image (mknand.py) and
 *    the firmware reads it through its own FTL; the plugin used to serve
 *    it from a host directory at CFileSystemService's Open/Close/Read/
 *    Seek/GetSize.
 * 2. (gone) SRIC result OK: the KP's SRIC boots on the board's model (io.c)
 *    as the K-1 II's does; the plugin used to rewrite its NG event 0x11003
 *    to OK 0x11002 at the KP's startup listener 0x404e0088.
 * 3. (gone) First-boot markers: the plugin wrote 0xA55A5AA5 into three
 *    CUserDataInfo flags (0x429ae0e0/e4/f8) on every entry to FUN_40460bf0,
 *    so the GUI started in mode 1, not language select. The launcher now
 *    runs the first-boot setup once on a new NAND (keys/BODY-first-boot.keys)
 *    and the firmware saves the flags itself at the main-switch-off.
 * 4. (gone) Shutter open/close (live view) and 5. (gone) the still's
 *    mirror, exposure and mirror down: both bodies' ReleaseDriveService
 *    task drives them on the board's models (hw/arm/pentax/drive.c, the
 *    reload timers' drive tick and curtain timer) and posts every drive
 *    event and the sequence end itself.
 * 5a. Release gate (RGATE), both bodies: K-1 II ReleaseCheck FUN_402bd9b8
 *    (r4 = this) gets its gate byte +0xf0 cleared at 0x402bdb14 while A
 *    has no AF; the KP's ReleaseCheck FUN_4045eb5c its +0xed at 0x4045f68c.
 *    The byte is A's release lock (CpuCoreState bit 0x21, copied from A,
 *    K-1 II FUN_402be248): with AF (machine af=1) A clears it once AF-S
 *    has focused (focus priority) and in MF, and keeps it set while it
 *    cannot focus (FACT, traced), so it is cleared only while A has no AF
 *    (AfAccessor +0xdb2 / KP +0xda2 = 2, the M100 absent, af=0), where A
 *    never clears it. ponytail: the release gate is forced while A has no
 *    AF (af=0).
 * 6. (gone) No auto power off: TriggerShutDown 0x404B41B0 returned at once
 *    for cause 1; the same first-boot setup sets Auto Power Off = Off.
 * 7. Exposure report, to the board's mechanism mock 0x1F000000 (sensor.c,
 *    u32 words), so the sensor-raw picture follows the shutter and lens the
 *    firmware believes it drove. ponytail: stands in for the shutter
 *    timing and the lens, which the board has neither of.
 *    - At CaptureBayer's entry (FUN_40389180, r1 = the shot's recipe): +0
 *      shutter time in us, +4 f-number x 100. The recipe holds APEX codes,
 *      code = 8 x APEX + 68: Tv at +0x0C, Av at +0x10 (FACT, recipe dumps:
 *      Tv 0x7C 1/125, 0x81 1/200; Av 0x74 F8, 0x79 F10). The ISO, from
 *      the u16 Sv code after Tv, ISO = 100 x 2^((code - 32) / 8) (FACT,
 *      K-1 II dumps: 0x20 ISO 100, 0x28 200, 0x30 400, 0x38 800), is only
 *      logged.
 *    - +8 f-number x 100 of the aperture the LV AE believes the lens is
 *      at, cfg +0x88 (u16, 8 x Av; 0x30 in M at F8, 0x14 in P = wide
 *      open): read at each LV AE run (FUN_40235dfc, cfg = [r0 + 8]) and
 *      taken from r8 at its two stores (strh r8, [r0, #0x88] at
 *      0x402369F8 / 0x40236B44), where the AE also adds the change to the
 *      exposure (FACT), so the lens and the sensor move together; read at
 *      the next run only, the change came about 5 frames after the
 *      compensation and threw the P-mode AE off by up to 3 EV.
 * PENTAX KP 1.31 (model=kp), at the KP addresses in fnpcs[1], found by
 *    matching the K-1 II code.
 *    Job 7: CaptureBayer FUN_40932ca8, Tv at recipe +0x44, Av at +0x48
 *    (1/80 0x77, F6.3 0x6F); LV AE FUN_408ec7f4, cfg = [r0 + 0xC], Av at
 *    +0x84, stores 0x408ED488 / 0x408ED5D4 (by code match with the
 *    K-1 II's).
 * first-boot=skip (opt-in, for tests on a new NAND; off by default): the
 *    old jobs 3 and 6 come back so a camera that never ran its first-boot
 *    setup starts in mode 1 and stays on. MARK writes 0xA55A5AA5 into the
 *    three CUserDataInfo first-boot flags, [[this + 0xa0] + 0xc] + 0x20 /
 *    0x24 / 0x38 as their getters (FUN_4065DA68 ...) read them, on every
 *    entry to the startup mode select (K-1 II FUN_40460BF0, KP 0x404998EC);
 *    APO returns at once from TriggerShutDown (K-1 II 0x404B41B0, KP
 *    0x404A8290) for cause 1, auto power off. ponytail: RAM copy only, as
 *    before, so nothing of it is saved: the setting holds for the runs that
 *    pass the option; the launcher's FIRST_BOOT=skip passes it.
 * Args: model=k1 (default, K-1 II 2.51) or model=kp (KP 1.31), matching
 *       the machine (-M pentax-k1ii / pentax-kp); first-boot=skip.
 * Build: see prime-iv/emulator/EMULATION.md. SPDX-License-Identifier: GPL-2.0-or-later
 */
#include <glib.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <qemu-plugin.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

enum { RGATE, CAPT, LVAE, LVS1, LVS2, NFN };
/* Hook PCs per firmware: [0] K-1 II 2.51, [1] KP 1.31 (model=kp). */
static const uint64_t fnpcs[2][NFN] = {
    { 0x402bdb14, 0x40389180, 0x40235dfc, 0x402369f8, 0x40236b44 },
    { 0x4045f68c, 0x40932ca8, 0x408ec7f4, 0x408ed488, 0x408ed5d4 },
};
/*
 * Hook guard: FNV-1a of the 16 stock bytes at each hooked PC, checked once
 * when the PC is translated. A firmware or patch that changes them is
 * still hooked, so the plugin warns that the change may be bypassed. The
 * warning prints the sum found, which is how a new hook's entry is filled
 * in. ponytail: only the first 16 bytes; no hook replaces a whole
 * function.
 */
static const char *const fnname[NFN] = {
    "RGATE", "CAPT", "LVAE", "LVS1", "LVS2",
};
static const uint32_t fnsum[2][NFN] = {
    { 0x00b3fa9d, 0x191ec52a, 0x99b95b21, 0x3cbfa664, 0x3cbfa664 },
    { 0xdb96b52e, 0xc5668372, 0xede1d0d1, 0xbc27c260, 0xbc27c260 },
};
static uint64_t checked;    /* bit i: fnsum[mdl][i] done */
/*
 * Per-firmware constants (job 7): the Tv and Av bytes in CaptureBayer's
 * recipe and the LV AE's cfg pointer and lens Av.
 */
static const struct {
    uint32_t tv, av, aecfg, aeav;
} mdls[2] = {
    { 0x0c, 0x10, 0x08, 0x88 },
    { 0x44, 0x48, 0x0c, 0x84 },
};
static const uint64_t *fnpc = fnpcs[0];
static int mdl;
static struct qemu_plugin_register *rg[8];
static const char *rn[] = { "r0", "r1", "r2", "r3", "lr", "cpsr", "r4", "r8" };

static uint32_t rdm(uint32_t a)
{
    g_autoptr(GByteArray) b = g_byte_array_new();
    uint32_t v = 0;

    if (qemu_plugin_read_memory_vaddr(a, b, 4)) {
        memcpy(&v, b->data, 4);
    }
    return v;
}

static uint32_t rd(int i)
{
    g_autoptr(GByteArray) b = g_byte_array_new();
    uint32_t v = 0;

    if (qemu_plugin_read_register(rg[i], b) && b->len >= 4) {
        memcpy(&v, b->data, 4);
    }
    return v;
}

static void wr(int i, uint32_t v)
{
    g_autoptr(GByteArray) b = g_byte_array_new();

    g_byte_array_append(b, (guint8 *)&v, 4);
    qemu_plugin_write_register(rg[i], b);
}

static void wrm(uint32_t a, const void *p, size_t n)
{
    g_autoptr(GByteArray) b = g_byte_array_new();

    g_byte_array_append(b, p, n);
    qemu_plugin_write_memory_vaddr(a, b);
}

/* first-boot=skip: [model][0] mode select (MARK), [1] TriggerShutDown (APO) */
static const uint64_t fbpc[2][2] = {
    { 0x40460bf0, 0x404b41b0 }, { 0x404998ec, 0x404a8290 },
};
static bool fbskip;
enum { FB_MARK = 0x100, FB_APO };

static void fb_hit(unsigned int vcpu, void *ud)
{
    if (GPOINTER_TO_INT(ud) == FB_APO) {
        static bool said;
        uint32_t lr = rd(4);

        if (rd(1) != 1) {
            return;                 /* other causes still shut down */
        }
        if (!said) {
            said = true;
            qemu_plugin_outs("k1hle: auto power off skipped\n");
        }
        wr(0, 0);                   /* return 0 to the caller */
        if (lr & 1) {
            wr(5, rd(5) | 0x20);
        }
        qemu_plugin_set_pc(lr & ~1u);
    } else {
        /* obj = [[this + 0xa0] + 0xc], as the flag getters reach it */
        uint32_t obj = rdm(rdm(rd(0) + 0xa0) + 0xc);
        static const uint32_t off[] = { 0x20, 0x24, 0x38 };
        uint32_t v = 0xa55a5aa5;

        if (obj < 0x40000000 || obj >= 0x80000000) {
            return;     /* chain not set up (rdm gives 0 on a fault): skip */
        }
        for (int i = 0; i < 3; i++) {
            wrm(obj + off[i], &v, 4);
        }
    }
}

static void hit(unsigned int vcpu, void *ud)
{
    int fn = GPOINTER_TO_INT(ud);
    uint32_t r1 = rd(1);

    if (fn == RGATE) {
        uint8_t f = 0;

        if (mdl == 1) {
            /*
             * KP: A's release lock (+0xed), cleared only while A has no AF
             * (AfAccessor 0x40202490 -> +0xda2 = 2, the M100 absent, af=0;
             * set at 0x4005a9c8 as on the K-1 II), where A never clears it.
             * With AF A clears it once AF-S has focused (focus priority).
             */
            if ((rdm(0x40202490 + 0xda0) >> 16 & 0xff) == 2) {
                wrm(rd(6) + 0xed, &f, 1);
            }
            return;
        }
        /* +0xf0 only while A has no AF: AfAccessor +0xdb2 = 2 */
        if ((rdm(rdm(0x40185a04) + 0xdb0) >> 16 & 0xff) == 2) {
            wrm(rd(6) + 0xf0, &f, 1);
        }
        return;
    }
    if (fn >= CAPT) {
        static uint32_t lv;
        g_autoptr(GByteArray) b = g_byte_array_new();
        uint32_t m[3], tv;

        if (fn != CAPT) {
            uint32_t cfg = fn == LVAE ? rdm(rd(0) + mdls[mdl].aecfg) : 0;
            uint32_t av = rd(7);            /* at a store, r8 = new Av */

            if (fn == LVAE) {
                if (cfg < 0x40000000 || cfg >= 0x80000000) {
                    return;             /* not set up (rdm gives 0) */
                }
                av = rdm(cfg + mdls[mdl].aeav);
            }
            m[0] = av & 0xffff ? lrint(100 * exp2((av & 0xffff) / 16.0)) : 0;
            if (m[0] == lv) {
                return;                 /* once per change, not per frame */
            }
            lv = m[0];
            g_byte_array_append(b, (guint8 *)m, 4);
            qemu_plugin_write_memory_hwaddr(0x1f000008, b);
            return;
        }
        tv = rdm(r1 + mdls[mdl].tv);        /* u16 Tv, u16 Sv */
        m[0] = lrint(1e6 * exp2((68 - (int)(tv & 0xff)) / 8.0));
        m[1] = lrint(100 * exp2(((int)(rdm(r1 + mdls[mdl].av) & 0xff) - 68)
                                / 16.0));
        g_byte_array_append(b, (guint8 *)m, 8);
        qemu_plugin_write_memory_hwaddr(0x1f000000, b);
        m[2] = lrint(100 * exp2(((int)(tv >> 16 & 0xff) - 32) / 8.0));
        g_autofree char *s = g_strdup_printf(
            "k1hle: still exposure %u us F%.1f ISO %u\n", m[0], m[1] / 100.0,
            m[2]);
        qemu_plugin_outs(s);
    }
}

static void guard(int i, uint64_t va)
{
    g_autoptr(GByteArray) b = g_byte_array_new();
    uint32_t h = 0x811c9dc5;

    if (checked & 1ull << i) {
        return;
    }
    checked |= 1ull << i;
    if (!qemu_plugin_read_memory_vaddr(va, b, 16)) {
        return;
    }
    for (int k = 0; k < 16; k++) {
        h = (h ^ b->data[k]) * 0x01000193;
    }
    if (h != fnsum[mdl][i]) {
        fprintf(stderr, "k1hle: WARNING: firmware differs at hooked PC "
                "0x%08" PRIx64 " (%s, sum 0x%08x, stock 0x%08x): the hook "
                "may bypass the change\n", va, fnname[i],
                h, fnsum[mdl][i]);
    }
}

static void tb_trans(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
    for (size_t i = 0; i < qemu_plugin_tb_n_insns(tb); i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        uint64_t va = qemu_plugin_insn_vaddr(insn);

        for (int f = 0; f < NFN; f++) {
            if (fnpc[f] && va == fnpc[f]) {
                guard(f, va);
                qemu_plugin_register_vcpu_insn_exec_cb(
                    insn, hit, QEMU_PLUGIN_CB_RW_REGS_PC, GINT_TO_POINTER(f));
            }
        }
        for (int k = 0; fbskip && k < 2; k++) {
            if (va == fbpc[mdl][k]) {
                qemu_plugin_register_vcpu_insn_exec_cb(
                    insn, fb_hit, QEMU_PLUGIN_CB_RW_REGS_PC,
                    GINT_TO_POINTER(FB_MARK + k));
            }
        }
    }
}

static void vcpu_init(qemu_plugin_id_t id, unsigned int vcpu)
{
    g_autoptr(GArray) l = qemu_plugin_get_registers();

    for (guint i = 0; i < l->len; i++) {
        qemu_plugin_reg_descriptor *d =
            &g_array_index(l, qemu_plugin_reg_descriptor, i);
        for (int r = 0; r < 8; r++) {
            if (!strcmp(d->name, rn[r])) {
                rg[r] = d->handle;
            }
        }
    }
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id,
                                           const qemu_info_t *info,
                                           int argc, char **argv)
{
    for (int i = 0; i < argc; i++) {
        if (!strcmp(argv[i], "model=k1")) {
            fnpc = fnpcs[mdl = 0];
        } else if (!strcmp(argv[i], "model=kp")) {
            fnpc = fnpcs[mdl = 1];
        } else if (!strcmp(argv[i], "first-boot=skip")) {
            fbskip = true;
        } else {
            fprintf(stderr, "k1hle: bad arg %s\n", argv[i]);
            return -1;
        }
    }
    qemu_plugin_register_vcpu_init_cb(id, vcpu_init);
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans);
    return 0;
}
