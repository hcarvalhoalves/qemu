/*
 * k1hle: high-level stand-ins that let the K-1 II firmware reach its GUI on
 * the pentax board (see prime-iv/emulator/EMULATION.md). Every job is gone
 * (numbered as they were); only the opt-in first-boot=skip test hooks are
 * left:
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
 * 5a. (gone) Release gate (RGATE): cleared A's release lock in ReleaseCheck
 *    while A had no AF (machine af=0); the board always models the AF
 *    sensor now, and A clears the lock itself (focus priority, MF).
 * 6. (gone) No auto power off: TriggerShutDown 0x404B41B0 returned at once
 *    for cause 1; the same first-boot setup sets Auto Power Off = Off.
 * 7. (gone) Exposure report (CAPT): wrote the recipe's shutter time at
 *    CaptureBayer's entry to a board mailbox; the board now times the
 *    still from the curtain magnets the drive task releases (drive.c).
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
#include <stdio.h>
#include <string.h>
#include <qemu-plugin.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

static int mdl;
static struct qemu_plugin_register *rg[6];
static const char *rn[] = { "r0", "r1", "r2", "r3", "lr", "cpsr" };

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

static void tb_trans(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
    for (size_t i = 0; i < qemu_plugin_tb_n_insns(tb); i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        uint64_t va = qemu_plugin_insn_vaddr(insn);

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
        for (int r = 0; r < 6; r++) {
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
            mdl = 0;
        } else if (!strcmp(argv[i], "model=kp")) {
            mdl = 1;
        } else if (!strcmp(argv[i], "first-boot=skip")) {
            fbskip = true;
        } else {
            fprintf(stderr, "k1hle: bad arg %s\n", argv[i]);
            return -1;
        }
    }
    if (fbskip) {
        qemu_plugin_register_vcpu_init_cb(id, vcpu_init);
        qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans);
    }
    return 0;
}
