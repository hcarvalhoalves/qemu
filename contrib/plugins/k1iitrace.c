/*
 * k1iitrace: QEMU TCG plugin, logs registers when listed PCs execute.
 *   -plugin ./libk1iitrace.dylib,pc=0x4067b248,pc=0x4049d6a8,lr0=0x400f5a04
 *   pc=ADDR   log "cpu pc r0 r1 r2 r3 sp lr cpsr" every time ADDR executes
 *   lr0=ADDR  same, but only when lr == 0 or the T bit is set at ADDR
 *   wlo=A,whi=B,wcpu=N  log stores by vCPU N into [A,B) (first hit per PC)
 *   ring=ADDR when ADDR executes, dump that vCPU's last 256 TB start PCs
 *   wzero=1   with wlo/whi: log every store of 0 instead (value-filtered)
 * Output goes to the QEMU log (-D file, needs -d plugin).
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include <glib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <qemu-plugin.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

#define MAXPC 64
#define MAXCPU 4
static uint64_t pcs[MAXPC];
static int lr0[MAXPC], npc;
static const char *names[] = { "r0", "r1", "r2", "r3", "sp", "lr", "cpsr" };
#define NREG 7
static struct qemu_plugin_register *reg[MAXCPU][NREG];
static bool have[MAXCPU][NREG]; /* handles can be NULL (r0 = gdb reg 0) */

static void vcpu_init(qemu_plugin_id_t id, unsigned int vcpu)
{
    g_autoptr(GArray) l = qemu_plugin_get_registers();

    for (guint i = 0; i < l->len; i++) {
        qemu_plugin_reg_descriptor *rd =
            &g_array_index(l, qemu_plugin_reg_descriptor, i);
        for (int r = 0; r < NREG; r++) {
            if (vcpu < MAXCPU && !strcmp(rd->name, names[r])) {
                reg[vcpu][r] = rd->handle;
                have[vcpu][r] = true;
            }
        }
    }
}

static uint32_t rd32(unsigned vcpu, int r)
{
    g_autoptr(GByteArray) b = g_byte_array_new();
    uint32_t v = 0;

    if (have[vcpu][r] && qemu_plugin_read_register(reg[vcpu][r], b)) {
        memcpy(&v, b->data, b->len < 4 ? b->len : 4);
    }
    return v;
}

static void exec_cb(unsigned int vcpu, void *udata)
{
    int i = GPOINTER_TO_INT(udata);
    uint32_t v[NREG];
    char s[160];

    if (vcpu >= MAXCPU) {
        return;
    }
    for (int r = 0; r < NREG; r++) {
        v[r] = rd32(vcpu, r);
    }
    if (lr0[i] && v[5] != 0 && !(v[6] & 0x20)) {
        return;
    }
    snprintf(s, sizeof(s), "k1t cpu%u pc=%08x r0=%08x r1=%08x r2=%08x r3=%08x "
             "sp=%08x lr=%08x cpsr=%08x\n", vcpu, (uint32_t)pcs[i], v[0], v[1],
             v[2], v[3], v[4], v[5], v[6]);
    qemu_plugin_outs(s);
}

static uint64_t wlo, whi;
static int wcpu = -1, wzero;
static GHashTable *wseen;
static GMutex wlock;

static void mem_cb(unsigned int vcpu, qemu_plugin_meminfo_t info,
                   uint64_t va, void *udata)
{
    char s[128];
    gboolean fresh;

    if ((int)vcpu != wcpu || va < wlo || va >= whi ||
        !qemu_plugin_mem_is_store(info)) {
        return;
    }
    if (wzero) {
        qemu_plugin_mem_value mv = qemu_plugin_mem_get_value(info);

        fresh = mv.data.u64 == 0; /* ponytail: union read, fine for <= 8 bytes */
    } else {
        g_mutex_lock(&wlock);
        fresh = g_hash_table_add(wseen, udata);
        g_mutex_unlock(&wlock);
    }
    if (fresh) {
        snprintf(s, sizeof(s), "k1t store cpu%u pc=%08x addr=%08x\n", vcpu,
                 (uint32_t)GPOINTER_TO_SIZE(udata), (uint32_t)va);
        qemu_plugin_outs(s);
    }
}

#define RING 256
static uint64_t ringpc = 1;
static uint32_t ring[MAXCPU][RING];
static unsigned ringpos[MAXCPU];

static void tb_exec(unsigned int vcpu, void *udata)
{
    if (vcpu < MAXCPU) {
        ring[vcpu][ringpos[vcpu]++ % RING] = GPOINTER_TO_SIZE(udata);
    }
}

static void ring_dump(unsigned int vcpu, void *udata)
{
    GString *g = g_string_new(NULL);

    g_string_append_printf(g, "k1t ring cpu%u (oldest first):", vcpu);
    for (unsigned k = 0; k < RING; k++) {
        g_string_append_printf(g, " %08x",
                               ring[vcpu][(ringpos[vcpu] + k) % RING]);
    }
    g_string_append(g, "\n");
    qemu_plugin_outs(g->str);
    g_string_free(g, TRUE);
}

static void tb_trans(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
    size_t n = qemu_plugin_tb_n_insns(tb);

    if (ringpc != 1) {
        uint64_t v = qemu_plugin_tb_vaddr(tb);

        qemu_plugin_register_vcpu_tb_exec_cb(tb, tb_exec, QEMU_PLUGIN_CB_NO_REGS,
                                             GSIZE_TO_POINTER(v));
        if (v == ringpc) {
            qemu_plugin_register_vcpu_tb_exec_cb(tb, ring_dump,
                                                 QEMU_PLUGIN_CB_NO_REGS, NULL);
        }
    }

    for (size_t k = 0; k < n; k++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, k);
        uint64_t va = qemu_plugin_insn_vaddr(insn);

        if (wcpu >= 0) {
            qemu_plugin_register_vcpu_mem_cb(insn, mem_cb, QEMU_PLUGIN_CB_NO_REGS,
                                             QEMU_PLUGIN_MEM_W,
                                             GSIZE_TO_POINTER(va));
        }

        for (int i = 0; i < npc; i++) {
            if (pcs[i] == va) {
                qemu_plugin_register_vcpu_insn_exec_cb(insn, exec_cb,
                    QEMU_PLUGIN_CB_R_REGS, GINT_TO_POINTER(i));
            }
        }
    }
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id,
                                           const qemu_info_t *info,
                                           int argc, char **argv)
{
    for (int i = 0; i < argc && npc < MAXPC; i++) {
        if (!strncmp(argv[i], "pc=", 3)) {
            pcs[npc++] = strtoull(argv[i] + 3, NULL, 0);
        } else if (!strncmp(argv[i], "lr0=", 4)) {
            lr0[npc] = 1;
            pcs[npc++] = strtoull(argv[i] + 4, NULL, 0);
        } else if (!strncmp(argv[i], "wlo=", 4)) {
            wlo = strtoull(argv[i] + 4, NULL, 0);
        } else if (!strncmp(argv[i], "whi=", 4)) {
            whi = strtoull(argv[i] + 4, NULL, 0);
        } else if (!strncmp(argv[i], "ring=", 5)) {
            ringpc = strtoull(argv[i] + 5, NULL, 0);
        } else if (!strncmp(argv[i], "wzero=", 6)) {
            wzero = atoi(argv[i] + 6);
        } else if (!strncmp(argv[i], "wcpu=", 5)) {
            wcpu = atoi(argv[i] + 5);
        } else {
            fprintf(stderr, "k1iitrace: bad arg %s\n", argv[i]);
            return -1;
        }
    }
    wseen = g_hash_table_new(NULL, NULL);
    qemu_plugin_register_vcpu_init_cb(id, vcpu_init);
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans);
    return 0;
}
