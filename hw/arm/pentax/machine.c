/*
 * PENTAX bodies on the Socionext Milbeaut "PRIME IV" (Cortex-A9 MPCore):
 * the shared machine core. Each body is a machine type of its own over
 * this core (k1ii.c: -M pentax-k1ii, K-1 Mark II fw 2.51; kp.c: -M
 * pentax-kp, KP fw 1.31), and what differs between them is data in its
 * PentaxBody (pentax.h).
 *
 * Memory map from the firmware's own L1 page table (K-1 II @0x40E48000).
 * Real models: Arm A9 MPCore private block (SCU/GIC/timers), PL310, two
 * SDHCI (the card host gets an SD card from -drive if=sd; hw/sd/sdhci.c
 * keeps ADMA2 addresses byte-exact for it). Board models: MFS UART (6 ch,
 * ch5 = console on serial0), IPCU mailboxes with interrupts (soc.c), the
 * body sub-MCU on MFS ch2 + GPIO handshakes, A's DPU IO expander on MFS
 * ch1, EXIU, host keyboard -> body buttons/dials (io.c), a Denali NAND
 * controller with the chip in nand-image= (the board boots from it) and
 * the DMA channel its driver uses (nand.c), the TransRect fill/copy engine, LCD
 * VSYNC and scan-out (NV12 main layer + OSD planes -> a 720x480 console),
 * the IZA image engine (rotate, resize, fill as used by playback;
 * display.c), the RAW, JPEG and H.264 codecs (codec.c) and, for live
 * view and stills, a mock image sensor (frame clock, picture, sensor-raw
 * readout and B2Y development, AE/AWB statistics) and the PPU link
 * (sensor.c). Every other device window is a RAM-like register file
 * (reads return the last value written, 0 by default); a table of
 * overrides forces the bits the firmware polls.
 *
 * Usage: -M pentax-k1ii|pentax-kp[,mmio-log=FILE][,osd-top=0|1]
 *        [,honor-force=0|1][,sensor-raw=FILE]
 *        [,sensor-raw-exposure=T:ISO[:F]][,scene-ev=EV][,nand-image=FILE]
 *        [,nand-strict=on|off]
 *        [,scene-focus=PULSES][,scene-faces=X:Y:W:H[/...]]
 *        [,lens=f50|a|da][,lens-focal=MM]
 *        [,jack=0|1|2|3][,board-id=0..15][,door-open=on|off][,h264-fill=PCT]
 *        [,gps=LAT:LON[:ALT]]
 *        [-drive if=sd,format=raw,file=sd.img]
 *   The board boots from the NAND alone (nand.c, pentax_nand_boot): the
 *   firmware the user update flashed there is decoded to 0x40000000 and
 *   both cores start at the body's image B entry, in Secure SVC, MMU off;
 *   -bios, -kernel and -device loader are refused, and so is loading saved
 *   guest state (-incoming, -loadvm, loadvm, snapshot-load). The gdbstub
 *   and -plugin can still write guest memory: they are debug tools, not
 *   boot paths. mmio-log records every write to the imaging pipeline
 *   windows (0x20000000-0x27FFFFFF, 0xD0000000-0xD00FFFFF except GPIO
 *   0xD0002xxx) as "cpu addr size value lr" (hex).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "cpu.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/loader.h"
#include "hw/arm/machines-qom.h"
#include "hw/cpu/a9mpcore.h"
#include "hw/sd/sdhci.h"
#include "hw/sd/sd.h"
#include "system/blockdev.h"
#include "system/reset.h"
#include "system/system.h"
#include "hw/core/generic-loader.h"
#include "migration/register.h"
#include "exec/icount.h"
#include "qemu/timer.h"
#include "target/arm/cpu-qom.h"
#include "pentax.h"

const PentaxBody *pentax_body;          /* the machine's body */

#define PENTAX_DDR_BASE   0x40000000
#define PENTAX_PERIPHBASE 0xF8100000

static DeviceState *pentax_gic;
static FILE *pentax_mmio_log;
static char *pentax_mmio_log_path;
uint8_t *pentax_w20, *pentax_w2c, *pentax_d0;

qemu_irq pentax_irq(int gic_id)
{
    return qdev_get_gpio_in(pentax_gic, gic_id - 32);
}

uint32_t pentax_lr(void)
{
    return current_cpu ? ARM_CPU(current_cpu)->env.regs[14] : 0;
}

/*
 * Under -icount QEMU runs the cores in turns on one host thread, each turn
 * up to half the virtual time to the next timer deadline (rr TCG).
 * F (-d exec, KP, shift=3): with no timer armed early in boot, core 0
 * (image B) ran about 1.5 M blocks before core 1 (image A) first ran; A
 * then faulted at address 0 in its log writer (0x40029FE4, a ring with no
 * buffer yet) and the KP never booted at shift 0-3 (the K-1 II at 0).
 * INF: on the SoC both cores run at once.
 * ponytail: a timer every PENTAX_QUANTUM_NS bounds a turn; 10 us made the
 * boot about twice as slow, 100 us and 1 ms cost nothing measurable.
 */
#define PENTAX_QUANTUM_NS 100000
static QEMUTimer *pentax_quantum_t;

static void pentax_quantum(void *opaque)
{
    timer_mod(pentax_quantum_t,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PENTAX_QUANTUM_NS);
}

static void pentax_cpu_reset(void *opaque)
{
    CPUState *cs = opaque;

    cpu_reset(cs);
    cpu_set_pc(cs, pentax_body->entry);
}

/*
 * Read overrides inside the register-file windows:
 * read = (stored & keep) | set. Each entry cites the polling code.
 */
static const struct {
    hwaddr addr; uint32_t keep, set; const char *why;
} pentax_ovr[] = {
    /* 0x4067EA58 (FUN_4067ea4c): clears bit0 of +0/+8, waits [+0x24] bit0 */
    { 0x20010024, 0, 0x1, "MXIC TCFMD ready" },
    /* FUN_402229cc/FUN_4021bed0: b7 ready (no timeout), b6 osc OK, b3/4 0 */
    { 0xD0003000, 0, 0xC0, "RTC status" },
    /* 0x40312B08: codec CPU start-up poll waits bits[1:0] == 3 */
    { 0xD0020000, ~3u, 3, "H.264 codec CPU ready" },
    /* FUN_4046a030: sensor serial busy bit31 must read 0 */
    { 0xD000501C, 0x7FFFFFFF, 0, "AFE serial not busy" },
    /* AHIP face-detect init expects version 0x221 (else returns -6) */
    { 0x2414040C, 0, 0x221, "AHIP version" },
    /* LV start resets the AHIP (+0x400 bit 8) and spins until it clears */
    { 0x24140400, ~0x100u, 0, "AHIP reset done" },
    /* IZA start FUN_40303714 waits bit0 (unit-table access ready) per unit */
    { 0x20080020, ~0u, 1, "IZA table ready" },
    /* USB: bit0 = 0 before PHY reset */
    { 0x38010004, ~1u, 0, "USB PHY" },
};

/* ---- RAM-like register-file windows ---------------------------------- */

/*
 * Each unit answers its own registers through a read and a write hook;
 * the register sets are disjoint. The timer and 0x3F000000 reads answer
 * at once, the override table comes last.
 */
static uint64_t pentax_win_read(void *opaque, hwaddr addr, unsigned size)
{
    PentaxWin *w = opaque;
    hwaddr pa = w->base + addr;
    uint32_t val = ldn_le_p(w->mem + addr, size);
    int i;

    if (pentax_af_sync(pa, false)) {
        val = ldn_le_p(w->mem + addr, size);
    }
    if (pentax_soc_rd(pa, &val)) {
        return val;
    }
    if (pa == 0x3F000000) {
        /*
         * B FUN_4023d268 sets bit0, waits for bits 16 and 8, clears bit0,
         * waits for both to drop (verified); "ack follows request" is likely.
         */
        return (val & ~0x10100) | (val & 1 ? 0x10100 : 0);
    }
    val = pentax_display_rd(pa, val);
    val = pentax_codec_rd(pa, val);
    val = pentax_sensor_rd(pa, val);
    val = pentax_io_rd(w, pa, size, val);
    val = pentax_nand_rd(pa, val);
    if (pa == 0x2C01001C) {
        val = pentax_body->thermistor;
    }
    for (i = 0; i < ARRAY_SIZE(pentax_ovr); i++) {
        if (pentax_ovr[i].addr == pa) {
            val = (val & pentax_ovr[i].keep) | pentax_ovr[i].set;
        }
    }
    if (!w->quiet) {
        qemu_log_mask(LOG_UNIMP, "k1ii: rd 0x%08" HWADDR_PRIx "/%u -> 0x%x\n",
                      pa, size, val);
    }
    return val;
}

static void pentax_win_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    PentaxWin *w = opaque;
    hwaddr pa = w->base + addr;
    uint32_t p0b = pentax_d0 ? PENTAX_GPIO(0xD000202C) : 0;
    uint32_t cs0 = pentax_d0 ? PENTAX_GPIO(0xD0002038) : 0;
    uint32_t mag;

    pentax_af_sync(pa, true);
    pentax_drive_sync(pa);
    mag = ldl_le_p(w->mem + (addr & ~3ULL));
    stn_le_p(w->mem + addr, size, val);
    if ((pa & ~3ULL) == 0xD0002004) {
        pentax_drive_magnets(mag, ldl_le_p(w->mem + (addr & ~3ULL)));
    }
    pentax_af_wr(pa);
    pentax_display_wr(w, addr, pa, val);
    pentax_sensor_wr(w, addr, pa, val);
    pentax_codec_wr(w, addr, pa, val);
    pentax_soc_wr(w, addr, pa, val);
    pentax_io_wr(pa, val, p0b, cs0);
    pentax_nand_wr(pa, val);
    /* ponytail: GPIO 0xD0002xxx is bit-banged ~40k writes/s, keep it out */
    if (w->log && pentax_mmio_log && (pa & ~0xfffULL) != 0xD0002000) {
        fprintf(pentax_mmio_log, "%d %08" HWADDR_PRIx " %u %08" PRIx64
                " %08x\n", current_cpu ? current_cpu->cpu_index : -1, pa,
                size, val, pentax_lr());
    }
    if (!w->quiet) {
        qemu_log_mask(LOG_UNIMP, "k1ii: wr 0x%08" HWADDR_PRIx "/%u = 0x%"
                      PRIx64 " lr=%08x\n", pa, size, val, pentax_lr());
    }
}

static const MemoryRegionOps pentax_win_ops = {
    .read = pentax_win_read,
    .write = pentax_win_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8, /* LDRD/STRD, split by impl */
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ---- board ------------------------------------------------------------ */

static MemoryRegion *pentax_ram(const char *name, hwaddr base, uint64_t size)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);

    memory_region_init_ram(mr, NULL, name, size, &error_fatal);
    memory_region_add_subregion(get_system_memory(), base, mr);
    return mr;
}

static SDBus *pentax_sd_bus, *pentax_sd_park[2];
static int pentax_sd_slot;

static void pentax_sd_move(SDBus *from, SDBus *to)
{
    BusChild *kid = QTAILQ_FIRST(&from->qbus.children);

    if (kid) {
        qdev_set_parent_bus(kid->child, &to->qbus, &error_abort);
    }
}

/*
 * SdBusSwitch: put the slot's card on the host, park the other one. The
 * switch only moves the bus lines: the host keeps its power, clock and
 * card-present state, and raises no insert/remove interrupt (B reads card
 * detect from the sub-MCU; with sdbus_reparent_card's eject and insert
 * slot 1 failed to mount: "no card or mount error"). ponytail: the host's
 * card-present bit is the one slot 1 had at reset.
 */
void pentax_sd_switch(int slot)
{
    if (slot != pentax_sd_slot) {
        pentax_sd_move(pentax_sd_bus, pentax_sd_park[pentax_sd_slot]);
        pentax_sd_move(pentax_sd_park[slot], pentax_sd_bus);
        pentax_sd_slot = slot;
    }
}

/*
 * -device devices are created after the board init, so -device loader, which
 * writes guest memory or sets a CPU's PC beside the NAND boot, is refused
 * once the machine is done. device_add refuses it already (no bus, and the
 * board has no hotplug handler); guest-loader fails without an FDT.
 */
static void pentax_refuse_loader(Notifier *n, void *data)
{
    bool ambiguous = false;

    if (object_resolve_path_type("", TYPE_GENERIC_LOADER, &ambiguous) ||
        ambiguous) {
        error_report("pentax: the board boots from its NAND (nand-image=), "
                     "not -device loader");
        exit(1);
    }
}

static Notifier pentax_loader_check = { .notify = pentax_refuse_loader };

/*
 * Saved guest state (-incoming, -loadvm, monitor loadvm, snapshot-load)
 * would put RAM and CPU state the NAND never produced. Every load runs
 * each handler's load_setup before it reads a section, whatever the
 * stream holds, so this one refuses them all. Exit rather than fail:
 * loadvm has already reverted the drives by then.
 */
static int pentax_refuse_loadvm(QEMUFile *f, void *opaque, Error **errp)
{
    error_report("pentax: the board boots from its NAND (nand-image=), "
                 "not from saved guest state");
    exit(1);
}

static const SaveVMHandlers pentax_loadvm_check = {
    .load_setup = pentax_refuse_loadvm,
};

void pentax_init(MachineState *machine, const PentaxBody *body)
{
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *sram, *mr;
    DeviceState *dev, *sdhci;
    DriveInfo *di;
    SysBusDevice *busdev;
    int n;

    pentax_body = body;
    if (pentax_gps_fix && !body->gps) {
        warn_report("pentax: gps= has no effect: this body has no built-in "
                    "GPS (K-1 II only)");
    }
    if (!body->board_id || pentax_board_id == 0xFF) {
        pentax_board_id = body->board_id;
    }
    /* Device windows (page-table "device" sections), lowest priority. */
    static const struct {
        const char *name; hwaddr base; uint64_t size; bool log, quiet;
    } win[] = {
        { "io-20",  0x20000000, 128 * MiB, true,  false },
        { "io-2c",  0x2C000000,  64 * MiB, false, false },
        { "io-31",  0x31000000,   1 * MiB, false, false },
        { "io-32",  0x32000000,  32 * MiB, false, false },
        { "io-36",  0x36000000,  48 * MiB, false, false },
        { "io-3a",  0x3A000000,  32 * MiB, false, false },
        { "io-3f",  0x3F000000,  16 * MiB, false, true  },
        { "io-d0",  0xD0000000,   1 * MiB, true,  false },
        { "io-f8",  0xF8000000,   2 * MiB, false, false }, /* MPCore, L2C */
        { "io-ffe", 0xFFE00000,   2 * MiB, false, false }, /* IPCU on top */
    };

    if (pentax_mmio_log_path) {
        pentax_mmio_log = fopen(pentax_mmio_log_path, "w");
        if (!pentax_mmio_log) {
            error_report("pentax: cannot open %s", pentax_mmio_log_path);
            exit(1);
        }
    }
    for (n = 0; n < ARRAY_SIZE(win); n++) {
        PentaxWin *w = g_new0(PentaxWin, 1);

        w->base = win[n].base;
        w->mem = g_malloc0(win[n].size); /* host commits pages lazily */
        w->log = win[n].log;
        w->quiet = win[n].quiet;
        if (w->base == 0x32000000) {
            pentax_nand_win(w->mem);
        }
        if (w->base == 0x20000000) {
            pentax_w20 = w->mem;
        }
        if (w->base == 0x2C000000) {
            pentax_w2c = w->mem;
        }
        if (w->base == 0xD0000000) {
            pentax_d0 = w->mem;
            /*
             * Power block wake latches (B FUN_40360654: 0xD0004004 bit8 =
             * sw0 ... bit12 = rtc; FUN_4068874c "power monitor : sw0" is
             * the main-switch power-on, sw0 = sw_main, live level
             * 0xD0004008 bit0 in A FUN_4001fe44). Reset value: woken by
             * the main switch. B clears the latches at 0x40360xxx
             * (& 0xffffe0ff), which the register file keeps.
             */
            stl_le_p(w->mem + 0x4004, 0x100);
            /*
             * RTC (B FUN_402229CC reads it, FUN_40222890 sets it): +0x10
             * time h << 16 | m << 8 | s, +0x14 date (year - 2000) << 24 |
             * (month - 1) << 16 | (day - 1) << 8 | weekday. Its backup
             * battery holds 2018-01-01 00:00:00, a Monday, at every power-on.
             * ponytail: it does not tick and a set time lasts one run;
             * upgrade: count virtual seconds and keep the time across runs.
             */
            stl_le_p(w->mem + 0x3014, 18 << 24 | 1);
        }
        mr = g_new(MemoryRegion, 1);
        memory_region_init_io(mr, NULL, &pentax_win_ops, w, win[n].name,
                              win[n].size);
        memory_region_add_subregion_overlap(sysmem, win[n].base, mr, -1000);
    }

    /*
     * SD host controllers, SDHCI layout (verified: "SdHostControllerM7M.cpp"
     * FUN_4028f944 sets clock ctrl 0x2C bit0, polls bit1, then present state
     * 0x24 bit17). Card host 0x36000000 on GIC 0x60 (MediaDriverFactory
     * FUN_4035f7b4 attaches its controller to 0x60, verified); the card is
     * -drive if=sd,index=0 and also shows in the sub-MCU's SD1 detect bit.
     * 0x37000000 is the WLAN SDIO host (likely; no card, IRQ unknown).
     */
    sdhci = sysbus_create_simple(TYPE_SYSBUS_SDHCI, 0x36000000, NULL);
    sysbus_create_simple(TYPE_SYSBUS_SDHCI, 0x37000000, NULL);

    /* RAM. ponytail: all plain RAM, cache attributes ignored. */
    sram = pentax_ram("sram", 0x01000000, 1 * MiB);
    for (n = 1; n <= 2; n++) {
        MemoryRegion *a = g_new(MemoryRegion, 1);
        memory_region_init_alias(a, NULL,
                                 n == 1 ? "sram-alias1" : "sram-alias2",
                                 sram, 0, 1 * MiB);
        memory_region_add_subregion(sysmem, 0x01000000 + n * MiB, a);
    }
    pentax_ram("nc-30", 0x30000000, 16 * MiB);
    pentax_ram("nc-34", 0x34000000, 16 * MiB);
    /* DDR: whole 0x40000000-0xBFFFFFFF range the page table maps (2 GB). */
    pentax_ram("ddr", PENTAX_DDR_BASE, 2 * GiB);
    pentax_ram("nc-c0", 0xC0000000, 256 * MiB);

    /* CPUs */
    for (n = 0; n < machine->smp.cpus; n++) {
        Object *cpuobj = object_new(machine->cpu_type);

        object_property_set_int(cpuobj, "reset-cbar", PENTAX_PERIPHBASE,
                                &error_fatal);
        qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
        qemu_register_reset(pentax_cpu_reset, CPU(cpuobj));
    }
    if (icount_enabled()) {
        pentax_quantum_t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_quantum,
                                        NULL);
        pentax_quantum(NULL);
    }

    /*
     * SCU +0, GIC CPU +0x100, gtimer +0x200, ptimer +0x600, wdt +0x620,
     * dist +0x1000
     */
    dev = qdev_new(TYPE_A9MPCORE_PRIV);
    qdev_prop_set_uint32(dev, "num-cpu", machine->smp.cpus);
    /* firmware enables up to ID 220 */
    qdev_prop_set_uint32(dev, "num-irq", 256);
    busdev = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(busdev, &error_fatal);
    sysbus_mmio_map(busdev, 0, PENTAX_PERIPHBASE);
    for (n = 0; n < machine->smp.cpus; n++) {
        DeviceState *cpudev = DEVICE(qemu_get_cpu(n));
        sysbus_connect_irq(busdev, n, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(busdev, n + machine->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
    }
    pentax_gic = dev;
    sysbus_connect_irq(SYS_BUS_DEVICE(sdhci), 0, pentax_irq(0x60));
    /*
     * Slot n is -drive if=sd,index=n. Both slots share the one host behind
     * SdBusSwitch (B FUN_40291748): GPIO 0xD0002028 bit 1 picks the slot
     * (0 = SD1, 1 = SD2), bit 0 is its enable (active low; ignored). The
     * card of the other slot waits on a bus of its own (pentax_sd_switch).
     */
    pentax_sd_bus = SD_BUS(qdev_get_child_bus(sdhci, "sd-bus"));
    for (n = 0; n < 2; n++) {
        pentax_sd_park[n] = SD_BUS(qbus_new(TYPE_SD_BUS, sdhci,
                                            n ? "sd-slot2" : "sd-slot1"));
        di = drive_get(IF_SD, 0, n);
        if (!di) {
            continue;
        }
        if (n && !body->sd2) {
            error_report("pentax: this body has one card slot");
            exit(1);
        }
        dev = qdev_new(TYPE_SD_CARD);
        qdev_prop_set_drive_err(dev, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
        qdev_realize_and_unref(dev, n ? &pentax_sd_park[1]->qbus
                               : &pentax_sd_bus->qbus, &error_fatal);
        pentax_mcu_sw[1] &= ~(0x30 << 2 * n);   /* present, not locked */
    }
    sysbus_create_simple("l2x0", PENTAX_PERIPHBASE + 0x2000, NULL);

    pentax_soc_init();
    pentax_io_init();
    pentax_sensor_load();
    if (pentax_nand_path) {
        pentax_nand_load(pentax_nand_path);
    }
    pentax_display_init();
    pentax_kbd_init();

    if (machine->firmware || machine->kernel_filename) {
        error_report("pentax: the board boots from its NAND (nand-image=), "
                     "not -bios or -kernel");
        exit(1);
    }
    pentax_nand_boot();
    qemu_add_machine_init_done_notifier(&pentax_loader_check);
    register_savevm_live("pentax-nand-boot", 0, 1, &pentax_loadvm_check, NULL);
}

static char *pentax_get_log(Object *obj, Error **errp)
{
    return g_strdup(pentax_mmio_log_path ? pentax_mmio_log_path : "");
}

static void pentax_set_log(Object *obj, const char *v, Error **errp)
{
    g_free(pentax_mmio_log_path);
    pentax_mmio_log_path = *v ? g_strdup(v) : NULL;
}

static char *pentax_get_sraw(Object *obj, Error **errp)
{
    return g_strdup(pentax_sraw_path ? pentax_sraw_path : "");
}

static void pentax_set_sraw(Object *obj, const char *v, Error **errp)
{
    g_free(pentax_sraw_path);
    pentax_sraw_path = *v ? g_strdup(v) : NULL;
}

static char *pentax_get_ev(Object *obj, Error **errp)
{
    return g_strdup_printf("%g", log2(pentax_ev_q12 / 4096.0));
}

static void pentax_set_ev(Object *obj, const char *v, Error **errp)
{
    char *end;
    double ev = g_ascii_strtod(v, &end);

    if (*end || !(ev >= -12 && ev <= 12)) {
        error_setg(errp, "pentax: scene-ev must be a number in -12..12");
        return;
    }
    pentax_ev_q12 = lrint(4096 * exp2(ev));
}

static char *pentax_get_lens(Object *obj, Error **errp)
{
    return g_strdup(pentax_lens_name());
}

static void pentax_set_lens(Object *obj, const char *v, Error **errp)
{
    if (!pentax_lens_select(v)) {
        error_setg(errp, "pentax: unknown lens '%s'", v);
    }
}

static char *pentax_get_rawexp(Object *obj, Error **errp)
{
    return g_strdup_printf("%g:%g:%g", pentax_sraw_t, pentax_sraw_iso,
                           pentax_sraw_f);
}

/* T:ISO[:F], T in seconds or as 1/N */
static void pentax_set_rawexp(Object *obj, const char *v, Error **errp)
{
    char *end;
    double t = g_ascii_strtod(v, &end), iso = 0, f = 8;

    if (*end == '/' && t == 1) {
        t /= g_ascii_strtod(end + 1, &end);
    }
    if (*end == ':') {
        iso = g_ascii_strtod(end + 1, &end);
    }
    if (*end == ':') {
        f = g_ascii_strtod(end + 1, &end);
    }
    if (*end || !(t > 0 && t < 1e4) || !(iso >= 1 && iso < 1e7) ||
        !(f >= 0.5 && f <= 128)) {
        error_setg(errp, "pentax: sensor-raw-exposure must be T:ISO[:F], T "
                   "in seconds or 1/N (e.g. 1/160:400:8)");
        return;
    }
    pentax_sraw_t = t;
    pentax_sraw_iso = iso;
    pentax_sraw_f = f;
}

static char *pentax_get_faces(Object *obj, Error **errp)
{
    GString *g = g_string_new("");
    int i;

    for (i = 0; i < pentax_nfaces; i++) {
        g_string_append_printf(g, "%s%g:%g:%g:%g", i ? "/" : "",
                               pentax_faces[i][0], pentax_faces[i][1],
                               pentax_faces[i][2], pentax_faces[i][3]);
    }
    return g_string_free(g, false);
}

/* "x:y:w:h[/x:y:w:h...]", each in 0..1 of the picture area; "" = none */
static void pentax_set_faces(Object *obj, const char *v, Error **errp)
{
    g_auto(GStrv) l = g_strsplit(v, "/", 0);
    float f[PENTAX_MAX_FACES][4];
    int n, c;

    for (n = 0; *v && l[n]; n++) {
        if (n == PENTAX_MAX_FACES ||
            sscanf(l[n], "%f:%f:%f:%f%n", &f[n][0], &f[n][1], &f[n][2],
                   &f[n][3], &c) != 4 || l[n][c] ||
            !(f[n][0] >= 0 && f[n][1] >= 0 && f[n][2] > 0 && f[n][3] > 0 &&
              f[n][0] + f[n][2] <= 1 && f[n][1] + f[n][3] <= 1)) {
            error_setg(errp, "pentax: scene-faces must be x:y:w:h[/...] "
                       "inside 0..1 of the picture, at most %d faces",
                       PENTAX_MAX_FACES);
            return;
        }
    }
    memcpy(pentax_faces, f, sizeof(f[0]) * n);
    pentax_nfaces = n;
}

static char *pentax_get_nand(Object *obj, Error **errp)
{
    return g_strdup(pentax_nand_path ? pentax_nand_path : "");
}

static void pentax_set_nand(Object *obj, const char *v, Error **errp)
{
    g_free(pentax_nand_path);
    pentax_nand_path = *v ? g_strdup(v) : NULL;
}

static bool pentax_get_nand_strict(Object *obj, Error **errp)
{
    return pentax_nand_strict;
}

static void pentax_set_nand_strict(Object *obj, bool on, Error **errp)
{
    pentax_nand_strict = on;
}

static char *pentax_get_keys(Object *obj, Error **errp)
{
    return g_strdup(pentax_keys_path ? pentax_keys_path : "");
}

static void pentax_set_keys(Object *obj, const char *v, Error **errp)
{
    g_free(pentax_keys_path);
    pentax_keys_path = *v ? g_strdup(v) : NULL;
}

static char *pentax_get_keys_log(Object *obj, Error **errp)
{
    return g_strdup(pentax_keys_log_path ? pentax_keys_log_path : "");
}

static void pentax_set_keys_log(Object *obj, const char *v, Error **errp)
{
    g_free(pentax_keys_log_path);
    pentax_keys_log_path = *v ? g_strdup(v) : NULL;
}

static bool pentax_get_door(Object *obj, Error **errp)
{
    return !(pentax_mcu_sw[0] & 0x80);
}

static void pentax_set_door(Object *obj, bool open, Error **errp)
{
    pentax_mcu_sw[0] = open ? pentax_mcu_sw[0] & ~0x80
                            : pentax_mcu_sw[0] | 0x80;
}

static char *pentax_get_gps(Object *obj, Error **errp)
{
    return g_strdup_printf("%.6f:%.6f:%g", pentax_gps_pos[0],
                           pentax_gps_pos[1], pentax_gps_pos[2]);
}

/* LAT:LON[:ALT], degrees (S and W negative) and metres */
static void pentax_set_gps(Object *obj, const char *v, Error **errp)
{
    double p[3] = { 0, 0, 0 };
    const char *s = v;
    char *end;
    int n = 0;

    for (;;) {
        p[n] = g_ascii_strtod(s, &end);
        if (end == s || !isfinite(p[n++]) || *end != ':' || n == 3) {
            break;
        }
        s = end + 1;
    }
    /* altitude: 31-bit magnitude in cm (pentax_gps_page0) */
    if (end == s || *end || n < 2 || !isfinite(p[n - 1]) ||
        fabs(p[0]) > 90 || fabs(p[1]) > 180 ||
        fabs(p[2]) > INT32_MAX / 100.0) {
        error_setg(errp, "pentax: gps must be LAT:LON[:ALT] in degrees "
                   "(-90..90, -180..180) and metres (|ALT| < 21474836)");
        return;
    }
    memcpy(pentax_gps_pos, p, sizeof(p));
    pentax_gps_fix = true;
}

static char *pentax_get_stop_on(Object *obj, Error **errp)
{
    return g_strdup(pentax_stop_on ? pentax_stop_on : "");
}

static void pentax_set_stop_on(Object *obj, const char *v, Error **errp)
{
    g_free(pentax_stop_on);
    pentax_stop_on = *v ? g_strdup(v) : NULL;
}

static void pentax_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->max_cpus = 2;
    mc->default_cpus = 2;
    mc->min_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a9");
    object_class_property_add_str(oc, "mmio-log", pentax_get_log,
                                  pentax_set_log);
    object_class_property_set_description(oc, "mmio-log",
        "file receiving every write to the imaging-pipeline windows");
    object_class_property_add_uint8_ptr(oc, "osd-top", &pentax_osd_top,
                                        OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "osd-top",
        "LCD plane drawn on top: 1 = OSD1 (default), 0 = OSD0 (unverified)");
    object_class_property_add_uint8_ptr(oc, "honor-force",
                                        &pentax_honor_force,
                                        OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "honor-force",
        "1 = blank the LCD while 0x200C5410 bit 0 (forced black) is set");
    object_class_property_add_uint32_ptr(oc, "h264-fill", &pentax_h264_fill,
                                         OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "h264-fill",
        "pad each encoded movie frame to this % of the firmware's average "
        "bit rate (0 = off: the mosaic's own size), to test rate patches");
    object_class_property_add_str(oc, "sensor-raw", pentax_get_sraw,
                                  pentax_set_sraw);
    object_class_property_set_description(oc, "sensor-raw",
        "the image sensor's Bayer frame (live view and stills): u16 LE "
        "samples, row-major, a body's full stored raw frame from a DNG "
        "(K-1 II 7392x4950, KP 6112x4060); default: colour bars in the "
        "body's frame");
    object_class_property_add_str(oc, "sensor-raw-exposure", pentax_get_rawexp,
                                  pentax_set_rawexp);
    object_class_property_set_description(oc, "sensor-raw-exposure",
        "the sensor-raw frame's own exposure T:ISO[:F] (its DNG ExposureTime, "
        "ISO and FNumber, e.g. 1/160:400:8; default 1/125:100:8): the frame "
        "is scaled by the programmed exposure over this");
    object_class_property_add_uint32_ptr(oc, "sensor-raw-black",
                                         &pentax_sraw_black,
                                         OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "sensor-raw-black",
        "the sensor-raw frame's black level (its DNG BlackLevel, default "
        "64); the frame is rebased to black 64 at load");
    object_class_property_add_uint8_ptr(oc, "jack", &pentax_mcu_sw[4],
                                        OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "jack",
        "KP only: the plug in the cable switch / microphone jack, sent as "
        "sub-MCU CpuSwitch byte 4: 0 (default) = none, 1 = a plug, "
        "2 = cable switch, 3 = microphone (status screen icon)");
    object_class_property_add_bool(oc, "door-open", pentax_get_door,
                                   pentax_set_door);
    object_class_property_set_description(oc, "door-open",
        "on = the card door is open at power-on (sub-MCU CpuSwitch byte 0 "
        "bit 7; KP also GPIO P9.1); default off. Key D opens or closes it "
        "while the camera runs");
    object_class_property_add_str(oc, "gps", pentax_get_gps, pentax_set_gps);
    object_class_property_set_description(oc, "gps",
        "K-1 II only: the built-in GPS has a 3D fix at LAT:LON[:ALT] "
        "(degrees, S and W negative; metres) once it is switched on (GPS "
        "button H or the menu); default: no fix");
    object_class_property_add_uint8_ptr(oc, "board-id", &pentax_board_id,
                                        OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "board-id",
        "KP only: the board ID its GPIO straps read (BoardVer), 0-15; "
        "default 15 as on a production body; 0 takes the firmware's ID-0 "
        "paths: no mirror or shutter drives, and the AE-sensor services "
        "stay off (blank viewfinder P / Tv / Av readouts)");
    object_class_property_add_uint32_ptr(oc, "scene-focus", &pentax_af_focus,
                                         OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "scene-focus",
        "the lens position at which the subject is sharp, in AF "
        "motor pulses from the infinity end (0-1200, default 400); "
        "settable at run time (qom-set, or keys N / B: 50 pulses nearer / "
        "farther, 10 with Shift)");
    object_class_property_add_str(oc, "lens", pentax_get_lens,
                                  pentax_set_lens);
    object_class_property_set_description(oc, "lens",
        "the lens on the mount: f50 (default, the firmware's own test "
        "vector, an F 50mm F1.4), a (an A lens: no ROM, MF, F1.4-F22) or "
        "da (a DA-style zoom ROM, focal length from lens-focal)");
    object_class_property_add_uint32_ptr(oc, "lens-focal", &pentax_lens_focal,
                                         OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "lens-focal",
        "lens=da: the zoom's focal length in mm (default 35, at most "
        "2520; the camera reads under 10 as 0 mm); settable at run time "
        "(qom-set /machine lens-focal 55), read at the firmware's next "
        "lens detection");
    object_class_property_add_str(oc, "scene-ev", pentax_get_ev,
                                  pentax_set_ev);
    object_class_property_set_description(oc, "scene-ev",
        "scene brightness in EV (default 0) for the LV picture and the AE "
        "statistics; settable at run time (qom-set /machine scene-ev 2)");
    object_class_property_add_str(oc, "scene-faces", pentax_get_faces,
                                  pentax_set_faces);
    object_class_property_set_description(oc, "scene-faces",
        "faces the live-view face detector reports, as x:y:w:h[/...] in "
        "0..1 of the sensor-raw picture area (default none); settable at "
        "run time");
    object_class_property_add_str(oc, "nand-image", pentax_get_nand,
                                  pentax_set_nand);
    object_class_property_set_description(oc, "nand-image",
        "raw NAND pages (2048 + 64 bytes, from block 0) the chip answers"
        " with; programs and erases are written back to it (default: no chip)");
    object_class_property_add_bool(oc, "nand-strict", pentax_get_nand_strict,
                                   pentax_set_nand_strict);
    object_class_property_set_description(oc, "nand-strict",
        "on (default) = boot only a stream inside the factory envelope "
        "(prime-iv/firmware/envelope.py); off = any stream that decodes");
    object_class_property_add_str(oc, "keys", pentax_get_keys,
                                  pentax_set_keys);
    object_class_property_set_description(oc, "keys",
        "key script on the virtual clock: lines \"MS KEY [down|up]\", MS "
        "virtual ms from power-on, KEY a QKeyCode name (no down/up: held "
        "100 ms), \"MS quit [STATUS]\" and \"wait MS TEXT\" (wait at most "
        "MS for a console line holding TEXT; later MS count from it); with "
        "-icount sleep=off a run with keys replays exactly");
    object_class_property_add_str(oc, "keys-log", pentax_get_keys_log,
                                  pentax_set_keys_log);
    object_class_property_set_description(oc, "keys-log",
        "file receiving every key the board gets, in the keys format");
    object_class_property_add_str(oc, "stop-on", pentax_get_stop_on,
                                  pentax_set_stop_on);
    object_class_property_set_description(oc, "stop-on",
        "end the run (exit status 0) on a console line holding TEXT; "
        "several as TEXT;TEXT");
}

/* The abstract parent of every body's machine type (k1ii.c, kp.c). */
static const TypeInfo pentax_common_type = {
    .name = TYPE_PENTAX_MACHINE,
    .parent = TYPE_MACHINE,
    .abstract = true,
    .class_init = pentax_class_init,
    .interfaces = arm_machine_interfaces,
};

static void pentax_register_types(void)
{
    type_register_static(&pentax_common_type);
}
type_init(pentax_register_types)
