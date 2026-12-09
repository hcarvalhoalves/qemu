/*
 * PENTAX core: reload timers, IPCU mailboxes, MFS UART, F_I2C.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "chardev/char-fe.h"
#include "hw/core/cpu.h"
#include "system/system.h"
#include "pentax.h"

/*
 * 0x2C011000 timer block, 10 channels at +n*0x10 (ctrl +0, count +4,
 * reload +8).
 * A FUN_4001c1f8 (delay) loads a channel then polls ctrl bit2 (0x400F68CC),
 * the underflow flag UF. UF sets once a started channel (CNTE + TRG) has
 * counted (reload + 1) ticks and stays set until written 0 (pentax_tmr_uf).
 * It used to read always set: every such wait ended at once, e.g. KP A's
 * IPCU send waits up to 100 ms (0x400AF08C, timer 0x4003CAE8) for B's ack
 * of the last message, then overwrote it unread, so B missed one of A's two
 * key reports per scan and with them e-dial detents (B takes a detent only
 * when two reports in a row carry it).
 * A FUN_4001e070/FUN_4001e08c read ch6 (+0x64) as a free-running timebase
 * with timeout = ms * 27000 (constant 0x6978 verified) => 27 MHz (likely).
 * Count source (ctrl bits 11-10, CSL): 0 is 27 MHz, 1 / 4 and 2 / 32 (INF,
 * from K-1 II B's loads: FUN_4035D790 writes ctrl 0x1002 and us x 27,
 * FUN_4035D848 0x1802 and ms x 843.5, and the drive task's curtain timer
 * at 1/125 s ctrl 0x1402 and 0xCDC0, 7.8 ms at 27 MHz / 4); 3 counts
 * events (below).
 * ponytail: a started channel counts down from its reload on the virtual
 * clock at the rate of its count source (pentax_tmr_left); one never
 * started reads a free-running down count; interrupts only on the
 * channels the body lists (below).
 * PENTAX_TMR_HZ is the calibration knob.
 * Two reads never return the same value: TCG can run the code between two
 * reads within one 37 ns tick, and A's elapsed time (FUN_400298F0, ts - now
 * - 1 when now >= ts) then wraps to 159 s, so AfMotor's stall check
 * (FUN_4005087C, ts just set by FUN_400508C0) stopped drives at random.
 */
#define PENTAX_TMR_HZ 27000000ULL

/* the count source's divider of a channel's ctrl (CSL 3 counts events) */
static unsigned pentax_tmr_div(uint32_t ctrl)
{
    static const uint8_t div[4] = { 1, 4, 32, 1 };

    return div[ctrl >> 10 & 3];
}

static uint32_t pentax_tmr_count(int ch, uint32_t ctrl)
{
    static uint32_t last[10];
    uint32_t v = ~(uint32_t)muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                     PENTAX_TMR_HZ,
                                     NANOSECONDS_PER_SECOND *
                                     (uint64_t)pentax_tmr_div(ctrl));

    if ((int32_t)(v - last[ch]) >= 0) {
        v = last[ch] - 1;               /* down counter: one tick at least */
    }
    return last[ch] = v;
}

/*
 * Reload-timer underflow interrupts, GIC 0x80 + channel, only on the
 * channels in PentaxBody.tmr_irqs (why: kp.c). The ISR needs UF (bit 2)
 * and INTE, then writes UF = 0, which drops the line
 * here, (reload + 1) counts after the start.
 * The request is the level UF & INTE: a write that sets INTE while UF is
 * still latched raises it again. Image A flips ch1's INTE off and on
 * every ~9.5 us (FACT, timer traces; INF: a polling loop, the writer is
 * not identified), on only ~2 us of that; under icount
 * the 1 ms underflows phase-locked to the off window and were dropped for
 * 8-39 ms in a row, so A missed B's capture phase 6 (SRAM 0x0100FC01),
 * kept 0x40182525 set and never reported the release: LV entry stalled
 * (K-1 II no LV still, KP stuck in mode 2). Event-count channels do not
 * keep the latch (pentax_tmr_pulse), so they are left out.
 * The AF hardware adds ch1, A's 1 ms AF tick (io.c, AF hardware), ch2,
 * the AF motor's pulse counter, and ch5, AfMotor's control tick (GIC 0x85,
 * AfMotor OnInterrupt FUN_40051634; af.c).
 * Event-count mode (ctrl bits 11-10 = 3; A's AF motor writes 0xC8F, then
 * reload 0xFFFF): the channel counts the TIN pin's edges down from the
 * reload value and reads give that count (INF: FM3-style reload timer CSL).
 */
static QEMUTimer *pentax_tmr_t[10];
static uint8_t *pentax_tmr_mem;           /* io-2c window at 0x2C011000 */
static uint32_t pentax_tmr_ev[10];        /* event-count mode counts */
static int64_t pentax_tmr_due[10];        /* next underflow (ns), 0 = none */
static bool pentax_tmr_uf[10];            /* UF latch */
static int64_t pentax_tmr_held[10];       /* count held by CNTE off, or -1 */

static int64_t pentax_tmr_period(uint8_t *mem, int ch)
{
    return muldiv64(((uint32_t)ldl_le_p(mem + ch * 16 + 8) + 1ULL) *
                    pentax_tmr_div(ldl_le_p(mem + ch * 16)),
                    NANOSECONDS_PER_SECOND, PENTAX_TMR_HZ);
}

/* UF of channel ch now; ctrl = its ctrl register. */
static bool pentax_tmr_uf_now(uint8_t *mem, int ch, uint32_t ctrl)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), p;

    if (pentax_tmr_due[ch] && now >= pentax_tmr_due[ch]) {
        pentax_tmr_uf[ch] = true;
        p = pentax_tmr_period(mem, ch);
        pentax_tmr_due[ch] = ctrl & 0x10 ?      /* RELD: the next one */
            now + p - (now - pentax_tmr_due[ch]) % p : 0;
        if (!pentax_tmr_due[ch]) {
            /* one-shot: reloaded and stopped (INF, see pentax_tmr_left) */
            pentax_tmr_held[ch] = ldl_le_p(mem + ch * 16 + 8);
        }
    }
    return pentax_tmr_uf[ch];
}

static bool pentax_tmr_evmode(int ch)
{
    return pentax_tmr_mem &&
           (ldl_le_p(pentax_tmr_mem + ch * 16) >> 10 & 3) == 3;
}

/* n edges on channel ch's TIN pin */
void pentax_tmr_pulse(int ch, unsigned n)
{
    uint32_t c;

    if (!pentax_tmr_evmode(ch)) {
        return;
    }
    c = ldl_le_p(pentax_tmr_mem + ch * 16);
    for (; n && (c & 2); n--) {
        if (pentax_tmr_ev[ch]-- == 0) {
            pentax_tmr_ev[ch] = ldl_le_p(pentax_tmr_mem + ch * 16 + 8) &
                                0xFFFF;
            if (c & 8) {
                qemu_set_irq(pentax_irq(0x80 + ch), 1);
            }
        }
    }
}

/*
 * The count of a started channel: from the reload value down to 0 within
 * each period, (reload + 1) counts to the underflow. KP B's release-drive
 * timer (ch4, FUN_40370788) takes its elapsed time as (reload - count) / 27
 * + the periods counted in its ISR; with the free-running count it read
 * 1.8 s at the first tick and the drive task cut every run as a "SEQUENCE
 * TIMEOUT" (190 ms). CNTE off holds the count (pentax_tmr_held): the
 * same timer's stop takes its elapsed time from it. A one-shot channel
 * holds its reload value after the underflow (INF: the ISR adds the whole
 * period, so (reload - count) must then be 0). Two reads in a row still
 * differ (above).
 */
static uint32_t pentax_tmr_left(int ch)
{
    static uint32_t last[10];
    uint32_t c = ldl_le_p(pentax_tmr_mem + ch * 16);
    int64_t ns = pentax_tmr_due[ch] - qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t n = muldiv64(MAX(ns, 0), PENTAX_TMR_HZ,
                          NANOSECONDS_PER_SECOND *
                          (uint64_t)pentax_tmr_div(c));
    uint32_t v = n ? n - 1 : 0;

    if (v == last[ch] && v) {
        v--;
    }
    return last[ch] = v;
}

static void pentax_tmr_arm(int ch)
{
    timer_mod(pentax_tmr_t[ch], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              pentax_tmr_period(pentax_tmr_mem, ch));
}

static void pentax_tmr_fire(void *opaque)
{
    int ch = (intptr_t)opaque;
    uint32_t c = ldl_le_p(pentax_tmr_mem + ch * 16);

    pentax_tmr_uf[ch] = true;
    if (c & 8) {
        qemu_set_irq(pentax_irq(0x80 + ch), 1);
    }
    if (c & 0x10) {
        pentax_tmr_arm(ch);
    }
}

static void pentax_tmr_write(uint8_t *mem, int ch, uint32_t c)
{
    pentax_tmr_mem = mem;
    if (!pentax_tmr_t[ch]) {
        pentax_tmr_t[ch] = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_tmr_fire,
                                        (void *)(intptr_t)ch);
    }
    if (!(c & 4) || !(c & 8)) {
        qemu_set_irq(pentax_irq(0x80 + ch), 0);
    } else if (pentax_tmr_uf[ch] && !pentax_tmr_evmode(ch)) {
        qemu_set_irq(pentax_irq(0x80 + ch), 1);
    }
    if (!(c & 2) || pentax_tmr_evmode(ch)) {
        timer_del(pentax_tmr_t[ch]);
        if ((c & 3) == 3) {
            pentax_tmr_ev[ch] = ldl_le_p(mem + ch * 16 + 8) & 0xFFFF;
        }
    } else if (c & 1) {
        stl_le_p(mem + ch * 16, c & ~1u);   /* TRG reads 0 (inferred) */
        pentax_tmr_arm(ch);
    }
}

/* ---- IPCU 0xFFF50000 ---------------------------------------------------
 * Verified from B FUN_4049d49c (send) / FUN_4049d598 (IRQ 0x3C, line 12)
 * and A FUN_400d7f50 (IRQ 0x3D, line 13); both images use mailbox 3.
 * Mailbox n at 0xFFF50100 + n*0x80: +0 SRC (claim = write 1<<line, read
 * back; 0 frees), +4 MODE, +8 SEND bit0, +0x10 DSET (dest lines), +0x14
 * receiver ack (1<<line), +0x34 sender ack-clear (written with +0x38),
 * +0x40 count, +0x44.. data. Line status 0xFFF50080 + 4*line: bits[11:0]
 * mailbox offset, bit12 message, bit13 ack. 0xFFF50900 bit n: SRC(n) != 0.
 * Line L -> GIC ID 0x30 + L (verified for 12/13, likely for the rest).
 * The same SRC registers serve as inter-core locks (0x402460C4 slot 2 ID
 * 0x4000, 0x400D8270 ID 0x8000, 0x400D7E8C ID 1<<r8).
 * ponytail: +0x24 mask and MODE are stored, not interpreted.
 * The cores run in turn (TCG round robin), so a receiver runs only once
 * the sender's time slice is over, where on the SoC it runs alongside.
 * B does not wait for the ack before its next send on mailbox 0
 * (CoreCommunicationService FUN_4032a534 claims SRC with 1 << 0 and
 * asserts the read-back (FUN_40468bdc, "blRet"), sets DSET 1 << 2, writes
 * the 9 words, ORs SEND; its ack IRQ writes +0x34, clears SEND and frees
 * SRC). Its claim checks only that SRC reads back its own bit, which it
 * still does while its last message is untaken, so nothing in the
 * protocol stops a second send: it relies on the receiver having taken
 * the first. B's 0x2800 report followed the GPS button's 0x2A00 switch
 * report by 14 us and overwrote it unread: A never saw the press. Ways
 * to let A run first were tried and dropped (ending the claimer's slice
 * at a claim split FUN_40468bdc's SRC write from its read-back, "[CoreComS]
 * Assertion failed : ' blRet '" in every K-1 II LV session; at every
 * send, B answered A's instruction 6 before A had marked it busy,
 * "WaitBusyAnyCommand ... TimeUp!!!"; at a mailbox 0 send, B still
 * overwrote and the KP's LV entry stayed in mode 2; halting B until an
 * interrupt lost a K-1 II VF still after LV).
 * So the mailbox keeps each sent message (pentax_ipcu_q, a snapshot of
 * the 9 words and DSET at SEND) until a receiver acks it, and shows the
 * next one only after the sender has taken that ack (its ack IRQ ends
 * with SRC = 0): the receiver sees every message once, in order, as it
 * would when it ran alongside. A sender that frees SRC while its message
 * is untaken gives it up (A after 100 ms without an ack), as before.
 * Data reads see the message on offer. A send to a mailbox whose queue
 * is full overwrites its last entry (logged with -d guest_errors).
 * ponytail: one ack bit, so two sends acked together raise one ack IRQ
 * (B's ack handler notifies only the last requester, +200, either way).
 * A send by B (core 0) also ends B's time slice, so A takes the message
 * next, as it would within microseconds on the SoC; without it A took it
 * only when B's slice ran out. FACT (K-1 II, k1-gps-still.keys with gps=,
 * IPCU, store and PC traces): CaptureProcessService sent 0x2900
 * (SetCounterInfo, FUN_405fc74c) and waited for A's ack; meanwhile
 * BackEndProcessService ran SetState (FUN_4062b03c), an unlocked
 * read-modify-write of the A-info record (FUN_40659470 read, FUN_40659580
 * write); A's take came 30 us later and its ack woke CaptureProcessService
 * inside that window, so its clear of A-info byte 6 bit 0 (0x41602006) was
 * overwritten. A then kept deferring its key reports (A FUN_40001a54), B
 * never saw the shutter button's release and CaptureProcessService polled
 * for it every 10 ms (FUN_40562580, flag 0x200): no review, at 2 of 15
 * half-press times. INF: the window is the firmware's own; the late take
 * made it reachable. Before the queue, ending the slice at a mailbox 0
 * send was among the tries above; the KP LV-entry stall in mode 2 seen
 * then still comes at some key times, with or without this (TODO.md).
 */
#define PENTAX_IPCU_MB    16
#define PENTAX_IPCU_LINES 16
static uint32_t pentax_ipcu[0x1000 / 4];
/* bit 2mb msg, 2mb+1 ack */
static uint32_t pentax_ipcu_pend[PENTAX_IPCU_LINES];
#define PENTAX_IPCU_QD    8
#define PENTAX_IPCU_DATA  9                /* +0x40.. words */
static struct {
    unsigned n;                            /* untaken, [0] on offer */
    uint32_t dset[PENTAX_IPCU_QD];
    uint32_t d[PENTAX_IPCU_QD][PENTAX_IPCU_DATA];
} pentax_ipcu_q[PENTAX_IPCU_MB];

static void pentax_ipcu_update(void)
{
    int l;

    for (l = 0; l < PENTAX_IPCU_LINES; l++) {
        qemu_set_irq(pentax_irq(0x30 + l), pentax_ipcu_pend[l] != 0);
    }
}

#define MBR(mb, off) pentax_ipcu[(0x100 + (mb) * 0x80 + (off)) / 4]

static void pentax_ipcu_pop(int mb)
{
    if (pentax_ipcu_q[mb].n) {
        pentax_ipcu_q[mb].n--;
        memmove(&pentax_ipcu_q[mb].dset[0], &pentax_ipcu_q[mb].dset[1],
                sizeof(uint32_t) * pentax_ipcu_q[mb].n);
        memmove(pentax_ipcu_q[mb].d[0], pentax_ipcu_q[mb].d[1],
                sizeof(pentax_ipcu_q[mb].d[0]) * pentax_ipcu_q[mb].n);
    }
}

/* raise the message on offer on its DSET lines, unless one is pending */
static void pentax_ipcu_offer(int mb)
{
    int l;

    if (!pentax_ipcu_q[mb].n) {
        return;
    }
    for (l = 0; l < PENTAX_IPCU_LINES; l++) {
        if (pentax_ipcu_pend[l] & (1u << (2 * mb))) {
            return;
        }
    }
    for (l = 0; l < PENTAX_IPCU_LINES; l++) {
        if (pentax_ipcu_q[mb].dset[0] & (1u << l)) {
            pentax_ipcu_pend[l] |= 1u << (2 * mb);
        }
    }
}

static uint64_t pentax_ipcu_read(void *opaque, hwaddr addr, unsigned size)
{
    int i, b;
    uint32_t v = 0;

    if (addr >= 0x80 && addr < 0x80 + 4 * PENTAX_IPCU_LINES) {
        uint32_t p = pentax_ipcu_pend[(addr - 0x80) / 4];

        if (p) {
            b = ctz32(p);
            v = (0x100 + (b / 2) * 0x80) | (b & 1 ? 0x2000 : 0x1000);
        }
        return v;
    }
    if (addr == 0x900) {
        for (i = 0; i < PENTAX_IPCU_MB; i++) {
            v |= (MBR(i, 0) != 0) << i;
        }
        return v;
    }
    if (addr >= 0x100 && (addr - 0x100) / 0x80 < PENTAX_IPCU_MB) {
        int mb = (addr - 0x100) / 0x80, i = ((addr - 0x100) % 0x80 - 0x40) / 4;

        if (i >= 0 && i < PENTAX_IPCU_DATA && pentax_ipcu_q[mb].n) {
            return pentax_ipcu_q[mb].d[0][i];
        }
    }
    return pentax_ipcu[addr / 4];
}

static void pentax_ipcu_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    int mb = (addr - 0x100) / 0x80, off = (addr - 0x100) % 0x80, l;

    if (addr < 0x100 || mb >= PENTAX_IPCU_MB) {
        pentax_ipcu[addr / 4] = val;
        return;
    }
    switch (off) {
    case 0x00: /* SRC: claim if free, 0 releases (no owner check) */
        if (val == 0 || MBR(mb, 0) == 0) {
            MBR(mb, 0) = val;
        }
        if (val == 0) {
            bool untaken = false;

            for (l = 0; l < PENTAX_IPCU_LINES; l++) {
                untaken |= pentax_ipcu_pend[l] & (1u << (2 * mb));
                pentax_ipcu_pend[l] &= ~(3u << (2 * mb));
            }
            if (untaken) {
                pentax_ipcu_pop(mb);    /* given up (A's 100 ms timeout) */
            }
            pentax_ipcu_offer(mb);
        }
        break;
    case 0x08: /* SEND */
        MBR(mb, off) = val;
        if (val & 1) {
            unsigned n = pentax_ipcu_q[mb].n;

            if (n == PENTAX_IPCU_QD) {
                qemu_log_mask(LOG_GUEST_ERROR, "pentax-ipcu: mailbox %d full, "
                              "last message overwritten\n", mb);
                n--;
            }
            pentax_ipcu_q[mb].dset[n] = MBR(mb, 0x10);
            memcpy(pentax_ipcu_q[mb].d[n], &MBR(mb, 0x40),
                   sizeof(pentax_ipcu_q[mb].d[n]));
            pentax_ipcu_q[mb].n = n + 1;
            pentax_ipcu_offer(mb);
            if (current_cpu && current_cpu->cpu_index == 0) {
                cpu_exit(current_cpu);          /* B sent: A runs next */
            }
        }
        break;
    case 0x14: /* receiver: take the message, ack to the source lines */
    case 0x30: {
        bool took = false;

        for (l = 0; l < PENTAX_IPCU_LINES; l++) {
            if ((val & (1u << l)) && (pentax_ipcu_pend[l] & (1u << (2 * mb)))) {
                pentax_ipcu_pend[l] &= ~(1u << (2 * mb));
                took = true;
            }
        }
        if (took) {
            for (l = 0; l < PENTAX_IPCU_LINES; l++) {
                if (pentax_ipcu_pend[l] & (1u << (2 * mb))) {
                    took = false;          /* another DSET line still due */
                }
            }
        }
        if (took) {
            pentax_ipcu_pop(mb);
        }
        MBR(mb, 0x38) |= val;
        MBR(mb, 0x3C) |= val;
        for (l = 0; l < PENTAX_IPCU_LINES; l++) {
            if (MBR(mb, 0) & (1u << l)) {
                pentax_ipcu_pend[l] |= 2u << (2 * mb);
            }
        }
        break;
    }
    case 0x34: /* sender: ack clear */
        MBR(mb, 0x38) &= ~val;
        MBR(mb, 0x3C) &= ~val;
        if (!MBR(mb, 0x38)) {
            for (l = 0; l < PENTAX_IPCU_LINES; l++) {
                pentax_ipcu_pend[l] &= ~(2u << (2 * mb));
            }
        }
        break;
    default:
        MBR(mb, off) = val;
    }
    pentax_ipcu_update();
}

static const MemoryRegionOps pentax_ipcu_ops = {
    .read = pentax_ipcu_read,
    .write = pentax_ipcu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 8, /* LDRD/STRD, split by impl */
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/* ---- MFS UART 0x2C090000, 6 channels x 0x10 ----------------------------
 * Byte registers (B driver FUN_40200dd4 putc, FUN_4068a564 console init
 * on ch5 @115200, A driver FUN_400e7a54): SMR +0 (MD bits 7:5, 2 = CSIO:
 * likely), SCR +1 (bit4 RIE, bit3 TIE, bit2 TBIE, bit1 RXE, bit0 TXE,
 * bit7 UPCL), SSR +3
 * (bit2 RDRF, bit1 TDRE, bit0 TBI), DR +4/5, BGR +6, FCR0 +0xC, FCR1 +0xD
 * (bit2 FDRQ, bit1 FTIE), FBYTE +0xE. Interrupt TX mode spins *while*
 * TDRE = 1 after a DR write, so TDRE drops for PENTAX_UART_TX_NS.
 * GIC IDs: ch5 RX 0xCE / TX 0xCF (verified: B table 0x41011880 -> 0x40201279
 * / 0x4020122d); ch0-4 RX 0xA2 + 2n / TX 0xA3 + 2n (likely).
 * In CSIO mode a DR write also "receives" a byte into the RX FIFO (A's SPI
 * exchanges in FUN_4000bd60 / FUN_4001e760 wait for RDRF): 0x00, or on ch2
 * the body sub-MCU's byte (see pentax_mcu_xfer). FBYTE must report the real RX
 * FIFO fill (FBYTE2 when FCR1.FSEL = 0): A FUN_4007d3d0 copies FBYTE2 bytes
 * per poll without a bounds check (a stored 0x0A overflowed its stack).
 * ponytail: no FIFO depth, no baud timing; ch5 is the only one on serial0.
 */
#define PENTAX_UART_CH    6
#define PENTAX_UART_TX_NS 2000
typedef struct {
    uint8_t r[16];
    bool tx_busy, fdrq;
    unsigned rx_cnt, rx_head;
    uint8_t rx[128];            /* RX FIFO: A's PPU reads 0x80 at once */
    QEMUTimer *t;
    qemu_irq irx, itx;
    CharFrontend *chr;
} PentaxUart;
static PentaxUart pentax_uart[PENTAX_UART_CH];

static void pentax_uart_update(PentaxUart *u)
{
    uint8_t scr = u->r[1], fcr1 = u->r[0xd];

    qemu_set_irq(u->itx, ((scr & 0xc) && !u->tx_busy) ||
                 ((fcr1 & 2) && u->fdrq));
    qemu_set_irq(u->irx, (scr & 0x10) && u->rx_cnt);
}

static void pentax_uart_tick(void *opaque)
{
    PentaxUart *u = opaque;

    u->tx_busy = false;
    u->fdrq = true;
    pentax_uart_update(u);
}

static uint64_t pentax_uart_read(void *opaque, hwaddr addr, unsigned size)
{
    uint64_t v = 0;
    unsigned i;

    for (i = 0; i < size; i++) {
        PentaxUart *u = &pentax_uart[(addr + i) / 16];
        unsigned o = (addr + i) % 16;
        uint8_t b = u->r[o];

        if (o == 3) {
            b = (b & ~7) | (u->rx_cnt ? 4 : 0) | (u->tx_busy ? 0 : 3);
        } else if (o == 4) {
            if (u->rx_cnt) {
                b = u->rx[u->rx_head++ % 128];
                u->rx_cnt--;
            } else {
                b = 0;
            }
            if (u->chr) {
                qemu_chr_fe_accept_input(u->chr);
            }
            pentax_uart_update(u);
        } else if (o == 0xd) {
            b = (b & ~4) | (u->fdrq << 2);
        } else if (o == 0xe || o == 0xf) {
            /* FBYTE1/2: TX FIFO empties at once; RX FIFO is the other one */
            b = (o == 0xf) == !(u->r[0xd] & 1) ? MIN(u->rx_cnt, 0xff) : 0;
        }
        v |= (uint64_t)b << (8 * i);
    }
    return v;
}

static void pentax_uart_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size);

/*
 * MFS ch2 TX on HDMAC1 (0x2C030000, channel n at +0x10 + 0x10 n: CONFA +0,
 * CONFB +4, SRC +8, DST +0xC). FACT (KP 1.31, the sub-MCU update's block
 * data, CpuCom FUN_40379118 -> DMA set-up 0x40379090..0x4037910C, traced):
 * SRC the block, DST 0x2C090024 (ch2 DR), CONFA 0x95000400 (EB, IS 0x15,
 * TC 0x400), CONFB 0x21080000; then SCR 0x48 / 0x49 (TIE, TXE, no RXE);
 * B polls CONFA bit 31 (EB) every 10 ms for up to 100 ms (FUN_40292a38,
 * K-1 II) and logs `cpu fwup blockdata com err : 00030008` if it stays.
 * INF (FM3-style DMAC, as af.c's ADC channels): CONFB bits 29-28 = 2 is
 * demand mode (here the MFS TX request, IS 0x15), 27-26 = 0 bytes,
 * bit 24 a fixed destination, bit 19 the completion interrupt; TC is the
 * count - 1 (B's other DMA users pass count - 1; this one passes 0x400,
 * so 0x401 bytes go out). The request runs while ch2 has TXE and TIE: the
 * channel then empties at once into DR, EB clears and CONFB SS = 5.
 * ponytail: bytes to ch2's DR only, no IRQ (B polls), instant; other
 * requests, widths and destinations are left alone.
 */
static void pentax_mfs2_dma(void)
{
    PentaxUart *u = &pentax_uart[2];
    int n;

    if ((u->r[1] & 9) != 9 || !pentax_w2c) {
        return;
    }
    for (n = 0; n < 8; n++) {
        uint8_t *c = pentax_w2c + 0x30010 + 0x10 * n;
        uint32_t a = ldl_le_p(c), b = ldl_le_p(c + 4);
        uint32_t len = ((a >> 16 & 0xF) + 1) * ((a & 0xFFFF) + 1);
        uint32_t src = ldl_le_p(c + 8);
        g_autofree uint8_t *buf = NULL;
        uint32_t i;

        if (!(a & 0x80000000) || (a >> 24 & 0x1F) != 0x15 ||
            (b >> 26 & 3) || ldl_le_p(c + 0xC) != 0x2C090024) {
            continue;
        }
        buf = g_malloc(len);
        PENTAX_RD(src, buf, len);
        stl_le_p(c, a & 0x7FFFFFFF);
        for (i = 0; i < len; i++) {
            pentax_uart_write(NULL, 2 * 16 + 4, buf[i], 1);
        }
        if (!(b & (1u << 25))) {
            stl_le_p(c + 8, src + len);
        }
        stl_le_p(c + 4, (b & ~0x70000u) | 0x50000);
    }
}

static void pentax_uart_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    unsigned i;

    for (i = 0; i < size; i++) {
        PentaxUart *u = &pentax_uart[(addr + i) / 16];
        unsigned o = (addr + i) % 16;
        uint8_t b = val >> (8 * i);

        switch (o) {
        case 1:
            if (u == &pentax_uart[4] && (b & 3) && !(u->r[1] & 3)) {
                pentax_ppu_txrx();  /* PPU SPI frame ends on TXE|RXE */
            }
            u->r[1] = b & 0x7f; /* UPCL self-clears */
            if (u == &pentax_uart[2]) {
                pentax_mfs2_dma();
            }
            break;
        case 3:
            break;              /* REC (bit7) clears errors; none modelled */
        case 4:
            if (u == &pentax_uart[5]) {
                pentax_console_byte(b);
            }
            if (u->chr) {
                qemu_chr_fe_write_all(u->chr, &b, 1);
            }
            if ((u->r[0] >> 5) == 2) {
                /*
                 * CSIO: clocks one byte in; ch2 slaves = body sub-MCU or
                 * SRIC. The slave sees every byte; the RX FIFO keeps it
                 * if there is room and, on ch2, SCR.RXE is set (the
                 * SRIC upload and the sub-MCU update's DMA blocks are TX
                 * only and never read; B's sub-MCU frames and bytes set
                 * TXE|RXE, SCR 0x43). ponytail: RXE not checked on the
                 * other channels (their drivers unverified).
                 */
                bool sric = u == &pentax_uart[2] && !pentax_mcu_selected();
                uint8_t in =
                    u == &pentax_uart[2] && !sric ? pentax_mcu_xfer(b) :
                    sric ? pentax_sric_xfer(b) :
                    u == &pentax_uart[1] && pentax_afppu_selected() ?
                    pentax_afppu_xfer(b) :
                    u == &pentax_uart[1] ? pentax_dpu_xfer(b) :
                    u == &pentax_uart[3] && pentax_m100_selected() ?
                    pentax_m100_xfer(b) :
                    u == &pentax_uart[0] ? pentax_lens_xfer(b) : 0;

                if (u->rx_cnt < 128 &&
                    (u != &pentax_uart[2] || u->r[1] & 2)) {
                    u->rx[(u->rx_head + u->rx_cnt++) % 128] = in;
                }
            }
            u->tx_busy = true;
            timer_mod(u->t, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      PENTAX_UART_TX_NS);
            break;
        case 0xd:
            if (!(b & 4)) {
                u->fdrq = false;
            }
            u->r[o] = b & ~4;
            break;
        default:
            u->r[o] = b;
        }
        pentax_uart_update(u);
    }
}

static const MemoryRegionOps pentax_uart_ops = {
    .read = pentax_uart_read,
    .write = pentax_uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8, /* LDRD/STRD, split by impl */
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static int pentax_uart_can_rx(void *opaque)
{
    return !((PentaxUart *)opaque)->rx_cnt;
}

static void pentax_uart_rx(void *opaque, const uint8_t *buf, int size)
{
    PentaxUart *u = opaque;

    /*
     * SCR.RXE clear: the receiver is off and the byte is lost. B sets and
     * clears ch5 RXE by its NAND "serial input" flag (K-1 II 0x40201661,
     * KP 0x40301639); without it the shell must not hear the host.
     */
    if (!(u->r[1] & 2)) {
        return;
    }
    u->rx[u->rx_head % 128] = buf[0];
    u->rx_cnt = 1;
    pentax_uart_update(u);
}

/* ---- F_I2C masters 0x2C013000 + n*0x400 --------------------------------
 * SynQuacer/F_I2C bits, layout seen in A's bit-level driver (FUN_400151f0..
 * FUN_40015524, object +0x20..+0x3c): BCR +0 (BER 7, SCC 5, MSS 4, INT 0;
 * writing INT=0 starts the next byte), BSR +4 (BB 7, AL 5, LRB 4, TRX 3),
 * DAR +0x18, CCR +0x1C (EN 5). Transfers complete instantly (INT reads 1).
 * Devices: every 7-bit address ACKs and is a 256-byte register file with an
 * auto-incrementing pointer (ponytail: shared by all channels). Presets:
 *  0x1C reg 0x0D = 0x2A: accelerometer WHO_AM_I ('*', A FUN_40099bac
 *       "ACC-IC ID"); MMA8452Q-like (likely).
 *  0x30 reg 0x30 bit7 forced: B FUN_403a8d50 "I2CReadDataWithReadStatus"
 *       re-reads reg 0x30 until bit7 is set, without a timeout (verified);
 *       the bit's meaning is unknown (device likely the PMIC).
 */
#define PENTAX_I2C_CH 4
typedef struct {
    uint32_t r[0x400 / 4];
    bool rd, first, scc;
    uint8_t addr, ptr;
} PentaxI2c;
static PentaxI2c pentax_i2c[PENTAX_I2C_CH];
static uint8_t pentax_i2c_dev[128][256] = { [0x1C][0x0D] = 0x2A };

static void pentax_i2c_start(PentaxI2c *c)
{
    c->addr = c->r[0x18 / 4] >> 1;
    c->rd = c->r[0x18 / 4] & 1;
    c->first = true;
}

static void pentax_i2c_byte(PentaxI2c *c)
{
    uint8_t *dev = pentax_i2c_dev[c->addr & 0x7f];

    if (c->rd) {
        c->r[0x18 / 4] = dev[c->ptr] |
                         (c->addr == 0x30 && c->ptr == 0x30 ? 0x80 : 0);
        c->ptr++;
    } else if (c->first) {
        c->ptr = c->r[0x18 / 4];
        c->first = false;
    } else {
        dev[c->ptr++] = c->r[0x18 / 4];
    }
}

static uint64_t pentax_i2c_read(void *opaque, hwaddr addr, unsigned size)
{
    PentaxI2c *c = &pentax_i2c[addr / 0x400];
    hwaddr o = addr % 0x400;
    uint32_t bcr = c->r[0];

    if (o == 0) {
        return bcr | 1;
    }
    if (o == 4) {
        return (bcr & 0x10 ? 0x80 : 0) | (c->rd ? 0 : 0x08);
    }
    return c->r[o / 4];
}

static void pentax_i2c_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    PentaxI2c *c = &pentax_i2c[addr / 0x400];
    hwaddr o = addr % 0x400;
    uint32_t old = c->r[0];

    qemu_log_mask(LOG_UNIMP, "k1ii-i2c%d: cpu%d wr +0x%" HWADDR_PRIx " = 0x%"
                  PRIx64 " (addr 0x%02x %s ptr 0x%02x) lr=%08x\n",
                  (int)(addr / 0x400),
                  current_cpu ? current_cpu->cpu_index : -1,
                  o, val, c->addr, c->rd ? "rd" : "wr", c->ptr, pentax_lr());

    if (o != 0) {
        c->r[o / 4] = val;
        return;
    }
    /* BER: no bus errors; SCC self-clears; INT computed */
    c->r[0] = val & ~0xA1;
    if (!(old & 0x10) && (val & 0x10)) {
        pentax_i2c_start(c);      /* START: address byte from DAR */
    } else if ((val & 0x30) == 0x30 && (val & 1)) {
        c->scc = true;          /* repeated START runs when INT is cleared */
    } else if ((val & 0x10) && !(val & 1)) {
        if ((val & 0x20) || c->scc) {
            c->scc = false;
            pentax_i2c_start(c);  /* repeated START */
        } else {
            pentax_i2c_byte(c);
        }
    }
}

static const MemoryRegionOps pentax_i2c_ops = {
    .read = pentax_i2c_read,
    .write = pentax_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void pentax_uart_init(void)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);
    int n;

    for (n = 0; n < PENTAX_UART_CH; n++) {
        PentaxUart *u = &pentax_uart[n];

        u->fdrq = true;
        u->t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_uart_tick, u);
        u->irx = pentax_irq(n == 5 ? 0xCE : 0xA2 + 2 * n);
        u->itx = pentax_irq(n == 5 ? 0xCF : 0xA3 + 2 * n);
    }
    if (serial_hd(0)) {
        PentaxUart *u = &pentax_uart[5];

        u->chr = g_new0(CharFrontend, 1);
        qemu_chr_fe_init(u->chr, serial_hd(0), &error_fatal);
        qemu_chr_fe_set_handlers(u->chr, pentax_uart_can_rx, pentax_uart_rx,
                                 NULL, NULL, u, NULL, true);
    }
    memory_region_init_io(mr, NULL, &pentax_uart_ops, NULL, "k1ii-uart",
                          PENTAX_UART_CH * 16);
    memory_region_add_subregion(get_system_memory(), 0x2C090000, mr);
}

/* ---- Audio DMA: AudioMacro 0x2C080000 on HDMAC0 0x2C020000 -------------
 * FACT (K-1 II B, AudioDriver FUN_408bcc24 record / FUN_408bcfa8 play,
 * DmaControlDriverFactory, register dumps in movie mode): channel n at
 * 0x2C020010 + 0x10 n (CONFA +0, CONFB +4, SRC +8, DST +0xC) is started
 * with CONFA EB (bit 31), IS (28-24) = 0x10 / 0x12 / 0x14 for AudioMacro
 * port 0-2 record (SRC its FIFO 0x2C080100) or 0x11 / 0x13 / 0x15 play,
 * BC (19-16) / TC (15-0) = blocks / beats - 1, CONFB TW (29-28) 2 = words,
 * CI (19) completion interrupt; GIC 0x8F + n. Movie LV keeps one record
 * buffer of 0x1680 bytes in flight (AudioService state 0xC, re-armed from
 * the completion, FUN_405066d4); recording starts only once a stop
 * (state 0xD) has seen its buffer complete (state 1, FUN_40505358 tested
 * by LiveViewService FUN_405accf4), so without this no movie started.
 * The transfer ends after its bytes at 48 kHz, 2 x 16 bit (INF: 0x1680
 * bytes = 30 ms); record buffers get silence (zeros). End: SS (CONFB
 * 18-16) = 5, EB clears, SRC / DST advance unless fixed (FS 27 / FD 26),
 * the IRQ rises with CI; a CONFB write sets it to SS != 0 (as HDMAC1 for
 * the PPU, sensor.c). Each play transfer prints a `pentax-audio:` line
 * (FACT: the AF beep, AudioService FUN_40505D94 category 1 -> AudioDriver
 * FUN_408BCFA8, is one transfer of 0x4380 bytes).
 * ponytail: no microphone, no AudioMacro registers or rate; upgrade with
 * a host audio source if sound in the file matters.
 * Record runs at half that rate, the board's frame rate: the VD is 67 ms
 * in every mode (sensor.c), so a 30p movie gets 15 frames a second, and
 * MovieService frees a record buffer only once the video has caught up
 * with it (INF: the 1 s StoreUnitData units). At the full rate the free
 * buffers ran out 2.1 s into a recording, the DMA stopped (FACT, KP and
 * K-1 II traces), and the stop then never saw the completion it waits
 * for in state 0xA (FUN_405066d4): StoreImageService timed out 2 s per
 * unit (`Timeout!! -- Audio Comlete Wait --`, FUN_40374b90 on message
 * 0x800007). Upgrade: the readout modes' own VD (33.4 ms in movie LV),
 * then the full rate here.
 */
#define PENTAX_AUD_BPS 192000
static QEMUTimer *pentax_aud_t[8];

static uint8_t *pentax_aud_ch(int n)
{
    return pentax_w2c + 0x20010 + 0x10 * n;
}

static uint32_t pentax_aud_len(uint8_t *c)
{
    uint32_t a = ldl_le_p(c);

    return ((a >> 16 & 0xF) + 1) * ((a & 0xFFFF) + 1) *
           (1u << (ldl_le_p(c + 4) >> 28 & 3));
}

static void pentax_aud_end(void *opaque)
{
    int n = (intptr_t)opaque;
    uint8_t *c = pentax_aud_ch(n);
    uint32_t a = ldl_le_p(c), b = ldl_le_p(c + 4), len = pentax_aud_len(c);

    if (!(a & 0x80000000)) {
        return;                                 /* stopped meanwhile */
    }
    if (!((a >> 24) & 1)) {                     /* record: silence */
        g_autofree uint8_t *z = g_malloc0(len);

        PENTAX_WR(ldl_le_p(c + 0xC), z, len);
    }
    if (!(b & (1u << 27))) {
        stl_le_p(c + 8, ldl_le_p(c + 8) + len);
    }
    if (!(b & (1u << 26))) {
        stl_le_p(c + 0xC, ldl_le_p(c + 0xC) + len);
    }
    stl_le_p(c, a & 0x7FFFFFFF);
    stl_le_p(c + 4, (b & ~0x70000u) | 0x50000);
    qemu_set_irq(pentax_irq(0x8F + n), !!(b & 0x80000));
}

static void pentax_aud_wr(hwaddr pa, uint64_t val)
{
    int n = (pa - 0x2C020010) >> 4;
    uint8_t *c = pentax_aud_ch(n);
    uint32_t is = ldl_le_p(c) >> 24 & 0x1F;

    if (is < 0x10 || is > 0x15) {
        return;                                 /* not an audio channel */
    }
    if (!pentax_aud_t[n]) {
        pentax_aud_t[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL, pentax_aud_end,
                                       (void *)(intptr_t)n);
    }
    if (!(pa & 0xF) && (val & 0x80000000)) {
        if (is & 1) {   /* play: the only audible output (e.g. the AF beep) */
            qemu_log("pentax-audio: %.3f s play %u bytes (%u ms) from "
                     "0x%08x\n", qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9,
                     pentax_aud_len(c),
                     pentax_aud_len(c) * 1000 / PENTAX_AUD_BPS,
                     ldl_le_p(c + 8));
        }
        timer_mod(pentax_aud_t[n], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  muldiv64(pentax_aud_len(c), NANOSECONDS_PER_SECOND,
                           is & 1 ? PENTAX_AUD_BPS : PENTAX_AUD_BPS / 2));
    } else if ((pa & 0xF) == 4) {
        qemu_set_irq(pentax_irq(0x8F + n), ldl_le_p(c + 4) >> 16 & 7);
    }
}

/* Register-file window hooks (machine.c); true: the read is answered. */
bool pentax_soc_rd(hwaddr pa, uint32_t *val)
{
    if (pa >= 0x2C011000 && pa < 0x2C0110A0) {
        int ch = (pa >> 4) & 0xF;

        if ((pa & 0xf) == 0) {
            /* event-count channels keep UF read set (af.c's motor) */
            bool uf = pentax_tmr_evmode(ch) ||
                      pentax_tmr_uf_now(pentax_tmr_mem, ch, *val);

            *val = (*val & ~4u) | (uf ? 4 : 0);
            return true;
        }
        if ((pa & 0xf) == 4) {
            if (pentax_tmr_evmode(ch)) {
                pentax_af_motor();
                *val = pentax_tmr_ev[ch];
            } else {
                uint32_t c = pentax_tmr_mem ?
                             ldl_le_p(pentax_tmr_mem + ch * 16) : 0;

                if (pentax_tmr_mem) {
                    pentax_tmr_uf_now(pentax_tmr_mem, ch, c);  /* due */
                }
                *val = pentax_tmr_due[ch] ? pentax_tmr_left(ch) :
                       pentax_tmr_held[ch] >= 0 ? pentax_tmr_held[ch] :
                       pentax_tmr_count(ch, c);
            }
            return true;
        }
    }
    return false;
}

void pentax_soc_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val)
{
    if (pa >= 0x2C011000 && pa < 0x2C0110A0 && !(pa & 0xF)) {
        int ch = (pa >> 4) & 0xF;

        pentax_tmr_mem = w->mem + addr - (pa - 0x2C011000);
        if (!(val & 4)) {
            pentax_tmr_uf[ch] = false;          /* UF is cleared by 0 */
        }
        if (!(val & 2)) {                       /* CNTE off: holds */
            if (pentax_tmr_due[ch]) {
                pentax_tmr_uf_now(pentax_tmr_mem, ch, val);
            }
            if (pentax_tmr_due[ch]) {
                pentax_tmr_held[ch] = pentax_tmr_left(ch);
            }
            pentax_tmr_due[ch] = 0;
        } else if (val & 1) {                   /* TRG: (re)start */
            pentax_tmr_held[ch] = -1;
            stl_le_p(pentax_tmr_mem + ch * 16, val & ~1u);  /* reads 0 */
            pentax_tmr_due[ch] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                 pentax_tmr_period(pentax_tmr_mem, ch);
        }
    }
    if (pa >= 0x2C011000 && pa < 0x2C0110A0 && !(pa & 0xF) &&
        ((pentax_body->tmr_irqs | 0x26) >> ((pa >> 4) & 0xF) & 1)) {
        pentax_tmr_write(w->mem + addr - (pa - 0x2C011000), (pa >> 4) & 0xF,
                         val);
    }
    if (pa >= 0x2C020010 && pa < 0x2C020090 && (pa & 0xF) <= 4) {
        pentax_aud_wr(pa, val);
    }
    if (pa >= 0x2C030010 && pa < 0x2C030090 && !(pa & 0xF)) {
        pentax_mfs2_dma();
    }
}

void pentax_soc_init(void)
{
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *mr = g_new(MemoryRegion, 1);

    for (int i = 0; i < ARRAY_SIZE(pentax_tmr_held); i++) {
        pentax_tmr_held[i] = -1;            /* never started: free-running */
    }

    memory_region_init_io(mr, NULL, &pentax_ipcu_ops, NULL, "k1ii-ipcu",
                          0x1000);
    memory_region_add_subregion(sysmem, 0xFFF50000, mr);
    pentax_uart_init();
    mr = g_new(MemoryRegion, 1);
    memory_region_init_io(mr, NULL, &pentax_i2c_ops, NULL, "k1ii-i2c",
                          PENTAX_I2C_CH * 0x400);
    memory_region_add_subregion(sysmem, 0x2C013000, mr);
}
