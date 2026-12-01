/*
 * k1hle: high-level stand-ins that let the K-1 II firmware reach its GUI on
 * the pentax board (see prime-iv/emulator/EMULATION.md). One plugin, seven jobs:
 *
 * 1. A: drive from a host directory. Image B's CFileSystemService (vtable
 *    0x40DD08AC) is intercepted at function entry and the call returns at
 *    once with our result:
 *      Open    0x40635008 (this, path, mode, &handle) -> bool
 *      Close   0x406350FC (this, handle) -> bool
 *      Read    0x40635188 (this, handle, buf, size) -> bool
 *      Seek    0x406352E4 (this, handle, off, whence) -> bool
 *      GetSize 0x406353FC (this, handle, &size) -> bool
 *    The files are the A: package inside fwdc240b.bin (prime-iv/firmware/respkg.py).
 *    Paths not found on the host fall through to the firmware (empty NAND).
 *    ponytail: replaces a NAND model; whence 0/1/2 = SET/CUR/END (likely),
 *    handles are fake pointers 0xBF000000 + 8n never dereferenced by callers.
 *    Upgrade: Denali data DMA plus a Pentax FTL/FAT image.
 * 2. SRIC result OK. The startup listener (KP 0x404e0088) maps event 0x11003
 *    (SRIC NG) to flag 0x10 and 0x11002 (OK) to 8; FUN_406d9b50 sets
 *    startup-info byte 0 = !(flag & 0x10), and DspOnly is chosen unless it is
 *    non-zero. KP only: the K-1 II's SRIC is a board model (io.c), and
 *    boots. ponytail: rewrites 0x11003 to 0x11002 at the listener; upgrade:
 *    the KP's SRIC pins in that model.
 * 3. First-boot markers. 0xA55A5AA5 at 0x429ae0e0/e4/f8 (B: user data) make
 *    the GUI start in mode 1 instead of LanguageSetMode 159. ponytail: written
 *    on every entry to FUN_40460bf0, at [[this + 0xa0] + 0xc] + 0x20/0x24/
 *    0x38 as its getters (FUN_4066fd10..) read them. Upgrade: a B: drive
 *    with user settings.
 * 4. Shutter open/close (live view). ReleaseService PermitShutterOpen
 *    FUN_4026232c / PermitShutterClose FUN_402623d0 (r0 = this) set state
 *    +0x3b = 4 / 5 and tail-call the drive request (b 0x4057c12c at
 *    0x402623b4, b 0x4057c140 at 0x40262448); the caller then waits for flag
 *    0x100 / 0x200, which the listener FUN_40261a68 sets on drive events
 *    0x400007 / 0x400008 (and clears +0x3b). At the branch the plugin calls
 *    the listener instead: r0 = this, r1 = event, r2 = 0; it returns to the
 *    permit's caller through the untouched lr. ponytail: the shutter opens
 *    and closes instantly (no motor, encoder or timer IRQ 0x84); upgrade
 *    with reload-timer IRQs plus encoder toggles on 0xD000200C b7 /
 *    0xD0002018 b1.
 * 5. Still capture (Space in viewfinder mode). ReleaseService drive events
 *    (listener FUN_40261a68, r0 = this from any Permit entry 0x402620d0 /
 *    0x40262040 / 0x4026232c / 0x402623d0) are posted instead
 *    of driving the mirror and shutter:
 *      PermitMirrorUp's request FUN_4057b5dc   -> 0x400001
 *      PermitExposure's request FUN_4057beb8   -> 0x400004
 *      PermitMirrorDown FUN_40262200's request -> 0x400002 in place of
 *        its post of drive-task flag 0x10 (bl at 0x4057c0e8); the permit
 *        body runs (state +0x3b = 3)
 *      CaptureBayer waits (FUN_4067b8f0) at lr 0x4038a82c -> 0x400005,
 *      at lr 0x4038a8ec -> 0x400018 (the listener returns past the wait).
 *    Also: ReleaseCheck FUN_402bd9b8 (r4 = this) gets its gate bytes
 *    +0xf0 / +0xf1 cleared at 0x402bdb14, so it takes the release path
 *    (f1 | f0 != 1; copied from A's CpuCoreState, FUN_402be248: f0 = state
 *    bit 0x21, byte 4 bit 7; f1 = bit 0x26, set in live view, where the
 *    path then waits for +0xe8 at 0x402bdc38). f0 is A's release lock: with
 *    AF (machine af=1) A clears it once focused in AF-S focus-priority and
 *    in MF, and keeps it set while it cannot focus (FACT, traced), so f0 is
 *    cleared only while A has no AF (AfAccessor 0x40185a04 -> +0xdb2 = 2,
 *    the M100 absent), where A never clears it;
 *    not hooked any more: the DspState wait at lr 0x4055c5a0 (flag 0x1000)
 *    gets its flag with no timeout, and MakerNote tag 0x404's
 *    ShootingInformation (FUN_404e6e10, [this + 0x64]) is never NULL
 *    (both traced over four stills). Image A: B's release sends
 *    A "Sequence request" 0x71 with byte 0x40 (FUN_40092044 stores it at
 *    CC-comm +0xf6, 0x40092160); A's 24 Hz tick FUN_40001aec then takes the
 *    in-sequence branch (FUN_40001a54 tests bit 6) and stops scanning
 *    keys until the sequence ends; A then clears +0xf6 and replies 0x71
 *    (FUN_40092004). The skipped drive task ends the sequence: it sets
 *    the shared release phase (0x0120FC01, shared variable 0x69) to 6 once the
 *    mirror is down, then to 0 and sends A 0x71 with 0 (FUN_4057F8A8,
 *    FUN_40579890). Image A's AF (af=1) waits for phase 6 to end its own
 *    release sequence (AfAccessor +0x109 / +0x10D, FUN_4003D06C), and
 *    until then runs no AF: AF stopped after the first still. So the
 *    mirror-down hook writes phase 6, and back in CaptureBayer B sleeps
 *    SEQ_SETTLE_MS and runs ReleaseService's own sequence end
 *    FUN_402622E8 (phase 0, 0x71 with 0), see mdn_ret_hit.
 *    ponytail: mirror and exposure complete instantly and the release
 *    gate is forced; upgrade with reload-timer IRQs (A's 1 ms tick, which
 *    should clear the gate) plus the encoder inputs.
 * 6. No auto power off. SwitchService's TriggerShutDown 0x404B41B0 (this,
 *    cause) returns at once for cause 1, auto power off (inferred: it comes
 *    about a minute after the last key). Other causes (card door 3,
 *    battery 2) still shut down. ponytail: the firmware retries about
 *    every 0.1 s and each call is skipped; upgrade: stop its timer.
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
 * PENTAX KP 1.31 (model=kp): jobs 1, 2, 3 and 6 at the KP addresses in
 *    fnpcs[1] (CFileSystemService vtable 0x40E0F230, startup listener
 *    0x404E0088, mode select 0x404998EC with language mode 148, markers at
 *    0x430ABCDC/E0/F4, TriggerShutDown 0x404A8290), found by matching the
 *    K-1 II code. Job 4, shutter open only: PermitShutterOpen 0x40355690
 *    (state +0x38 = 4, clears flag 0x100) tail-calls the drive request
 *    (b 0x4035b2f4 at 0x40355718, which posts 0x10000000 to the drive task
 *    FUN_4035ae4c); the listener FUN_40354e1c (mdls[1].relcb) maps 0x400007 to
 *    flag 0x100 as on the K-1 II. The KP has no PermitShutterClose wait
 *    (FUN_40355838 calls the close request FUN_4035b3ec directly; its
 *    listener has no 0x400008 case), so SHC stays off. These hooks only run
 *    when the board ID (FUN_408f66dc, GPIO 0xD000202C b4/b3, 0xD0002028
 *    b1/b0, io.c) is not 0; the board reads 0x0F, a production KP's (with
 *    board-id=0 LiveViewService and CaptureBayer skip the mechanics,
 *    +0x17e set by FUN_4092ea7c, and none of the KP drive hooks runs).
 *    Job 5 (capture), KP, as on the K-1 II: PermitMirrorUp 0x403552e8 /
 *    request FUN_4035b108 -> 0x400001, PermitExposure 0x403554f8 / request
 *    FUN_4035b274 -> 0x400004, PermitMirrorDown 0x403555b0's request
 *    FUN_4035b378 -> 0x400002 in place of its post (b at 0x4035b3e8),
 *    CaptureBayer's waits at lr 0x40934938 / 0x40934a2c ->
 *    0x400005 / 0x400018, then the sequence end FUN_4035564c (what
 *    CaptureBayer calls itself with ID 0) at PermitMirrorDown's return
 *    sites (without it the GUI stayed in mode 259 and A stopped scanning
 *    keys); an LV still has no mirror down, so there it runs after the
 *    shutter close FUN_40355838 (SHC) returns to CaptureBayer, 0x40934b2c.
 *    The release gate: ReleaseCheck FUN_4045eb5c's +0xed (A's
 *    release lock, CpuCoreState bit 0x21, copied at 0x4045f688) is
 *    cleared at 0x4045f68c while A has no AF sensor (the M100's SP line,
 *    GPIO 0xD0002044 b2, reads high: af=0), where A never clears it;
 *    without the hook no still released. With af=1 A keeps it set until
 *    it focuses (AF-S, focus priority), and the KP's AF never focuses
 *    yet, so there only MF (J) releases. PHOLD: the LV
 *    still's shutter close FUN_40355838 waits with no timeout for the
 *    power hold (FUN_4070c868, item 4), which the skipped drive task
 *    holds; called from there it returns 1 (the K-1 II only asserts
 *    IsPowerHoldOn there).
 *    The DspState wait (flag 0x1000, lr 0x40635518 in
 *    FUN_40741154) gets the 1 ms timeout, and SRDT: FUN_405ee970 (Exif
 *    tag writer FUN_405d79ac, tag 0x241 via FUN_406fe87c) returns at once.
 *    It formats SricInformationService's date (ASCII digits at record
 *    +0xC..+0x1A, FUN_40449ca8) with "%04d:%02d:%02d %02d:%02d:%02d" into
 *    a 20-byte buffer; with no SRIC the record is zeros, every field is
 *    -48 or less, the 36-character string overwrote the caller's saved
 *    registers and ImageContentsWriteService took a data abort at
 *    0x406accb8. The K-1 II's FUN_4050f76c is the same and is hooked too:
 *    its movie MakerNote (H264MakernoteEntryDataSetter, tag 0x241 via
 *    FUN_40626d30, a 20-byte buffer at the same place) overflowed in
 *    H264ContentsWriteService, which took a data abort at 0x4022dc48 on
 *    the next tag (0x8C) with the overwritten this. ponytail: the tag's
 *    date is left empty; upgrade: an SRIC model that fills the record.
 *    Job 7: CaptureBayer FUN_40932ca8, Tv at recipe +0x44, Av at +0x48
 *    (1/80 0x77, F6.3 0x6F); LV AE FUN_408ec7f4, cfg = [r0 + 0xC], Av at
 *    +0x84, stores 0x408ED488 / 0x408ED5D4 (by code match with the
 *    K-1 II's).
 * * Args: dir=HOSTDIR (holds A/ as written by respkg.py), drives=A (letters
 *       served from HOSTDIR), sric=0 / markers=0 to disable jobs 2 / 3,
 *       model=k1 (default, K-1 II 2.51) or model=kp (KP 1.31), matching the
 *       machine (-M pentax-k1ii / pentax-kp),
 *       apo=1 to keep the firmware's auto power off.
 * Build: see prime-iv/emulator/EMULATION.md. SPDX-License-Identifier: GPL-2.0-or-later
 */
#include <glib.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <qemu-plugin.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

enum { OPEN, CLOSE, READ, SEEK, GSIZE, SRIC, MARK, SHO, SHC, SHO_B, SHC_B,
       MUP, EXPO, MDN, WAIT, RGATE, PMUP, PEXP, APO, SRDT, PHOLD,
       CAPT,
       LVAE, LVS1, LVS2, NFN };
/*
 * Hook PCs per firmware: [0] K-1 II 2.51, [1] KP 1.31 (model=kp). 0 = not
 * hooked on that firmware (see the KP paragraph above for why).
 */
static const uint64_t fnpcs[2][NFN] = {
    { 0x40635008, 0x406350fc, 0x40635188, 0x406352e4, 0x406353fc, 0,
      0x40460bf0, 0x4026232c, 0x402623d0, 0x402623b4, 0x40262448, 0x4057b5dc,
      0x4057beb8, 0x4057c0e8, 0x4067b8f0, 0x402bdb14, 0x402620d0, 0x40262040,
      0x404b41b0, 0x4050f76c, [CAPT] = 0x40389180,
      [LVAE] = 0x40235dfc, 0x402369f8, 0x40236b44 },
    { 0x40702bf4, 0x40702ce8, 0x40702d74, 0x40702ed0, 0x40702fe8, 0x404e0088,
      0x404998ec, 0x40355690, [SHO_B] = 0x40355718, [MUP] = 0x4035b108,
      0x4035b274, 0x4035b3e8, 0x40741154, [PMUP] = 0x403552e8, 0x403554f8,
      [RGATE] = 0x4045f68c, [APO] = 0x404a8290, [SRDT] = 0x405ee970,
      [PHOLD] = 0x4070c868, [SHC] = 0x40355838,
      [CAPT] = 0x40932ca8,
      [LVAE] = 0x408ec7f4, 0x408ed488, 0x408ed5d4 },
};
/*
 * Hook guard: FNV-1a of the 16 stock bytes at each hooked PC (fnpcs[], then
 * mdn[].ret), checked once when the PC is translated. A firmware or patch
 * that changes them is still hooked, so the plugin warns that the change may
 * be bypassed. The warning prints the sum found, which is how a new hook's
 * entry is filled in. ponytail: only the first 16 bytes; a patch deeper in
 * a function the plugin replaces whole (OPEN..GSIZE, APO, SRDT) still goes
 * unseen.
 */
static const char *const fnname[NFN] = {
    "OPEN", "CLOSE", "READ", "SEEK", "GSIZE", "SRIC", "MARK", "SHO", "SHC",
    "SHO_B", "SHC_B", "MUP", "EXPO", "MDN", "WAIT", "RGATE", "PMUP", "PEXP",
    "APO", "SRDT", "PHOLD", "CAPT", "LVAE", "LVS1", "LVS2",
};
static const uint32_t fnsum[2][NFN + 5] = {
    { 0x1afaf366, 0x673fd0ec, 0xfec3bf75, 0xfec3bf75, 0x9f80e2ab, 0,
      0xa5c049a9, 0xeb9b90df, 0xf282ea9f, 0x29b5d329, 0xeb9f86ca, 0xedfc5c80,
      0x723e63b3, 0x74f089cf, 0x4e332c0a, 0x00b3fa9d, 0xd11ad63a, 0xd65e6655,
      0xad1cb1f9, 0x516dd142, 0, 0x191ec52a, 0x99b95b21, 0x3cbfa664,
      0x3cbfa664,
      0x228b10ba, 0x6ba2c30c, 0x3cfcc6be, 0xd6d0b173 },
    { 0x1afaf366, 0x673fd0ec, 0xfec3bf75, 0xfec3bf75, 0x9f80e2ab, 0x1add4724,
      0x5fd21233, 0xeb9b90df, 0xf282ea9f, 0xa63e2008, 0, 0x25910d81,
      0xacef8304, 0x3549a89a, 0x4e332c0a, 0xdb96b52e, 0x800b9d4b, 0xd65e6655,
      0xb3953cca, 0x516dd142, 0xf4938a0d, 0xc5668372, 0xede1d0d1, 0xbc27c260,
      0xbc27c260,
      0x281678ff, 0x112dacdb, 0xb5c76a4d, 0x8c537fe6, 0x49f23962 },
};
static uint64_t checked;    /* bit i: fnsum[mdl][i] done */
/*
 * Per-firmware constants: ReleaseService drive-event listener (this, event,
 * arg); the WAIT hook's callers: DspState (lr gets a
 * 1 ms timeout; KP only, see job 5) and CaptureBayer's two drive waits
 * (0x400005, 0x400018);
 * the Tv and Av bytes in CaptureBayer's recipe and the LV AE's cfg pointer
 * and lens Av (job 7).
 */
static const struct {
    uint32_t relcb, dsp_lr, cb_lr[2], tv, av, aecfg, aeav;
} mdls[2] = {
    { 0x40261a68, 0, { 0x4038a82c, 0x4038a8ec }, 0x0c, 0x10, 0x08, 0x88 },
    { 0x40354e1c, 0x40635518, { 0x40934938, 0x40934a2c }, 0x44, 0x48,
      0x0c, 0x84 },
};
static const uint64_t *fnpc = fnpcs[0];
static int mdl;
static uint32_t shutter_this;
/*
 * K-1 II sequence end (job 5): PermitMirrorDown's return sites in
 * CaptureBayer, the shared release-phase byte (shared variable 0x69), B's
 * sleep(ms) and ReleaseService's sequence end FUN_402622E8 (this).
 */
static const struct {
    uint64_t ret[5];
    uint32_t sleep, end;
} mdn[2] = {
    { { 0x4038802c, 0x403897bc, 0x4038a97c, 0x4038b3cc },
      0x4067ab8c, 0x402622e8 },
    { { 0x40931764, 0x409335dc, 0x40934ba8, 0x40935614, 0x40934b2c },
      0x4074036c, 0x4035564c },
};
#define REL_PHASE 0x0120fc01u
#define SEQ_SETTLE_MS 10
static int seq_end;
/* user-data marker words: K-1 II 0x429ae0e0/e4/f8 = obj + 0x20/0x24/0x38 */
static const uint32_t marker[] = { 0x20, 0x24, 0x38 };
#define HBASE 0xBF000000u
#define NH 64
static struct { GBytes *data; uint32_t pos; } fh[NH];
static const char *dir = ".", *drives = "A";
static bool sric = true, markers = true, apo;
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

static void ret(uint32_t v)         /* return v from the hooked function */
{
    uint32_t lr = rd(4);

    wr(0, v);
    if (lr & 1) {
        wr(5, rd(5) | 0x20);
    }
    qemu_plugin_set_pc(lr & ~1u);
}

static GBytes *load(const char *path)
{
    g_autofree char *rel = g_strdup(path + 2);
    char d[2] = { path[0], 0 }, *c;
    gsize n;

    for (char *p = rel; *p; p++) {
        if (*p == '\\') {
            *p = '/';
        }
    }
    g_autofree char *hp = g_build_filename(dir, d, rel, NULL);
    if (g_file_get_contents(hp, &c, &n, NULL)) {
        return g_bytes_new_take(c, n);
    }
    /* FAT is case-insensitive: retry the leaf name */
    g_autofree char *dn = g_path_get_dirname(hp);
    g_autofree char *bn = g_path_get_basename(hp);
    GDir *gd = g_dir_open(dn, 0, NULL);
    const char *e;
    GBytes *r = NULL;

    while (gd && !r && (e = g_dir_read_name(gd))) {
        g_autofree char *hp2 = g_build_filename(dn, e, NULL);
        if (!g_ascii_strcasecmp(e, bn) && g_file_get_contents(hp2, &c, &n, NULL)) {
            r = g_bytes_new_take(c, n);
        }
    }
    if (gd) {
        g_dir_close(gd);
    }
    return r;
}

static void hit(unsigned int vcpu, void *ud)
{
    int fn = GPOINTER_TO_INT(ud), s = -1;
    uint32_t r1 = rd(1), r2 = rd(2), r3 = rd(3);

    if (fn == SRIC) {
        if (r1 == 0x11003) {
            wr(1, 0x11002);
            qemu_plugin_outs("k1hle: SRIC NG -> OK\n");
        }
        return;
    }
    if (fn == RGATE) {
        uint8_t f = 0;

        if (mdl == 1) {
            /*
             * KP: A's release lock (+0xed). Without the M100 (SP high,
             * af=0) A never clears it, so the hook does. With af=1 A keeps
             * it set until AF-S focuses, which KP AF cannot do yet (its
             * line picture is the K-1 II's, af.c), so the lock would never
             * clear and no still would release on the default KP.
             * ponytail: clear it regardless, so the default KP (af=1,
             * board 0x0F) stays shootable. Ceiling: no focus priority on
             * the KP (it releases whether or not AF reached the subject).
             * Remove once KP AF-S focuses (the KP af_pixel, TODO).
             */
            wrm(rd(6) + 0xed, &f, 1);
            return;
        }
        /* +0xf0 only while A has no AF: AfAccessor +0xdb2 = 2 */
        if ((rdm(rdm(0x40185a04) + 0xdb0) >> 16 & 0xff) == 2) {
            wrm(rd(6) + 0xf0, &f, 1);
        }
        wrm(rd(6) + 0xf1, &f, 1);
        return;
    }
    if (fn == APO) {
        static bool said;

        if (r1 == 1) {
            if (!said) {
                said = true;
                qemu_plugin_outs("k1hle: auto power off skipped\n");
            }
            ret(0);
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
        return;
    }
    if (fn == PHOLD) {
        if (rd(4) == 0x40355854) {
            ret(1);             /* KP: power hold, see top */
        }
        return;
    }
    if (fn == SRDT) {
        ret(0);                 /* SRIC date not formatted (see top) */
        return;
    }
    if (fn == WAIT && rd(4) == mdls[mdl].dsp_lr) {
        wr(3, 1);                           /* DspState: 1 ms, not forever */
        return;
    }
    if (fn == WAIT && rd(4) != mdls[mdl].cb_lr[0] &&
        rd(4) != mdls[mdl].cb_lr[1]) {
        return;
    }
    if (fn == SHO || fn == SHC || fn == PMUP || fn == PEXP) {
        shutter_this = rd(0);
        if (fn == SHC && mdl == 1) {
            seq_end = 2;        /* KP LV still: ends after the close */
        }
        return;
    }
    if (fn == MDN) {
        /* in the request: this is ReleaseService, saved by PMUP / PEXP */
        if (mdl == 0) {
            uint8_t ph = 6;     /* the drive task's "mirror down" phase */

            wrm(REL_PHASE, &ph, 1);
            wr(4, fnpc[MDN] + 4);   /* K-1 II: a bl, return after it */
        }
        seq_end = 2;
    }
    if (fn >= SHO_B && fn <= WAIT) {
        static const uint32_t ev[] = { 0x400007, 0x400008, 0x400001,
                                       0x400004, 0x400002 };
        uint32_t e = fn != WAIT ? ev[fn - SHO_B] :
                     rd(4) == mdls[mdl].cb_lr[0] ? 0x400005 : 0x400018;
        g_autofree char *m = g_strdup_printf(
            "k1hle: drive event %06x%s\n", e, fn == SHO_B ? " (shutter open)"
            : fn == SHC_B ? " (shutter close)" : "");

        if (fn == SHC_B || fn == MDN) {
            /*
             * The skipped drive-task branches (flag 0x100 shutter close,
             * 0x10 mirror down) drop port 0x7e, 0xD000202C bit 7; the
             * next aperture drive FUN_4057fb8c raises it and waits for the
             * ack the board starts on that edge (0x4057fbe8).
             * ponytail: only this output; the branches' Mtos/Stom
             * handshake and state +0x12c are not replayed.
             */
            uint32_t p = rdm(0xd000202c) & ~0x80u;

            wrm(0xd000202c, &p, 4);
        }
        wr(0, shutter_this);
        wr(1, e);
        wr(2, 0);
        qemu_plugin_outs(m);
        qemu_plugin_set_pc(mdls[mdl].relcb);
        return;
    }
    if (fn == MARK) {
        /* obj = [[this + 0xa0] + 0xc], as the getters reach it */
        uint32_t obj = rdm(rdm(rd(0) + 0xa0) + 0xc);

        if (obj < 0x40000000 || obj >= 0x80000000) {
            return;     /* chain not set up (rdm gives 0 on a fault): skip */
        }
        for (int i = 0; i < 3; i++) {
            uint32_t v = 0xa55a5aa5;
            wrm(obj + marker[i], &v, 4);
        }
        return;
    }
    if (fn == OPEN) {
        char path[96] = { 0 };
        g_autoptr(GByteArray) b = g_byte_array_new();
        GBytes *data = NULL;

        for (int i = 0; i < 95; i++) {
            g_byte_array_set_size(b, 0);
            if (!qemu_plugin_read_memory_vaddr(r1 + i, b, 1) || !b->data[0]) {
                break;
            }
            path[i] = b->data[0];
        }
        if (path[0] && path[1] == ':' && strchr(drives, path[0])) {
            data = load(path);
        }
        g_autofree char *m = g_strdup_printf("k1hle: open %s -> %s\n", path,
                                             data ? "served" : "passthru");
        qemu_plugin_outs(m);
        for (int i = 0; data && i < NH; i++) {
            if (!fh[i].data) {
                uint32_t h = HBASE + i * 8;

                fh[i].data = data;
                fh[i].pos = 0;
                wrm(r3, &h, 4);
                ret(1);
                return;
            }
        }
        if (data) {
            g_bytes_unref(data);    /* out of handles: let the firmware fail */
        }
        return;
    }
    if (r1 >= HBASE && r1 < HBASE + NH * 8 && !(r1 & 7)) {
        s = (r1 - HBASE) / 8;
    }
    if (s < 0 || !fh[s].data) {
        return;
    }
    gsize n;
    const uint8_t *p = g_bytes_get_data(fh[s].data, &n);

    switch (fn) {
    case CLOSE:
        g_bytes_unref(fh[s].data);
        fh[s].data = NULL;
        ret(1);
        break;
    case READ: {
        uint32_t len = fh[s].pos < n ? MIN(r3, n - fh[s].pos) : 0;

        if (len) {
            wrm(r2, p + fh[s].pos, len);
        }
        fh[s].pos += len;
        ret(len == r3);
        break;
    }
    case SEEK:
        fh[s].pos = (r3 == 1 ? fh[s].pos : r3 == 2 ? n : 0) + (int32_t)r2;
        ret(1);
        break;
    case GSIZE: {
        uint32_t sz = n;

        wrm(r2, &sz, 4);
        ret(1);
        break;
    }
    }
}

/*
 * Back in CaptureBayer after the posted mirror-down: call what the skipped
 * drive task does at its end (FUN_4057F8A8 / FUN_40579890), B's own
 * FUN_402622E8: phase 0 and "Sequence request" 0x71 with 0 to A, after
 * SEQ_SETTLE_MS in phase 6. Image A's AF ends its release sequence on
 * phase 6 (FUN_4003D06C -> FUN_4003C60C) and needs the 0x71 to drop its
 * sequence flag (CC-comm +0xF6 bit 6), or it starts the sequence again.
 * Each call returns to the hooked instruction (lr = its address).
 * ponytail: a fixed settle time; the phases 1-5 are not written.
 */
static void mdn_ret_hit(unsigned int vcpu, void *ud)
{
    if (!seq_end) {
        return;
    }
    wr(4, (uint32_t)(uintptr_t)ud);
    wr(0, seq_end-- == 2 ? SEQ_SETTLE_MS : shutter_this);
    qemu_plugin_set_pc(seq_end ? mdn[mdl].sleep : mdn[mdl].end);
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
                "may bypass the change\n", va, i < NFN ? fnname[i] : "SEQ",
                h, fnsum[mdl][i]);
    }
}

static void tb_trans(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
    for (size_t i = 0; i < qemu_plugin_tb_n_insns(tb); i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        uint64_t va = qemu_plugin_insn_vaddr(insn);

        for (int f = 0; f < NFN; f++) {
            if (fnpc[f] && va == fnpc[f] && (f != SRIC || sric) &&
                (f != MARK || markers) && (f != APO || !apo)) {
                guard(f, va);
                qemu_plugin_register_vcpu_insn_exec_cb(
                    insn, hit, QEMU_PLUGIN_CB_RW_REGS_PC, GINT_TO_POINTER(f));
            }
        }
        for (size_t k = 0; k < G_N_ELEMENTS(mdn[0].ret); k++) {
            if (va == mdn[mdl].ret[k]) {
                guard(NFN + k, va);
                qemu_plugin_register_vcpu_insn_exec_cb(
                    insn, mdn_ret_hit, QEMU_PLUGIN_CB_RW_REGS_PC,
                    (void *)(uintptr_t)va);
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
        if (g_str_has_prefix(argv[i], "dir=")) {
            dir = argv[i] + 4;
        } else if (g_str_has_prefix(argv[i], "drives=")) {
            drives = argv[i] + 7;
        } else if (!strcmp(argv[i], "sric=0")) {
            sric = false;
        } else if (!strcmp(argv[i], "markers=0")) {
            markers = false;
        } else if (!strcmp(argv[i], "model=k1")) {
            fnpc = fnpcs[mdl = 0];
        } else if (!strcmp(argv[i], "model=kp")) {
            fnpc = fnpcs[mdl = 1];
        } else if (!strcmp(argv[i], "apo=1")) {
            apo = true;
        } else {
            fprintf(stderr, "k1hle: bad arg %s\n", argv[i]);
            return -1;
        }
    }
    qemu_plugin_register_vcpu_init_cb(id, vcpu_init);
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans);
    return 0;
}
