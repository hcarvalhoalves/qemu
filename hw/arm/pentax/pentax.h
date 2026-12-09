/*
 * PENTAX Milbeaut PRIME IV bodies: shared core interface.
 *
 * The core (machine.c, soc.c, io.c, nand.c, display.c, codec.c, sensor.c)
 * models the SoC and the board parts every supported body shares. What
 * differs between bodies is data in a PentaxBody (k1ii.c, kp.c), which
 * the body's machine type hands to pentax_init().
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_PENTAX_H
#define HW_ARM_PENTAX_H

#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qemu/units.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "system/address-spaces.h"
#include "ui/input.h"
#ifdef CONFIG_VNC_JPEG
#include <jpeglib.h>       /* libjpeg, already linked for VNC */
#endif

/* ---- body description ------------------------------------------------- */

/* Where a host key's bit lives (resolved by io.c). */
typedef enum {
    PK_ROW0, PK_ROW1, PK_ROW2, PK_ROW3,     /* DPU reg 0, key rows 0-3 */
    PK_REG1,                                /* DPU reg 1 levels */
    PK_PWR,                                 /* power block 0xD0004008 */
    PK_GP,                                  /* SwR / AF start GPIO bits */
    PK_MCUSW0,                              /* CpuSwitch byte 0 (sub-MCU) */
} PentaxKeyDst;

/*
 * Host key -> active-low bit; toggle: each release flips the line. rev:
 * 0 every board, PK_REV01 only board IDs 0-1, PK_REV2 only 2 and up (the
 * firmware's key scan for the board revision reads the switch elsewhere).
 */
enum { PK_REV01 = 1, PK_REV2 };
typedef struct {
    int qcode;
    uint8_t dst, mask;
    bool toggle;
    uint8_t rev;
} PentaxKey;

/*
 * A rotary dial on DPU key row `row`: keys[row] = (keys[row] & ~mask) |
 * codes[pos] << shift. dec/inc = 0: the digit keys 0-9 select position
 * 0-9 and Shift+0-9 position 10-19 (a code 0xFF: no position); else those
 * qcodes step it cyclically. pos starts at `start`.
 */
typedef struct {
    uint8_t row, shift, mask;
    const uint8_t *codes;
    uint8_t n, start;
    int dec, inc;
} PentaxDial;

/* A CpuInformation command the sub-MCU answers, and its reply length. */
typedef struct {
    uint8_t cmd, len;
} PentaxMcuReply;

/*
 * A PPU register read: when the last read header named `reg` and the data
 * phase is nmin..nmax bytes, the reply starts with data[0..len-1].
 */
typedef struct {
    uint32_t reg;
    uint8_t nmin, nmax, len;
    uint8_t data[16];
} PentaxPpuReply;

/*
 * The image sensor's (CIS) register link and the registers that set its
 * exposure (sensor.c). A register field is the byte at lo, plus the low
 * hbits of the byte at hi as bits 8 and up (hbits 0: lo only).
 */
typedef enum {
    PENTAX_CIS_NONE,        /* not modelled: the sensor ignores exposure */
    PENTAX_CIS_GPIO,        /* bit-banged: CE active low, data LSB first on
                             * the clock's rising edge */
    PENTAX_CIS_SPI,         /* SPI unit 0xD0005000, select bit ce_bit of +0 */
} PentaxCisBus;

typedef struct {
    uint16_t lo, hi;
    uint8_t hbits;
} PentaxCisField;

/*
 * a readout mode with its own frame timing: CIS register mode_reg = val
 * (and register reg2 = val2 if reg2 is set; the first match wins); af:
 * the contrast AF readout, which keeps its own frame rate below the
 * board's 67 ms LV floor
 */
typedef struct {
    uint8_t val;
    uint16_t vmax, lt_ns;
    uint16_t reg2;
    uint8_t val2;
    bool af;
} PentaxCisMode;

typedef struct {
    uint8_t bus;                        /* PentaxCisBus */
    uint32_t ce, clk;                   /* GPIO ports: CE; clock and data */
    uint8_t ce_bit, clk_bit, dat_bit;
    uint8_t op, abytes;     /* write frame: op, register (MSB first), value */
    PentaxCisField shr, svr, gain;      /* shutter, frames, analog gain */
    uint8_t shr_mul, shr_sub;           /* lines from the end: SHR*mul - sub */
    uint16_t vmax;                      /* LV lines per frame */
    uint16_t lt_ns;                     /* LV line time */
    uint16_t mode_reg;                  /* other modes (zoom): their timing */
    const PentaxCisMode *modes;
    unsigned nmodes;
    uint8_t band_reg;       /* LV zoom's 1:1 band: first line, regs lo, hi */
    uint16_t band_top;      /* the line in it that is the picture's top */
} PentaxCis;

typedef struct PentaxBody {
    uint32_t entry;                     /* image B reset vector */
    uint32_t image_len;                 /* decoded firmware image (nand.c) */
    uint8_t keys_idle[4];               /* DPU key rows at reset */
    const PentaxKey *keys;              /* on top of the common keys */
    unsigned nkeys;
    const PentaxDial *dials;
    unsigned ndials;
    const PentaxMcuReply *mcu;          /* answered commands only */
    unsigned nmcu;
    const PentaxPpuReply *ppu;
    unsigned nppu;
    uint32_t tmr_irqs;                  /* timer channels with underflow IRQ */
    bool sric_cs_pullup;                /* SRIC CS high until first driven */
    bool sric;                          /* SRIC model (io.c) */
    bool lv_exiu_pulse;                 /* EXIU ch 30 pulse per LV frame */
    bool jpeg_rate_size;                /* rate passes use +0x1C/+0x18 size */
    bool ae_afe_spi;                    /* AE-sensor AFE on the SPI unit */
    bool ae_ppu_wd;                     /* AE wave detection in the PPU */
    bool af_ppu;                        /* AF lines read from the PPU */
    bool af_enc_near_up;                /* UDC3 counts up driving near */
    double aewd_k;                      /* its scale, a calibration knob */
    uint16_t raw_w, raw_h;              /* its raw frame (the colour bars) */
    uint32_t fd_stages[2];  /* AHFD stage lists (ROM): frontal, yaw 45 */
    uint16_t thermistor;    /* ADC unit 0 ch 3 (0x2C01001C): 25 C */
    bool seg_lcd;           /* K-1 II VF segment LCD and 0x06 maps (io.c) */
    bool sd2;               /* second card slot behind SdBusSwitch */
    bool x_contact;         /* X contact on 0xD0002004 bit 5 (drive.c) */
    bool gps;               /* built-in GPS behind the sub-MCU (io.c) */
    uint8_t board_id;       /* KP board-ID straps (io.c); 0 = not driven */
    uint8_t drive;          /* release drive (drive.c): 1 K-1 II, 2 KP */
    PentaxCis cis;
} PentaxBody;

#define TYPE_PENTAX_MACHINE MACHINE_TYPE_NAME("pentax-common")

extern const PentaxBody *pentax_body;
void pentax_init(MachineState *machine, const PentaxBody *body);

/* ---- shared core ------------------------------------------------------ */

typedef struct {
    hwaddr base;
    uint8_t *mem;
    bool log;       /* imaging pipeline window: goes to mmio-log */
    bool quiet;     /* don't trace under -d unimp */
} PentaxWin;

#define PENTAX_RD(a, b, n) \
    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED, b, n)
#define PENTAX_WR(a, b, n) \
    address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED, b, n)

extern uint8_t *pentax_w2c;         /* 0x2C000000 window (SoC peripherals) */
extern uint8_t *pentax_w20;         /* 0x20000000 window (imaging, display) */
extern uint8_t *pentax_d0;          /* 0xD0000000 window (GPIO, power) */
#define PENTAX_W20(a) ((uint32_t)ldl_le_p(pentax_w20 + ((a) - 0x20000000)))
#define PENTAX_GPIO(a) ldl_le_p(pentax_d0 + ((a) - 0xD0000000))
#define PENTAX_IZA(o) PENTAX_W20(0x20080000 + (o))

qemu_irq pentax_irq(int gic_id);
uint32_t pentax_lr(void);

/* machine properties */
extern uint8_t pentax_osd_top, pentax_honor_force;
extern uint32_t pentax_h264_fill;    /* codec.c */
extern int pentax_ev_q12;
/* sensor-raw-exposure T:ISO:F */
extern double pentax_sraw_t, pentax_sraw_iso, pentax_sraw_f;
extern uint32_t pentax_sraw_black;
extern char *pentax_sraw_path, *pentax_nand_path;
/* io.c */
extern char *pentax_keys_path, *pentax_keys_log_path, *pentax_stop_on;
/* scene-faces: x, y, w, h in 0..1 of the raw's picture area */
#define PENTAX_MAX_FACES 8
extern float pentax_faces[PENTAX_MAX_FACES][4];
extern int pentax_nfaces;

/* soc.c: timers, IPCU, UART, I2C */
bool pentax_soc_rd(hwaddr pa, uint32_t *val);
void pentax_soc_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val);
void pentax_soc_init(void);

/* io.c: sub-MCU, EXIU, GPIO inputs, DPU expander, keyboard */
void pentax_console_byte(uint8_t b);   /* keys= wait, stop-on */
extern uint8_t pentax_mcu_sw[5];
extern uint8_t pentax_board_id;
extern double pentax_gps_pos[3];       /* gps=LAT:LON[:ALT] (io.c) */
extern bool pentax_gps_fix;
uint32_t pentax_io_rd(PentaxWin *w, hwaddr pa, unsigned size, uint32_t val);
void pentax_io_wr(hwaddr pa, uint64_t val, uint32_t p0b, uint32_t cs0);
void pentax_io_init(void);
void pentax_sd_switch(int slot);
bool pentax_mcu_selected(void);
uint8_t pentax_mcu_xfer(uint8_t out);
uint8_t pentax_sric_xfer(uint8_t out);
uint8_t pentax_dpu_xfer(uint8_t out);
bool pentax_m100_selected(void);
uint8_t pentax_m100_xfer(uint8_t out);
uint8_t pentax_lens_xfer(uint8_t out);

/* the lens on the mount (io.c, lens= option) */
typedef struct PentaxLens {
    const char *name;
    uint8_t c;          /* contact code C (see AF hardware in io.c) */
    uint8_t av8;        /* open aperture, 8 x Av */
    uint8_t corr;       /* command 7 value = Av8 - av8 - corr */
    uint8_t rom_len;    /* 0: no ROM (DPU reg 0x19 bit 3 clear) */
    bool zoom;          /* ROM[8] follows pentax_lens_focal */
    uint8_t rom[32];
    bool kaf2;          /* a KAF2 lens CPU answers (io.c) */
} PentaxLens;
bool pentax_lens_select(const char *name);
const char *pentax_lens_name(void);
extern uint32_t pentax_lens_focal;

/* af.c: the M100 line-sensor readout, AF motor */
bool pentax_af_sync(hwaddr pa, bool wr);
void pentax_af_motor(void);
double pentax_af_lens(void);
uint32_t pentax_lens_fnum(void);
void pentax_tmr_pulse(int ch, unsigned n);
extern uint32_t pentax_af_focus;
void pentax_af_wr(hwaddr pa);
bool pentax_afppu_selected(void);
void pentax_afppu_cs(void);
bool pentax_afppu_line(void);
uint8_t pentax_afppu_xfer(uint8_t out);
#define PENTAX_EXIU_AE 0x18        /* AE-sensor AFE VSYNC, GIC 0xD4 */
#define PENTAX_EXIU_PPU 30          /* LV process done, GIC 0xDA */
#define PENTAX_EXIU_INT0 7          /* PPU INT0, GIC 0xB3 */
#define PENTAX_EXIU_AFM 0x10        /* AF motor encoder edge (polled) */
#define PENTAX_EXIU_AFPPU 0x1C      /* KP PPU INT1: AF AD end, GIC 0xD8 */
void pentax_exiu_pulse(int ch);
void pentax_exiu_input(int ch, bool old, bool new);
void pentax_kbd_init(void);

/* drive.c: the release drive's motors and cam switches */
void pentax_drive_sync(hwaddr pa);
uint32_t pentax_drive_gpio(hwaddr pa, uint32_t word);
void pentax_drive_magnets(uint32_t old, uint32_t val);
extern uint32_t pentax_shutter_us;
extern unsigned pentax_cis_mode_n;

/* nand.c: Denali NAND, DMA ch0 */
uint32_t pentax_nand_rd(hwaddr pa, uint32_t val);
void pentax_nand_wr(hwaddr pa, uint64_t val);
void pentax_nand_win(uint8_t *mem);
void pentax_nand_load(const char *path);
void pentax_nand_boot(void);

/* display.c: XCH, LCD, scan-out, IZA */
uint32_t pentax_display_rd(hwaddr pa, uint32_t val);
void pentax_display_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val);
void pentax_display_init(void);
void pentax_iza_lv_frame(void);

/* codec.c: RAW, JPEG and H.264 codecs */
uint32_t pentax_codec_rd(hwaddr pa, uint32_t val);
void pentax_codec_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val);
bool pentax_lz_block(GByteArray *out, const uint8_t *blk, uint32_t n);
extern hwaddr pentax_jpg_c420;     /* CbCr plane of the last 4:2:0 decode */
#ifdef CONFIG_VNC_JPEG
typedef struct {
    struct jpeg_error_mgr pub;
    /*
     * sigjmp_buf, saved without the signal mask: macOS setjmp/longjmp save
     * and restore it with sigprocmask, which there set the whole process's
     * mask to the vCPU thread's (all blocked), so QEMU then ignored SIGTERM.
     */
    sigjmp_buf jb;
} PentaxJerr;
void pentax_jpg_error(j_common_ptr c);
#endif

/* sensor.c: sensor mock, sensor-raw, B2Y, LV, AE/AWB, PPU */
extern uint8_t *pentax_sraw;            /* sensor-raw frame, u16 LE */
extern gsize pentax_sraw_len;
extern uint32_t pentax_sraw_at, pentax_sraw_frames[4];
uint32_t pentax_sensor_rd(hwaddr pa, uint32_t val);
void pentax_sensor_wr(PentaxWin *w, hwaddr addr, hwaddr pa, uint64_t val);
void pentax_sensor_load(void);
void pentax_lv_picture(void);
void pentax_ppu_txrx(void);

#endif
