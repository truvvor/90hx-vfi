// PWMVID injector for CMP 90HX (GA102) + uP9512P, Raspberry Pi Pico 2.
//
// Wiring: docs/90hx-pico2-injector.md (schematic docs/img/90hx-pico2-injector.svg).
//   GP2  -> 1k/1.2k divider -> 100R -> R972 pin2 (U812 pin39)
//   GP22 -> PEX_RST*      (drive low only, then high-Z; never drive high)
//   GP26 <- GPU_NVVDD_SENSE via 1k
//
// Boot states, selected by the flash slot:
//   calib  (no valid slot): GP2 = 30 % duty, PEX_RST held low.  The card is
//          held in reset while the rail is calibrated; `J` releases it so
//          `record-v0` can capture the stock rail before R972 is removed.
//   normal (valid slot):    GP2 = stock_ccr, PEX_RST high-Z.
//   `p` holds reset and returns to 30 % for a new calibration; `e` erases the
//   slot and does the same.
//
// The rail is defined before stdio_init_all(): the card's VRM may enable
// while USB is still enumerating, so the PWM pin must never sit at 0 % by
// default.  See docs/90hx-pico2-injector.md section 8.
//
// Serial protocol (USB CDC, line oriented; every command ends with "ok" or
// "err <reason>"):
//   v                             status line
//   d <ccr>                       set duty (CCR_MIN..CCR_MAX)
//   s                             ADC average over 100 ms
//   c <target_counts>             servo to the stock ADC target
//   p / e                         prepare calibration / erase stock slot + prepare
//   j / J                         hold / release PEX_RST
//   r                             PEX_RST low pulse, 100 ms
//   g <dip> [pw gap pulses delay post]   one glitch attempt, t=0 = PEX_RST release
//   z <a_ns> <b_ns> <c_ns> [n]     ns-scale PEX_RST pulse train (cycle-timed)
//   k <pre_us> [post_us]          hold 1V8 FB injection; post_us>0 releases RST
//   i s | i r <addr> <reg> <n> | i f <hz> | i q   read-only VRM I2C
//   w                             persist current CCR as stock_ccr
//   y                             dump the last glitch ADC capture (t=0 aligned)
//   b                             reboot into BOOTSEL
//   a <src> <thr_mv> <delay_us> <width_us> <count> <gap_us> <post_us> <mask> [dip_ccr]
//                                 arm the rail-edge trigger (one shot); the rail must
//                                 be low, i.e. the card is switched off
//   A <same args>                 the same, but a rail that is high now is accepted: the
//                                 trigger waits for it to fall, then fires on the next
//                                 rise through thr_mv (the stand is switched off after
//                                 arming; the Pico keeps its power)
//   q                             disarm the rail-edge trigger
//   Q 1 [n] | Q 0                 keep (n armed boots) / clear auto-arm in the flash slot
//   Q 1 n <same args>             store an auto-arm without an armed trigger: nothing is
//                                 fired now, the next n boots of the Pico arm themselves
//
// Rail-edge trigger (section below): t = 0 is the sample where the chosen
// rail (0 = NVVDD, 1 = MSVDD) rises through thr_mv, i.e. a cold power-on.
// The result line is kept in RAM and returned by 'v'.
//
// Timing (glitch): t = 0 is the PEX_RST release edge.  The dip train starts at
// -delay_us; each pulse is pw_us low and gap_us high.  A duty step writes the
// PWM compare level immediately, so its edge lands within the current or next
// period (<= 1.48 us at 675.7 kHz); pw/gap below ~5 us are not representable
// and are floored.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/flash.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "pico/bootrom.h"

#include "board.h"

#define PWM_WRAP     221u             // 150 MHz / 222 = 675.7 kHz
#define CCR_MIN      2u
#define CCR_MAX      (PWM_WRAP - 2u)  // 219
#define BOOT_DUTY_PCT 30u

#define STOCK_SLOT_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define STOCK_MAGIC       0x31544948u  // "HIT1"
#define STOCK_VERSION_V1  1u           // upstream slot: stock CCR only
#define STOCK_VERSION     2u           // + rail trigger auto-arm

// Arguments of 'a' in order; also the layout of slot.rail[].
typedef struct {
    uint16_t src, thr_mv, delay_us, width_us, count, gap_us, post_us, mask, dip;
} rail_cfg_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t ccr;
    uint32_t sum;
    uint16_t auto_arm;                  // version 2: arm the trigger at boot
    uint16_t auto_left;                 // version 2: armed boots left
    uint16_t rail[9];                   // rail_cfg_t, see RAIL_ARGS
} stock_slot_t;

static bool rail_cfg_valid(const rail_cfg_t *c);

typedef enum { ACT_CCR, ACT_RST_LOW, ACT_RST_REL } act_t;
typedef struct {
    int32_t t_us;
    act_t act;
    uint16_t arg;
} gstep_t;

static uint pwm_slice, pwm_chan;
static uint16_t cur_ccr = CCR_MIN;
static uint16_t stock_ccr;
static bool stock_valid;
static bool calib_mode;
static bool rst_held;
static uint32_t last_adc;

static void print_duty(void) {
    uint32_t n = cur_ccr * 10000u / (PWM_WRAP + 1u);
    printf("ccr=%u duty=%lu.%02lu%%", cur_ccr,
           (unsigned long)(n / 100u), (unsigned long)(n % 100u));
}

static uint16_t pct_to_ccr(uint32_t pct) {
    uint32_t c = (pct * (PWM_WRAP + 1u) + 50u) / 100u;
    if (c < CCR_MIN) c = CCR_MIN;
    if (c > CCR_MAX) c = CCR_MAX;
    return (uint16_t)c;
}

// --------------------------------------------------------------- actuation
static void pwm_out_init(uint16_t ccr) {
    gpio_set_function(PIN_PWMVID_OUT, GPIO_FUNC_PWM);
    pwm_slice = pwm_gpio_to_slice_num(PIN_PWMVID_OUT);
    pwm_chan = pwm_gpio_to_channel(PIN_PWMVID_OUT);
    pwm_set_clkdiv_int_frac(pwm_slice, 1, 0);  // 150 MHz / 222 = 675.7 kHz
    pwm_set_wrap(pwm_slice, PWM_WRAP);
    pwm_set_chan_level(pwm_slice, pwm_chan, ccr);
    pwm_set_enabled(pwm_slice, true);
    cur_ccr = ccr;
}

static void __not_in_flash_func(pwm_set)(uint16_t ccr) {
    if (ccr < CCR_MIN) ccr = CCR_MIN;
    if (ccr > CCR_MAX) ccr = CCR_MAX;
    pwm_set_chan_level(pwm_slice, pwm_chan, ccr);
    cur_ccr = ccr;
}

// PEX_RST_BUF* carries an external pull-up; drive low, release to high-Z.
// Never drive high: the net is a 1.8 V push-pull reset.
static void card_ctl_init(void) {
    gpio_init(PIN_PEX_RST);
    gpio_disable_pulls(PIN_PEX_RST);
    gpio_set_dir(PIN_PEX_RST, GPIO_IN);
    rst_held = false;
}

static void rst_low(void) {
    gpio_set_dir(PIN_PEX_RST, GPIO_OUT);
    gpio_put(PIN_PEX_RST, 0);
    rst_held = true;
}

static void rst_release(void) {
    gpio_set_dir(PIN_PEX_RST, GPIO_IN);
    gpio_disable_pulls(PIN_PEX_RST);
    rst_held = false;
}

static void pulse_low(uint32_t ms) {
    rst_low();
    sleep_ms(ms);
    rst_release();
}

// Injects current into the 1V8 buck's FB node to lower Vout:
//   Vout = Vref*(1+Ra/Rb) - Ra*(Vp - Vref)/Rinj
//   Ra=12.7k, Rb=10k, Vref~0.8V, Vp = 3.3V minus any switch drop
//   100k -> ~1.50V, 150k -> ~1.60V, 62k -> ~1.30V (no series diode)
// The pin is high-Z (input) at power-up, so the board's pull keeps the
// injector off until this firmware enables it.
//
// FB_INJ_ACTIVE_LOW selects the switch (CMake default 0 = series diode):
//   0 (default): series diode with the pin driving the anode, or an N-MOS in
//                series with the resistor (source at FB, drain at the
//                resistor, 10k gate pulldown).  Pin high = on; high-Z = off.
//   1:           high-side PNP or P-MOS, active-low.  Pin low = on; high-Z =
//                off (10k base/gate pull-up on the board).
#ifndef FB_INJ_ACTIVE_LOW
#define FB_INJ_ACTIVE_LOW 0
#endif

// Longest single injection hold: 30 s is enough for a slow multimeter while
// staying well inside the uint32 microsecond counter.
#define FB_INJ_MAX_US 30000000L

static void fb_inj_init(void) {
    gpio_init(PIN_FB_INJ);
    gpio_disable_pulls(PIN_FB_INJ);
    gpio_set_drive_strength(PIN_FB_INJ, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_dir(PIN_FB_INJ, GPIO_IN);
}

static void fb_inj_set(bool on) {
    if (on) {
        gpio_set_dir(PIN_FB_INJ, GPIO_OUT);
#if FB_INJ_ACTIVE_LOW
        gpio_put(PIN_FB_INJ, 0);              // base/gate low: PNP or P-MOS on
#else
        gpio_put(PIN_FB_INJ, 1);              // gate high / diode anode high
#endif
    } else {
        gpio_set_dir(PIN_FB_INJ, GPIO_IN);    // high-Z: board pull turns it off
        gpio_disable_pulls(PIN_FB_INJ);
    }
}

// `k <pre_us> [post_us]`: hold the FB injection for pre_us, then (post_us>0)
// release PEX_RST and keep injecting for post_us so the lowered 1V8 covers
// the fuse sense window (<1.35 ms after release), then restore Vout.
// With post_us=0 the reset is left untouched (standalone Vout test).
static void cmd_fb_inject(char *line) {
    long pre = 0, post = 0;
    int got = sscanf(line + 1, "%ld %ld", &pre, &post);
    if (got < 1) {
        printf("err usage k <pre_us> [post_us]\n");
        return;
    }
    if (pre < 0) pre = 0;
    if (pre > FB_INJ_MAX_US) pre = FB_INJ_MAX_US;
    if (post < 0) post = 0;
    if (post > FB_INJ_MAX_US) post = FB_INJ_MAX_US;

    bool may_release = !calib_mode;
    fb_inj_set(true);
    busy_wait_us_32((uint32_t)pre);
    if (post > 0) {
        if (may_release) rst_release();
        busy_wait_us_32((uint32_t)post);
    }
    fb_inj_set(false);
    printf("fb inj done pre=%ld post=%ld rst=%s\n",
           pre, post, (post > 0 && may_release) ? "hz" : (rst_held ? "held" : "hz"));
    printf("ok\n");
}

// `m <delay_us> <hold_us>`: release PEX_RST first (at nominal 1.8 V, so the
// reset path is unaffected), then start the 1V8 droop after delay_us and hold
// it for hold_us.  This places the falling edge at a known time after release,
// instead of relying on the reset line while the rail is low.
static void cmd_rst_then_inject(char *line) {
    long delay = 0, hold = 0;
    if (sscanf(line + 1, "%ld %ld", &delay, &hold) != 2) {
        printf("err usage m <delay_us> <hold_us>\n");
        return;
    }
    if (delay < 0) delay = 0;
    if (delay > FB_INJ_MAX_US) delay = FB_INJ_MAX_US;
    if (hold < 0) hold = 0;
    if (hold > FB_INJ_MAX_US) hold = FB_INJ_MAX_US;

    if (!calib_mode) rst_release();
    busy_wait_us_32((uint32_t)delay);
    fb_inj_set(true);
    busy_wait_us_32((uint32_t)hold);
    fb_inj_set(false);
    printf("rst-inj done delay=%ld hold=%ld rst=%s\n",
           delay, hold, calib_mode ? "held" : "hz");
    printf("ok\n");
}

// ---------------------------------------------------------- PEX_DVDD crowbar
// `x <delay_us> <width_us> [hold_us]`: release PEX_RST at nominal rails, wait
// delay_us, pull the PEX_DVDD crowbar low for width_us, and optionally
// re-inject 1V8 for hold_us afterwards.  Both edges are placed by the Pico,
// so this is the only actuator fast enough for the fuse sense window
// (<1.35 ms after release).
static void crow_init(void) {
    gpio_init(PIN_CROWBAR);
    gpio_disable_pulls(PIN_CROWBAR);
    gpio_set_drive_strength(PIN_CROWBAR, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_dir(PIN_CROWBAR, GPIO_IN);
}

static void crow_set(bool on) {
    if (on) {
        gpio_set_dir(PIN_CROWBAR, GPIO_OUT);
        gpio_put(PIN_CROWBAR, 1);
    } else {
        gpio_set_dir(PIN_CROWBAR, GPIO_IN);
        gpio_disable_pulls(PIN_CROWBAR);
    }
}

// `n <hold_us>`: hold the PEX_DVDD injection (GP5) without touching PEX_RST.
// Current is injected into TP514 (PS_PEXVDD_FB_R) through the external
// resistor; U4 keeps the node at 1.816 V and lowers Vout:
//   Vout = 1.824 - 100*I_inj,  I_inj = (3.3 - Vf - 1.816)/R
//   475 ohm -> 1.575 V, 377 ohm -> 1.51 V, 330 ohm -> 1.465 V.
// Sinking TP514 instead RAISES Vout (overvoltage) - never wire it to GND.
static void cmd_pex_inj(char *line) {
    long hold = 0;
    if (sscanf(line + 1, "%ld", &hold) != 1) {
        printf("err usage n <hold_us>\n");
        return;
    }
    if (hold < 0) hold = 0;
    if (hold > FB_INJ_MAX_US) hold = FB_INJ_MAX_US;
    crow_set(true);
    busy_wait_us_32((uint32_t)hold);
    crow_set(false);
    printf("pex inj done hold=%ld\n", hold);
    printf("ok\n");
}

static void cmd_crowbar(char *line) {
    long delay = 0, width = 0, hold = 0;
    int got = sscanf(line + 1, "%ld %ld %ld", &delay, &width, &hold);
    if (got < 2) {
        printf("err usage x <delay_us> <width_us> [hold_us]\n");
        return;
    }
    if (delay < 0) delay = 0;
    if (delay > FB_INJ_MAX_US) delay = FB_INJ_MAX_US;
    if (width < 1) width = 1;
    if (width > 100000L) width = 100000L;
    if (hold < 0) hold = 0;
    if (hold > FB_INJ_MAX_US) hold = FB_INJ_MAX_US;

    if (!calib_mode) rst_release();
    busy_wait_us_32((uint32_t)delay);
    crow_set(true);
    busy_wait_us_32((uint32_t)width);
    crow_set(false);
    if (hold > 0) {
        /* keep the same actuator (PEX_DVDD) on after the crowbar pulse */
        crow_set(true);
        busy_wait_us_32((uint32_t)hold);
        crow_set(false);
    }
    printf("crow done delay=%ld width=%ld hold=%ld rst=%s\n",
           delay, width, hold, calib_mode ? "held" : "hz");
    printf("ok\n");
}

// ------------------------------------------------------------ I2C (read-only)
// The VRM's SCL/SDA sit on GP0/GP1 (I2C0).  Nothing here writes payload
// bytes: `i r` emits the one-byte register address with a repeated START and
// immediately reads.  The pins are left high-Z until the first `i` command,
// so boot and the PWM rail never depend on the bus.
#define I2C_TO_US 20000

static bool i2c_up;
static uint32_t i2c_baud_hz = 100000;

static void i2c_pins_float(void) {
    gpio_disable_pulls(PIN_I2C_SDA);
    gpio_init(PIN_I2C_SDA);
    gpio_disable_pulls(PIN_I2C_SCL);
    gpio_init(PIN_I2C_SCL);
}

// Both lines must read high before the controller takes them over: a low line
// means the GPU is unpowered, the bus is shorted, or another master is busy.
static bool i2c_bring_up(void) {
    if (i2c_up) return true;
    i2c_pins_float();
    if (!gpio_get(PIN_I2C_SDA) || !gpio_get(PIN_I2C_SCL)) {
        printf("err i2c-bus-low\n");
        return false;
    }
    i2c_init(I2C_BUS, i2c_baud_hz);
    gpio_disable_pulls(PIN_I2C_SDA);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_disable_pulls(PIN_I2C_SCL);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    i2c_up = true;
    return true;
}

static void i2c_release(void) {
    if (i2c_up) i2c_deinit(I2C_BUS);
    i2c_up = false;
    i2c_pins_float();
}

static void cmd_i2c(char *line) {
    char op = line[1];
    while (op == ' ') op = *(++line + 1);   // tolerate "i  s"
    if (op == 'q') {
        i2c_release();
        printf("i2c released\nok\n");
        return;
    }
    if (op == 'f') {
        long hz = strtol(line + 2, NULL, 10);
        if (hz == 100000 || hz == 400000 || hz == 1000000) {
            i2c_baud_hz = (uint32_t)hz;
            if (i2c_up) { i2c_deinit(I2C_BUS); i2c_up = false; }
            printf("i2c baud %ld\nok\n", hz);
        } else {
            printf("err i2c-baud\n");
        }
        return;
    }
    if (op != 's' && op != 'r') {
        printf("err usage i s | i r <addr> <reg> <n> | i f <hz> | i q\n");
        return;
    }
    if (!i2c_bring_up()) return;

    if (op == 's') {
        printf("i2c scan:");
        for (uint a = 0x08; a < 0x78; a++) {
            uint8_t d;
            if (i2c_read_timeout_us(I2C_BUS, a, &d, 1, false, I2C_TO_US) == 1)
                printf(" %02x", a);
        }
        printf("\nok\n");
        return;
    }

    // i r <addr> <reg> <n>: one-byte register address, repeated START, read.
    long addr = 0, reg = 0, n = 0;
    if (sscanf(line + 2, "%ld %ld %ld", &addr, &reg, &n) != 3 ||
        addr < 0x08 || addr > 0x77 || reg < 0 || reg > 0xff ||
        n < 1 || n > 32) {
        printf("err usage i s | i r <addr> <reg> <n> | i f <hz> | i q\n");
        return;
    }
    uint8_t r = (uint8_t)reg;
    int w = i2c_write_timeout_us(I2C_BUS, (uint8_t)addr, &r, 1, true, I2C_TO_US);
    if (w != 1) {
        printf("err i2c %d\n", w);
        return;
    }
    uint8_t d[32];
    int got = i2c_read_timeout_us(I2C_BUS, (uint8_t)addr, d, (size_t)n, false,
                                  I2C_TO_US);
    if (got != (int)n) {
        printf("err i2c %d\n", got);
        return;
    }
    printf("i2c ok");
    for (int i = 0; i < got; i++) printf(" %02x", d[i]);
    printf("\nok\n");
}


// ---------------------------------------------------------- ns timing
// `z` shapes the reset pulse below the 1 us timer tick.  RP2350's DWT has no
// cycle counter (DWT_CTRL.NOCYCCNT reads 1), so a free PWM slice counts
// clk_sys (6.67 ns per tick at 150 MHz) and software extends its 16-bit
// counter to 32 bits.  Polling stays far below one 65536-tick wrap (437 us),
// so no wrap is missed; intervals up to the 28.6 s 32-bit wrap measure with
// unsigned differences.
#define RUNT_MAX_NS 100000000u  // 100 ms per segment
#define CYC_SLICE   0u          // no pin mapped to slice 0; counter only

static uint32_t cyc_hz;
static uint16_t cyc_last;
static uint32_t cyc_hi;

static void cyc_init(void) {
    cyc_hz = clock_get_hz(clk_sys);
    if (!cyc_hz) cyc_hz = 150000000u;
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv_int_frac(&c, 1, 0);
    pwm_config_set_wrap(&c, 0xFFFFu);
    pwm_init(CYC_SLICE, &c, true);
    cyc_last = (uint16_t)pwm_get_counter(CYC_SLICE);
    cyc_hi = 0;
}

static uint32_t __not_in_flash_func(cyc_now)(void) {
    uint16_t v = (uint16_t)pwm_get_counter(CYC_SLICE);
    if (v < cyc_last) cyc_hi += 0x10000u;
    cyc_last = v;
    return cyc_hi | v;
}

// Wait ns and return the measured width in ns.  The start count is read after
// the caller's edge write and the return is just before the next one, so the
// measurement is the wait plus a few cycles of loop overhead; the edge-to-edge
// interval adds the next GPIO write's latency on top.
static uint32_t __not_in_flash_func(cyc_wait_ns)(uint32_t ns) {
    uint32_t t0 = cyc_now();
    if (ns) {
        uint32_t cycles =
            (uint32_t)(((uint64_t)ns * cyc_hz + 500000000ull) / 1000000000ull);
        if (!cycles) cycles = 1;
        while (cyc_now() - t0 < cycles) tight_loop_contents();
    }
    return (uint32_t)((uint64_t)(cyc_now() - t0) * 1000000000ull / cyc_hz);
}

// ---------------------------------------------------------------- ADC
static void adc_setup(void) {
    adc_init();
    adc_gpio_init(PIN_NVVDD_ADC);
    adc_select_input(NVVDD_ADC_CH);
}

static uint32_t adc_avg_ms(uint32_t ms, uint32_t *n_out) {
    uint64_t deadline = time_us_64() + (uint64_t)ms * 1000u;
    uint32_t n = 0;
    uint64_t acc = 0;
    do {
        acc += adc_read();
        n++;
    } while (time_us_64() < deadline);
    if (n_out) *n_out = n;
    if (!n) return 0;
    last_adc = (uint32_t)((acc + n / 2u) / n);
    return last_adc;
}

// ------------------------------------------------------- stock calibration
static bool stock_auto;            // the slot asks for an armed boot
static uint16_t stock_left;        // armed boots left
static rail_cfg_t stock_rail;

static stock_slot_t slot_build(uint16_t ccr, uint16_t auto_arm, uint16_t auto_left,
                               const rail_cfg_t *rail) {
    stock_slot_t s;
    memset(&s, 0, sizeof s);
    s.magic = STOCK_MAGIC;
    s.version = STOCK_VERSION;
    s.ccr = ccr;
    s.auto_arm = auto_arm;
    s.auto_left = auto_left;
    if (rail) {
        const uint16_t *f = (const uint16_t *)rail;
        for (size_t i = 0; i < sizeof *rail / sizeof *f; i++) s.rail[i] = f[i];
    }
    s.sum = s.magic + s.version + s.ccr + s.auto_arm + s.auto_left;
    for (size_t i = 0; i < sizeof s.rail / sizeof s.rail[0]; i++) s.sum += s.rail[i];
    return s;
}

static bool slot_matches(const stock_slot_t *s, const stock_slot_t *want) {
    if (s->magic != want->magic || s->version != want->version ||
        s->ccr != want->ccr || s->sum != want->sum ||
        s->auto_arm != want->auto_arm || s->auto_left != want->auto_left) return false;
    for (size_t i = 0; i < sizeof s->rail / sizeof s->rail[0]; i++)
        if (s->rail[i] != want->rail[i]) return false;
    return true;
}

// A v1 image (upstream: stock CCR only) stays valid and is read unchanged.
static void stock_load(void) {
    const stock_slot_t *s = (const stock_slot_t *)(XIP_BASE + STOCK_SLOT_OFFSET);
    stock_valid = false;
    stock_auto = false;
    stock_left = 0;
    memset(&stock_rail, 0, sizeof stock_rail);
    if (s->magic != STOCK_MAGIC || s->ccr < CCR_MIN || s->ccr > CCR_MAX) return;
    if (s->version == STOCK_VERSION_V1) {
        if (s->sum == s->magic + s->version + s->ccr) {
            stock_ccr = s->ccr;
            stock_valid = true;
        }
        return;
    }
    if (s->version != STOCK_VERSION || s->auto_arm > 1u) return;
    rail_cfg_t rail;
    uint16_t *f = (uint16_t *)&rail;
    for (size_t i = 0; i < sizeof rail / sizeof *f; i++) f[i] = s->rail[i];
    if (s->auto_arm == 1u && (!rail_cfg_valid(&rail) || s->auto_left == 0u)) return;
    stock_slot_t want = slot_build(s->ccr, s->auto_arm, s->auto_left, s->auto_arm ? &rail : NULL);
    if (s->sum != want.sum) return;
    stock_ccr = s->ccr;
    stock_valid = true;
    if (s->auto_arm == 1u) {
        stock_auto = true;
        stock_left = s->auto_left;
        stock_rail = rail;
    }
}

// Read the slot back through XIP.  flash_range_erase/program flush the XIP
// cache before returning, so these reads see what flash holds now.
static bool stock_erased_ok(void) {
    const uint8_t *p = (const uint8_t *)(XIP_BASE + STOCK_SLOT_OFFSET);
    for (size_t i = 0; i < sizeof(stock_slot_t); i++)
        if (p[i] != 0xFFu) return false;
    return true;
}

// Runs with interrupts off while XIP is unusable, so it lives in RAM.
static bool __not_in_flash_func(stock_save)(const stock_slot_t *want) {
    uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 0, sizeof page);
    memcpy(page, want, sizeof *want);
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(STOCK_SLOT_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(STOCK_SLOT_OFFSET, page, FLASH_PAGE_SIZE);
    restore_interrupts(ints);
    return slot_matches((const stock_slot_t *)(XIP_BASE + STOCK_SLOT_OFFSET), want);
}

static bool __not_in_flash_func(stock_erase)(void) {
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(STOCK_SLOT_OFFSET, FLASH_SECTOR_SIZE);
    restore_interrupts(ints);
    return stock_erased_ok();
}

// ------------------------------------------------------- glitch trace
// Free-running ADC into a 32 KiB DMA ring, best effort: if no DMA channel or
// the capture cannot start, `g` still runs and reports trace=off.  Absolute
// sample index k lives at trace_buf[k & TRACE_MASK]; `y` prints the window
// around t0 (PEX_RST release) using those absolute indices, so an unwrapped
// buffer never mixes in uninitialised samples.
#define TRACE_RING_BITS   15   // DMA ring size is 2^15 bytes
#define TRACE_SAMPLES     (1u << (TRACE_RING_BITS - 1))  // 16384 halfwords
#define TRACE_MASK        (TRACE_SAMPLES - 1u)
#define TRACE_COUNT_INIT  0x0FFFFFFFu
#define TRACE_PRE         1500u   // 3 ms before t0 at 2 us/sample
#define TRACE_POST        6000u   // 12 ms after t0

static uint16_t trace_buf[TRACE_SAMPLES] __attribute__((aligned(1u << TRACE_RING_BITS)));
static int trace_dma = -1;
static uint32_t trace_consumed;
static uint32_t trace_t0;
static uint32_t trace_sample_ns;
static uint64_t trace_t_start;
static bool trace_ok;
static bool trace_valid;
static bool trace_overflow;
static uint32_t trace_pre = TRACE_PRE;    // samples printed before t0
static uint32_t trace_post = TRACE_POST;  // samples printed after t0

static uint32_t trace_remaining(void) {
    return dma_channel_hw_addr(trace_dma)->transfer_count &
           DMA_CH0_TRANS_COUNT_COUNT_BITS;
}

static bool trace_begin(void) {
    if (trace_dma < 0) trace_dma = dma_claim_unused_channel(false);
    if (trace_dma < 0) return false;
    dma_channel_config c = dma_channel_get_default_config(trace_dma);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_ring(&c, true, TRACE_RING_BITS);
    dma_channel_set_config(trace_dma, &c, false);
    dma_channel_set_read_addr(trace_dma, &adc_hw->fifo, false);
    dma_channel_set_write_addr(trace_dma, trace_buf, false);
    dma_channel_set_transfer_count(
        trace_dma, dma_encode_transfer_count(TRACE_COUNT_INIT), false);
    adc_run(false);
    adc_fifo_drain();
    adc_fifo_setup(true, true, 1, false, false);
    trace_consumed = 0;
    trace_t0 = 0;
    trace_sample_ns = 0;
    trace_valid = false;   // no stale window between g and y
    trace_overflow = false;
    trace_t_start = time_us_64();
    dma_channel_start(trace_dma);
    adc_run(true);
    trace_ok = true;
    return true;
}

// Called in the timed loop right after the PEX_RST release.  One register
// read costs well under an ADC sample (2 us).
static void trace_mark_t0(void) {
    if (trace_ok) trace_t0 = TRACE_COUNT_INIT - trace_remaining();
}

static void trace_end(void) {
    if (!trace_ok) return;
    uint32_t rem = trace_remaining();   // snapshot before stopping
    adc_run(false);
    busy_wait_us_32(2);
    uint32_t rem2 = trace_remaining();
    if (rem2 < rem) rem = rem2;
    trace_overflow = (adc_hw->fcs & ADC_FCS_OVER_BITS) != 0;
    dma_channel_abort(trace_dma);
    adc_fifo_setup(false, false, 0, false, false);
    adc_fifo_drain();
    trace_consumed = TRACE_COUNT_INIT - rem;
    uint64_t elapsed = time_us_64() - trace_t_start;
    trace_sample_ns = trace_consumed
        ? (uint32_t)(elapsed * 1000u / trace_consumed) : 0;
    trace_valid = trace_consumed > 0;
    trace_ok = false;
}

// ------------------------------------------------------- rail-edge trigger
// 'a' arms a one-shot that waits for a rail to rise through a threshold, so
// the dip lands on the cold power-on path where the GA10x boot ROM really
// senses the fuses (a warm PEX_RST release does not run that path).
//
// Actuators, selected by mask bits (OR):
//   bit0  GP6 -> gate of a logic-level N-MOS, drain -> R_pd -> U812 pin 1 REFIN (NVVDD)
//   bit1  GP7 -> gate of a logic-level N-MOS, drain -> R_pd -> U503 pin 1 REFIN (MSVDD)
//   bit2  PWMVID dip to the optional 9th argument (default CCR_MIN)
// The pull-down pins are high-Z (FET off) at power-up and after every shot.
//
// While armed the ADC capture ring runs free and the main loop, which then
// does not sleep, examines every new sample: the crossing is seen within one
// or two samples (2 us each).  t = 0 is the crossing sample; after delay_us
// come count pulses of width_us, gap_us apart; then PEX_RST* (GP8, read-only)
// is watched for post_us and its first rising edge is reported as pexrel_us.
//
// The shot prints nothing: USB is usually down during the power cycle, so the
// result line is kept in RAM and returned by 'v'.
//
// 'Q 1 [n]' stores the armed configuration with an auto-arm flag: the next n
// boots arm the trigger before stdio is initialised, so a cycle that also
// removes +5VSB still fires (the RP2350 runs long before the VRM of the
// card).  A crossing seen more than RAIL_LATE_MAX_US late is not fired.
#define RAIL_ARGS          8u
#define RAIL_THR_MIN_MV    100u
#define RAIL_THR_MAX_MV    1200u
#define RAIL_DELAY_MAX_US  5000u
#define RAIL_WIDTH_MIN_US  1u
#define RAIL_WIDTH_MAX_US  2000u
#define RAIL_COUNT_MAX     16u
#define RAIL_GAP_MAX_US    5000u
#define RAIL_POST_MAX_US   60000u    // post_us is a uint16_t
#define RAIL_MASK_MIN      1u
#define RAIL_MASK_MAX      7u
#define RAIL_PRE_SAMPLES   1500u    // 3 ms of rail before the trigger sample
#define RAIL_POST_SAMPLES  8192u    // cap: half the ring after the trigger
#define RAIL_BACK_MAX      1024u    // samples to walk back to the crossing
#define RAIL_LATE_MAX_US   500u     // detected later than this: not fired
#define RAIL_AUTO_DEFAULT  20u      // armed boots stored by 'Q 1'
#define RAIL_AUTO_MAX      1000u
#define RAIL_USAGE "a <src> <thr_mv> <delay_us> <width_us> <count> <gap_us> <post_us> <mask> [dip_ccr]"

static rail_cfg_t rail_cfg;
static bool rail_armed;
static bool rail_fired;              // a result line is waiting in 'v'
static bool rail_auto_boot;          // this arm came from the flash slot
static bool rail_auto_skipped;       // boot: the rail was already high
static bool rail_wait_low;            // 'A': the rail is high now; wait for it to fall first
static bool rail_slot_saved = true;
static char rail_result[192];
static uint32_t rail_thr;            // threshold in ADC counts
static uint32_t rail_seen;           // samples already examined
static uint32_t rail_floor;          // sample index the capture started at

static const uint16_t rail_lo[RAIL_ARGS] = {
    0, RAIL_THR_MIN_MV, 0, RAIL_WIDTH_MIN_US, 1, 0, 0, RAIL_MASK_MIN };
static const uint16_t rail_hi[RAIL_ARGS] = {
    1, RAIL_THR_MAX_MV, RAIL_DELAY_MAX_US, RAIL_WIDTH_MAX_US, RAIL_COUNT_MAX,
    RAIL_GAP_MAX_US, RAIL_POST_MAX_US, RAIL_MASK_MAX };
static const char *const rail_name[RAIL_ARGS] = {
    "src", "thr", "delay", "width", "count", "gap", "post", "mask" };

static bool rail_cfg_valid(const rail_cfg_t *c) {
    const uint16_t *f = (const uint16_t *)c;
    for (size_t i = 0; i < RAIL_ARGS; i++)
        if (f[i] < rail_lo[i] || f[i] > rail_hi[i]) return false;
    return c->dip >= CCR_MIN && c->dip < CCR_MAX;
}

static uint32_t mv_to_counts(uint32_t mv) {
    return (mv * 4095u + 1650u) / 3300u;     // 3.3 V reference, as the 'v' mv= field
}

static uint32_t trace_written(void) {
    return TRACE_COUNT_INIT - trace_remaining();
}

// REFIN pull-down actuator.
//   PD_DIRECT 0: the pin drives the gate of a logic-level N-MOS, drain -> R_pd ->
//   REFIN.  High = on, high-Z = off; the gate pull-down on the board keeps the
//   FET off while the Pico is in reset or unpowered.
//   PD_DIRECT 1: no transistor, pin -> R_pd -> REFIN.  Low = on.  The IO bank
//   interlocks the pad: OUT is overridden LOW for good and OE is forced off
//   between pulses, so no software path can put 3.3 V on REFIN.
static void pd_init(uint pin) {
    gpio_init(pin);
    gpio_disable_pulls(pin);
#if PD_DIRECT
    gpio_put(pin, 0);
    gpio_set_outover(pin, GPIO_OVERRIDE_LOW);
    gpio_set_oeover(pin, GPIO_OVERRIDE_LOW);
#else
    gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_dir(pin, GPIO_IN);
#endif
}

static inline void pd_set(uint pin, bool on) {
#if PD_DIRECT
    gpio_set_oeover(pin, on ? GPIO_OVERRIDE_HIGH : GPIO_OVERRIDE_LOW);
#else
    if (on) {
        gpio_put(pin, 1);
        gpio_set_dir(pin, GPIO_OUT);
    } else {
        gpio_set_dir(pin, GPIO_IN);
        gpio_disable_pulls(pin);
    }
#endif
}

// PEX_RST* of the card through 10k: an input only, never driven.
static void pex_sense_init(void) {
    gpio_init(PIN_PEX_SENSE);
    gpio_disable_pulls(PIN_PEX_SENSE);
    gpio_set_dir(PIN_PEX_SENSE, GPIO_IN);
}

// Free-running capture on one rail; only samples written from now on are
// trigger candidates.
static bool rail_start_capture(uint ch) {
    adc_run(false);
    adc_fifo_drain();
    adc_select_input(ch);
    trace_pre = RAIL_PRE_SAMPLES;
    trace_post = RAIL_POST_SAMPLES;
    if (!trace_begin()) return false;
    rail_floor = rail_seen = trace_written();
    return true;
}

static void rail_stop_capture(void) {
    trace_end();
    adc_select_input(NVVDD_ADC_CH);
}

// 0 = armed, 1 = the rail is already above the threshold, 2 = no capture.
// defer: a rail above the threshold is not an error; the trigger then waits
// for it to fall first ('A').
static int rail_arm(const rail_cfg_t *c, bool automatic, bool defer) {
    uint ch = c->src ? MSVDD_ADC_CH : NVVDD_ADC_CH;
    uint32_t thr = mv_to_counts(c->thr_mv);
    adc_run(false);
    adc_select_input(ch);
    uint32_t now = adc_avg_ms(5, NULL);
    rail_wait_low = now >= thr;
    if (rail_wait_low && !defer) {
        adc_select_input(NVVDD_ADC_CH);
        return 1;
    }
    if (!rail_start_capture(ch)) {
        adc_select_input(NVVDD_ADC_CH);
        return 2;
    }
    rail_cfg = *c;
    rail_thr = thr;
    rail_auto_boot = automatic;
    rail_armed = true;
    return 0;
}

static void __not_in_flash_func(rail_actuators)(bool on) {
    if (rail_cfg.mask & 1u) pd_set(PIN_NVVDD_PD, on);
    if (rail_cfg.mask & 2u) pd_set(PIN_MSVDD_PD, on);
    if (rail_cfg.mask & 4u) pwm_set(on ? rail_cfg.dip : (uint16_t)cur_ccr);
}

// The timed part, in RAM: delay, pulse train, then the PEX_RST* watch.
// Returns the time of the first rising PEX_RST* edge after t_trig (0 = none).
static uint32_t __not_in_flash_func(rail_pulse)(uint32_t t_trig, uint32_t *lat_us,
                                                uint32_t *pex0) {
    const rail_cfg_t *c = &rail_cfg;
    *pex0 = gpio_get(PIN_PEX_SENSE) ? 1u : 0u;
    cyc_wait_ns((uint32_t)c->delay_us * 1000u);
    *lat_us = time_us_32() - t_trig;         // detection to the first actuator edge
    for (uint32_t p = 0; p < c->count; p++) {
        rail_actuators(true);
        cyc_wait_ns((uint32_t)c->width_us * 1000u);
        rail_actuators(false);
        if (p + 1u < c->count) cyc_wait_ns((uint32_t)c->gap_us * 1000u);
    }
    uint32_t t_end = time_us_32();
    uint32_t t_rel = 0, prev = *pex0;
    while (time_us_32() - t_end < c->post_us) {
        uint32_t lvl = gpio_get(PIN_PEX_SENSE) ? 1u : 0u;
        if (lvl && !prev && !t_rel) t_rel = time_us_32() - t_trig;
        prev = lvl;
    }
    return t_rel;
}

static void rail_fire(uint32_t idx) {
    rail_armed = false;
    const rail_cfg_t *c = &rail_cfg;
    // t0 for 'y' and for the lateness: the first sample at or above the threshold
    uint32_t k = idx, n = 0;
    while (k > rail_floor && n < RAIL_BACK_MAX &&
           (trace_buf[(k - 1u) & TRACE_MASK] & 0xFFFu) >= rail_thr) {
        k--;
        n++;
    }
    bool found = n < RAIL_BACK_MAX && k > rail_floor;
    uint32_t t_trig = time_us_32();
    uint32_t lat_us = 0, pex0 = 0, t_rel = 0;
    bool fired = found && (idx + 1u - k) * 2000u <= RAIL_LATE_MAX_US * 1000u;
    if (fired) {
        t_rel = rail_pulse(t_trig, &lat_us, &pex0);
    } else {
        pex0 = gpio_get(PIN_PEX_SENSE) ? 1u : 0u;
    }
    rail_actuators(false);
    trace_t0 = found ? k : idx;
    trace_post = c->post_us / 2u + 2000u;
    if (trace_post > RAIL_POST_SAMPLES) trace_post = RAIL_POST_SAMPLES;
    rail_stop_capture();
    uint32_t late_us = found ? (uint32_t)((uint64_t)(idx + 1u - k) * trace_sample_ns / 1000u)
                             : 999999u;
    snprintf(rail_result, sizeof rail_result,
             "src=%u thr=%u delay=%u width=%u count=%u gap=%u post=%u mask=%u trig=%lu "
             "lat_us=%lu late_us=%lu pex0=%lu pexrel_us=%ld trace=%s skipped=%u",
             rail_cfg.src, rail_cfg.thr_mv, rail_cfg.delay_us, rail_cfg.width_us,
             rail_cfg.count, rail_cfg.gap_us, rail_cfg.post_us, rail_cfg.mask,
             (unsigned long)rail_thr, (unsigned long)lat_us, (unsigned long)late_us,
             (unsigned long)pex0, (long)(fired && t_rel ? (int32_t)t_rel : -1),
             trace_valid ? "ok" : "off", fired ? 0u : 1u);
    rail_fired = true;
    // An armed boot from the slot is spent by a fired shot only.
    if (fired && rail_auto_boot) {
        rail_auto_boot = false;
        if (stock_left) stock_left--;
        stock_auto = stock_left != 0;
        stock_slot_t want = slot_build(stock_ccr, stock_auto ? 1u : 0u, stock_left,
                                       stock_auto ? &rail_cfg : NULL);
        rail_slot_saved = stock_save(&want);
    }
}

// Called from the main loop for every new sample while armed.
static void rail_poll(void) {
    if (!trace_ok) {
        rail_armed = false;
        return;
    }
    uint32_t now = trace_written();
    if (now == rail_seen) {
        // The DMA count lasts about 400 s (0x0FFFFFFF samples).  A trigger that has
        // outlived it gets a fresh capture: nothing before the crossing matters.
        if (now == TRACE_COUNT_INIT &&
            !rail_start_capture(rail_cfg.src ? MSVDD_ADC_CH : NVVDD_ADC_CH)) rail_armed = false;
        return;
    }
    rail_seen = now;
    uint32_t idx = now - 1u;
    if ((trace_buf[idx & TRACE_MASK] & 0xFFFu) < rail_thr) {
        rail_wait_low = false;     // the rail has been below thr: its next rise is a power-on
        return;
    }
    if (rail_wait_low) return;    // 'A' while the rail was high: wait for the switch-off
    rail_fire(idx);
}


// The arguments of 'a' that follow the first `skip` blank-separated fields of
// the line.  Returns the number of fields read (0 = none) or -1 after printing
// a range error.
static int rail_parse(char *line, int skip, rail_cfg_t *c) {
    char *p = line;
    for (int i = 0; i < skip && p; i++) {
        p = strchr(p, ' ');
        if (p) p++;
    }
    long v[9] = { 0 };
    int got = p ? sscanf(p, "%ld %ld %ld %ld %ld %ld %ld %ld %ld",
                        &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8]) : 0;
    if (got <= 0) return 0;
    if (got < (int)RAIL_ARGS) return got;      // the caller decides whether that is a usage error
    uint16_t *f = (uint16_t *)c;
    for (size_t i = 0; i < RAIL_ARGS; i++) {
        if (v[i] < (long)rail_lo[i] || v[i] > (long)rail_hi[i]) {
            printf("err %s-range %u..%u\n", rail_name[i], rail_lo[i], rail_hi[i]);
            return -1;
        }
        f[i] = (uint16_t)v[i];
    }
    if (got > (int)RAIL_ARGS && (v[RAIL_ARGS] < (long)CCR_MIN || v[RAIL_ARGS] >= (long)CCR_MAX)) {
        printf("err dip-range %u..%u\n", CCR_MIN, CCR_MAX - 1u);
        return -1;
    }
    c->dip = got > (int)RAIL_ARGS ? (uint16_t)v[RAIL_ARGS] : (uint16_t)CCR_MIN;
    return got;
}

// 'a': the rail must be low.  'A' (defer): a high rail is accepted, see rail_poll.
static void cmd_rail_arm(char *line, bool defer) {
    rail_cfg_t c;
    int got = rail_parse(line, 1, &c);
    if (got < (int)RAIL_ARGS) {
        printf("err usage " RAIL_USAGE "\n");
        return;
    }
    if (rail_armed) {
        printf("err already-armed\n");
        return;
    }
    if (!stock_valid) {
        printf("err calib-mode (store a stock CCR with 'w' first)\n");
        return;
    }
    int rc = rail_arm(&c, false, defer);
    if (rc == 1) {
        printf("err rail-already-high (src=%u reads above thr_mv=%u; power the card off first)\n",
               c.src, c.thr_mv);
        return;
    }
    if (rc != 0) {
        printf("err no-capture (DMA unavailable)\n");
        return;
    }
    rail_fired = false;
    printf("rail armed src=%u thr_mv=%u delay=%u width=%u count=%u gap=%u post=%u mask=%u dip=%u\n",
           c.src, c.thr_mv, c.delay_us, c.width_us, c.count, c.gap_us, c.post_us, c.mask, c.dip);
    if (rail_wait_low)
        printf("rail high now: the trigger waits until it falls (card off), then fires on its rise\n");
    printf("ok\n");
}

static void cmd_rail_disarm(void) {
    if (!rail_armed) {
        printf("err not-armed\n");
        return;
    }
    rail_armed = false;
    rail_stop_capture();
    printf("rail disarmed\nok\n");
}

// 'Q 1 [n]': store the armed configuration as an auto-arm for n boots.
// 'Q 0': clear it.  Without it a cycle that also removes +5VSB finds the
// Pico disarmed when the rail rises.
static void cmd_rail_persist(char *line) {
    long on = 0, n = RAIL_AUTO_DEFAULT;
    int got = sscanf(line + 1, "%ld %ld", &on, &n);
    if (got < 1 || (on != 0 && on != 1)) {
        printf("err usage Q 1 [n [a-args]] | Q 0\n");
        return;
    }
    if (!stock_valid) {
        printf("err calib-mode (store a stock CCR with 'w' first)\n");
        return;
    }
    stock_slot_t want;
    rail_cfg_t cfg = rail_cfg;     // the armed configuration, or "Q 1 n <a-args>"
    if (on) {
        int args = rail_parse(line, 3, &cfg);
        if (args < 0) return;                         // range error, printed
        if (args > 0 && args < (int)RAIL_ARGS) {
            printf("err usage Q 1 n " RAIL_USAGE "\n");
            return;
        }
        if (args == 0 && !rail_armed) {
            printf("err not-armed (arm with 'a' or 'A' first, or pass the a-arguments)\n");
            return;
        }
        if (n < 1) n = 1;
        if (n > (long)RAIL_AUTO_MAX) n = RAIL_AUTO_MAX;
        want = slot_build(stock_ccr, 1u, (uint16_t)n, &cfg);
    } else {
        want = slot_build(stock_ccr, 0u, 0u, NULL);
    }
    if (!stock_save(&want)) {
        rail_slot_saved = false;
        printf("err stock-write-failed\n");
        return;
    }
    rail_slot_saved = true;
    stock_auto = on != 0;
    stock_left = want.auto_left;
    stock_rail = cfg;
    printf("slot auto=%u left=%u ccr=%u src=%u thr_mv=%u delay=%u width=%u count=%u gap=%u "
           "post=%u mask=%u dip=%u\n",
           stock_auto ? 1u : 0u, stock_left, stock_ccr, cfg.src, cfg.thr_mv,
           cfg.delay_us, cfg.width_us, cfg.count, cfg.gap_us,
           cfg.post_us, cfg.mask, cfg.dip);
    printf("ok\n");
}

// ------------------------------------------------------------- commands
static void cmd_status(void) {
    uint32_t mv = last_adc * 3300u / 4095u;
    uint32_t now = last_adc;
    if (trace_ok) {                       // live sample while a capture runs
        uint32_t w = trace_written();
        if (w) now = trace_buf[(w - 1u) & TRACE_MASK] & 0xFFFu;
    }
    printf("pwmvid clk=%luMHz mode=%s wrap=%u ",
           (unsigned long)(clock_get_hz(clk_sys) / 1000000u),
           calib_mode ? "calib" : "normal", PWM_WRAP);
    print_duty();
    printf(" adc=%lu mv=%lu stock=%u flash=%s rst=%s\n",
           (unsigned long)last_adc, (unsigned long)mv,
           stock_ccr, stock_valid ? "valid" : "none",
           rst_held ? "low" : "hz");
    printf(" armed=%u fired=%u auto=%u left=%u now=%lu waitlow=%u\n",
           rail_armed ? 1u : 0u, rail_fired ? 1u : 0u, stock_auto ? 1u : 0u,
           stock_left, (unsigned long)now, rail_armed && rail_wait_low ? 1u : 0u);
    printf(" pd=%s\n", PD_WIRING);
    if (stock_auto && !rail_slot_saved) printf("slot-flash-stale\n");
    if (rail_fired) printf("rail %s\n", rail_result);
    printf("ok\n");
}

static void cmd_duty(char *line) {
    char *end = NULL;
    long v = strtol(line + 1, &end, 10);
    if (end == line + 1) { printf("err usage d <ccr>\n"); return; }
    if (v < (long)CCR_MIN || v > (long)CCR_MAX) {
        printf("err ccr-range %u..%u\n", CCR_MIN, CCR_MAX);
        return;
    }
    pwm_set((uint16_t)v);
    printf("duty ");
    print_duty();
    printf("\nok\n");
}

static void cmd_adc(void) {
    uint32_t n = 0;
    uint32_t c = adc_avg_ms(100, &n);
    printf("adc avg=%lu n=%lu mv=%lu\n",
           (unsigned long)c, (unsigned long)n,
           (unsigned long)(c * 3300u / 4095u));
    printf("ok\n");
}

// Servo to a recorded stock ADC target.  Initial calibration starts at 30 %,
// below the target, so its first move is up; an idle recheck may need a small
// move down (lower duty is the safe direction).  The first step must move the
// ADC: before PGOOD the uP9512P ignores PWMVID and the rail sits at its boot
// divider, so stepping blind would jump when PGOOD rises.
static void cmd_servo(char *line) {
    char *end = NULL;
    long target = strtol(line + 1, &end, 10);
    if (end == line + 1 || target < 0 || target > 4095) {
        printf("err usage c <target_counts 0..4095>\n");
        return;
    }

    uint32_t before = adc_avg_ms(100, NULL);
    uint16_t start = cur_ccr;
    long gap = target - (long)before;
    if (labs(gap) <= 2) {
        printf("servo follow delta=0\n");
        printf("servo done ccr=%u adc=%lu target=%ld status=OK\n",
               start, (unsigned long)before, target);
        printf("ok\n");
        return;
    }

    int dir = gap > 0 ? 1 : -1;
    if ((dir > 0 && start >= CCR_MAX) || (dir < 0 && start <= CCR_MIN)) {
        printf("servo done ccr=%u adc=%lu target=%ld status=CCR_LIMIT\n",
               start, (unsigned long)before, target);
        printf("ok\n");
        return;
    }

    pwm_set((uint16_t)(start + dir));
    uint32_t after = adc_avg_ms(100, NULL);
    long delta = (long)after - (long)before;
    if (labs(delta) < 2) {
        pwm_set(start);
        printf("servo status=NOT_FOLLOWING ccr=%u adc=%lu target=%ld\n",
               start, (unsigned long)before, target);
        printf("err not-following\n");
        return;
    }
    printf("servo follow delta=%ld dir=%d\n", delta, dir);

    const char *status = "OK";
    uint16_t prev_ccr = start;
    uint32_t prev_adc = before;
    uint32_t adc = after;
    while (true) {
        if (getchar_timeout_us(0) != PICO_ERROR_TIMEOUT) {
            status = "ABORTED";
            break;
        }
        if ((long)adc >= target - 2 && (long)adc <= target + 2) break;
        if (dir > 0 && (long)adc > target + 25) {
            status = "OVERSHOOT";
            break;
        }
        if ((dir > 0 && (long)adc > target) ||
            (dir < 0 && (long)adc < target)) break;  // crossed; choose below
        if ((dir > 0 && cur_ccr >= CCR_MAX) ||
            (dir < 0 && cur_ccr <= CCR_MIN)) break;
        prev_ccr = cur_ccr;
        prev_adc = adc;
        pwm_set((uint16_t)(cur_ccr + dir));
        adc = adc_avg_ms(100, NULL);
        printf("servo step ");
        print_duty();
        printf(" adc=%lu\n", (unsigned long)adc);
    }
    if (strcmp(status, "OVERSHOOT") == 0) {
        // The guard fires when a step jumped past target+25; return to the
        // step before the jump even if that sample is farther from target.
        pwm_set(prev_ccr);
        adc = prev_adc;
    } else if (labs((long)prev_adc - target) < labs((long)adc - target)) {
        pwm_set(prev_ccr);
        adc = prev_adc;
        if (strcmp(status, "OK") == 0) status = "CLOSEST_BACK";
    }
    if (strcmp(status, "OK") == 0 && dir > 0 && cur_ccr >= CCR_MAX &&
        (long)adc < target - 2)
        status = "CCR_MAX";
    if (strcmp(status, "OK") == 0 && dir < 0 && cur_ccr <= CCR_MIN &&
        (long)adc > target + 2)
        status = "CCR_MIN";
    printf("servo done ccr=%u adc=%lu target=%ld status=%s\n",
           cur_ccr, (unsigned long)adc, target, status);
    printf("ok\n");
}

static void cmd_hold(void) {
    rst_low();
    printf("rst low\nok\n");
}

static void cmd_release(void) {
    rst_release();
    printf("rst high-z\nok\n");
}

static void cmd_pulse(void) {
    pulse_low(100);
    printf("rst pulse 100ms\nok\n");
}

static void cmd_persist(void) {
    stock_slot_t want = slot_build(cur_ccr, stock_auto ? 1u : 0u, stock_left,
                                   stock_auto ? &stock_rail : NULL);
    if (!stock_save(&want)) {
        // Slot did not read back as programmed: stay in the current mode and
        // leave PEX_RST untouched.
        printf("err stock-write-failed\n");
        return;
    }
    stock_ccr = cur_ccr;
    stock_valid = true;
    calib_mode = false;
    if (rst_held) rst_release();
    printf("stock ccr=%u saved rst=hz\nok\n", stock_ccr);
}

// Explicit calibration entry: reset first, then drop to the 30 % starting
// point.  Used after V0 has been recorded and R972 has been removed.
static void cmd_prepare(void) {
    rst_low();
    pwm_set(pct_to_ccr(BOOT_DUTY_PCT));
    calib_mode = true;
    printf("calib prepared ");
    print_duty();
    printf(" rst=low\nok\n");
}

// Erase the stock slot and verify it, then enter calibration.  A UF2 reflash
// does not reliably clear the last flash sector, so this is the supported way
// back.  A failed erase leaves the mode and PEX_RST as they were.
static void cmd_erase(void) {
    if (!stock_erase()) {
        printf("err stock-erase-failed\n");
        return;
    }
    rst_low();
    pwm_set(pct_to_ccr(BOOT_DUTY_PCT));
    calib_mode = true;
    stock_valid = false;
    stock_ccr = 0;
    stock_auto = false;
    stock_left = 0;
    printf("stock erased; calib prepared ");
    print_duty();
    printf(" rst=low\nok\n");
}

static void cmd_glitch(char *line) {
    int dip = 0, pw = 50, gap = 50, pulses = 3, delay = 117, post = 200;
    int got = sscanf(line + 1, "%d %d %d %d %d %d",
                     &dip, &pw, &gap, &pulses, &delay, &post);
    if (got < 1) {
        printf("err usage g <dip_ccr> [pw_us gap_us pulses delay_us post_us]\n");
        return;
    }
    if (dip < (int)CCR_MIN || dip > (int)CCR_MAX) {
        printf("err dip-range %u..%u\n", CCR_MIN, CCR_MAX);
        return;
    }
    if (pw < 5) pw = 5;
    if (gap < 5) gap = 5;
    if (pulses < 1) pulses = 1;
    if (pulses > 16) pulses = 16;
    if (delay < 0) delay = 0;
    if (delay > 5000) delay = 5000;
    if (post < 0) post = 0;
    if (post > 100000) post = 100000;

    uint16_t restore = cur_ccr;
    gstep_t st[40];
    int ns = 0;
    // Reset must be asserted before the first dip, or the card is dragged low
    // while still running.  The default delay keeps the fixed -1000 us edge;
    // a longer train moves it to -(delay + 100) so it still leads by 100 us.
    int32_t t_rst_low = delay <= 900 ? -1000 : -(int32_t)(delay + 100);
    st[ns++] = (gstep_t){ t_rst_low, ACT_RST_LOW, 0 };
    int32_t t = -(int32_t)delay;
    int32_t train_end = t;
    for (int p = 0; p < pulses && ns < 36; p++) {
        st[ns++] = (gstep_t){ t, ACT_CCR, (uint16_t)dip };
        train_end = t + pw;
        st[ns++] = (gstep_t){ train_end, ACT_CCR, restore };
        t += pw + gap;
    }
    st[ns++] = (gstep_t){ 0, ACT_RST_REL, 0 };
    st[ns++] = (gstep_t){ (train_end > 0 ? train_end : 0) + post,
                          ACT_CCR, restore };
    for (int i = 1; i < ns; i++) {
        gstep_t k = st[i];
        int j = i - 1;
        while (j >= 0 && st[j].t_us > k.t_us) {
            st[j + 1] = st[j];
            j--;
        }
        st[j + 1] = k;
    }

    // In calib mode the card is intentionally held in reset.  `g` may still
    // run (bench capture), but it must not release PEX_RST: that would let the
    // GPU boot at the dip voltage.  Persist a stock CCR and reboot to normal
    // mode before using `g` on a live card.
    bool may_release = !calib_mode;
    trace_pre = TRACE_PRE;
    trace_post = TRACE_POST;
    bool tracing = trace_begin();
    if (!tracing) trace_valid = false;  // no stale capture
    uint64_t t0 = time_us_64() - (uint64_t)(int64_t)st[0].t_us;
    for (int i = 0; i < ns; i++) {
        int64_t want = (int64_t)(t0 + (uint64_t)(int64_t)st[i].t_us);
        while ((int64_t)time_us_64() < want) tight_loop_contents();
        switch (st[i].act) {
        case ACT_CCR:      pwm_set(st[i].arg); break;
        case ACT_RST_LOW:  rst_low(); break;
        case ACT_RST_REL:
            if (may_release) rst_release();
            trace_mark_t0();  // scheduled t=0 even when the release is skipped
            break;
        }
    }
    // Invariants: rail restored; reset released only outside calib mode.
    if (may_release) rst_release();
    pwm_set(restore);
    busy_wait_us_32(12000);  // cover the post-release window in the ring
    trace_end();
    uint32_t adc = adc_avg_ms(20, NULL);
    printf("glitch done dip=%d pw=%d gap=%d pulses=%d delay=%d post=%d adc=%lu steps=%d trace=%s rst=%s\n",
           dip, pw, gap, pulses, delay, post, (unsigned long)adc, ns,
           (tracing && trace_valid) ? "ok" : "off",
           may_release ? "hz" : "held");
    printf("ok\n");
}

// ns-scale reset pulse train: low for a, then n times [release for b, low
// for c], then released.  n=0 is a single a-wide low pulse.  Calib mode
// keeps PEX_RST low (the release steps are skipped), so bmeas/cmeas are 0:
// without a release edge there is no b/c interval to measure.
static void cmd_runt(char *line) {
    long a = 0, b = 0, c = 0;
    int n = 1;
    int got = sscanf(line + 1, "%ld %ld %ld %d", &a, &b, &c, &n);
    if (got < 3) {
        printf("err usage z <a_ns> <b_ns> <c_ns> [n]\n");
        return;
    }
    if (a < 0) a = 0;
    if (b < 0) b = 0;
    if (c < 0) c = 0;
    if (a > (long)RUNT_MAX_NS) a = (long)RUNT_MAX_NS;
    if (b > (long)RUNT_MAX_NS) b = (long)RUNT_MAX_NS;
    if (c > (long)RUNT_MAX_NS) c = (long)RUNT_MAX_NS;
    if (n < 0) n = 0;
    if (n > 16) n = 16;

    // Same safety rule as `g`: calib mode never releases the card, so the
    // GPU cannot boot at an unverified rail.
    bool may_release = !calib_mode;
    uint32_t ameas = 0, bmeas = 0, cmeas = 0;
    rst_low();
    ameas = cyc_wait_ns((uint32_t)a);
    for (int i = 0; i < n; i++) {
        if (may_release) rst_release();
        uint32_t m = cyc_wait_ns((uint32_t)b);
        if (i == 0 && may_release) bmeas = m;
        rst_low();
        m = cyc_wait_ns((uint32_t)c);
        if (i == 0) cmeas = m;
    }
    if (may_release) rst_release();
    printf("runt done a=%ld b=%ld c=%ld n=%d ameas=%lu bmeas=%lu cmeas=%lu rst=%s\n",
           a, b, c, n, (unsigned long)ameas, (unsigned long)bmeas,
           (unsigned long)cmeas, may_release ? "hz" : "held");
    printf("ok\n");
}

static void cmd_trace(void) {
    if (!trace_valid) {
        printf("err no-glitch-capture (run 'g', or arm with 'a' and power-cycle)\n");
        return;
    }
    // Absolute index k is stored at trace_buf[k & TRACE_MASK].  Clamp the
    // requested window to what the ring still holds and to t0 +/- the
    // pre/post margins, so only written samples are printed.
    uint32_t oldest = trace_consumed > TRACE_SAMPLES
        ? trace_consumed - TRACE_SAMPLES : 0;
    uint32_t newest = trace_consumed - 1u;
    if (trace_t0 < oldest || trace_t0 > newest) {
        printf("err capture-window-lost (t0=%lu oldest=%lu newest=%lu)\n",
               (unsigned long)trace_t0, (unsigned long)oldest,
               (unsigned long)newest);
        return;
    }
    uint32_t first = trace_t0 > trace_pre ? trace_t0 - trace_pre : 0;
    if (first < oldest) first = oldest;
    uint32_t last = trace_t0 + trace_post;
    if (last > newest) last = newest;
    if (last < first) {
        printf("err capture-window-lost (t0=%lu oldest=%lu newest=%lu)\n",
               (unsigned long)trace_t0, (unsigned long)oldest,
               (unsigned long)newest);
        return;
    }
    uint32_t n = last - first + 1u;
    printf("trace n=%lu first=%lu t0=%lu ns_per=%lu over=%u ring=%lu\n",
           (unsigned long)n, (unsigned long)first, (unsigned long)trace_t0,
           (unsigned long)trace_sample_ns, trace_overflow ? 1u : 0u,
           (unsigned long)TRACE_SAMPLES);
    for (uint32_t k = 0; k < n; k += 8u) {
        for (uint32_t j = 0; j < 8u && k + j < n; j++) {
            uint32_t idx = (first + k + j) & TRACE_MASK;
            printf("%s%03X", j ? " " : "", (unsigned)(trace_buf[idx] & 0xFFFu));
        }
        printf("\n");
    }
    printf("ok\n");
}

static void cmd_bootsel(void) {
    printf("reboot to BOOTSEL\nok\n");
    sleep_ms(50);
    reset_usb_boot(0, 0);
}

static bool armed_blocks(char c);

static void dispatch(char *line) {
    if (rail_armed && armed_blocks(line[0])) {
        printf("err armed (q disarms first)\n");
        return;
    }
    switch (line[0]) {
    case 'v': cmd_status(); break;
    case 'd': cmd_duty(line); break;
    case 's': cmd_adc(); break;
    case 'c': cmd_servo(line); break;
    case 'p': cmd_prepare(); break;
    case 'e': cmd_erase(); break;
    case 'j': cmd_hold(); break;
    case 'J': cmd_release(); break;
    case 'r': cmd_pulse(); break;
    case 'g': cmd_glitch(line); break;
    case 'z': cmd_runt(line); break;
    case 'k': cmd_fb_inject(line); break;
    case 'm': cmd_rst_then_inject(line); break;
    case 'x': cmd_crowbar(line); break;
    case 'n': cmd_pex_inj(line); break;
    case 'i': cmd_i2c(line); break;
    case 'w': cmd_persist(); break;
    case 'y': cmd_trace(); break;
    case 'b': cmd_bootsel(); break;
    case 'a': cmd_rail_arm(line, false); break;
    case 'A': cmd_rail_arm(line, true); break;
    case 'q': cmd_rail_disarm(); break;
    case 'Q': cmd_rail_persist(line); break;
    default:  printf("err unknown\n"); break;
    }
}

// While the trigger is armed the ADC and the PWM level belong to the shot.
static bool armed_blocks(char c) {
    return c == 'd' || c == 's' || c == 'c' || c == 'p' || c == 'e' || c == 'j' ||
           c == 'J' || c == 'r' || c == 'g' || c == 'z' || c == 'k' || c == 'm' ||
           c == 'x' || c == 'n' || c == 'w';
}

int main(void) {
    stock_load();

    // Define the rail before anything slow: USB enumeration must not delay
    // the PWM pin out of its safe duty.
    uint16_t boot = stock_valid ? stock_ccr : pct_to_ccr(BOOT_DUTY_PCT);
    pwm_out_init(boot);
    card_ctl_init();
    fb_inj_init();
    crow_init();
    pd_init(PIN_NVVDD_PD);
    pd_init(PIN_MSVDD_PD);
    pex_sense_init();
    cyc_init();  // `z` edge schedule runs off the PWM cycle counter
    calib_mode = !stock_valid;
    if (calib_mode) rst_low();  // no slot: hold the card in reset until J
    adc_setup();
    // Armed from the slot before USB and before the first 10 ms average: a cycle
    // that removes +5VSB brings the RP2350 up long before the VRM of the card,
    // so the crossing is still seen.
    if (stock_valid && stock_auto) rail_auto_skipped = rail_arm(&stock_rail, true, false) != 0;
    if (!rail_armed) last_adc = adc_avg_ms(10, NULL);

    stdio_init_all();
    printf("\npwmvid 90hx wrap=%u clk=%luMHz mode=%s stock=%u(%s) pd=%s\n",
           PWM_WRAP, (unsigned long)(clock_get_hz(clk_sys) / 1000000u),
           calib_mode ? "calib" : "normal", stock_ccr,
           stock_valid ? "flash" : "none", PD_WIRING);
    printf("commands: v d s c p e j J r g z k m x n w y b i a A q Q\n");
    if (rail_armed)
        printf("rail trigger armed from flash (left=%u src=%u thr_mv=%u): q disarms\n",
               stock_left, rail_cfg.src, rail_cfg.thr_mv);
    if (rail_auto_skipped) printf("auto-arm skipped: rail already high\n");
    if (calib_mode)
        printf("calib: PEX_RST low; 'J' releases for record-v0, 'p' re-arms\n");

    char line[64];
    int len = 0;
    while (true) {
        int ch = getchar_timeout_us(0);
        if (ch == PICO_ERROR_TIMEOUT) {
            if (rail_armed) rail_poll();   // no sleep: every ADC sample is examined
            else sleep_us(200);
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (len) {
                line[len] = 0;
                dispatch(line);
                len = 0;
            }
            continue;
        }
        if (ch >= 32 && ch < 127) {
            if (len < (int)sizeof(line) - 1) {
                line[len++] = (char)ch;
            } else {
                len = 0;
                printf("err line-too-long\n");
            }
        }
    }
}