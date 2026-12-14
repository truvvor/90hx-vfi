// Pin map for the 90HX PWMVID injector (RP2350A or RP2350B; this rig is a
// 16 MiB RP2350B, see firmware/90hx/boards/pwmvid_2350b.h).
//
// Single source of truth for the firmware side; mirrors
// docs/90hx-pico2-injector.md (wiring table §2, schematic §4: docs/img/90hx-pico2-injector.svg).
//
//   GP2  -> R1 1k / R2 1.2k divider -> R3 100R -> R972 pin2 (U812 pin39,
//           PS_NVVDD_PWMVID_IN).  3.3 V PWM becomes 1.8 V at the pad.
//   GP22 -> PEX_RST* pad.  3.3 V push-pull net (slot side): driven LOW only,
//           then released to high-Z.  Never driven high.
//   GP26/ADC0 (RP2350A) or GP42/ADC2 (RP2350B) <- GPU_NVVDD_SENSE through
//           R4 1k.  ~0.8 V at stock.
//   GP3  <- R972 pin1 (GPIO0_NVVDD_PWMVID) through the optional inverting
//           NPN stage.  Input only; the firmware never drives it.
//   GP0/GP1 = I2C0 SDA/SCL, wired to the VRM's SCL/SDA (read-only commands).
#ifndef BOARD_90HX_H
#define BOARD_90HX_H

#define PIN_PWMVID_OUT 2
#define PIN_PEX_RST    22
#define PIN_GPU_PWM_IN 3
// FB injection gate: drives a small NMOS/PNP that pulls the 1V8 buck's FB
// node toward 3V3 through a series resistor, lowering Vout while high.
#define PIN_FB_INJ     4
// PEX_DVDD actuator (TP514 through a series diode + resistor, or a crowbar
// MOSFET on a back-side cap).  The same probe that injects the 1V8 FB node is
// moved to GP5 and TP514, so the two injection targets are mutually
// exclusive.  High = on; high-Z at power-up = off (board 10k pulldown).
#define PIN_CROWBAR    5

// Rail-edge trigger.  Pull-down accompaniments for the VRM reference pins and a
// read-only sense of the card's PEX_RST* (never driven by the firmware):
//   PIN_NVVDD_PD   gate of a logic-level N-MOS, drain -> R_pd -> U812 pin 1 REFIN (NVVDD)
//   PIN_MSVDD_PD   gate of a logic-level N-MOS, drain -> R_pd -> U503 pin 1 REFIN (MSVDD)
//                  high = pull-down on, high-Z = off (gate pull-down on the board)
//   PIN_PEX_SENSE  PEX_RST* of the card through 10k, input only
//   PIN_MSVDD_ADC  TP513 (GPU_MSVDD_SENSE) through 1k, like PIN_NVVDD_ADC
#define PIN_NVVDD_PD   6
#define PIN_MSVDD_PD   7
#define PIN_PEX_SENSE  8

// How the pull-down pin meets REFIN (build-time: CMake FIX90_PD_DIRECT):
//   PD_DIRECT 0 (default): pin -> gate/base of a logic-level N-MOS or NPN,
//       drain/collector -> R_pd -> REFIN.  High = on, high-Z = off; the gate
//       pull-down on the board keeps the switch off in reset and unpowered.
//   PD_DIRECT 1: no transistor, pin -> R_pd -> REFIN.  Low = on.  The IO bank
//       interlocks the pad (OUT overridden LOW, OE forced off between pulses),
//       so no software path can put 3.3 V on REFIN.  With the Pico unpowered
//       the pad's protection diode loads REFIN through R_pd.
#ifndef PD_DIRECT
#define PD_DIRECT 0
#endif
#if PD_DIRECT
#define PD_WIRING "direct"
#else
#define PD_WIRING "gate"
#endif

// I2C to the VRM (external pull-ups; read-only).  Hardware I2C pins on the
// same controller (i2c0 or i2c1):
//   i2c0: SDA = GP % 4 == 0 (0, 4, 8, ...),  SCL = GP % 4 == 1 (1, 5, 9, ...)
//   i2c1: SDA = GP % 4 == 2 (2, 6, 10, ...), SCL = GP % 4 == 3 (3, 7, 11, ...)
// I2C_BUS selects i2c0 or i2c1 from PIN_I2C_SDA; pwmvid.c includes
// hardware/i2c.h for the i2c0/i2c1 symbols.
#define PIN_I2C_SDA    0
#define PIN_I2C_SCL    1
#define I2C_BUS        (((PIN_I2C_SDA) & 2) ? i2c1 : i2c0)

// ADC pins follow the package: GP26-GP29 on RP2350A (QFN-60), GP40-GP47 on
// RP2350B (QFN-80).  PICO_RP2350A comes from the board header (pico/stdlib.h
// must be included first).
#ifndef PICO_RP2350A
#error "include the Pico SDK board header before board.h"
#endif
#if PICO_RP2350A
#define NVVDD_ADC_BASE 26
#define PIN_MAX        29
#ifndef PIN_NVVDD_ADC
#define PIN_NVVDD_ADC  26
#endif
#ifndef PIN_MSVDD_ADC
#define PIN_MSVDD_ADC  27
#endif
#else
#define NVVDD_ADC_BASE 40
#define PIN_MAX        47
#ifndef PIN_NVVDD_ADC
#define PIN_NVVDD_ADC  42
#endif
#ifndef PIN_MSVDD_ADC
#define PIN_MSVDD_ADC  43
#endif
#endif

#define NVVDD_ADC_CH (PIN_NVVDD_ADC - NVVDD_ADC_BASE)
#define MSVDD_ADC_CH (PIN_MSVDD_ADC - NVVDD_ADC_BASE)

#if PIN_PWMVID_OUT > PIN_MAX || PIN_PEX_RST > PIN_MAX || \
    PIN_NVVDD_ADC > PIN_MAX || PIN_GPU_PWM_IN > PIN_MAX || \
    PIN_I2C_SDA > PIN_MAX || PIN_I2C_SCL > PIN_MAX || PIN_FB_INJ > PIN_MAX || \
    PIN_CROWBAR > PIN_MAX || PIN_NVVDD_PD > PIN_MAX || PIN_MSVDD_PD > PIN_MAX || \
    PIN_PEX_SENSE > PIN_MAX || PIN_MSVDD_ADC > PIN_MAX
#error "pin outside the package's GPIO range"
#endif
#if PIN_NVVDD_ADC < NVVDD_ADC_BASE || PIN_NVVDD_ADC > NVVDD_ADC_BASE + 7 || \
    PIN_MSVDD_ADC < NVVDD_ADC_BASE || PIN_MSVDD_ADC > NVVDD_ADC_BASE + 7
#error "PIN_NVVDD_ADC and PIN_MSVDD_ADC must be ADC pins for this package"
#endif
#if PIN_NVVDD_PD == PIN_MSVDD_PD || PIN_NVVDD_PD == PIN_PEX_SENSE || \
    PIN_NVVDD_PD == PIN_MSVDD_ADC || PIN_MSVDD_PD == PIN_PEX_SENSE || \
    PIN_MSVDD_PD == PIN_MSVDD_ADC || PIN_PEX_SENSE == PIN_MSVDD_ADC || \
    PIN_NVVDD_ADC == PIN_MSVDD_ADC || \
    PIN_NVVDD_PD == PIN_PWMVID_OUT || PIN_NVVDD_PD == PIN_PEX_RST || \
    PIN_NVVDD_PD == PIN_NVVDD_ADC || PIN_NVVDD_PD == PIN_GPU_PWM_IN || \
    PIN_NVVDD_PD == PIN_I2C_SDA || PIN_NVVDD_PD == PIN_I2C_SCL || \
    PIN_NVVDD_PD == PIN_FB_INJ || \
    PIN_MSVDD_PD == PIN_PWMVID_OUT || PIN_MSVDD_PD == PIN_PEX_RST || \
    PIN_MSVDD_PD == PIN_NVVDD_ADC || PIN_MSVDD_PD == PIN_GPU_PWM_IN || \
    PIN_MSVDD_PD == PIN_I2C_SDA || PIN_MSVDD_PD == PIN_I2C_SCL || \
    PIN_MSVDD_PD == PIN_FB_INJ || \
    PIN_PEX_SENSE == PIN_PWMVID_OUT || PIN_PEX_SENSE == PIN_PEX_RST || \
    PIN_PEX_SENSE == PIN_NVVDD_ADC || PIN_PEX_SENSE == PIN_GPU_PWM_IN || \
    PIN_PEX_SENSE == PIN_I2C_SDA || PIN_PEX_SENSE == PIN_I2C_SCL || \
    PIN_PEX_SENSE == PIN_FB_INJ || \
    PIN_MSVDD_ADC == PIN_PWMVID_OUT || PIN_MSVDD_ADC == PIN_PEX_RST || \
    PIN_MSVDD_ADC == PIN_GPU_PWM_IN || PIN_MSVDD_ADC == PIN_I2C_SDA || \
    PIN_MSVDD_ADC == PIN_I2C_SCL || PIN_MSVDD_ADC == PIN_FB_INJ
#error "pin conflict: rail trigger pins"
#endif
#if (PIN_I2C_SDA % 4) != 0 && (PIN_I2C_SDA % 4) != 2
#error "PIN_I2C_SDA must be a hardware I2C SDA pin (GP % 4 == 0 for i2c0, GP % 4 == 2 for i2c1)"
#endif
#if (PIN_I2C_SCL % 4) != ((PIN_I2C_SDA % 4) + 1)
#error "PIN_I2C_SCL must be an SCL pin on the same hardware I2C controller as PIN_I2C_SDA"
#endif
#if PIN_PWMVID_OUT == PIN_PEX_RST || PIN_PWMVID_OUT == PIN_NVVDD_ADC || \
    PIN_PWMVID_OUT == PIN_GPU_PWM_IN || PIN_PEX_RST == PIN_NVVDD_ADC || \
    PIN_PEX_RST == PIN_GPU_PWM_IN || PIN_NVVDD_ADC == PIN_GPU_PWM_IN || \
    PIN_FB_INJ == PIN_PWMVID_OUT || PIN_FB_INJ == PIN_PEX_RST || \
    PIN_FB_INJ == PIN_NVVDD_ADC || PIN_FB_INJ == PIN_GPU_PWM_IN || \
    PIN_CROWBAR == PIN_PWMVID_OUT || PIN_CROWBAR == PIN_PEX_RST || \
    PIN_CROWBAR == PIN_NVVDD_ADC || PIN_CROWBAR == PIN_GPU_PWM_IN || \
    PIN_CROWBAR == PIN_FB_INJ
#error "pin conflict in board.h"
#endif
#if PIN_I2C_SDA == PIN_I2C_SCL || PIN_I2C_SDA == PIN_PWMVID_OUT || \
    PIN_I2C_SDA == PIN_PEX_RST || PIN_I2C_SDA == PIN_NVVDD_ADC || \
    PIN_I2C_SDA == PIN_GPU_PWM_IN || PIN_I2C_SCL == PIN_PWMVID_OUT || \
    PIN_I2C_SCL == PIN_PEX_RST || PIN_I2C_SCL == PIN_NVVDD_ADC || \
    PIN_I2C_SCL == PIN_GPU_PWM_IN || PIN_I2C_SDA == PIN_FB_INJ || \
    PIN_I2C_SCL == PIN_FB_INJ || PIN_I2C_SDA == PIN_CROWBAR || \
    PIN_I2C_SCL == PIN_CROWBAR
#error "pin conflict in board.h"
#endif

#endif  // BOARD_90HX_H
