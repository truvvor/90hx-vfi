# fix90 glitcher firmware (pwmvid, rail-trigger build)

Ready-to-flash images of `firmware/90hx` (RP2350, USB CDC 115200).  Protocol twin and
host tool: `scripts/fix90` (`python3 -m fix90.cli pico --port ... status`).
Operator manual (RU): `docs/fix90-ru.md` (wiring §4.4, flashing §4.7).

**Pick the image by the wiring.**  The running firmware reports it in the `v` status as
`pd=gate` / `pd=direct`:

| wiring | board | file | `pd` |
|---|---|---|---|
| gate: pin -> gate of an N-MOS/NPN, drain -> R_pd -> REFIN | RP2350B, QFN-80, 16 MiB (`pwmvid_2350b`) | `pwmvid.uf2` | `gate` |
| gate | Raspberry Pi Pico 2 (RP2350A) | `pico2/pwmvid.uf2` | `gate` |
| direct: pin -> R_pd -> REFIN, no transistor (pad interlocked: low or high-Z only) | RP2350B | `direct/pwmvid.uf2` | `direct` |
| direct | Raspberry Pi Pico 2 (RP2350A) | `direct/pico2/pwmvid.uf2` | `direct` |

A `gate` image on a `direct` wired board puts 3.3 V on REFIN at the first pulse.  Pass
`--pd direct` or `--pd gate` to `fix90.cli campaign`: it stops unless the Pico reports
the same.

Flash: hold BOOTSEL, plug USB, copy the UF2 to the `RPI-RP2` drive.  The board
re-enumerates as a CDC port (VID:PID `2e8a:0009`).  Then, once:

    python3 -m fix90.cli pico --port /dev/ttyACM0 status
    python3 -m fix90.cli pico --port /dev/ttyACM0 store      # leaves calibration mode, unlocks 'a' and 'Q'

A fresh Pico without a stored slot boots in calibration mode and holds GP22 low; GP22
is not wired in the fix90 rig, so this is harmless.

Fork, 2026-12-14: `A <a-args>` arms the trigger while the rail is high (it waits for the card
to be switched off, then fires on the next power-on; status `waitlow=1`), `Q 1 n <a-args>`
stores an auto-arm without an armed trigger (a Pico powered from the stand arms itself at
its next boot, before USB), an armed trigger no longer expires after ~400 s of DMA count,
and the boot auto-arm runs before the first 10 ms ADC average.  Host side:
`pico ... darm <a-args>`, `pico ... auto N <a-args>`.

## Build

    cmake -S firmware/90hx -B build -G Ninja -DPICO_SDK_PATH=<pico-sdk> \
          -DPICO_TOOLCHAIN_PATH=<arm-none-eabi>/bin -DCMAKE_BUILD_TYPE=Release
    ninja -C build                      # pwmvid.uf2  (add -DPICO_BOARD=pico2 for Pico 2 / RP2350A)
    # wiring without a transistor: add -DFIX90_PD_DIRECT=1  (images in dist/direct/)
    #   pass FIX90_PD_DIRECT=0|1 explicitly in every build: it is a CMake CACHE variable,
    #   a build tree shared by both wirings keeps the previous value (a direct image
    #   labelled "gate" = 3.3 V on REFIN of a direct-wired board)

Keep the ARM GCC `bin` directory **off PATH**: its host DLLs shadow the ones
`picotool.exe` was built with and the final `picotool uf2 convert` dies with
`0xC0000005` — no UF2, ninja only reports "build stopped: subcommand failed".

## SHA256

```
3a312dcfc440a7dce8c36da56d86016506ac55d7dade1c84b6167a1f50ef365f  pwmvid.uf2
8c1ba2073e4592a4b5040610860b94e5402941cfabb1db69ab52633788e1f762  pwmvid.bin
97db54df811c5c152e2996f279df955afb910b4783eb10ec33f7cfca97669a05  pico2/pwmvid.uf2
fc326cd687f2ec59c4c669c52171ec714f55c9fb4fa4a5ecf2a11c42e9ea9adf  pico2/pwmvid.bin
b649aba4dd1298f8bc1bc67e3ee7387553c38b80713d702fb115661471e79a57  direct/pwmvid.uf2
2ccc1eacb61c422a4da2f70010d50f3f1cb228e94badfa43d0d4d9cc84d00623  direct/pwmvid.bin
2336d494ad59941a70150d5425cd149a6238267f48f35a1852be5b368fb1302e  direct/pico2/pwmvid.uf2
2bce1427c68d66be4d78c2b7416e7248e75010290d478aee88c0db280ab2fd19  direct/pico2/pwmvid.bin
```

`pwmvid.bin` is the same image without the UF2 container (for SWD / picotool load).
