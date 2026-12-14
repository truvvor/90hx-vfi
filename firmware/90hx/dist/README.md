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

## Build

    cmake -S firmware/90hx -B build -G Ninja -DPICO_SDK_PATH=<pico-sdk> \
          -DPICO_TOOLCHAIN_PATH=<arm-none-eabi>/bin -DCMAKE_BUILD_TYPE=Release
    ninja -C build                      # pwmvid.uf2  (add -DPICO_BOARD=pico2 for Pico 2 / RP2350A)
    # wiring without a transistor: add -DFIX90_PD_DIRECT=1  (images in dist/direct/)

Keep the ARM GCC `bin` directory **off PATH**: its host DLLs shadow the ones
`picotool.exe` was built with and the final `picotool uf2 convert` dies with
`0xC0000005` — no UF2, ninja only reports "build stopped: subcommand failed".

## SHA256

```
55731d10bf60b0d7eaf6e313ea07542dbe8511d9e633c900ae65eb3448d461e6  pwmvid.uf2
c782923fecc35d1129c53e5e6408b94343ce2dbc881cd0a06d13084bacf009d3  pwmvid.bin
cc342b2642f2d7f925625e1cd6f360dc38ea3c469d7ae8c764e6691f0bdf65e4  pico2/pwmvid.uf2
d6f268ae8c0ebe8ed74b269f0d607d0b4ca8ac7df4d0b2f6a24b87ad2b616a10  pico2/pwmvid.bin
5a92694396224add114c7675f2ab68911b3fbab1b34abdeb16cd2587ab61f46e  direct/pwmvid.uf2
db661bea53a0ee230c5c474691972ae2affcfaf3bc53968b326f4147ee82b583  direct/pwmvid.bin
1ea6c4692bb5b2b144fb234b7602e1f334c6289656768ef5cf3e8eed91d8d0db  direct/pico2/pwmvid.uf2
a0003d13da998306885330d73e7aca42d5ddf313543ea16cc6d3c4f98306545a  direct/pico2/pwmvid.bin
```

`pwmvid.bin` is the same image without the UF2 container (for SWD / picotool load).
