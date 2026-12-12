# fix90 glitcher firmware (pwmvid, rail-trigger build)

Ready-to-flash images of `firmware/90hx` (RP2350, USB CDC 115200).  Protocol twin and
host tool: `scripts/fix90` (`python3 -m fix90.cli pico --port ... status`).
Operator manual (RU): `docs/fix90-ru.md`.

| image | board | file |
|---|---|---|
| RP2350B, QFN-80, 16 MiB (upstream `pwmvid_2350b`) | vendor board | `pwmvid.uf2` |
| RP2350A | Raspberry Pi Pico 2 | `pico2/pwmvid.uf2` |

Flash: hold BOOTSEL, plug USB, copy the UF2 to the `RPI-RP2` drive.  The board
re-enumerates as a CDC port (VID:PID `2e8a:000a`).  Then, once:

    python3 -m fix90.cli pico --port /dev/ttyACM0 status
    python3 -m fix90.cli pico --port /dev/ttyACM0 store      # leaves calibration mode, unlocks 'a' and 'Q'

A fresh Pico without a stored slot boots in calibration mode and holds GP22 low; GP22
is not wired in the fix90 rig, so this is harmless.

## Build

    cmake -S firmware/90hx -B build -G Ninja -DPICO_SDK_PATH=<pico-sdk> \
          -DPICO_TOOLCHAIN_PATH=<arm-none-eabi>/bin -DCMAKE_BUILD_TYPE=Release
    ninja -C build                      # pwmvid.uf2  (add -DPICO_BOARD=pico2 for Pico 2 / RP2350A)

Keep the ARM GCC `bin` directory **off PATH**: its host DLLs shadow the ones
`picotool.exe` was built with and the final `picotool uf2 convert` dies with
`0xC0000005` — no UF2, ninja only reports "build stopped: subcommand failed".

## SHA256

```
212e35a0d1d4846765a2e6985648cd1c9a3bccfec13e4274d67232cd3f16b8df  pwmvid.uf2
c69f9ef5b26c5c24e71e06fb0d2d7660986cf32ea0093717a1c343b7b40f8462  pwmvid.bin
50df4ee6ffd7cfbff74e5d3d1a7275bb0fc433352650a9925081324a713f84f4  pico2/pwmvid.uf2
cecd185f3617d671cd41c533939d7994c7426dee12603d85f2a7c5c23f4714f3  pico2/pwmvid.bin
```

`pwmvid.bin` is the same image without the UF2 container (for SWD / picotool load).
