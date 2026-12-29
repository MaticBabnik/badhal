# BadHAL

A Hobby-grade HAL/BSP for the STM32-H750-disco board.

## TODO

- [ ] Tune memory timings
- [ ] Doom
- [ ] Ethernet + network stack
- [ ] UDP pixelflut
- [ ] Build a pixelflut wall @ DCTF27 or something.

## BSP features

- System clock setup (480MHz + QSPI + LTDC)
- Setup for external SDRAM (8 MiB @ `0x9000_0000`)
- Header only include fault handlers (`crash.h`)

## HAL Drivers

- `usart` (blocking only for now)
- `nvic`
- `clock` (subset of RCC; work in progress)
- `mpu`
- `gpio`
- `debug` (SWO logging)
- `qspi`
- `ltdc`

## Libraries

- `badfs` (a simple read-only filesystem for QSPI flash)
- `text` (a simple text rendering library for LTDC)
- `sprintf` (stb_sprintf)

## Other features

- `SysTick` and `sys_delay`
- FPU setup
- I-Cache, D-Cache and branch predictor setup
- C23 only codebase with a couple intrinsics

## Building

On Arch Linux (btw) you can grab all deps by doing

```sh
sudo pacman -Syu --needed \
    cmake \
    arm-none-eabi-gcc \
    arm-none-eabi-gdb \
    arm-none-eabi-newlib \
    arm-none-eabi-binutils \
    stlink
```

If targeting clang also grab `clang`, `lld`, and `baremetal-compiler-rt`(AUR).

Otherwise hunt down these deps for your system of choice.
Make sure your compiler is new enough for C23

Then you can build the in-tree examples (`examples/`) by doing

```sh
cmake -G Ninja -B build -DCMAKE_BUILD_TYPE=Release

# you can also set:
# -DGCC_PREFIX="/path/to/your/gcc/arm-none-eabi"
# -- or --
# -DUSE_CLANG=ON
# -DCLANG_PATH="/path/to/folder/containing/clang/"
# -DCLANG_RTLIB_PATH="/dir/libclang_rt.builtins-armv7em.a"
```

And then build and flash with

```sh
cd build
ninja burn # has build as a dependency (or burn-reset)
```

`burn` flashes the first example; pick another with
`-DBADHAL_BURN_TARGET=<example>`, or use `ninja <example>-burn` directly.

## Debugging

The project is setup for VSCode debugging with Cortex-Debug.
Pressing F5 should start a debug session.

Make sure you rebuild and flash before debugging.

---

## Module stuff

### Using BadHAL in your own project

BadHAL works like the pico SDK: copy `badhal_import.cmake` into your project,
point `BADHAL_PATH` at this repo (env var or `-DBADHAL_PATH=...`), and link
only the modules you need.

```cmake
cmake_minimum_required(VERSION 3.24)
include(badhal_import.cmake) # must come before project()
project(my_app C ASM)
badhal_init()

add_executable(my_app main.c)
target_link_libraries(my_app badhal_hal badhal_bsp badhal_gpio badhal_usart)

# build-time config (defaults in src/core/config.h)
target_compile_definitions(my_app PRIVATE BAD_NULL_PAGE=0)

# optional: stack in DTCM instead of D1 (AXI SRAM)
badhal_set_stack(my_app DTCM)

# optional: badhal_set_linker_script(my_app my_app.ld)
badhal_add_extra_outputs(my_app) # my_app.bin + flash targets
```

```sh
BADHAL_PATH=~/git/badhal cmake -G Ninja -B build -DCMAKE_BUILD_TYPE=Release
ninja -C build burn
```

Your app provides `void entry()`, which is called after `.data`/`.bss` setup.

### Flashing

`badhal_add_extra_outputs(<app>)` adds `<app>-burn` and `<app>-burn-reset`
(`st-flash --connect-under-reset`). The first app passed to it also gets plain
`burn` / `burn-reset`; with several apps in one project, choose which with
`-DBADHAL_BURN_TARGET=<app>`.

### Modules

Modules are INTERFACE libraries, so their sources compile as part of your
executable with your defines. Dependencies between modules are pulled in
automatically. Each linked module also defines `LIB_<MODULE>=1`
(e.g. `LIB_BADHAL_GPIO`).

| Module | Contents |
| --- | --- |
| `badhal_hal` | startup, vector table, linker script, `sys_*`, core + stdbad (always needed) |
| `badhal_bsp` | board bring-up: clocks, power, SDRAM, `bsp/crash.h` |
| `badhal_clock` `badhal_debug` `badhal_gpio` `badhal_ltdc` `badhal_mpu` `badhal_nvic` `badhal_qspi` `badhal_usart` | drivers |
| `badhal_badfs` `badhal_sprintf` `badhal_text` | libraries |
| `badhal_loader` | QSPI flash loader protocol |
| `badhal_memtest` | memory tester |

### Config defines

Set per app with `target_compile_definitions()`.

| Define | Default | |
| --- | --- | --- |
| `BAD_RELOCATE_ISR` | `1` | Copy the vector table to the null page (ITCM) at boot; enables `nvic_set_handler()` |
| `BAD_NULL_PAGE` | `1` | Make the first KiB inaccessible, so null dereferences fault. Enables the MPU and uses region 7 |

### Memory placement

| Macro | Goes to | |
| --- | --- | --- |
| `FAST_CODE` | ITCM (63K) | Functions; regular functions they call still run from flash |
| `FAST_DATA` | DTCM (128K) | Non-const variables; of the DMAs, only MDMA can reach DTCM |
| `FAST_BSS` | DTCM (shared with `FAST_DATA`) | Zero-initialized variables and buffers; takes no flash |
| `ISR_VECT` | null page (1K) | The vector table, used by `startup.c` |

Everything except `FAST_BSS` is copied from flash at boot, so it counts towards the
128K of flash (including zero-initialized `FAST_DATA`).

The stack is at the top of D1 by default; `badhal_set_stack(<app> DTCM)` moves it
to the top of DTCM. Don't use stack buffers with DMAs other than MDMA then.

Custom linker scripts need to provide the symbols for these sections, see
`linker/badhal_flash.ld`.

### CMake options

| Option | Default | |
| --- | --- | --- |
| `BADHAL_PATH` | | Path to this repo (also read from the environment) |
| `BADHAL_BURN_TARGET` | first app | Which app `burn` flashes |
| `BADHAL_FLASH_ADDRESS` | `0x8000000` | Where `st-flash` writes the image |
| `BADHAL_DEFAULT_LINKER_SCRIPT` | `linker/badhal_flash.ld` | Used unless `badhal_set_linker_script()` overrides it |
| `USE_CLANG`, `GCC_PREFIX`, `CLANG_PATH`, `CLANG_RTLIB_PATH` | | Toolchain selection (see Building) |

---

## Docs / learning

You should check the following docs in order from most to least specific:

- [UM2488 - Discovery kit manual](https://www.st.com/resource/en/user_manual/um2488-discovery-kits-with-stm32h745xi-and-stm32h750xb-mcus-stmicroelectronics.pdf) (pinout, names other components on board)
- [Discovery board schematics](https://www.st.com/resource/en/schematic_pack/mb1381-h750xb-b01-schematic.pdf) (very specific part numbers)
- [STM32H750xB datasheet](https://www.st.com/resource/en/datasheet/stm32h750ib.pdf) (contains GPIO AF table)
- [RM0433 - STM32H7 series manual](https://www.st.com/resource/en/reference_manual/rm0433-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf) (documents most peripherals, memory map)
- [ARM Cortex-M7 manual](https://documentation-service.arm.com/static/5e906b038259fe2368e2a7bb) (MPU, FPU, NVIC...)
- [ARMv7-M Architecture Reference Manual](https://documentation-service.arm.com/static/606dc36485368c4c2b1bf62f) (ISA, SCB, ...)

There are also the specific manuals for the DK components:

- [LCD datasheet](https://www.rocktech.com.hk/wp-content/uploads/tft-lcd-datasheet/RK043FN88H-CT661C.pdf)
- [Flash datasheet](https://jm.pl/gfx-base/s_1/orgs/18/MT25QL512ABB8ESF-0SIT.pdf)

Shoutout:

- [iKramp/stm32-project](https://github.com/iKramp/stm32-project) (Good place to "borrow" some code)

<!-- ## Rants / observations / comments

- ST software is... not great...
- All SVD files FUCKING SUCK.
- FMC, memory buses, MPU, QSPI, and other are confusing and I don't know enough to claim I did it correctly.
- LTDC registers are fucky and require random +1,-1,+3 offsets... They also require you to sum the sync/porch/active values.
- The DMA system seems genuinly cool, but I'm not touching it...
- Building with -O3 by default is a ***Bad*** idea. The compiler does goofy shit all over the place and causes random unaligned accesses. GCC and clang seem to be equaly goofy.
- I really should invest in some CMake fuckery and make multiple projects/entrypoints calling into the same HAL.
- Embeded "people" succesfully gatekept their fuckass code and Claude kinda sucks at it. -->
