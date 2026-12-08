# Cores SDK — AI Assistant Reference

Architecture, APIs, and conventions for the Cores SDK. This file gives any AI coding assistant the context needed to write firmware for Tiletown Core boards.

For operational workflows (driver authoring checklist, commit procedures, CI/CD) see the project's CLAUDE.md.

---

## What This Repo Is

The **Cores SDK** is a firmware development kit for the Tiletown **Core** family of STM32-based tiles. It provides:

- A **HAL** (hardware abstraction layer) over STM32 LL drivers — no CubeIDE, no STM32Cube HAL
- A **code generator** (`coregen`) that turns a declarative `config.json` into initialisation C code
- The **tile driver framework** — platform-agnostic drivers for Tiletown sensor/actuator/power tiles
- A clean **build system** (Make + arm-none-eabi-gcc) targeting four Core MCU families

---

## Supported Cores (MCUs)

| Public name | MCU | Definition stem | Architecture |
|---|---|---|---|
| `Core.ST.L0` | STM32L011E4 | `Core-ST-L0-a` | Cortex-M0+, 32 MHz max, ultra-low-power |
| `Core.ST.L4` | STM32L422TB | `Core-ST-L4-b` | Cortex-M4F, 80 MHz (first shipping L4; was `Core.ST.L4.1`) |
| `Core.ST.L4.2` | STM32L422TB | `Core-ST-L4-2-a` | Cortex-M4F, 80 MHz (more pads) |
| `Core.ST.W5` | STM32WBA55HGF6 | `Core-ST-W5-b` | Cortex-M33, 100 MHz, BLE, Thread |
| `Core.ST.H5` | STM32H523HE | `Core-ST-H5-a` | Cortex-M33, 248 MHz |

Pass either the **public name** or the **definition stem** as `TILE`. The
public names (matching each board's silkscreen) resolve to their definition
stem in the Makefile (e.g. `Core.ST.L4` → `Core-ST-L4-b`); the matching alias
map is `CORE_NAME_ALIASES` in `tools/coregen/coregen.py`.

- **`Core.ST.L4` is not `Core.ST.L4.2`.** Two different boards on the same
  STM32L422, with different pad maps and their own templates. Where SDK
  comments say "Core.ST.L4" about the MCU (USB, NVM, SPI, clocks), they mean
  both L422 boards.
- **Renamed 2026-09** (to the silkscreens): `Core.ST.L4.1` → `Core.ST.L4`,
  `Core.ST.L0.1` → `Core.ST.L0`, `Core.ST.H5.1` → `Core.ST.H5`; stems lost the
  `-1` (`Core-ST-L4-1-b` → `Core-ST-L4-b`, …); templates `core-st-l4-1/` →
  `core-st-l4/` and likewise for L0 and H5. The old names are deprecated
  aliases: still accepted as `TILE` and in config.json `"core"`, with a
  one-line NOTE (`CORE_DEPRECATED_NAMES` in coregen, the matching block in the
  Makefile). `Core.ST.L4.2` and `Core.ST.W5` are unchanged. The same DB change
  moved the C0 Core and Sense.A.3 into the T24 "m" families:
  `mCore-ST-C0-a` (mCore.ST.C0, not yet buildable) and `mSense-A-3-a`.

Each Core's build settings live in **`cores/<stem>/core.mk`**, one file per
definition stem, which the Makefile includes after resolving `TILE`:
`MCU_FAMILY`, `MCU_PART`, `PROBE_RS_CHIP`, `CPU`, `FPU`/`FLOAT_ABI` (unset on
the L0, which has no FPU), `LDSCRIPT`, `STARTUP`, `OPENOCD_CFG`, optional
`FLASH_TOOL`, plus `PORT` (`stm32`), `ARCH` (`cortex-m`) and `TOOLCHAIN`
(`arm-none-eabi`; the compiler is `$(TOOLCHAIN)-gcc`). The per-Core facts the
Makefile used to key on a stem or on `MCU_PART` are there too:
`LDSCRIPT_ROMDFU` (`"bootloader": "rom"`, app at 0x08000000: the L4s'
`stm32l422tb_romdfu.ld`, the standard script on H5 / L0 / W5) and
`LDSCRIPT_APP` (the parked custom-bootloader layout, L4s and H5 only), each
refused with a clear error when the Core has none; `SERIAL_UPDATE_DEV_ID`
(`make flash-serial`'s device id: L4s 0x464, H5 0x478); and the capability
flags `HAS_BLE_ST` / `HAS_THREAD_ST` with `LDSCRIPT_BLE` / `LDSCRIPT_THREAD` /
`LDSCRIPT_BLE_THREAD` (W5 only: without them "ble" / "thread" in config.json
is the old "only supported on Core.ST.W5" error). The contract is in each
file's header. The lookup matches
the definition's: `cores/<stem>/core.mk` here first, then each
`TILES_OVERLAY` checkout's, so a non-public Core ships its own core.mk in its
private repo and public tiles never names it. Such a Core may also be passed by
its public name (`TILE=Core.N.LM20B` picks the overlay's highest-rev
`cores/Core-N-LM20B-<rev>/`). A core.mk for a non-stm32 port sets `PORT_MK`
to its port's make fragment (included right after; `CORE_DIR` is the core.mk's
own directory), which supplies its own sources, flags, startup, link script
and flash targets (see Build System, "Port fragment").

MCU capabilities (PLL ranges, APB clocks, SPI/I2C peripheral mapping) live in `MCU_DB` inside `tools/coregen/ports/stm32.py`, coregen's STM32 back end (see coregen below).

---

## Repo Layout

```
tiles/
├── Makefile                    # Top-level build orchestrator
├── AI.md                       # ← this file
├── cores/<stem>/core.mk        # Per-Core build settings (MCU, CPU/FPU, link script, startup, probe)
├── sdk/
│   ├── core/                   # User-facing API (core_ namespace, see Core Layer section)
│   ├── hal/                    # HAL implementations (see HAL Layer section)
│   ├── ll/                     # Low-level register access (wraps CMSIS)
│   ├── port/stm32/core/        # STM32 port headers for the core_ layer: port_caps.h (CORE_HAS_DWT / _SMALL_RAM),
│   │                           #   port_core_types.h (core_status_t, CORE_INLINE), port_core_<x>.h
│   │                           #   (per-subsystem types, checks on the neutral constants, and the
│   │                           #   bodies of the CORE_INLINE functions moved out of core_<x>.h;
│   │                           #   types in port_core_<x>_types.h where core_<x>.h needs them first)
│   ├── tal/                    # Tile abstraction layer (pad→peripheral mapping)
│   │   ├── tal_adc.h           # Pad → ADC channel resolution
│   │   ├── tal_timer.h         # Pad → timer instance/channel resolution
│   │   └── tal_exti.h          # Pad → EXTI with auto-pull
│   ├── device/                 # Linker scripts, startup code, device headers (per MCU)
│   ├── wpan/                   # Core.ST.W5 2.4 GHz radio plumbing shared by every ST link-layer
│   │                           #   protocol (BLE, Thread): sequencer, timer server, flash manager
│   │                           #   (wpan_flash.c), link-layer platform + ll_sys glue (wpan_sys.c,
│   │                           #   radio IRQs wpan_irq.c, idle hooks), RNG/AES, memory managers;
│   │                           #   include/, link_layer/inc/ (ST/Synopsys/OpenThread headers),
│   │                           #   link_layer/config/{ble,thread,ble_thread}/ll_fw_config.h (one
│   │                           #   per build), lib/ (link-layer .a: BLE basic, Thread, or the
│   │                           #   concurrent BLE_Thread one; WPAN_LL_LIB picks one per build)
│   ├── ble/                    # BLE host stack (lib/), its glue (ble_*.c, bleplat, svc_ctl,
│   │                           #   host_stack_if, bond store), Studio Link + BLE update. Built
│   │                           #   with sdk/wpan when BLE_ENABLED=1. ST code: THIRD_PARTY.md
│   ├── thread/                 # OpenThread (ST's prebuilt FTD + mbedTLS libs in lib/, plus
│   │                           #   stm32wba_ot_ftd_trim_lib.a, the trimmed rebuild BLE + Thread
│   │                           #   builds link: tools/build_openthread_trim.py, its config
│   │                           #   config/stm32wba-openthread-ftd-trim-config.h; public
│   │                           #   headers in include/openthread/, ST config in config/) and its
│   │                           #   platform glue: thread_app.c (bring-up, sequencer tasks),
│   │                           #   thread_platform.c (radio callbacks, entropy, reset), thread_alarm.c
│   │                           #   (link-layer os_timer), thread_settings.c (settings in flash pages
│   │                           #   122-123), thread_crypto_hal.c (the ST HAL calls mbedTLS makes:
│   │                           #   AES on the AES peripheral, SHA-256 in software, no PKA). Built
│   │                           #   with sdk/wpan when THREAD_ENABLED=1, alone or with BLE
│   └── status/                 # SDK implementation status per Core subfamily
│       ├── features.json       # Canonical feature manifest (groups, IDs, layer, desc)
│       ├── core-l.json         # Core.ST.L0 (STM32L011) feature statuses
│       ├── core-u.json         # Core.ST.L4 + Core.ST.L4.2 (STM32L422) feature statuses
│       ├── core-w.json         # Core.ST.W5 (STM32WBA55) feature statuses
│       └── core-h.json         # Core.ST.H5 (STM32H523) feature statuses
├── tiles.h                     # Tile framework entry point — include this
├── tiles_pal.h                 # Platform abstraction interface
├── definitions/                # Tile JSON definitions, public tiles only (DB mirror)
├── drivers/                    # Tile peripheral drivers (tile_*.h/c)
│   └── _template/              # Driver scaffolding (tile_template.{h,c})
├── hal/                        # Tile PAL adapters (Arduino / ESP-IDF / STM32)
├── twins/                      # Tile digital twins (TypeScript), one per tile — see twins/README.md
├── manifests/                  # Generated manifests (per-tile + SDK)
├── tools/
│   └── coregen/
│       ├── coregen.py          # Main generator — entry point, vendor-neutral front
│       ├── core_caps.py        # core_caps.h from the Core's status file (CORE_HAS_*, unavailable marks)
│       ├── ports/stm32.py      # STM32 back end (MCU_DB, clocks, pin mux, clock enables)
│       └── templates/          # Jinja2 templates (see below)
├── templates/                  # One minimal, buildable starter per Core — copy one
│   ├── core-st-l0/           # Makefile + config.json + main.c
│   ├── core-st-l4/
│   ├── core-st-l4-2/
│   ├── core-st-w5/
│   └── core-st-h5/
├── tests/                      # Validation (val-*) and bench (hw-*) projects
└── examples/                   # Reference projects that ship to the community
    ├── u2-blink/
    ├── h1-usb-hid/             # USB HID example
    └── ...
```

**Core.ST.H5 (STM32H523) specifics** (RM0481; fixed and benched 2026-09-26):
- Clocks: `core_clock_init()` calls `ll_rcc_h5_clock_config()`, which works
  from any starting state and sets HSIDIV (the HSI resets to /2), the voltage
  scale, and the flash wait states + WRHIGHFREQ per RM0481 Table 45. "low" is
  HSI/4 = 16 MHz (USB needs APB2 >= 12 MHz), not CSI. The ICACHE is on;
  `ll_flash.h` turns it off around every erase/program (`ll_icache_*`).
- May start without a reset: the ST ROM's DFU `leave` jumps to 0x08000000,
  and so does the serial-update flasher unless the last reset booted user
  flash (BOOT0 low: GTZC1_TZSC clear and SBS HDPL1), when it resets instead.
  The startup code resets VTOR, NVIC, SysTick, MPU and CONTROL first, then
  pulses the RCC reset of every peripheral (GPIO, DMA, timers, serial, USB,
  ADC, ...), clears their clock enables and writes EXTI back to reset values.
  Flash, SRAM, PWR, SBS, GTZC, the clock tree and the backup domain are left
  alone, and a running IWDG / WWDG can't be reset. After a ROM `leave`,
  GTZC1_TZSC keeps many peripherals (TIM1-8, CRS, ADC, I2C2, ...) secured
  until the next reset, so their clocks can't be enabled
  (`hal_dfu_started_by_rom()`; their RCC resets are presumably ignored too,
  not benched). With BOOT0
  strapped high that is the only way the app runs; with BOOT0 low it starts
  from a reset and everything is available.
- No empty-flash check: BOOT0 high always boots the ROM bootloader (the
  1200-baud touch just resets), BOOT0 low always boots the app (the touch
  jumps to the ROM from `core_init`, before the clocks). Keep BOOT0
  reachable: an interrupted flash-serial needs it to recover.
- SPI (v2, as on the W5): a master clocks only with its SCK pin in the
  alternate function (the serial side runs from SCK, RM0481 §52.4.1); a pin
  left analog gives a bounded `HAL_TIMEOUT`. coregen sets the pins. The SPI
  kernel clock is per_ck = HSI (64 MHz), not SYSCLK. DMA: GPDMA1 CH6/CH7.
- core_nvm lives in the flash high-cycle data area (EDATA). `core_init()`
  calls `_core_nvm_h5_boot()` right after the clocks: on a Core's first boot
  it switches the area on (option byte FLASH_EDATA2R, nothing else) and
  resets once; every later boot only reads the option.

**Starting a new project:** copy the `templates/` folder for your Core rather
than hand-assembling one. Each is a complete, building project, and the
USB-capable ones (Core.ST.L4 / L4.2 / H5) come pre-wired in the fleet-standard
shape — `bootloader: "rom"`, USB CDC up before `main()`, and the `iwdg`
watchdog + strike→ROM-DFU brick recovery, fed from the starter loop. See
[`templates/README.md`](templates/README.md).

---

## Build System

### Variables

| Variable | Default | Description |
|---|---|---|
| `TILE` | `Core.ST.L4.2` | Core to build for — public name or definition stem |
| `PROJECT` | `blink` | Project name under `examples/` (there is no `examples/blink`: pass `PROJECT` or `PROJECT_DIR`) |
| `PROJECT_DIR` | `examples/$(PROJECT)` | The project directory; a project's own Makefile sets it to itself |
| `TILES_ENABLED` | `0` | `1` = build tile drivers (`core_drivers.mk`); a project with `tiles` in config.json sets it in its Makefile |
| `TILES_OVERLAY` | empty (`~/.zshrc` may export it) | Space-separated private overlay checkouts (definitions + drivers of non-public tiles) |
| `SCOPE_ENABLED` | from config.json (`1`) | `0` = compile every `core_scope_*` call out (config `"scope": {"enabled": false}`) |
| `WAMR_ENABLED` | `0` | `1` = link the WAMR interpreter for on-device `.wasm` (Cortex-M33 Cores: H5, W5) |
| `BLE_ENABLED` | from config.json | `1` = link the BLE stack (Core.ST.W5; config `"ble": {"enabled": true}`) |
| `THREAD_ENABLED` | from config.json | `1` = link OpenThread (Core.ST.W5; config `"thread": {"enabled": true}`). With `BLE_ENABLED=1` too: one image runs both (`BLE_THREAD`: ST's concurrent `LinkLayer_BLE_Thread_lib.a`, the trimmed OpenThread lib, `stm32wba55hg_ble_thread.ld`) |
| `BOOTLOADER` | from config.json | `1` = custom DFU bootloader (app at 0x08002000). **Parked**: refused unless `CUSTOM_BOOTLOADER_ACK=1`; use `"bootloader": "rom"` |
| `ROM_DFU` | from config.json | `1` = ROM DfuSe bootloader (app at 0x08000000) |
| `V` | `0` | Verbosity (1 = show all commands) |
| `PYTHON` | auto-probed | Python 3 for coregen — tries `python3`, `py -3`, `python` |
| `SERIAL_PORT` | auto-detected | CDC port for the 1200-baud touch; required on Windows (`COM5`) |
| `STM32_PROG_CLI` | per-host default | STM32CubeProgrammer CLI path (Core.ST.W5 SWD flashing) |

### Port fragment (`PORT_MK`)

The Makefile builds `PORT = stm32` as it is. For any other port the Core's
core.mk sets `PORT_MK`, included right after core.mk (before the flags and
object lists are put together), and these STM32-only parts drop out:
`-D$(MCU_PART)`, the `sdk/ll`, `sdk/hal`, `sdk/tal` and
`sdk/port/stm32/core` include dirs, the `sdk/hal/*.c` sources, the `sdk/core`
objects (`CORE_OBJS`), the `sdk/device` startup rule, the bootloader, BLE and
Thread blocks, and the flash / debug targets (`flash`, `flash-dfu`,
`flash-rom`, `flash-serial`, `flash-bootloader`, `openocd`, `gdb`, `swo`).
What stays generic: the CPU flags for `TOOLCHAIN = arm-none-eabi` (`-mcpu`,
`-mthumb`, `-mfpu` / `-mfloat-abi`, `nosys` / `nano` specs), the warnings,
`-std=c17`, `-I` coregen dir, project dir and `sdk/core`, `-Og -g3`,
`EXTRA_CFLAGS`, coregen (`--port $(PORT)`), the project's `.c` files, tile
drivers, WAMR, `SCOPE_ENABLED`, and the targets `all`, `size`, `clean`,
`distclean`, `generate`, `doctor`, `flash-coreprobe`, `probe-power-check`,
`reset-serial`. The fragment sets (recursive `=` for anything reading
`BLE_ENABLED`, `THREAD_ENABLED`, `WAMR_ENABLED` or `_BOOT_MODE`, which are set
after it):

| Variable | What |
|---|---|
| `PORT_CFLAGS` | include dirs, defines, other compile flags; after `-I sdk/core`, where STM32 puts its port dir |
| `PORT_SOURCES` | its `.c` files (absolute paths, unique basenames), compiled with `CFLAGS` into `build/port/`, linked first |
| `STARTUP` | its startup `.s` / `.S` (or core.mk sets it), into `build/port/`, linked after the coregen objects |
| `PORT_ASFLAGS` | extra assembler flags (`-I` / `-D` for a `.S`) |
| `PORT_CPU_FLAGS` | CPU flags when `TOOLCHAIN` is not `arm-none-eabi` |
| `PORT_LDFLAGS` | extra link flags, after the generic ones |
| `PORT_LIBS` | archives, linked after the objects |
| `LDSCRIPT` | unless core.mk sets it |
| `flash` etc. | plain rules for its own flash / debug targets (`TARGET`, `BUILD_DIR` are already set) |

It can use `SDK_DIR`, `CORE_DIR`, `TILE`, `PROJECT`, `PROJECT_DIR`,
`GEN_DIR`, `CONFIG_JSON`, `BUILD_DIR`, `TARGET`, `PYTHON`, `CC` / `AS` /
`OBJCOPY`, `Q`, `LOG` and what core.mk set. The same list is in the comment
where the Makefile includes `PORT_MK`.

### Common Commands

```bash
make PROJECT=u2-blink                          # Build examples/u2-blink for the default Core (Core.ST.L4.2)
make TILE=Core.ST.W5 PROJECT_DIR=/path/to/my-project  # Build a project elsewhere (or run make in its directory)
make TILE=Core.ST.W5 PROJECT=my-project V=1 # Verbose build
make generate                                  # Run coregen only (no compile)
make flash                                     # Flash via OpenOCD / ST-Link
make flash-dfu                                 # Flash via USB DFU (1200-baud touch first)
make flash-rom                                 # dfu-util to a Core already in the ST ROM bootloader
make flash-serial                              # Flash a running Core.ST.L4 / H5 over its CDC port (docs/serial-update-protocol.md)
make reset-serial                              # Restart the running program on a Core.ST.L4 / H5 over its CDC port (§10 there)
make clean                                     # Remove build artefacts
make distclean                                 # Remove build + coregen output
make doctor                                    # Check the toolchain, report what's missing
make flash-coreprobe                           # Flash over SWD via the CoreProbe (probe-rs); powers the target per config.json "probe"
```

### SWD (CoreProbe, probe-rs, OpenOCD)

Bench facts from a Core.ST.H5 on the CoreProbe (2026-09-26, `tests/hw-swd-attach`):

- **Hot attach works while the chip runs.** 120 of 120 cold attaches (power-up
  handshake, reads, halt, PC, resume) from 100 kHz to 20 MHz, and one session
  polled across system resets with no errors: the DP stays powered through a
  system reset. The earlier "power-up handshake times out unless NRST is held
  low" came from clip-lead wiring (soldered since) and the old reset-looping
  images, not from the chip.
- **The CoreProbe is HID-bound** (CMSIS-DAP v1, 64-byte reports): ~18 KB/s
  reads from 1 MHz up, and an attach takes ~60-75 ms whatever the clock.
- **H5 DBGMCU through AP1 is at 0x44024000.** AP0 is the debug APB (DBGMCU
  answers at 0xE00E4000, and it decodes only the low bits); AP1 is the core's
  AHB-AP, where 0xE00E4000 reads as zero and ignores writes. OpenOCD's `mmw`
  and every host tool that talks through the core go via AP1. DBGMCU settings
  survive a system reset. `DBG_IWDG_STOP` (bit 12 of 0x44024008) is
  bench-verified: an 8 s halt under a 5 s IWDG resets the chip without it and
  not with it.
- **Flashing an H5:** `make flash-coreprobe` (probe-rs, ~4 s for 20 KB with
  verify), or an OpenOCD with an H5 flash driver: ST's fork shipped with
  STM32CubeIDE has `stm32h5x` (`openocd -c "set PROBE coreprobe" -f
  sdk/debug/stm32h5.cfg -c "program x.elf verify reset" -c shutdown`, ~2 s).
  Release OpenOCD 0.12.0 has none, so there `make flash` fails at the flash
  probe; attach, halt, memory and GDB still work.

### Host Platforms

macOS, Linux, and Windows are all supported; Windows must build from **Git Bash
or MSYS2**, never `cmd.exe` or PowerShell. The Makefile relies on POSIX shell
builtins throughout (`[`, `mkdir -p`, `rm -rf`, `ls`), so it forces
`SHELL := sh.exe` on Windows and hard-errors if no POSIX shell is on PATH —
without that, make silently falls back to `cmd.exe` *per recipe line* and the
build dies in a cascade of `'[' is not recognized`.

Four more host differences the Makefile handles, each with its own trap:

- **Python.** On Windows a bare `python3` is usually the Microsoft Store alias
  stub, which resolves but does nothing. `PYTHON` is probed by actually running
  each candidate (`python3`, `py -3`, `python`), so the stub is rejected rather
  than silently accepted; no working Python 3 is a hard error, not a config-less
  coregen run.
- **Serial port.** The 1200-baud DFU touch needs a device node:
  `/dev/tty.usbmodem*` + `stty -f` on macOS, `/dev/ttyACM*` + `stty -F` on
  Linux. Windows COM ports have no `/dev` entry, so `make flash-dfu` there
  either takes `SERIAL_PORT=COM5` (touch via pyserial) or expects the board to
  be put into DFU by hand — and `dfu-util` needs WinUSB bound with Zadig first.
- **Console encoding.** Windows Python encodes stdout with the legacy ANSI code
  page (cp1252) whenever stdout is not a real console — under make it is a pipe,
  so that is always. One non-ASCII character in a tool's output (coregen's `→`,
  validate's `✓`, the `µ` and `—` all over driver briefs) raises
  `UnicodeEncodeError` and takes the build down. **Every `tools/*.py` entry
  point forces UTF-8 on its own streams** in a short block after its imports —
  copy it into any new tool — and the Makefile exports `PYTHONIOENCODING=utf-8`
  to cover the inline `python -c` calls. Reproduce the failure on any host with
  `PYTHONIOENCODING=cp1252 make …`.
- **Paths with spaces.** Make cannot represent a space in a target or
  prerequisite name, so a project under `C:/Users/First Last/…` cannot be built
  at all. Both `SDK_DIR` and `PROJECT_DIR` are checked up front and rejected
  with the remedy, instead of failing later as `No rule to make target
  'Last/main.c'`.

### Build Flow

1. **coregen** runs → produces `project/coregen/` with generated `.h/.c/.mk` files
2. **compiler** builds project `main.c` + SDK HAL sources + `core_init.c` + tile drivers
3. **linker** uses MCU-specific linker script from `sdk/device/`
   - **Link order = flash order, project last.** Every script puts `.init`/`.fini`, then the prebuilt archives (ST BLE stack, libc, libgcc), then the objects in `OBJECTS` order (BLE builds: `sdk/wpan` + `sdk/ble` objects interleaved by file name, the moved `wpan_*` files under their old `ble_*` names, Makefile `WPAN_BLE_ORDER`, so BLE images did not change; Thread builds: `sdk/wpan`, then `sdk/thread`, then `core_thread.o`, with OpenThread / mbedTLS / the link layer as one `--start-group` of archives; BLE + Thread builds: the BLE order, then `sdk/thread`, `core_ble.o`, `core_thread.o`, all four archives in one group): SDK, coregen, startup (`Reset_Handler`, or on the W5 `Reset_Continue`, holds the layout), the project's `.c` files last; each file's `.rodata` sits with its `.text`. A small program edit changes only the last few flash pages, so SWD flash skips the rest; `tools/page_diff.py old.bin new.bin --page-size N` counts them. Keep new SDK code free of literals that move with the program (`__flash_image_end`, `end`, calls into `.ota_ram` from flash: see `ble_update.c` and its `-mlong-calls`). A new *initialized* project global still shifts `.bss` and so changes most pages.

### coregen — Code Generator

**Entry point:** `tools/coregen/coregen.py`
**Called by:** `Makefile` during build (or `make generate`), as
`coregen.py <definition> <out dir> --port $(PORT) --status $(CORE_STATUS) [--config config.json]`

#### Front and back ends (ports)

coregen is split in two:

- **Front** (`coregen.py`, vendor-neutral): config validation, pad map,
  buses and SPI chip selects, on-tile pull-ups, ADC, I3C resolution, tile
  drivers, `tile_handles.h`, the BLE contract, the Thread dataset, WAMR
  natives, `core_drivers.mk`, the project Makefile, and orchestration.
- **Back end** (`tools/coregen/ports/<port>.py`): one MCU vendor's part
  table, clock tree, pin mux and peripheral clock enables. `ports/stm32.py`
  serves every Core.ST.* board (`MCU_DB`, `solve_pll`, the clock config, the
  I2C/SPI/USART/timer clock maps, the L4 USB-pad rule, USB/I3C capability).

`--port <name>` picks the back end (default `stm32`, so direct calls keep
working); the Makefile passes `$(PORT)` from the Core's `core.mk`. coregen
loads `tools/coregen/ports/<name>.py` from this SDK, else from the first
`TILES_OVERLAY` checkout that has one, so a port that is not public (the
nRF54L port, `tiles-port-nrf54l`) ships its back end in its private repo and
public tiles never names it. An unknown port, or a back end missing part of
the interface, is a one-line ERROR. The Makefile regenerates when
`tools/coregen/ports/*.py` or the overlay's `ports/$(PORT).py` changes.

The back-end interface (documented at the top of `ports/stm32.py`): `PORT`,
`mcu_for_part(part)` (the MCU dict, which must carry `define`),
`template_dirs()`, `pad_gpio(pad)`, `pad_mux(func)`, `timer_channels(pad)`,
`led_info(tile)`, `validate(config, tile, pad_map, mcu)`, `usb_capable(mcu)`,
`i3c_unsupported(mcu)`, optional `thread_supported(mcu)` (True where a
`"thread"` block can build; STM32: WBA55 only; a back end without it has no
Thread), `clock_config(config, tile, mcu)`,
`i2c_config(config, mcu, clock_config)`,
`spi_config(bus_num, bus_cfg, mcu, clock_config)` (one bus, without its chip
selects), `usart_config(config, mcu)`, `pwm_config(config, mcu)` and
`extra_context(project, mcu)`. A back end may `import coregen` for the
front's helpers (`eprint`, `resolve_clock_block`). Templates load from the
back end's `template_dirs()` first, then `tools/coregen/templates/`, so a
port replaces any template by file name; STM32 uses the shared ones as they
are. The STM32 names that lived in `coregen.py` before the split (`MCU_DB`,
`solve_pll`, the clock maps) are still importable from `coregen`.

**Pin mux (`mux`).** A pad function names its pin-mux setting as
`"mux": {"kind": "af", "value": N}`; the older `"af": N` still works. The
STM32 back end's `pad_mux(func)` reads `mux` when its kind is `af`, else
`af` (0 is a real AF), and every AF coregen emits comes through it (the pad
map's `af_functions`, which the interface map, pad config and timer config
read, and the timer channels). coregen does not read the definition's
`config.pads.perPad[].options`.

#### What It Generates (`project/coregen/`)

| File | Always? | Contents |
|---|---|---|
| `core_caps.h` | with `--status` (every Makefile build) | The Core's `CORE_HAS_*` from its status file, the gate reasons and the unavailable marks (`tools/coregen/core_caps.py`; see Core Layer) |
| `core_pads.h` | yes | `PAD_n_PORT` / `PAD_n_PIN` macros for every pad; the project flags `CORE_USES_*` (see Core Layer) |
| `core_board.h` | yes | Board-level defines (LED pad, power rails) |
| `core_interfaces.h` | yes | AF constants per signal (e.g. `I2C1_CLK_AF`) |
| `core_config.h` | project only | `SYSCLK_MHZ`, `PLL_M/N/R`, assigned pad functions |
| `core_init.h` | project only | Init function declarations, extern bus handles |
| `core_init.c` | project only | `core_clock_init()`, `core_pads_init()`, I2C/SPI/UART/tile init |
| `core.h` | project only | Master include (includes all of the above) |
| `tile_handles.h` | project+tiles | Tile handle variables; preserves edits outside markers |
| `core_drivers.mk` | project+tiles | Makefile fragment listing tile driver source files |
| `ble_contract.c` / `.h` | `ble.contract` set | GATT services, characteristics and publishers from the contract |
| `thread_dataset.h` | `thread.enabled` | The Thread network from config.json (`THREAD_CFG_*`) |

#### Key Internal Functions

The `build_*_config()` functions in `coregen.py` each parse one section of `config.json` and return a config dict consumed by Jinja2 templates: `build_pad_map/config` (GPIO port/pin/AF), `build_clock_config` (PLL solver, HSE enforcement; the back end's `clock_config`), `build_i2c/spi/usart/pwm/timer_config` (peripheral setup; I2C, USART and PWM are the back end's, SPI is the front's bus and chip-select logic around the back end's per-bus `spi_config`), `resolve_i3c_buses` + `apply_i3c_buses` (switch an I2C bus asking `"i3c": true` to I3C when every tile on it speaks I3C, before the pad/bus builders run), `build_tiles_config` (driver paths + bus handles), and `validate_project_config` (cross-section validation).

#### Editing coregen

- `MCU_DB` (in `ports/stm32.py`) — add new STM32 MCUs (define, family, PLL ranges)
- `SPI_CLK_MAP` / `SPI_PRESCALER_MAP` / `I2C_CLK_MAP` / `USART_CLK_MAP` / `TIMER_CLK_MAP` (in `ports/stm32.py`) — peripheral clock enables and SPI prescalers
- A new vendor is a new back end, `tools/coregen/ports/<port>.py`, implementing the interface above
- Templates are Jinja2 in `tools/coregen/templates/`; context comes from the `ctx` dict in `generate()`

---

## config.json Format

Every project directory has a `config.json`. It is the single source of truth for hardware configuration. coregen derives all generated code from it. The filename is literal — coregen looks for `config.json` in the project directory; the project's human name comes from the directory name itself.

**→ Full authoring reference: [`config-json.md`](config-json.md).** It documents every key coregen actually reads (verified against `tools/coregen/coregen.py`), the per-MCU constraints, the validation/error behaviour, a cookbook, and — importantly — the keys that are **silently ignored**. Read it before hand-editing a config.

Minimal shape:

```jsonc
{
  "core": "Core.ST.W5",        // Public name (or a definitions/<name>.json stem)
  "clock": "max",               // a clock-level NAME from the tile JSON, not a frequency
  "pads": {                     // pad number (string) → function the tile JSON allows
    "10": "I2C1.CLK",
    "11": "I2C1.DAT",
    "2":  "SPI3.CLK",
    "6":  "SPI3.MOSI",
    "7":  "SPI3.MISO",
    "3":  "SPI3.CS",            // SPI CS pads → GPIO output (software CS)
    "8":  "GPIO.OUT",
    "9":  "GPIO.IN"
  },
  "interfaces": {               // TUNING ONLY — never creates a bus; a pad function does
    "I2C1": { "speed": 400000, "pullups": true },
    "SPI3": { "mode": 0, "prescaler": 8, "cs_polarity": "active-low" }
  },
  "gpio": {                     // per-pin pull / output_type / exti / default
    "9": { "pull": "up", "exti": "falling" }
  },
  "tiles": [
    { "tile": "Sense.I.6P6", "bus": "I2C1", "instance": 0 },              // SPI tiles also need "cs_pad"; several
    { "tile": "Store.O.128", "bus": "SPI3", "instance": 0, "cs_pad": "3" } // on one bus: own cs_pad + instance each
  ],
  "bootloader": "none",         // "rom" (L4 / H5, the fleet standard) | "none" (default; the W5 has no USB) | "custom" (parked)
  "iwdg": { "enabled": true, "timeout_ms": 5000 },   // core_init() starts it; feed it in the loop
  "ble": { "enabled": true, "name": "MY-DEVICE" },  // W5: link the BLE stack (BLE_ENABLED); see config-json.md §10
  "thread": { "enabled": true, "role": "ftd", "channel": 15, "panid": "0x1234",   // W5; DEVELOPMENT
              "network_key": "<32 hex>", "network_name": "tiles-dev",              // ONLY: a fixed network,
              "ext_panid": "<16 hex>", "mesh_local_prefix": "fdde:ad00:beef:0::",  // no commissioning
              "provisioning": false, "ble_provisioning": false }   // run-time network (stored one wins); BLE = DEV-ONLY open writes
}
```

**Key things that bite (see config-json.md for the rest):**
- Buses/PWM/ADC are **derived from `pads`**, not declared. `interfaces.X` only tunes a bus some pad already created, and must name an interface of the Core's definition. Timers are not interfaces: `interfaces.TIM<n>` is an error, coregen starts each used timer at 1 kHz, and `core_timer_set_freq()` changes it at run time.
- Most mistakes (bad pad/function, unknown clock level, illegal I2C speed, bad SPI mode/prescaler, unknown tile, SPI tiles sharing a bus without their own `cs_pad`/`instance`, bad bootloader) make coregen **exit** — it's fail-fast.
- coregen reads a **fixed allowlist** of keys; unknown/typo'd keys are silently ignored. In particular `debug`, `isp`, `programming`, and any `timers`/`pwm`/`capture` sections are **NOT read** and do nothing. `iwdg` IS read (`core_init()` starts the watchdog), and so is `ble` (W5: the Makefile sets `BLE_ENABLED` from `ble.enabled`; coregen generates the name, TX power, advertising interval, pairing and the GATT contract). BLE and Thread need `clock` medium or higher.
- `thread` IS read: the Makefile sets `THREAD_ENABLED` from `thread.enabled`, and coregen validates the block (channel 11-26, PAN ID, 16-byte key, 8-byte ext PAN ID, name <= 16 bytes, /64 mesh-local prefix, role `ftd` only, W5 only, clock medium or higher) and writes `coregen/thread_dataset.h`; `ble` may be enabled too (one image, both radios). Absent keys take the development defaults (`THREAD_DEFAULTS` in coregen.py, mirrored in `core_thread.c`). `thread.enabled` means **joins on boot**: the generated `core_init()` calls `core_thread_start()` (Thread-only; with `ble`, `core_ble_init()` does, BLE first), and in Thread builds `core_delay_ms()` (`ll_delay_ms`) and `core_watchdog_feed()` run `core_thread_process()`, so main.c need not mention core_thread (`tests/val-thread-auto`). `provisioning: true` makes a network stored at run time (`core_thread_set_dataset()`) win over config.json's at boot (config.json's = factory default); `ble_provisioning: true` (needs `ble`) adds the BLE service 0x5D00 for it (DEVELOPMENT ONLY, open writes; `docs/thread-provisioning-protocol.md`). coregen emits `THREAD_CFG_PROVISIONING` / `THREAD_CFG_BLE_PROVISIONING` into `thread_dataset.h` only when set.
- A tile entry may name its hardware revision: `{ "tile": "Sense.I.9", "bus": "I2C1", "instance": 0, "rev": "c" }`. coregen reads that revision's definition (else the newest) and warns when the rev has no definition or the driver's `@studio tile ... revs=` does not list it (the build still goes ahead). See config-json.md §9.
- Several SPI tiles can share a bus: each tile's `cs_pad` becomes an entry in a chip-select map keyed by its `instance` (the `cs` its driver passes as `tile->id`), and the tile bridge asserts only that pad. One CS pad on a bus stays the bus's own CS. A dual-bus tile (`bus` I2C + `bus2` SPI, e.g. Sense.CAM.P via `core_tiles_pal2`) is keyed by its `cs_id` instead, which the app passes as the driver's `cfg.spi_cs`. See config-json.md §9.
- I3C (Core.ST.H5 only) is requested on an I2C bus: `"interfaces": {"I2C1": {"i3c": true, "i3c_speed": 12500000}}`. coregen runs the bus as I3C (pads AF3 push-pull, `core_i3c1`, RSTDAA + SETDASA per known tile in `core_init()`) only when the MCU has I3C, both pads offer it, and every tile's definition lists `I3C.CLK/DAT` on its I2C pads; otherwise the bus stays I2C with one NOTE line. Tiles keep `"bus": "I2C1"`. Assigning `I3Cn.*` in `pads` is an error. See config-json.md §7.

---

## Core Layer (`sdk/core/`) — User-Facing API

The `core_` layer provides platform-agnostic naming for application code. It is a thin alias over the HAL: each `core_` function delegates to the corresponding `hal_` function, and `core_*_t` handle types are typedefs of `hal_*_t`. This lets user code remain stable even if the underlying HAL implementation changes, and keeps example code readable without exposing STM32-specific details.

**Capabilities and project flags.** Two macro families, not to be mixed up:

- `CORE_HAS_<FEATURE>` says what the Core has. Always defined, 1 or 0; test with `#if`. From `core_caps.h`, which coregen writes into the project's `coregen/` for every build from the Core's status file (`CORE_STATUS` in its core.mk; `tools/coregen/core_caps.py`), so the status table, Studio and the compiler agree. A feature in `sdk/status/features.json` may carry `"cap": "CORE_HAS_DAC"` and `"functions": ["core_dac_*"]` (fnmatch patterns over the functions `sdk/core/core_*.h` declare; `"!name"` leaves one out; a more specific pattern wins a function two features name). The cap is 1 when the feature is `verified`, `compile` or `partial`, else 0 (`wip`, `none`, `na`). Status-backed: `USB` (conn.usb_cdc), `BLE` (conn.ble), `THREAD` (thread.network), `AUDIO` (audio.pdm, SAI), `DAC` (adv.dac), `I3C` (i3c.controller), `SPI` (spi.master), `RNG` (security.rng), `OTP` (nvm.otp). Facts that are no status feature stay the port's `port_caps.h`, which core_caps.h includes first (STM32: `sdk/port/stm32/core/port_caps.h`, on the include path after the sdk dirs when `PORT = stm32`): `DWT` (cycle counter), `SMALL_RAM` (2 KB-class RAM: smaller buffer defaults); a port_caps.h that defines a status-backed cap stops the build. A core_ header for a feature the Core lacks gates with `#if !CORE_HAS_<X>` + `CORE_CAPS_MISSING_<X>`, a `#pragma GCC error` with the reason ("Core.ST.L4 has no DAC (adv.dac is na in core-u.json)", or "... is not implemented yet on ..." for `none` / `wip`), so the neutral headers never name a part. Every function of a feature that is `na` / `none` / `wip` on the Core gets an `unavailable` mark (`__typeof__(f) f __attribute__((unavailable(reason)))`): a call is a compile-time error with the reason, never a link error. `unavailable`, not `error`: -Og inlines the static inline core_ functions, and an inlined call never reaches the `error` attribute's check. The marks are redeclarations, so a header with such functions ends with `#define CORE_CAPS_DONE_<STEM>` + `#include "core_caps.h"` (the marks part sits outside core_caps.h's include guard); uses inside the header before that stay legal. `tools/test_core_caps.py` pins the wiring, the old port_caps.h table and the marks on GCC. nvm.otp has a cap but no functions: core_otp compiles everywhere and returns an error without OTP (tests/val-otp builds on every Core). Host tests make their own (`python3 tools/coregen/core_caps.py <status> -o build/core_caps.h`; tests/host-thread-prov, tools/test_core_scope.py). Per-MCU register code (addresses, clock sequences in core_power / nvm / watchdog / rng / uid / led) still tests part names.
- `CORE_USES_<X>` says what the project uses: `CORE_USES_ADC_PADS`, `_DAC`, `_I2C_BUSES`, `_SPI_BUSES`, `_I3C_BUSES`, `_SERIAL_BUSES`, `_TIMER_PADS`. Generated by coregen into `core_pads.h`, defined only when used; test with `#ifdef`. Read by the per-project WAMR natives (`tools/gen_studio_natives.py` `ADAPTER_GUARDS`), `core_timer.h` and `core_stepper.c`. (These were `CORE_HAS_*` before the capability macros took that name.)

**Vendor-neutral names.** Every core_ prototype, inline signature and public struct uses neutral types, so another port (nRF) can provide the same API with its own types. On STM32 each is a typedef or alias of the HAL's, so ABI and machine code are unchanged.

- `core_types.h` (included by the core_ headers that need it; it includes the port's `port_core_types.h`): `core_status_t` (= `hal_status_t`) with `CORE_OK` 0 / `CORE_ERROR` -1 / `CORE_BUSY` -2 / `CORE_TIMEOUT` -3 / `CORE_NACK` -4, `core_callback_t` (`void cb(void *ctx)`), and `CORE_INLINE` (storage class of a core_ function defined in a header: `static inline` on STM32). `tools/gen_studio_manifest.py` treats `CORE_INLINE` like `static inline`.
- Bodies live in the port (moving header by header). A moved `core_<x>.h` keeps the docs, `@studio` tags, neutral types / constants and `CORE_INLINE <ret> core_x_f(...);` prototypes, and ends with `#include "port_core_<x>.h"`, which holds the `static inline` definitions (same text) and the hal / ll / tal includes they need; so do printf macros that name a HAL function (`core_debug_printf`, `core_serial_printf`, `core_usb_printf`) and constants whose value is the MCU's (`CORE_UID_BASE`, `CORE_BACKUP_COUNT`, the `CORE_OTP_BASE` / `_SIZE` / `_SLOT_SIZE` / `_AVAILABLE` geometry; `CORE_OTP_SLOT_COUNT` stays neutral). Where the neutral header also needs port types before its prototypes (fault, dac, i3c, serial, i2c, spi, timer, pad, recovery), the port splits them into two files, each with a plain include guard: `port_core_<x>_types.h` (types only, included near the top of `core_<x>.h`) and `port_core_<x>.h` (bodies only, included at its end). A header that needs no port types has only `port_core_<x>.h` (adc, i2c and pad keep their value checks there too; pwm takes its types from core_timer.h). core_tiles.h keeps its docs, `core_tiles_dual_t`, the `core_tiles_pal()` `_Generic` macro and prototypes of the `_core_tiles_pal_<bus>()` constructors and `core_tiles_pal2()`; port_core_tiles.h has the bus adapters and constructors. A neutral `.c` that needs port code includes a port header of its own: core_led.c keeps the heartbeat and the on-time scaling and gets the VDD read (VREFINT, the L0 SYSCFG / ADC_CCR restore) from port_core_led_vdd.h as `static port_core_led_vdd_mv()`, so core_led.o keeps its place in CORE_OBJS. core_reset.c likewise keeps the captured reason, the getters and the core_reset() sequence (BLE hook, `cpsid i`, the AIRCR write: Cortex-M architecture, the same on every Core) and gets the RCC flag read / clear, their mapping onto `core_reset_reason_t`, the IWDG refresh, the USB CDC flush and the L4 empty-flash fix-up from port_core_reset_hw.h; core_power.h keeps the docs, prototypes, the `core_deep_sleep` / `core_shutdown` aliases and the `core_clock_init()` declaration (coregen's core_init.c defines it); port_core_power.h has the Stop / Standby / wake paths, `core_stop1_ctx_t` and the other `_core_*` helpers, and the weak `hal_usb_cdc_*` declarations; port_core_power_types.h, included first, has no types, only the LL headers in the order core_power.h always included them (GCC emits the out-of-line static `ll_` functions in definition order, so including them later reorders the image). core_nvm.h keeps the docs, the return codes, `CORE_NVM_ERASED` (in sdk-docs: 0x00 with `CORE_NVM_EEPROM`, else 0xFF, the flash emulation's) and `CORE_NVM_FLASH_SIZE` (the store's two pages); port_core_nvm_types.h, included before them, has the per-Core layout the linker scripts and the H5 option bytes are tied to (`CORE_NVM_SIZE`, `_EEPROM` / `_FLASH_EMU` / `_EDATA`, `_BASE`, `_FLASH_ADDR`, `_PAGE_SIZE`, `_FIRST_PAGE`, `_PROG_UNIT`, `_CODE_ADDR`), port_core_nvm.h the bodies and the H5 first-boot record (`core_nvm_h5_prov_t`, `_core_nvm_h5_*`, not API). core_nvm.c keeps the API, the range checks and the flash emulation's store format (records, CRC-32, replay, compaction: the nRF port reuses it on RRAM) and calls the chip through three port headers, each included where its code always sat, since GCC's function order follows definition order: port_core_nvm_hw.h at the top (the L0 EEPROM's `port_core_nvm_eeprom_begin/_wait/_end()`, the H5 `NVM_LAYOUT_OK()`, the L4 / W5 double-ECC `NMI_Handler`, `port_core_nvm_hw_begin/_end()`, `_flash_read()`, `_flash_is_blank()`, `_clear_ecc()`), port_core_nvm_hw_prog.h after the CRC-32 (`port_core_nvm_erase()` / `_program()`, cache upkeep, ST's flash manager), port_core_nvm_h5_boot.h at the end (`_core_nvm_h5_boot()`); tests/host-nvm-sim builds it with the port and hal include directories. core_reset.h has no bodies and keeps the `CORE_ST_RESET_FLAG_*` constants (ST-named API, in sdk-docs). A prototype under a guard (`__has_include("core_pads.h")` in core_timer.h / core_pwm.h) keeps the guard, and the port repeats it around the body; core_recovery.h's guard, `DFU_STRIKE_TAG_ADDR`, is the port's (port_core_recovery_types.h includes hal_dfu.h). Capability gates (`#if !CORE_HAS_USB` + `CORE_CAPS_MISSING_USB` in core_usb.h / core_usb_hid.h) stay in the neutral header, above its includes; the marks include (`CORE_CAPS_DONE_<STEM>`) is its last line before the closing `#endif`. Another port (nRF) supplies the same file names. core_stepper.c keeps the API, the profile math, the planner and the ISR; the timer register work comes from a small port API in port_core_stepper.h, included where the channel helpers always sat: `port_core_stepper_output(h, PORT_CORE_STEPPER_OUT_INACTIVE` / `_OUT_PULSE)` (STEP forced off, or active while counter >= compare), `_compare_write(h, v)` / `_compare_read(h)`, `_channel_setup(h)` (compare preload, polarity, output on), `_period_write(t, ticks)` (preloaded), `_counter_clear(t)`, `_counter_read(t)` (a macro: a plain read keeps core_stepper_halt()'s comparison as it was), `_irq_off(t)`, `_latch(t)` (load the preloads now, clear the flag, update interrupt on), `_tick_1us(t)`, `_is_32bit(t)`, `_lock()` / `_unlock(s)`; another port implements the same names over its own timer. core_audio.h keeps the docs, the capability gate, `core_audio_pcm_cb` and `CORE_INLINE` prototypes; port_core_audio_types.h has `core_dma_channel_t` and `core_audio_t` (it embeds the SAI capture state), port_core_audio.h the bodies. core_adc.c keeps the weak `core_adc1` and core_adc_default(); the bring-up on the ADC with the internal channels is the port's `port_core_adc_default_init()` (port_core_adc_default.h, `always_inline`: -Og never inlines a function called once). core_ble.c gets its IWDG refresh from port_core_ble_hw.h (`port_core_ble_feed_watchdog()`); core_thread.c times its service pass with core_millis(); core_scope.c's USB link uses core_usb_connected() / core_usb_try_write() and `CORE_USB_TX_QUEUE_SIZE` (port_core_usb.h: the transmit queue, `HAL_USB_CDC_TX_QUEUE_SIZE`; port_core_usb.h includes ll_rcc.h for ll_iwdg.h). Moved: debug, timing, uid, rng, fault, dac, i3c, adc, serial, i2c, spi, timer, pwm, pad, led, tiles, rtc, backup, otp, recovery, usb, usb_hid, watchdog, reset, power, nvm, stepper, audio, and the HAL calls of core_adc.c, core_ble.c, core_thread.c and core_scope.c (core_gpio.h / core_exti.h are re-exports of core_pad.h, nothing to move). What sdk/core still names from the STM32 side is neutral by design: the handle aliases `core_i2c_t`, `core_spi_t` / `core_spi_config_t`, `core_timer_t`, `core_adc_t`, `core_i3c_t`, `core_i2c_target_t` (typedefs of the hal_ types, with their hal_ / tal_ includes), Cortex-M architecture code (the AIRCR reset and `cpsid` in core_reset.c, the `mrs ipsr` / `primask` context checks in core_ble.c and core_thread.c), the ST-named `CORE_ST_RESET_FLAG_*` API, and docs.
- Naming: `core_<x>_t` handle, `core_<x>_instance_t` peripheral instance, `core_<x>_cb_t` callback. Instances (port_core_<x>.h, or port_core_<x>_types.h where the bodies moved): `core_pad_port_t` (GPIO port, in `core_pad_fast_t` / `core_pad_bulk_write`), `core_timer_instance_t`, `core_i2c_instance_t`, `core_spi_instance_t`, `core_uart_instance_t`, `core_i3c_instance_t`, `core_dma_channel_t` (audio). Handles: `core_serial_t` / `core_serial_config_t`, `core_dac_t`, `core_i2c_config_t`, `core_audio_t` (port headers); the older `core_i2c_t`, `core_spi_t`, `core_timer_t`, `core_adc_t`, `core_i3c_t`, `core_i2c_target_t` still sit in the neutral headers. Callbacks: `core_pad_cb_t`, `core_usb_cdc_rx_cb_t`, `core_usb_hid_rx_cb_t`, `core_i3c_ibi_cb_t`, `core_i2c_target_cb_t`, `core_fault_cb_t` (with port types `core_i2c_target_event_t`, `core_fault_type_t`, `core_fault_frame_t`).
- Neutral constants, defined in the neutral header with the LL/HAL value and `_Static_assert`ed equal in `port_core_pad.h` / `port_core_adc.h` / `port_core_i2c.h`: `CORE_PULL_NONE/UP/DOWN`, `CORE_OTYPE_PP/OD`, `CORE_SPEED_LOW/MED/HIGH/VHIGH`, `CORE_EDGE_RISING/FALLING/BOTH`, `CORE_ADC_SAMP_FAST/MED/SLOW/VERY_SLOW`, `CORE_ADC_RES_6BIT..12BIT`, `CORE_ADC_TRIG_NONE/RISING/FALLING/BOTH`, `CORE_I2C_TARGET_READ_START/WRITE/STOP`. Deprecated aliases still work: `PULL_*`, `PUSH_PULL`, `OPEN_DRAIN`, `SPEED_*`, `EDGE_*`, `SAMP_*`, `ADC_*BIT`, `ADC_TRIG_*`, `I2C_TARGET_*`. `I2C_OK/NACK/TIMEOUT/ERROR` and `I3C_*` now alias `CORE_*`. Still raw LL constants: `core_timer_set_trgo()` mms, `core_adc_set_trigger()` extsel, `core_spi_config_t.prescaler`, `core_i3c_enec()` events.
- ST-silicon-only APIs are `core_st_*`: `core_st_reset_flags()` + `CORE_ST_RESET_FLAG_*` (core_reset.h), `core_st_rom_dfu_note_boot()` / `_over_limit()` / `_clear_strikes()` (core_recovery.h). The old names (`core_reset_flags`, `CORE_RESET_FLAG_*`, `core_recovery_note_boot/over_limit/clear`) are deprecated `#define` aliases; coregen's `core_init.c` still calls the old recovery names.

**Key headers:**

| Header | Purpose |
|---|---|
| `core_timer.h` | `core_timer_init_freq()` (PWM/tick), `core_timer_init_tick()` (capture), `core_timer_set_freq()`, `core_timer_pwm_set()` (duty in per mille, 0-1000), `core_timer_capture_init/read()`, `core_timer_enable_tick()`, `core_timer_set_trgo()` (a timer event that paces `core_adc_set_trigger()` DMA) |
| `core_gpio.h` | Single include for `core_pad_output/input/read/write/toggle()` + `core_pad_on_change()` (EXTI) |
| `core_adc.h` | `core_adc_init()`, `core_adc_add()`, `core_adc_read()`, `core_adc_read_mv()`, `core_adc_read_pad()`, `core_adc_temp_decidegc()` and `core_adc_vdd_mv()` (no ADC pad needed), DMA (`core_adc_start_dma/stop_dma/dma_read()`), `core_adc_set_trigger()` (pace DMA from a timer TRGO or EXTI line) |
| `core_i2c.h` | `core_i2c_setup()` with auto-timing, `core_i2c_write/read/probe/scan()`; target (device) mode: `core_i2c_target_init()` / `_init_rw()` / `_deinit()` (register-file model, interrupt-driven; I2C1 only on Core.ST.H5) |
| `core_i3c.h` | Core.ST.H5 only (a compile-time error elsewhere). I3C SDR controller over `hal_i3c`: `core_i3c_init(&h, I3C1, I3C_12M5)` (kernel = APB clock: 12.4 MHz SCL at max), `core_i3c_rstdaa/setdasa/entdaa()`, `core_i3c_attach(&h, static)` (SETDASA if needed, returns the dynamic address; never the static one), `core_i3c_get_pid/bcr/dcr/status()`, `core_i3c_enec/disec()`, `core_i3c_read/write/read_reg/write_reg()`, `core_i3c_ibi_enable/disable()` (callback from the EV IRQ). Polled, timeout-bounded; `I3C_OK/NACK/TIMEOUT/ERROR`. HAL: `hal_i3c.{h,c}` (frame engine over the C/TX/RX FIFOs, RM0481 ch. 49); LL: `ll_i3c.h` (register map, RCC). Bench: `tests/hw-i3c`. |
| `core_watchdog.h` | `core_watchdog_start(ms)`, `core_watchdog_feed()`, `core_watchdog_caused_reset()` (= `core_reset_reason() == CORE_RESET_WATCHDOG`), `core_watchdog_running()`, `core_watchdog_sleep_chunk_ms()`. Timeout recorded in `core_watchdog.c` (compiled per project like `core_led.c`); `core_power.h` sleeps in fed chunks around it and `core_standby_for()` returns `HAL_ERROR` past half the timeout. On ROM-DFU builds `feed()` zeroes the brick-recovery strike count once after max(10 s, 2x timeout) of uptime. |
| `core_reset.h` | Every Core, `core_reset.c` compiled per project. `core_reset()` (noreturn): drops a connected BLE link (W5, waits at most 200 ms, `_core_reset_ble()` in `core_ble.c`), flushes USB CDC output (L4/H5, `hal_usb_cdc_flush_for_reset()`, polled, at most 50 ms of stall), on the L4 clears a stale `FLASH_SR.PEMPTY` (falls back to OBL_LAUNCH) so the reset doesn't land in the ROM bootloader, then AIRCR SYSRESETREQ. `core_reset_reason()` returns `core_reset_reason_t` (0 power-on or brownout, 1 pin, 2 watchdog, 3 software, 4 other); `core_st_reset_flags()` the raw RCC bits 31..24 (`CORE_ST_RESET_FLAG_*`; ST only, the old `core_reset_flags()` / `CORE_RESET_FLAG_*` are deprecated aliases). The generated `core_init()` calls `core_reset_capture()` first thing (reads the flags, keeps them, clears RMVF); the brick-recovery strike count and `core_watchdog_caused_reset()` read the kept value. DSL: `Core.Power.reset()`, `Core.Power.reset_reason()`. Remote reset: USB, a 16-byte "SU" `R` frame taken from the CDC data stream (`hal_usb_cdc.c`, `HAL_USB_REMOTE_RESET_DISABLE` compiles it out; `tools/serial_update.py --reset`, `make reset-serial`; docs/serial-update-protocol.md §10); BLE, frame `R` on Studio Update 0x5C02 (needs `A`, tag CMAC(K, "SUR1" ‖ nonce); docs/ble-update-protocol.md). |
| `core_nvm.h` | Persistent byte store, same API on every Core: `core_nvm_read/write(offset, buf, len)` (0 or negative `CORE_NVM_ERR_*`), `core_nvm_erase_all()`, `core_nvm_size()`, DSL `core_nvm_read_byte/write_byte()`. L0: 512 B data EEPROM. L4 / W5: 1 KB emulated in two flash pages (L4 0x0801F000, W5 0x080FA000; W5 page 127 above it is the BLE bond store): an append log with CRC'd records, compacted to the other page when full, power-loss safe, survives flash-serial / DFU / SWD reflashing (the linker scripts end the app below the pages, `__core_nvm_start`). A compaction erases a page: ~22 ms CPU stall on the L4. W5 with BLE schedules erases/writes through ST's flash manager (`sdk/wpan/wpan_flash.c`). H5: 1 KB in the flash high-cycle data area (bank 2 sectors 30-31, read at 0x09015000, 16-bit words, `ll_flash_edata.h`), switched on at first boot by `_core_nvm_h5_boot()` from `core_init()`. Backed by `core_nvm.c` (compiled per project; it also owns `NMI_Handler` on L4/W5 to survive ECC errors from torn writes; on the H5 it masks that NMI during its own reads and checks FLASH_ECCDETR instead). |
| `core_thread.h` | Core.ST.W5, `THREAD_ENABLED` builds (a compile-time error on other Cores). OpenThread FTD on a fixed development network from config.json: `core_thread_start()` (joins or forms it; settings in flash pages 122-123, `stm32wba55hg_thread.ld`), `core_thread_process()` (the sequencer: radio, OpenThread tasklets and alarms; WFI when idle), `core_thread_role()` + `core_thread_on_role_change()`, `core_thread_udp_open(port, cb, ctx)` (cb takes one `const core_thread_udp_packet_t *` with `data`, `len`, `src[16]`, `src_port`, plus ctx: a struct so a swapped-argument callback can't compile) / `_send(addr6, port, buf, len)` / `_broadcast(port, buf, len)` (ff03::1), diagnostics `core_thread_rloc16/ext_addr/partition_id/neighbor_count/parent_rssi/last_error()`, `core_thread_instance()` for the raw OpenThread API, `core_thread_get_network()` (dataset without the key), `core_thread_set_enabled(0/1)` (leave / attach). Provisioning (config `provisioning` / `ble_provisioning`): `core_thread_set_dataset()`, `core_thread_factory_reset()`, `core_thread_is_provisioned()`, the weak write gate `core_thread_prov_allow_write()`; the stored network is a vendor settings key (0x8B01) beside the dataset; the BLE service is `sdk/thread/thread_prov_ble.c`, wire format + boot rule `sdk/thread/thread_prov_codec.c` (host tests `tests/host-thread-prov`), spec `docs/thread-provisioning-protocol.md`. **Joins on boot**: `core_init()` / `core_ble_init()` start it, `core_thread_start()` again returns 0, and `core_thread_process()` is also run by `core_delay_ms()` / `core_watchdog_feed()` (rate-limited to every 5 ms); it is a no-op before start, inside a sequencer pass (`thread_app_seq_depth`, set by `thread_app_process()` and core_ble's runs), in an ISR or with PRIMASK set. 0 or negative `CORE_THREAD_ERR_*`. No commissioning, MTD, or ECC. **BLE + Thread** (config enables both): `core_ble_init()` first, then `core_thread_start()` (else `CORE_THREAD_ERR_STATE`; ST's BLE_HeartRate_Thread order: `thread_app_init()` skips the sequencer / timer / flash-manager init `ble_app_init()` did), both `core_ble_process()` and `core_thread_process()` in the loop (one sequencer; OpenThread tasks join BLE's in `sdk/ble/include/app_conf.h`), the trimmed OpenThread (`stm32wba-openthread-ftd-trim-config.h`: no commissioner / joiner / DTLS / SRP / DNS / TCP, 64 message buffers), settings pages 122-123 outside the BLE update's staging area (`su_ota.h` `SU_OTA_APP_LIMIT` = page 122 in these builds). Tests: `tests/val-thread`, `tests/hw-thread` (two-node bench, status block over SWD), `tests/val-ble-thread`, `tests/hw-ble-thread` (hw-thread + a BLE status characteristic + the provisioning service), `tests/hw-thread-ble-gw` (BLE + Thread gateway forwarding hw-thread beacons as notifications; `tools/thread_gw_listen.py` on the computer), `tests/val-thread-provision` (C API, no BLE), `tests/val-thread-auto` (no Thread code in main.c; `make check-linked`), `tests/host-thread-prov` (host cc). |
| `core_usb.h` | `core_usb_init()`, `core_usb_write()`, `core_usb_printf`, includes `<stdio.h>`. Writes queue and return; a terminal that stops reading gets at most a 50 ms wait, then the bytes drop (a short return). Text printed before the port opens is kept, up to the TX queue size |
| `core_timing.h` | `core_delay_ms/us()`, `core_millis()`, `core_timeout()` |
| (W5, BLE builds) | **BLE firmware update**, automatic, no API: Studio Link (`0x5C00`, registered by `core_ble` after the app's services) carries Studio Update (`0x5C02`): the image is received into flash above the running app (staging, `sdk/ble/ble_update.c`, `su_core.c` built with `SU_STAGING`), checked (CRC-32 + per-board AES-CMAC key in flash page 124, written by Studio's SWD flasher), then an install marker in page 124 hands it to the page-0 copier (`sdk/ble/ble_update_boot.c`, `su_ota.c`, run from SRAM by `Reset_EarlyHook` before `.data`/`.bss`). W5 images end below page 124 (992 KB, the plain and BLE linker scripts; Thread and BLE + Thread builds end below page 122, 976 KB, and in BLE + Thread builds the staging area ends there too, so the OpenThread settings survive an update). `tools/check_ota_boot.py` runs after every BLE link. Spec: `docs/ble-update-protocol.md`; host tests `make -C sdk/serial_update test`. |
| `core_scope.h` | Scope: live variable streaming to Studio or any host. `core_scope_watch(var)` / `core_scope_watch_array(arr, n)` register variables (type + name via `_Generic`); `core_scope_update()` in the loop snapshots and sends. ISR path: `core_scope_declare_rate_hz()`, `core_scope_sample()` (ISR-safe, copy only) + `core_scope_pump()` (main loop). Never blocks; drops whole samples and tells the host how many. Link chosen per Core: USB CDC (shares the port with print text, via `core_usb_try_write`), BLE notifications on the Studio Link service (`0x5C00/0x5C01`; core_ble registers Studio Link in every BLE build and scope attaches through `ble_studio_link_attach()` — first scope call must precede `core_ble_init()`), or any `core_scope_link_t`. `"scope": {"enabled": false}` in config.json compiles every call out. Wire format: `docs/scope-protocol.md`; reference decoder `tools/scope_decode.py`; host test `tools/test_core_scope.py`. Backed by `core_scope.c` (compiled per project; gc'd when unused). |
| `core_control.h` | Controls: buttons, toggles and detent sliders the program declares (`core_control_button/toggle/slider(id, name, ...)`) and Studio's Controls pane draws; `core_control_value(id)` / `core_control_changed(id)` / `core_control_on_change(cb)` read what the host set, `core_control_set()` changes one from the program. Rides core_scope's link and staging (`core_scope_frames.h`, shared seq): announces the list (0x06) once a second, applies host set frames (0x20: clamped, snapped, echoed as 0x07) from `core_scope_pump()`. USB: set frames are taken out of the CDC input in the USB ISR (`hal_usb_cdc_set_control_sink`, like the remote-reset frame), so the program's own RX never sees them. BLE: Studio Control `0x5C03` (write), first call before `core_ble_init()`. Compiled out with the Scope. Host test `tools/test_core_control.py`; bench program `tests/hw-control`. |
| `core_stepper.h` | STEP/DIR pulse generator for external stepper drivers: `core_stepper_init(&s, step_pad, dir_pad)` (STEP pad declared as `TIMx.y` in config.json; the pulse comes from that timer channel, one ISR per step), `set_speed/accel/min_speed()`, `move/move_to/run/stop/halt()`, `busy/position()`. Trapezoidal ramps, 1 us resolution. Backed by `core_stepper.c` (compiled per project like `core_led.c`). |

**Timer init has two variants:**
- `core_timer_init_freq(&t, TIM2, 1000)` — overflow at 1 kHz (for PWM, periodic tick)
- `core_timer_init_tick(&t, TIM2, 1000000)` — tick at 1 MHz, free-running (for input capture)

**PWM duty is per mille (0-1000)** at the core_ layer: `core_timer_pwm_set(&t, ch, 500)` is 50 %.

**`core.h`** (generated by coregen) includes `core_led.h`, `core_gpio.h`, `core_timing.h` and `core_reset.h` always, and `core_usb.h`, `core_dac.h`, `core_i2c.h`, `core_spi.h`, `core_i3c.h`, `core_tiles.h` when the project uses them. It never includes `core_ble.h`, `core_thread.h`, `core_rng.h`, `core_power.h`, `core_nvm.h`, `core_scope.h` or `core_control.h`: include those yourself.

---

## HAL Layer (`sdk/hal/`)

Design principles:
- Wraps STM32 LL (low-level) drivers — **never** STM32Cube HAL
- Opaque handle structs (`hal_i2c_t`, `hal_spi_t`, etc.) initialised with a config struct
- Single-threaded polling API; some DMA paths in `hal_spi`
- No STM32-specific types in public `.h` files

### Key HAL APIs

**I2C** (`hal_i2c.h`):
```c
hal_status_t hal_i2c_init(hal_i2c_t *h, I2C_TypeDef *instance, const hal_i2c_config_t *cfg);
hal_status_t hal_i2c_write_reg(hal_i2c_t *h, uint8_t addr, uint16_t reg, const uint8_t *data, uint32_t len);
hal_status_t hal_i2c_read_reg(hal_i2c_t *h, uint8_t addr, uint16_t reg, uint8_t *buf, uint32_t len);
hal_status_t hal_i2c_probe(hal_i2c_t *h, uint8_t addr);
```

**SPI** (`hal_spi.h`):
```c
hal_status_t hal_spi_init(hal_spi_t *h, SPI_TypeDef *instance, const hal_spi_config_t *cfg);
void         hal_spi_set_cs(hal_spi_t *h, GPIO_TypeDef *port, uint32_t pin);
hal_status_t hal_spi_write(hal_spi_t *h, const uint8_t *data, uint32_t len);
hal_status_t hal_spi_read(hal_spi_t *h, uint8_t *buf, uint32_t len);
// h->cs_active_low = 0  →  active-high CS
```

**UART** (`hal_uart.h`):
```c
// NOTE: instance is USART_TypeDef* (e.g. USART2), not a bus number.
// pclk_hz: PCLK1_HZ / PCLK2_HZ from core_config.h (core_serial_init() passes
// PCLK1_HZ; coregen leaves the APB dividers at 1).
// hal_uart_init() enables its own peripheral clock internally.
// 8N1 only; TX is polled; RX is an interrupt-driven ring with cfg.rx_interrupt.
hal_status_t hal_uart_init(hal_uart_t *h, USART_TypeDef *instance,
                           uint32_t pclk_hz, const hal_uart_config_t *cfg);
void         hal_uart_tx(hal_uart_t *h, const uint8_t *data, uint32_t len);
void         hal_uart_tx_str(hal_uart_t *h, const char *str);
int          hal_uart_printf(hal_uart_t *h, const char *fmt, ...);
int          hal_uart_rx_ready(hal_uart_t *h);
uint8_t      hal_uart_rx(hal_uart_t *h);         // blocking
int          hal_uart_rx_try(hal_uart_t *h, uint8_t *byte);  // non-blocking
```

**I3C** (`hal_i3c.h`, Core.ST.H5 only; SDR controller, verified 2026-09-27; `core_i3c.h` wraps it):
```c
hal_status_t hal_i3c_init(hal_i3c_t *h, I3C_TypeDef *instance, const hal_i3c_config_t *cfg);
hal_status_t hal_i3c_write(hal_i3c_t *h, uint8_t dyn_addr, const uint8_t *data, uint16_t len);
hal_status_t hal_i3c_read(hal_i3c_t *h, uint8_t dyn_addr, uint8_t *buf, uint16_t len,
                          uint16_t *got);   // got: bytes received (may be NULL)
hal_status_t hal_i3c_write_reg(hal_i3c_t *h, uint8_t dyn_addr, uint16_t reg,
                               const uint8_t *data, uint16_t len);
hal_status_t hal_i3c_read_reg(hal_i3c_t *h, uint8_t dyn_addr, uint16_t reg,
                              uint8_t *buf, uint16_t len);
```

**ADC** (`hal_adc.h` — Tier 1, all four Core families):
```c
// Initialise: enables clock, calibrates, enables ADC
hal_status_t hal_adc_init(hal_adc_t *adc, ADC_TypeDef *instance,
                          uint32_t sysclk_hz, hal_adc_res_t res);

// Add channels before reading (per-channel sampling time)
hal_status_t hal_adc_add_channel(hal_adc_t *adc, uint8_t channel, hal_adc_samp_t samp);

// Oversampling (applies to all channels; can be called after init)
hal_status_t hal_adc_set_oversample(hal_adc_t *adc, hal_adc_oversample_t ratio);

// Single-shot blocking reads
uint16_t hal_adc_read(hal_adc_t *adc, uint8_t channel);        // raw count
uint32_t hal_adc_read_mv(hal_adc_t *adc, uint8_t channel);     // millivolts (VREFINT-calibrated)

// Internal measurements
int32_t  hal_adc_read_temp_decidegc(hal_adc_t *adc);           // die temp x10 (e.g. 253 = 25.3C)
uint32_t hal_adc_read_vdda_mv(hal_adc_t *adc);                 // actual VDD supply

// Read all configured channels in one call
void hal_adc_read_all(hal_adc_t *adc, uint16_t *buf);

// DMA circular buffer (HT + TC callback)
hal_status_t hal_adc_start_dma(hal_adc_t *adc, uint16_t *buf, uint16_t len,
                                void (*callback)(void));
void hal_adc_stop_dma(hal_adc_t *adc);
```

Enums: `HAL_ADC_RES_6/8/10/12BIT` (all families). Sampling: `HAL_ADC_SAMP_FAST/MED/SLOW/VERY_SLOW`. Oversampling: `HAL_ADC_OVERSAMPLE_1X` to `_256X` in powers of two (plus `1024X` on H5).

`hal_adc_read_mv()` uses VREFINT factory calibration to derive true VDDA, so millivolt results are correct even when VDD differs from 3.3 V. VDDA is cached in `adc->vdda_mv` after first measurement.

**Per-family internal channel numbers:**

| Family     | VREFINT ch | TEMP ch | CAL voltage |
|------------|-----------|---------|-------------|
| L0 (L011)  | 17        | 16      | 3.0 V       |
| L4 (L422)  | 0         | 17      | 3.0 V       |
| WBA (WBA55)| 0         | 13      | 3.0 V       |
| H5 (H523)  | 17        | 16      | 3.3 V       |

`hal_adc_start_dma` uses DMA1 CH1 (L0/L4) or GPDMA1 CH0 (WBA/H5) in circular mode with HT+TC interrupts for double-buffered processing.

---

## Tile Driver Framework

### Framework Headers

**`tiles.h`** — include in all tile drivers and user code when `TILES_ENABLED=1`:
- Defines `tile_t` handle: `{ tiles_pal_t* hal, uint8_t id, tile_state_t state, ... }`
- States: `TILE_STATE_NONE -> TILE_STATE_FOUND -> TILE_STATE_READY` (or `TILE_STATE_ERROR`)
- `TILES_CHECK_VERSION(major, minor)` — compile-time SDK version assertion

**`tiles_pal.h`** — platform abstraction handle (`tiles_pal_t`):
- Function pointers for I2C, SPI, QSPI, delay, error callback
- Bus type flags: `TILES_BUS_I2C`, `TILES_BUS_SPI`, `TILES_BUS_QSPI`, `TILES_BUS_I3C` (set together with `TILES_BUS_I2C` on an I3C bus, for the drivers that need an I3C-specific step)

**`sdk/core/core_tiles.h`** — Cores SDK bridge (wires bus handles to `tiles_pal_t`):
```c
// Single function for I2C, SPI and (H5) I3C (C11 _Generic dispatch):
tiles_pal_t *hal = core_tiles_pal(&core_i2c1);   // I2C bus
tiles_pal_t *hal = core_tiles_pal(&core_spi1);   // SPI bus
tiles_pal_t *hal = core_tiles_pal(&core_i3c1);   // I3C bus (Core.ST.H5)
```
On an I3C bus the bridge maps each driver's static I2C address to the tile's dynamic address (SETDASA on first use), sends register access as I3C private transfers, probes presence with GETSTATUS, and re-assigns a dynamic address a tile loses on its own reset (NACK, then SETDASA again and one retry). I2C drivers run unchanged; Sense.I.6P6 (1.4.0) adds one I3C step (slower SDA slew after its soft reset).

### Tile Driver Conventions

Drivers live in `drivers/tile_<family>_<name>.h/c`:

```c
// Minimum viable tile driver
#include "tiles.h"

TILES_CHECK_VERSION(1, 0);

// Find: scan bus for the device, set tile state
uint8_t tile_sense_i_9_find(tiles_pal_t *hal, uint8_t instance);

// Init: configure registers, mark TILE_STATE_READY (cfg NULL = defaults)
void tile_sense_i_9_init(tiles_pal_t *hal, uint8_t instance, tile_t *tile,
                         const sense_i_9_cfg_t *cfg);

// Data access functions (after init)
void tile_sense_i_9_get_raw_accels(tile_t *tile, int16_t accel[3]);
```

- `instance` selects the I2C address variant (0 = primary address, 1 = alternate, etc.)
- For SPI tiles, `instance` is per-CS-line (each CS = one device = one instance)
- Drivers access hardware only through `tiles_pal_t` function pointers — never directly

### Vibe Settings (`@studio control` / `@studio require`)

Studio's Vibe interface lets someone who has never read a datasheet change a tile's
settings, from the tile inspector and from the plain-language story. **The driver
header is the only place those settings are defined.** Nothing is hand-curated in
Studio, and nothing is a second API: a setting is always an argument of a function
that is already `@studio expose`d. Reference driver: `drivers/tile_sense_i_6p6.h`.

```c
/**
 * @brief  Set accelerometer output data rate.
 * @studio expose category=tile name=set_accel_odr section=runtime
 * @studio control odr label="Accel data rate" tier=basic default=SENSE_I_6P6_ODR_100HZ role=sample_rate
 * @studio require expr="value(odr) >= 12.5" when="set_power_mode.accel == SENSE_I_6P6_MODE_LN" message="Below 12.5 Hz the accelerometer only runs in low-power mode. ..."
 */
```

`@studio control <arg> label="…" tier=basic|advanced …`

| Attribute | Meaning |
|---|---|
| `label` | What a person calls it. Unique per tile. |
| `tier` | `basic` = shown by default and always surfaced in the story; `advanced` = behind the inspector's Advanced toggle. |
| `default` | The value in force when the program never sets it: the driver's init value, else the chip's reset value **from the datasheet**. An enum member name or an integer. **Required** for `scope=config`. |
| `scope` | `config` (default): a pure setting, so Studio may write the call itself. `usage`: an argument of something the program *does* (a wait timeout, a detection threshold) and only a setting once the program makes that call. |
| `type=bool` | A 0/1 argument shown as on/off. |
| `allow=A,B,…` | The enum members THIS argument may take, when an enum type is shared between arguments or gives one register value two names. |
| `role=sample_rate` | This setting is the rate at which the part produces data. Studio never lets a program read or stream faster than it. The rate is the selected enum member's `@studio value=` (in Hz), so every offered member needs one, unless `rate=` is given. |
| `rate="<expr>"` | With `role=sample_rate`: the rate in Hz as an expression, for arguments that are not a rate enum. A period: `rate="1000 / period_ms"`. A divider: `rate="1125 / (1 + divider)"`. Required when the argument is numeric. |
| `scale=<n> unit=<u>` | The argument is stored in sub-units: people read and type `value × scale`, in `unit` (`scale=0.1 unit=dB` for a threshold in tenths of a dB). Invertible, so it drives the input as well as the display; numeric arguments only, and not together with `show=`. The `[min..max]` stays in raw units. |
| `when="<expr>"` | The setting only applies while this holds (a filter on a sensor that is switched off, a range on a powered-down axis). Studio greys it out in the inspector, and leaves it and the part that gates it out of the plain-language story. |
| `show="<expr>" unit=Hz` | What the value *means*, computed for the reader (a filter setting shown as its bandwidth in Hz rather than "ODR/16"). |
| `hazard="<reason>" hazard_values=A,B,…` | Values that can hurt a person or the hardware (Drive.P: `hazard="high voltage (±95 V)" hazard_values=DRIVE_P_OUTPUT_HIGH_V`). Members resolve to their register values like `default=`; integers work on numeric arguments. Emitted as `"hazard": {"reason": "…", "values": [0]}`; Studio never writes a hazard value on its own and makes the user confirm one. The two attributes go together, and the default may never be a hazard value: **a driver's init must leave the safe value in force**. |
| `hazard="<reason>" hazard_above=<n>` | The numeric form: every value above `n` is a hazard (Drive.P: `hazard="more than 10 V negative can damage PowerHap actuators" hazard_above=10` on the negative voltage limit). An integer in the argument's raw units, inside `[min..max)` (at max it would mark nothing). Emitted as `"hazard": {"reason": "…", "above": 10}`; Studio treats it like `hazard_values`. Numeric arguments only, never together with `hazard_values`, and the default may equal `n` but not exceed it. |

Numeric settings take their bounds from `@param <arg> [min..max] unit`, which is
required. Enum settings take their options and labels from the enum's member doc
comments; add `@studio value=<number>` to a member's comment to give it a physical
quantity (`/**< 100 Hz @studio value=100 */`).

`@studio require expr="…" [when="…"] message="…"` states a relation between settings.
`when` makes it conditional. `message` is shown to the user verbatim when a change
would break the rule, so write it as advice: say what to change first.

**Expressions are a strict language, not interpreted strings** (`tools/studio_expr.py`).
The generator parses them into a JSON AST, resolves every name, and fails the build on
anything it cannot resolve. Studio only ever evaluates the AST.

- Operands: numbers, enum member names, `arg` (an argument of this function),
  `function.arg` (another exposed function on this tile).
- A bare reference is the raw register value; `value(ref)` is the selected member's
  `@studio value=` quantity.
- Operators: `+ - * /`, `< <= > >= == !=`, `&& || !`, `a ? b : c`, parentheses,
  `min(...)`, `max(...)`.

The generator refuses to build (exit 1, `error: vibe settings: …`) when: a name or
member does not resolve, a `scope=config` control has no default, a numeric control
has no `[min..max]`, a default is not an offered member, two offered members share a
register value, two settings share a label, or a hazard is incomplete (`hazard` without
`hazard_values` / `hazard_above`, or the reverse), gives both forms, names a member the
argument doesn't offer, puts `hazard_above` on an enum or bool, outside the argument's
range or under its default, or includes the default (`hazard_values`). Treat these as compile errors.

Read the datasheet for every default and every rule (`~/Documents/local/tile references/<Stem>/`).
The 6P6 sweep found the header's own filter-bandwidth comments were wrong
(`max(400 Hz, ODR)/N`, not `ODR/N`).

The same annotations feed three places, all generated: `manifests/tile_<driver>.json`
(Studio), `manifests/tile-docs/<driver>.json` (`vibe_settings` + `vibe_rules`, the
"Vibe Settings" table on the docs site), and Studio's assistant briefing.

### Using Tile Drivers in User Code

Generated `core_init.c` initialises clocks, pads, and bus peripherals. User code includes `core_tiles.h` for the bridge and calls `core_tiles_pal()` to get a `tiles_pal_t*`:

```c
#include "core.h"           // Generated: clocks, pads, bus handles
#include "core_tiles.h"     // core_tiles_pal() — I2C and SPI
#include "tile_sense_i_9.h"

int main(void) {
    core_init();

    tile_t imu;
    tiles_pal_t *hal = core_tiles_pal(&core_i2c1);
    tile_sense_i_9_init(hal, 0, &imu, NULL);

    while (1) {
        int16_t accel[3];
        tile_sense_i_9_get_raw_accels(&imu, accel);
    }
}
```

---

## Design Rules

1. **No CubeIDE.** Never generate or use STM32CubeMX output. Write clean LL-based init from scratch.
2. **No STM32Cube HAL.** Use only `sdk/ll/` and `sdk/hal/`. The LL layer wraps CMSIS register access.
3. **Platform-agnostic tile drivers.** Drivers must compile on Arduino/ESP-IDF/Zephyr. No STM32 types in `tile_*.h`.
4. **config.json is the source of truth.** Never hand-edit generated files inside `coregen:begin/coregen:end` markers.
5. **CS lines are per-tile, not per-bus.** Each tile on an SPI bus gets its own GPIO CS line.
6. **`definitions/` is canonical.** Tile JSON lives there (synced from the product DB). Do not duplicate. It holds public tiles only (production, beta, obsolete); the rest live in private overlay repos, and a non-public Core builds with `make TILES_OVERLAY=/abs/path/to/tiles-internal` (space-separated for several; the Makefile and coregen search public `definitions/` first). The same goes for drivers: `drivers/` holds public tiles' drivers only. A non-public tile's driver, twin and manifests live in its private repo (`drivers/`, `twins/src/sims/`, `manifests/`), which declares its drivers in `drivers/drivers.json` (coregen merges those over `TILE_DRIVER_MAP` when the repo is in `TILES_OVERLAY`), and whose manifests are generated with `gen_studio_manifest.py --overlay <repo>` / `gen_tile_docs.py --overlay <repo>`.
7. **`sdk/status/` is the source of truth for SDK implementation status.** Update `features.json` when adding a feature row, and the relevant `core-*.json` when implementation status changes.

---

## Common Tasks

### Add a new tile driver

#### Phase 1 — Research

- [ ] Read IC datasheets: register map, I2C/SPI protocol, power-on defaults, device ID register
- [ ] Check `definitions/` for the tile JSON (already exists from the DB?)
- [ ] Check `TILE_DRIVER_MAP` in `tools/coregen/coregen.py` (entry exists?)
- [ ] Choose a reference driver to follow:
  - **Sensor (I2C, simple):** `tile_sense_mic.h/c` — config struct, calibration, data reads
  - **Sensor (I2C+SPI):** `tile_sense_i_6p6.h/c` — dual-bus dispatch, interrupt callbacks
  - **Actuator:** `tile_drive_p.h/c` — modes, FIFO, status monitoring
  - **Audio/multi-IC:** `tile_drive_a_2.h/c` — DAC+amp, safe startup sequence

#### Phase 2 — Driver implementation

Create `drivers/tile_<family>_<name>.h` and `.c`. All code must be platform-agnostic — no STM32 types, no direct register access. All bus I/O goes through `tile->hal` function pointers.

**Header (.h) structure:**

```
File-level Doxygen (brief, specs, quick-start @code example, datasheet links)
Include guard + #include "tiles.h"
Version macros: TILE_<FAMILY>_<NAME>_VERSION_{MAJOR,MINOR,PATCH}
TILES_CHECK_VERSION(1, 0)
Instance mapping table (Doxygen comment showing instance → address)
IC address defines (#define <IC>_I2C_ADDR_DEFAULT ...)
Register map defines (#define <IC>_REG_... grouped by function)
Enums (gain, mode, waveform, etc. — values map to hardware register fields)
Config structs (optional init config, AGC config, etc.)
Public API declarations with full Doxygen (@brief, @param, @return, @note)
```

**Implementation (.c) structure:**
```
id_table[] — maps instance index to I2C address (or CS index for SPI)
resolve_id(instance) — bounds-checked lookup, returns 0 for invalid
Per-instance state struct (static, private — cached config, addresses)
state_for(tile_t *) — lookup helper matching tile->id to state slot
Bus helpers — bus-aware read/write:
  For I2C+SPI: check tile->hal->buses & TILES_BUS_SPI to dispatch
  For amp/secondary ICs: use address from state, not tile->id
Lifecycle: find(), init(), sleep(), wake(), reset()
Data/control functions
```

**Init sequence pattern:**

1. Zero tile struct, set `tile->hal` and `tile->id` (resolve from instance)
2. Probe device (`i2c_is_ready` or SPI test read)
3. Read device ID register, verify expected value
4. Configure device (power up outputs, set defaults)
5. **For tiles with amplifiers/power stages:** settle outputs at safe level (e.g., mid-scale) before enabling the power stage. Put amp in shutdown -> configure -> wake. This prevents AGC gain runaway from DC offset transients.
6. Cache configuration in per-instance state
7. Set `tile->state = TILE_STATE_READY` (or `TILE_STATE_ERROR` + `TILE_ON_ERROR()`)

**Do NOT software-reset the device** unless necessary — resets can wipe NVM-stored analog configuration that the tile hardware depends on.

### Add a new HAL peripheral

1. Create `sdk/hal/hal_<name>.h` and `sdk/hal/hal_<name>.c`
2. Follow the opaque-handle + config-struct pattern from `hal_i2c.h`
3. Add to `SOURCES` in the Makefile if always needed, or conditionally

### Add a new Core (MCU variant)

1. Add entry to `MCU_DB` in `tools/coregen/ports/stm32.py` (another vendor: its back end's part table)
2. Add linker script + startup to `sdk/device/`
3. Add `SPI_CLK_MAP` (and I2C/USART/timer map) entries in `ports/stm32.py` for the new MCU's APB assignments
4. Add the tile JSON to `definitions/`
5. Add `cores/<stem>/core.mk` (copy a sibling's; contract in its header:
   `LDSCRIPT_ROMDFU`, `CORE_STATUS` (its status file), and `LDSCRIPT_APP`,
   `SERIAL_UPDATE_DEV_ID`, `HAS_BLE_ST` / `HAS_THREAD_ST` where they apply).
   A non-public Core keeps it, like its definition, in its private repo
   (found through `TILES_OVERLAY`).
6. Add a `sdk/status/core-<x>.json` with the new Core's feature statuses (a
   non-public Core: in its private repo's `sdk/status/`; check it with
   `check_status_consistency.py --overlay <repo>`). Its `CORE_HAS_*` come
   from it (`core_caps.h`); a Core on the same MCU as another may name that
   Core's file (Core.ST.L4.2 uses core-u.json, Core.ST.L4's)
7. A new MCU part: add its `CORE_HAS_DWT` / `CORE_HAS_SMALL_RAM` to `sdk/port/stm32/core/port_caps.h`

### SDK implementation status

Status files live in `sdk/status/`. `features.json` is the canonical feature manifest; `core-*.json` files hold per-subfamily statuses.

**Status values:**
- `"verified"` — hardware-tested and confirmed working
- `"compile"` — builds cleanly, not yet hardware-validated
- `"partial"` — partially working; a `note` field explains the limitation
- `"wip"` — actively in development
- `"none"` — not yet implemented. Every Core file lists every feature id with one of these values; `tools/check_status_consistency.py` fails on a missing id or a blank `""`
- `"na"` — not applicable for this Core (hide from display)

**`features.json` entry format:**
```json
{ "id": "uart.polling", "layer": "LL", "name": "TX / RX (polling)" }
{ "id": "system.tick",  "layer": "LL", "name": "SysTick", "desc": "Tooltip shown in the web table." }
```
Layer values: `"LL"`, `"HAL"`, `"TAL"`, `"Core"` — implies all layers below are also available.

Optional, for the compiler (coregen's `core_caps.h`, see Core Layer):
`"cap": "CORE_HAS_DAC"` (the capability macro the feature backs: 1 where it
is verified / compile / partial) and `"functions": ["core_dac_*"]` (the
core_ functions that need it: a call on a Core where the feature is na /
none / wip is a compile-time error). The site ignores both.
`tools/check_status_consistency.py` checks them, and with `--overlay <repo>`
a private repo's `sdk/status/*.json` too.

**`core-*.json` entry format:**
```json
{
  "id": "Core.ST.W5",
  "mcu": "STM32WBA55",
  "freq": "100 MHz",
  "arch": "M33",
  "bootloaders": ["uart", "i2c", "spi"],
  "features": {
    "uart.polling": "verified",
    "adc.mv": { "status": "partial", "note": "VREFINT bypassed on WBA55; hardcoded 3300 mV" },
    "conn.usb_cdc": "na"
  }
}
```

### Debug a coregen issue

```bash
make generate TILE=Core.ST.W5 PROJECT_DIR=/path/to/my-project V=1
# Check /path/to/my-project/coregen/ for generated files
# coregen prints validation errors to stderr
```
