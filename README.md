# HakiOS kernel — `zephyr` fork (Redmi Note 17 4G)

> **Made with AI.** This project is built with AI coding agents, with human direction and testing
> on the phone. AI writes most of the code, documentation and commits. A person reviews the work
> and runs the phone tests. Do not trust a claim until a build, a test or a phone log shows it.

This is a fork of [`oosexgang/hxnu-mainline-kernel`](https://github.com/oosexgang/hxnu-mainline-kernel)
for the **Xiaomi Redmi Note 17 4G (`zephyr` / `p19a`)** port of HakiOS: XNU 12377.121.6 + Darwin
user space on SoC **SM6225 "khaje"**, Adreno 610 v2, WCN3950. The port work is on branch
**`zephyr`** (the default branch of this fork), based on upstream `common` at `af2c2899`.

## What this fork is

- **Branch `zephyr`** is the port: loader and kernel changes, OpenCore/OpenDuet boot flow, USB
  host driver. It is based on the older upstream layout (`arch/arm64/boot/`, `tools/`,
  `kernel/overlay`, `kernel/patches`).
- Upstream later rewrote `common` (`hxnu-12377.121.6`, new layout) with **no merge base** with
  `zephyr`. Do not merge upstream `common` into `zephyr`; porting the work to the new layout is a
  later, separate project. `common` in this fork is only a mirror of upstream.
- **Related repositories:**
  - Device package: [`uzbforce/hakios-device-zephyr`](https://github.com/uzbforce/hakios-device-zephyr)
  - Workspace (status, plan, hardware inventory, test matrix, capture tools):
    [`uzbforce/hakios-zephyr`](https://github.com/uzbforce/hakios-zephyr)

## What works on the phone (2026-12-31)

RAM-only boots with `fastboot boot` (nothing is written to storage). Boot args:
`-v cpus=1 console_screen=1 console_scale=2 launchd_unsecure_cache=1 thermal=0 bootcpu=4 otg=3`.

- The loader starts the kernel on the first Cortex-A73 (core 4, MPIDR `0x100`) with 16K pages.
  The loader and kernel run on different cores; cache coherency is handled explicitly.
- The kernel reaches XNU, loads `/sbin/launchd`, shows the OpenCore boot menu, runs `startup.sh`
  and reaches the console shell prompt `#`.
- GICv3 timer works: virtual timer INTID 19 from the loader's `virtual-timer-intid` property.
- Loader log goes to the last 8 MB of `rawdump` and to ramoops; auto-return to Android saves the
  full kernel log. Reboot from the shell: `sysctl kern.hakios.restart_phone=1`.
- USB OTG host works (`otg=3`): boot-protocol USB keyboard types at the console shell, USB
  mouse works. SC6601/NU6601 boost and TCPC come up, VBUS ~5006 mV.
- USB device mode works (`usb=2` test boot; replace `otg=3`, never both): DWC3 CDC-ECM `ue0`
  at 192.168.7.2/24, live kernel console over UDP to 192.168.7.1:5140, raw console shell on TCP
  192.168.7.2:2323. Host helper: workspace `workbench/usbdebug.sh`. This is an ADB-like console
  channel, not the Android ADB protocol.
- Live device package (2026-12-31): active panel `p19a_38_0e_0a_mp` (1080x2396@120), FocalTech
  FT3683G touch on SPI SE2 (identified; driver not yet adapted), Adreno 610 v2, 4 GB RAM.
- `cpufreq-epss` and `buttons-pmic` work with `cpufreq=1 buttons=1` (group 0 row 4 -> 6 at
  1900 MHz, loop 34 -> 49; PMIC arbiter 0x50010000 reads the PM6125 keys).
- DCS backlight works with `backlight=1` (DSI 0x5e94000 version 2.4, on, video) and `backlight=2`
  (brightness sent, restored to 265 at run end). SM6225 has no MDSS GDSC; `backlight.c` skips that
  check when `dispcc-mdss-gdscr` is 0.
- All four Cortex-A73 cores run with `cpus=4` (test boot; MPIDR `0x100`–`0x103`). The loader lists
  the boot core's cluster first (kernel `dad39370`), so `cpus=4` does not take an A53 core; the
  normal image still uses `cpus=1`.

Not done yet: real ADB protocol / `adbd`, touch driver, thermal limits, storage, GPU (Adreno 610
v2, pre-GMU), radio (WCN3950), audio, camera, sensors, modem, and user-space LSE/LDAPR emulation
for later Darwin binaries. The full gap register is in the workspace `docs/PORTING_STATUS.md`.

## What is in branch `zephyr`

| Area | Files | What changed |
| --- | --- | --- |
| Loader core layout | `arch/arm64/boot/src/{run.c,platform.h}`, `arch/arm64/boot/dts/_template/`, `tools/{boards.py,devicetree.py}`, `workbench/boards_test.py` | optional `cores-per-cluster = <N>`; khaje MPIDR numbering; `small-cores` by core index; same-cluster cores listed first for `cpus=4`; `virtual-timer-intid` property |
| Loader logs and return | `arch/arm64/boot/src/{conventions.h,logstore.c,othercore.c,othercore_start.c,return.c}`, `arch/arm64/kernel/loader_return.c` | log offset in `rawdump`, ramoops pstore output, cache clean/invalidate between cores, PAN/UAO guards for ARMv8.0, `restart_phone` sysctl |
| ARMv8.0 kernel | `arch/arm64/include/pexpert/BCM2837.h`, `kernel/patches/0001-build.patch` | `HAKIOS_ARM_V80` gates `__ARM_AMP__` and `__ARM_PAN_AVAILABLE__`; no `+pan` flag; build with `XNU_CPU_FLAGS="-march=armv8-a -mtune=cortex-a73 -DHAKIOS_ARM_V80=1"` |
| GICv3 timer | `arch/arm64/kernel/gic_v3_irq.c`, `kernel/patches/0002-platform-arm64.patch`, `kernel/patches/0004-mach.patch` | `GICD_CTLR` bits 0+1+4 for the non-secure view; virtual timer INTID from `/arm-io/gic` |
| USB OTG host | `drivers/board/usb_host_zephyr.c`, `drivers/board/usb_lp_*.c/h` (14 files), `drivers/board/drivers.c` | DWC3 host mode, NU6601 boost/TCPC, libpayload xHCI/USB stack (BSD-3), HID boot keyboard/mouse to `cons_cinput()`, boot arg `otg=` |
| USB device mode | `drivers/board/usb_device_zephyr.c`, `drivers/board/drivers.c`, `drivers/board/usb_host_zephyr.c`, `kernel/patches/0001-build.patch`, `arch/arm64/kernel/loader_return.c` | DWC3 CDC-ECM gadget (adapted from `ios-sapphire`'s `sweet_usb.c` patches), `ue0` 192.168.7.2/24, UDP console log on 5140, raw TCP console shell on 2323, boot arg `usb=`; host conflict skips both USB modes; not the ADB protocol |
| DCS backlight (no GDSC) | `drivers/board/backlight.c` | Skip the MDSS GDSC power-on check when `dispcc-mdss-gdscr` is 0 (SM6225/khaje has no MDSS GDSC); test boot `backlight=1/2` reached DSI and sent brightness |

## USB debugging (test boot)

For the test image, replace `otg=3` with `usb=2` (never set both; both nonzero starts neither
USB mode). The phone enumerates as CDC-ECM `ue0` at 192.168.7.2/24; the host side is
192.168.7.1/24. Use the workspace helper:

```sh
sudo workbench/usbdebug.sh net          # wait for USB Ethernet and set 192.168.7.1/24
workbench/usbdebug.sh log logs/usb.log  # live console over UDP 5140
workbench/usbdebug.sh shell             # raw console shell over TCP 2323
```

Allow the host firewall on the USB interface first and remove the rule after the test.
`usb=1` only probes the controller; `usblog=0` / `usbshell=0` disable the two channels;
`usb_debug=1` adds per-event logs. This is console-level debugging, not the ADB protocol.

## Build and test

Host checks (no phone, no Darwin toolchain except the kernel build):

```sh
make boards-check kconfig-check      # board files and generated tables
make loader                          # arch/arm64/boot/loader.efi
python3 workbench/boards_test.py     # loader/board/core layout tests
workbench/porting_test.sh            # porting guide walk-through
workbench/loader_boot_test.sh arch/arm64/boot/loader.efi   # loader under UEFI in QEMU
tools/check-publishable.sh           # no Apple/vendor/built files
kernel/verify.sh                     # patches and overlay export back unchanged
```

Kernel build (needs theos cctools, iPhoneOS 16.5 SDK and an assembled XNU tree; see
[Documentation/building.md](Documentation/building.md) and the workspace `workbench/env.sh`):

```sh
XNU_CPU_FLAGS="-march=armv8-a -mtune=cortex-a73 -DHAKIOS_ARM_V80=1" kernel/build.sh -j8
```

At this base, `make check` as a whole fails on upstream drift (`lint` pins files removed
upstream, `docs-check`, and a few stale tests). The checks above are the ones that pass and
matter for the `zephyr` branch; see `AGENTS.md` for the full list.

## Contributing

1. Fork this repository and create a branch from `zephyr`.
2. Make the smallest change, then run the checks above.
3. Commit (one topic; AI-written commits end with the AI co-author footer) and open a pull
   request to `uzbforce/hxnu-mainline-kernel`, base branch **`zephyr`**.

If your account owns the repository (has push access), commit and push directly to `zephyr`.
See `CONTRIBUTING.md` and `AGENTS.md` for the rules, including what must never be committed
(no Apple files, vendor firmware, device-tree dumps, serials or logs). AI help is welcome;
say in the PR what AI wrote and how you checked it.

## Licence

Our work is MIT (`LICENSES/preferred/MIT`); what extends Apple's kernel and what came from
HakiOS is APSL-2.0 (`LICENSES/other/APSL-2.0`); the ported libpayload USB files keep their
BSD-3 licence. `drivers/board/usb_device_zephyr.c` adapts the CDC-ECM gadget from
`Angelpro09xd/ios-sapphire`'s HakiOS patch series (`sweet_usb.c`) under APSL-2.0. The full list
is in [NOTICE.md](NOTICE.md). The text below is the upstream README for the base.

---

# HakiOS kernel (upstream base)

Apple's XNU kernel (`xnu-12377.121.6`, Darwin 26 and 27) made to boot on Qualcomm phones and in QEMU.
On top of Apple's release there is a loader, drivers, and replacements for Apple's closed parts.

No Apple files are in this repository: no firmware, no IPSW, no system images, no screenshots. You make them on
your own machine from files you have.

Documentation in Simplified Chinese: [中文](Documentation/README.md#中文).

## Status

| What | State |
| --- | --- |
| Darwin 27.2 (24B119) | Home screen on a Snapdragon 780G phone, booted from RAM, drawn in software (`gpu=0`). Lock screen in QEMU. |
| Darwin 26.6.2 (23G90) | Home screen on the same phone, first on 31 October 2026. |
| Written, not yet seen on a phone | Bluetooth (`bt=2`), the kernel's own UFS driver (`phone_perf`), one image for a phone. Covered by the host tests and, where possible, by QEMU. |
| Not working | What Darwin draws with the GPU (app icons, Liquid Glass) while the GPU is off. |

"Seen on a phone", "runs in QEMU" and "passes the host tests" are three different things here.

More: [booting Darwin](Documentation/darwin26-boot.md), [drivers](Documentation/drivers.md),
[images](Documentation/images.md), [Metal and glass](Documentation/metal-glass.md).

## Build

Unified product workflow (`envsetup.sh` / `out/target/product/<codename>/`):

    source ./envsetup.sh
    lunch hakios_redwood-userdebug
    mka bootimage        # OpenCore EFI + OpenDuet boot.img
    mka package          # out/target/product/redwood/ bundle (manifest, SHA256SUMS, zip)

Or directly step by step:

1. Kernel: `kernel/build.sh` (or `make kernel-check`, with LLVM's tools).
2. Loader & OpenCore/OpenDuet: `arch/arm64/boot/build.sh`, then `tools/opencore.sh` (or `make package DEVICE=redwood`).
3. Darwin's images: `darwin/userland/inj26.sh`, then `darwin/userland/root26-darwin.sh`.

What each step needs: [Documentation/building.md](Documentation/building.md).

## Run

In QEMU:

    make qemu

On a phone:

    ./bench enter
    ./bench ramdisk IMAGE
    BENCH_DEFCONFIG=NAME ./bench run

On a phone's first day NAME goes `phone_first`, `phone_look`, `phone_metal`, `phone_ufs_check`, `phone_perf`.
`tools/defconfig.py --list` names all the defconfigs. The runs in order and what each must say:
[Documentation/phone-test.ru.md](Documentation/phone-test.ru.md).

A new phone: [Documentation/porting.md](Documentation/porting.md), and on one page
[Documentation/porting-checklist.md](Documentation/porting-checklist.md). The Redwood (POCO X5 Pro) files are kept in the
separate `poco-x5-pro-device` and `poco-x5-pro-uefi` repositories; this kernel is not tied to one phone.

## Layout

| Directory | What |
| --- | --- |
| `boot/opencore/` | **HakiOS OpenCore** & **OpenDuet** UEFI boot kit (portable Snapdragon ADB dumper, `EFI/` builder, `boot.img` packager) |
| `device/` | Declarative device and SoC product manifests (`device/common/`, `device/qcom/`, `device/xiaomi/redwood/`) |
| `arch/arm64/` | The loader, the UEFI port, the boards (`boot/dts/`), the defconfigs (`configs/`) |
| `drivers/` | The drivers (`board/`) and the IOKit replacements (`iokit/`) |
| `fs/` | APFS, read and written, and the file system in memory |
| `crypto/`, `security/` | The kernel's cryptography provider and the AMFI replacement |
| `init/`, `lib/` | The first programs Darwin runs and their small C library |
| `graphics/arcturus/` | **Arcturus Engine** GPU driver, PM4/GMEM scheduler, AIR→NIR→IR3 compiler, runtime plug-in & Rust helper |
| `components/` | Parts of Darwin: Apple ID, the keystore, camera, sound, brightness, wallpaper, status bar, tweaks |
| `kernel/` | Apple's release, the patches to it, and the tools that build the kernel |
| `darwin/` | Darwin 26/27 user space: the image and library builders |
| `tools/`, `workbench/`, `scripts/` | The tools, the tests that need no phone, and what you run by hand |
| `samples/` | Starting points to copy: a phone's own repository, a defconfig |

The whole map: [Documentation/layout.md](Documentation/layout.md). Who keeps what: `MAINTAINERS`.

## Contributing

* Change the file where it is kept (`drivers/board/thermal.c`), not a copy in an assembled tree.
* `make check` must pass; for a kernel change also `kernel/verify.sh` and `kernel/syntax-check.sh`.
* One topic a commit. The subject starts with what it touches (`drivers/board/thermal:`), the body says why.
* Nothing of Apple's, of a phone maker's or of a vendor's is committed: `tools/check-publishable.sh` looks.

More: [CONTRIBUTING.md](CONTRIBUTING.md).

## Developers

* @oodze
* @netusd
* @chainarb
* @wryzzew
* @hxfuxyyXD
* 🇨🇳 @hualuo520, Rhaenja Hun｜杭润嘉, Developer / Sponsor

## Licence

Our work is MIT (`LICENSES/preferred/MIT`). What extends Apple's kernel and what came from HakiOS is APSL 2.0
(`LICENSES/other/APSL-2.0`). The list: [NOTICE.md](NOTICE.md).
