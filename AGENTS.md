# AGENTS.md — instructions for AI sessions in this repository

> **Made with AI.** This project is built with AI coding agents and human direction/test on the
> phone. AI writes most of the code, documentation and commits. A person reviews and runs the
> phone tests. Say in every commit and PR what you verified and what you did not. Never present
> a guess as a fact.

Read this file first, then the `zephyr` section of `README.md`, `CONTRIBUTING.md` and
`Documentation/porting.md` (the device-package format and the build).

## What this repository is

This is the **kernel fork for the Xiaomi Redmi Note 17 4G (`zephyr` / `p19a`)** port of HakiOS:
XNU + Darwin user space, SoC SM6225 "khaje", Adreno 610 v2, WCN3950. It is a fork of
[`oosexgang/hxnu-mainline-kernel`](https://github.com/oosexgang/hxnu-mainline-kernel), with the
port work on branch **`zephyr`** (the default branch of this fork).

- Base of `zephyr`: upstream `common` at `af2c2899` (old layout: `arch/arm64/boot/`, `tools/`,
  `kernel/overlay`, `kernel/patches`).
- Upstream `common` was later rewritten (`hxnu-12377.121.6`, new layout) with **no merge base**
  with `zephyr`. Do not merge or force-push `common` into `zephyr`. Port the work to the new
  layout as a separate project later.
- Related repositories:
  - Device package: [`uzbforce/hakios-device-zephyr`](https://github.com/uzbforce/hakios-device-zephyr)
  - Workspace (status, plan, inventory, test matrix, capture tools):
    [`uzbforce/hakios-zephyr`](https://github.com/uzbforce/hakios-zephyr)

## Hard rules

1. **Phone safety.** Only RAM boots: `fastboot boot`, `./bench run`,
   `tools/opencore.sh boot/run`. Never `fastboot flash`, `erase`, `-w`, `set_active`, format, or
   `ufs_write=1`, or the OpenCore `save` profile unless the user asks for that exact storage
   change. A hung phone comes back with Power held ~15 s.
2. **No leaking.** Never commit or publish Apple files (IPSW content, `DeviceTree*.bin`,
   `identity.bin`, `ios27/`), vendor firmware, device-tree dumps, `firmware-extract/`, serial
   numbers, MAC addresses, IMEI, `fastboot getvar` output, phone logs or home-directory paths.
   `tools/check-publishable.sh` checks for some of these; keep the rule yourself. Device-specific
   values belong in the device package, not in driver code.
3. **Evidence.** "Compiles", "passes the host tests", "runs in QEMU" and "seen on the phone" are
   four different statements. Say which one applies. Never claim a phone result without a log.
4. **Keep the diff focused.** Do not "fix" stale upstream lint/docs/tests unless the task needs
   it. Do not merge the rewritten upstream `common`.
5. **Where changes go.**
   - Loader: `arch/arm64/boot/src/`, `arch/arm64/boot/dts/_template/`, `tools/boards.py`,
     `tools/devicetree.py`, tests in `workbench/boards_test.py`.
   - Kernel changes HakiOS adds: `kernel/overlay/`. Changes to Apple's files: `kernel/patches/`
     (never edit a patch by hand; `kernel/verify.sh` rejects a hand-edited patch).
   - Device data: the device package repo, then `tools/device.py add --from …`.
   - The assembled tree (`../xnu-12377-hakios` locally) holds Apple's files and is never pushed.
     Export changes from it with `kernel/export.sh`; keep the assembled tree clean after export.
6. **Phone boot path (zephyr, verified 2026-12-31).** RAM-only `fastboot boot`; normal boot args:
   `-v cpus=1 console_screen=1 console_scale=2 launchd_unsecure_cache=1 thermal=0 bootcpu=4 otg=3`.
   Test-only args (never in the normal image): `otg_debug=1`, `otg_poll_us=N`,
   `loader_return_after=N return_fast=1`; USB device mode test boot replaces `otg=3` with
   `usb=2` (`usb=1` probe only; `usb=` and `otg=` together start neither mode). Host helper:
   workspace `workbench/usbdebug.sh`. Reboot from the XNU shell:
   `sysctl kern.hakios.restart_phone=1`. Loader log: last 8 MB of the `rawdump` partition
   (`LOG_PARTITION "rawdump"`, `LOG_PARTITION_OFFSET 0x12400000` in
   `arch/arm64/boot/src/conventions.h`).

## Build and test without the phone

```sh
# Loader (host clang/lld; no Darwin toolchain needed)
make loader

# Kernel (needs theos cctools + iPhoneOS 16.5 SDK + assembled tree; see Documentation/building.md)
XNU_CPU_FLAGS="-march=armv8-a -mtune=cortex-a73 -DHAKIOS_ARM_V80=1" kernel/build.sh -j8
```

Host checks that pass at this base:

| Check | Command |
| --- | --- |
| Board files and generated tables | `make boards-check`, `make kconfig-check` |
| Loader build | `make loader` |
| Loader boot in QEMU under UEFI | `workbench/loader_boot_test.sh arch/arm64/boot/loader.efi` |
| Board/core layout tests | `python3 workbench/boards_test.py` |
| Porting guide test | `workbench/porting_test.sh` |
| No forbidden files | `tools/check-publishable.sh` |
| Kernel patches/overlay match export | `kernel/verify.sh` |

Known upstream failures at this base (not caused by the `zephyr` work): `make check` fails at
`lint` (`tools/components.py check`: files removed upstream are still pinned), `docs-check`
(`Documentation/boot-args.md`), and a few stale tests in `make test` (`tools_test.py`,
`maintainers_test.py`, `mkimage26`, `bootargs_test.py`). Do not chase them unless the task needs
it.

## Save every successful update

After a change builds and passes its checks:

- **If your GitHub account owns this repository** (has push access): commit the change and push
  it to `zephyr` (or to the branch you work on).
- **If your account does not own this repository** (you work from a fork): commit the change on
  a branch in your fork, push that branch, and open a pull request to
  `uzbforce/hxnu-mainline-kernel`, branch **`zephyr`**.

Also:

- Never push to another person's branch or to an upstream you do not own.
- One topic per commit. The subject starts with what it touches (`drivers/board/usb:`), the body
  says why and how it was verified. End AI-written commits with the AI co-author footer.
- Never commit Apple files, vendor firmware, device dumps, build output, logs or secrets.
- If you edited the assembled tree, run `kernel/export.sh` and `kernel/verify.sh` before you
  commit.
- After a meaningful result, update the workspace `docs/PORTING_STATUS.md` with date, command,
  log and outcome.

## State of the `zephyr` port (2026-12-31)

Done and verified on the phone:

- Loader core layout for khaje (`cores-per-cluster = <4>`), `bootcpu=4` starts the kernel on the
  first Cortex-A73 (MPIDR `0x100`); 16K pages work on the A73; A53s stay parked.
- ARMv8.0 kernel build (`-DHAKIOS_ARM_V80=1` gates `__ARM_AMP__` and `__ARM_PAN_AVAILABLE__` in
  `arch/arm64/include/pexpert/BCM2837.h`; no `+pan` in `MakeInc.def`).
- GICv3 fix: `GICD_CTLR` bits 0+1+4 (`EnableGrp1NS`, `EnableGrp1`, `ARE_NS`); virtual timer INTID
  19 from the loader property `virtual-timer-intid`.
- Loader cache clean/invalidate between the A53 loader core and A73 kernel core; loader log in
  `rawdump`; ramoops pstore log; auto-return with the full kernel log; PAN/UAO guards in the
  return stubs.
- XNU reaches the OpenCore menu, mounts `md0`, runs `/sbin/launchd`, `startup.sh`, reaches the
  shell prompt `#`.
- USB OTG host + SC6601 boost/TCPC (`otg=3`): boot-protocol USB keyboard types at the shell,
  USB mouse works. Files: `drivers/board/usb_host_zephyr.c` and `drivers/board/usb_lp_*.c/h`
  (libpayload xHCI/USB stack, BSD-3; globals prefixed `lp_`).
- USB device mode + console debugging (`usb=2` test boot): DWC3 CDC-ECM `ue0` at 192.168.7.2/24,
  live kernel console over UDP to 192.168.7.1:5140, raw console shell on TCP 192.168.7.2:2323.
  Files: `drivers/board/usb_device_zephyr.c` (adapted from `ios-sapphire`'s `sweet_usb.c`),
  `arch/arm64/kernel/loader_return.c`, `kernel/patches/0001-build.patch`. Host helper:
  workspace `workbench/usbdebug.sh`. This is an ADB-like console channel, not the ADB protocol.

Next big item: the remaining bring-up drivers in the workspace plan (display/backlight, touch,
buttons, thermal/cpufreq, storage, GPU, radio, audio, camera, sensors, modem). A real ADB
protocol/`adbd` transport is open (G13). Other open issues: LSE/LDAPR emulation for later Darwin
user binaries (G2), A610v2 pre-GMU GPU driver (G6), WCN3950 radio (G9), Darwin user-space images
(G10).

## Work style

- Batch tool calls; write docs as you learn; keep the workspace status file current.
- Edits in existing files before new files. Replies short, simple English (ASD-STE100), in the
  user's language.
- When the phone is not available, continue host-side work (loader tests, QEMU, board tools,
  docs).
