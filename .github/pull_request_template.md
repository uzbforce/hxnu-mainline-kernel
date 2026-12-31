## What changes

<!-- What the change does and why. Name the paths. -->

## Built with AI?

- [ ] Yes, AI helped write this change. What it wrote and how it was checked:
- [ ] No

## How it was verified

<!-- Tick what applies, and say what was NOT checked. "Compiles", "passes the host tests",
     "runs in QEMU" and "seen working on the phone" are different statements. -->

- [ ] `make boards-check kconfig-check` passes
- [ ] `make loader` passes
- [ ] `python3 workbench/boards_test.py` passes
- [ ] `workbench/porting_test.sh` passes
- [ ] `workbench/loader_boot_test.sh arch/arm64/boot/loader.efi` passes
- [ ] `kernel/verify.sh` passes (if `kernel/` changed; export from the assembled tree, do not edit patches by hand)
- [ ] `tools/check-publishable.sh` passes
- [ ] Kernel built with `kernel/build.sh` and the ARMv8.0 flags for zephyr
- [ ] Booted on a phone: which board, which boot arguments, what the log showed

## Checklist

- [ ] Target branch is `zephyr` on `uzbforce/hxnu-mainline-kernel` (not upstream `common`)
- [ ] No Apple files, vendor firmware, device trees, built output, serials, MAC/IMEI or phone logs
- [ ] Device-specific values are in the device package (`uzbforce/hakios-device-zephyr`), not in driver code
- [ ] Generated files are current (`make docs`, `kernel/export.sh`)
- [ ] A new driver is off by default, checks its feature, and has a read-only first level
- [ ] One topic per commit; the message says what was verified and what was not
