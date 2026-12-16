#!/usr/bin/env python3
#
# Copyright (c) 2026 Renesas Electronics Corporation
#
# SPDX-License-Identifier: Apache-2.0

"""Create the initial flash image of the Renesas RA dual bank sample.

The MCU starts in code flash linear mode and the dual bank mode is enabled by the DUALSEL
option-setting that is part of the MCUboot image. The whole initial content must therefore be
programmed while the MCU is still in linear mode (see R11AN0570, section 7.2), where the upper
bank starts at half of the code flash size. The script merges:

* the MCUboot image with the option-settings (lower bank),
* the signed application image (slot0_partition of the lower bank),
* a copy of the MCUboot image (without the option-settings) at the start of the upper bank.

After programming the file and resetting the MCU, the code flash is in dual bank mode and the
upper bank is visible in the upper address window (0x00200000, 0x02200000 on RA8).
"""

import argparse
import sys
from pathlib import Path

from intelhex import IntelHex

# base: start of the code flash, bank_size: size of one bank in dual bank mode, upper_linear: start
# of the upper bank in linear mode (half of the physical code flash capacity), boot_size: size of
# the boot_partition, slot0: start of slot0_partition
RA4_256K = {"base": 0x0, "bank_size": 0x40000, "upper_linear": 0x40000, "boot_size": 0x10000}
RA6_512K = {"base": 0x0, "bank_size": 0x80000, "upper_linear": 0x80000, "boot_size": 0x10000}
RA6_1M = {"base": 0x0, "bank_size": 0x100000, "upper_linear": 0x100000, "boot_size": 0x10000}
RA8_512K = {"base": 0x02000000, "bank_size": 0x80000, "upper_linear": 0x80000,
            "boot_size": 0x10000}
RA8_992K = {"base": 0x02000000, "bank_size": 0xF8000, "upper_linear": 0x100000,
            "boot_size": 0x10000}

BOARDS = {
    "ek_ra4c1": RA4_256K,
    "ek_ra4l1": RA4_256K,
    "ek_ra6m4": RA6_512K,
    "fpb_ra6e1": RA6_512K,
    "ek_ra6m5": RA6_1M,
    "fpb_ra8e1": RA8_512K,
    "ek_ra8m1": RA8_992K,
    "ek_ra8d1": RA8_992K,
    "aik_ra8d1": RA8_992K,
    "cpkcor_ra8d1b": RA8_992K,
    "mck_ra8t1": RA8_992K,
}


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--board", required=True, choices=sorted(BOARDS))
    parser.add_argument(
        "--build-dir", required=True, type=Path, help="sysbuild build directory of the sample"
    )
    parser.add_argument("--app", default="flash_dual_bank", help="name of the application image")
    parser.add_argument("--mcuboot-hex", type=Path, help="MCUboot hex (default: from build dir)")
    parser.add_argument("--app-hex", type=Path, help="signed app hex (default: from build dir)")
    parser.add_argument("-o", "--output", required=True, type=Path)
    args = parser.parse_args()

    cfg = BOARDS[args.board]
    mcuboot_hex = args.mcuboot_hex or args.build_dir / "mcuboot" / "zephyr" / "zephyr.hex"
    app_hex = args.app_hex or args.build_dir / args.app / "zephyr" / "zephyr.signed.hex"

    boot = IntelHex(str(mcuboot_hex))
    app = IntelHex(str(app_hex))

    base = cfg["base"]
    bank_end = base + cfg["bank_size"]

    # MCUboot code (everything in the lower bank) and the option-settings
    boot_code_end = max(a for a in boot.addresses() if base <= a < bank_end) + 1 - base
    if boot_code_end > cfg["boot_size"]:
        sys.exit(f"MCUboot ({boot_code_end:#x} bytes) does not fit the {cfg['boot_size']:#x} "
                 "bytes boot_partition")

    slot0 = base + cfg["boot_size"]
    if app.minaddr() != slot0 or app.maxaddr() >= bank_end:
        sys.exit(f"The application {app.minaddr():#x}-{app.maxaddr():#x} is not in slot0_partition "
                 f"({slot0:#x}-{bank_end - 1:#x})")

    out = IntelHex()
    out.merge(boot, overlap="error")
    out.merge(app, overlap="error")

    # The copy of MCUboot for the upper bank, without the option-settings: they are outside of
    # the banks and there is only one set of them.
    upper = base + cfg["upper_linear"]
    for addr in boot.addresses():
        if base <= addr < bank_end:
            out[addr - base + upper] = boot[addr]

    out.write_hex_file(str(args.output))

    print(f"{args.output}:")
    print(f"  lower bank MCUboot : {base:#x} - {base + boot_code_end - 1:#x} (+ option-settings)")
    print(f"  application        : {app.minaddr():#x} - {app.maxaddr():#x}")
    print(f"  upper bank MCUboot : {upper:#x} - {upper + boot_code_end - 1:#x} "
          "(linear mode address, the upper window in dual bank mode)")


if __name__ == "__main__":
    main()
