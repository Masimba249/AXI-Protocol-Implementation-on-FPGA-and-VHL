#!/usr/bin/env python3
"""Verify that the C register headers in sw/motion_node/ (sync_unit_regs.h,
foc_drive_regs.h) match the RTL register maps (rtl/sync_unit_defines.vh,
rtl/conv_ctrl_defines.vh, rtl/foc_defines.vh). Exit code 1 on mismatch.
Run from anywhere:  python sw/motion_node/check_regmap.py"""
import pathlib, re, sys

root = pathlib.Path(__file__).resolve().parents[2]

def vh_defines(path):
    out = {}
    for m in re.finditer(r"`define\s+(\w+)\s+(\d+)?'h([0-9A-Fa-f_]+)", path.read_text()):
        out[m.group(1)] = int(m.group(3).replace("_", ""), 16)
    for m in re.finditer(r"`define\s+(\w+)\s+(\d+)?'d(\d+)", path.read_text()):
        out[m.group(1)] = int(m.group(3))
    for m in re.finditer(r"`define\s+((?:SYNC|CONV|FOC)_(?:CTRL|ST)_\w+)\s+(\d+)\s", path.read_text()):
        out[m.group(1)] = 1 << int(m.group(2))          # bit index -> mask
    return out

def h_defines(path):
    out = {}
    text = path.read_text()
    for m in re.finditer(r"#define\s+(\w+)\s+0x([0-9A-Fa-f]+)u", text):
        out[m.group(1)] = int(m.group(2), 16)
    for m in re.finditer(r"#define\s+(\w+)\s+\(1u << (\d+)\)", text):
        out[m.group(1)] = 1 << int(m.group(2))
    return out

rtl = {}
rtl.update(vh_defines(root / "rtl" / "sync_unit_defines.vh"))
rtl.update(vh_defines(root / "rtl" / "conv_ctrl_defines.vh"))
rtl.update(vh_defines(root / "rtl" / "foc_defines.vh"))
rtl = {k: v for k, v in rtl.items() if not k.endswith("_BASE")}   # bases are system-specific
sw = h_defines(root / "sw" / "motion_node" / "sync_unit_regs.h")
sw.update(h_defines(root / "sw" / "motion_node" / "foc_drive_regs.h"))

errors = 0
for name, val in sorted(rtl.items()):
    if name not in sw:
        print(f"MISSING in header : {name} = 0x{val:X}"); errors += 1
    elif sw[name] != val:
        print(f"MISMATCH          : {name} rtl=0x{val:X} header=0x{sw[name]:X}"); errors += 1
for name in sorted(set(sw) - set(rtl)):
    print(f"EXTRA in header   : {name}"); errors += 1

checked = len(set(rtl) & set(sw))
print(f"{checked} register-map symbols compared, {errors} problem(s)")
sys.exit(1 if errors else 0)
