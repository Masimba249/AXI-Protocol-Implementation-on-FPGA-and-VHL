#!/usr/bin/env bash
# Host-side checks for the motion-node firmware skeleton:
#   1. register map in sync_unit_regs.h == RTL defines
#   2. the driver + example compile warning-free (against API stubs)
set -e
cd "$(dirname "$0")"
python check_regmap.py
gcc -std=c99 -Wall -Wextra -Wpedantic -Werror -fsyntax-only -Ihost_check motion_node.c example_app.c
echo "motion_node: compile check OK"
