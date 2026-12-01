#!/usr/bin/env bash
# Host tests of the EtherCAT drive firmware (no hardware needed):
#   1. test_lan9252_hal   -- HAL vs a register-level LAN9252 model (20000 random accesses)
#   2. test_cia402        -- CiA 402 state machine (every transition + statusword)
#   3. test_stack_smoke   -- real SOES + HAL + object dictionary reach OP, PDO packing
#   4. test_ethercat_app  -- master-side behaviour of the whole drive application
# SOES (GPLv2 with exceptions / commercial) is fetched at a pinned commit into
# sw/ethercat/third_party/ (git-ignored) -- it is not part of this repository.
set -e
cd "$(dirname "$0")"
SOES_REPO=https://github.com/OpenEtherCATsociety/SOES.git
SOES_REV=28459b2cb65853fcb67985c83d3e3540a18cdf4a   # v3.2.1
S=third_party/soes
if [ ! -d "$S/.git" ]; then
    mkdir -p third_party
    git clone --quiet "$SOES_REPO" "$S"
fi
git -C "$S" checkout --quiet "$SOES_REV"

B=build; mkdir -p "$B"
INC="-I. -I../motion_node -Itest -Itest/host_compat -I$S/soes -I$S/soes/include/sys/gcc"
SOES_SRC="$S/soes/esc.c $S/soes/esc_coe.c $S/soes/esc_foe.c $S/soes/esc_eoe.c $S/soes/ecat_slv.c"
OURS="lan9252_hal.c objectlist.c cia402.c ethercat_app.c"

# our sources: strict warnings, warnings are errors
for f in $OURS test/fake_lan9252.c; do gcc -std=gnu99 -Wall -Wextra -Werror $INC -c "$f" -o "$B/$(basename "$f" .c).o"; done
# SOES: built as-is
for f in $SOES_SRC; do gcc -std=gnu99 -w $INC -c "$f" -o "$B/soes_$(basename "$f" .c).o"; done

gcc -std=gnu99 -Wall -Wextra -Werror $INC -o "$B/test_lan9252_hal" lan9252_hal.c test/fake_lan9252.c test/test_lan9252_hal.c
gcc -std=c99   -Wall -Wextra -Wpedantic -Werror -o "$B/test_cia402" cia402.c test/test_cia402.c
gcc -std=gnu99 -Wall $INC -o "$B/test_stack_smoke"  $B/soes_*.o $B/lan9252_hal.o $B/objectlist.o $B/fake_lan9252.o test/test_stack_smoke.c
gcc -std=gnu99 -Wall $INC -o "$B/test_ethercat_app" $B/soes_*.o $B/lan9252_hal.o $B/objectlist.o $B/cia402.o $B/ethercat_app.o $B/fake_lan9252.o test/test_ethercat_app.c

rc=0
for t in test_lan9252_hal test_cia402 test_stack_smoke test_ethercat_app; do
    echo "== $t"; "./$B/$t" || rc=1
done
exit $rc
