#!/bin/sh
# Builds and runs the gearbox test from an existing Ninja build: tests/gearbox/run.sh [build dir]
set -e
B=$(cd "${1:-build}" && pwd); R=$(cd "$(dirname "$0")/../.." && pwd); O="$B/gearbox_test"; mkdir -p "$O"
python3 "$R/tests/gearbox/make_car.py" "$R/src/DETHRACE/common/car.c" "$O/car.c"
D="$B/src/DETHRACE/CMakeFiles/dethrace.dir"
CF=$(ninja -C "$B" -t commands src/DETHRACE/CMakeFiles/dethrace.dir/common/car.c.o | tail -1 | grep -oE ' (-I|-D|-isystem )[^ ]+' | tr '\n' ' ')
cd "$B"
cc -g -w $CF -c "$O/car.c" -o "$O/car.o"
cc -g -Wall $CF -c "$R/tests/gearbox/test_gearbox.c" -o "$O/test.o"
OBJ=$(find "$D" -name '*.o' ! -name car.c.o ! -path "$D/main.c.o")
LIBS=$(ninja -t commands dethrace | tail -1 | sed 's/.*-o dethrace//; s/&&.*//')
cc -g "$O/test.o" "$O/car.o" $OBJ -Wl,--wrap=PDKeyDown,--wrap=NewTextHeadupSlot,--wrap=DRS3StartSound2,--wrap=DRS3SoundStillPlaying,--wrap=PDGetTotalTime $LIBS -o "$O/test"
cd "$O"
./test 40 && ./test 16
