#!/bin/bash
# Boots two emulated boards with the real firmware image and tests them end to end.
#   emulation/run.sh f411|f103 firmware.elf [sx1262]     sx1262: the second board has that radio, and the first an SX1276
#   emulation/run.sh nrf52840 firmware.elf          both boards have an SX1262
#                                                   needs renode (>= 1.16) in the PATH and pyserial
#   emulation/run.sh esp32s3 build-emulated         a folder of idf.py. Needs the QEMU of Espressif (qemu-system-xtensa) instead
#   KEEP=1 leaves the boards running, to play with:  python3 -m arisr -p socket://127.0.0.1:3401 info
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
if [ "$1" = esp32s3 ]; then
    LOG=$(mktemp)
    "${PYTHON:-python3}" "$HERE"/esp32s3.py "$2" 3431 >"$LOG" 2>&1 & P=$!
    trap '[ -n "$KEEP" ] || kill $P' EXIT                     # it ends its two boards
    "${PYTHON:-python3}" "$HERE"/test_emulation.py 3431 || { tail -30 "$LOG"; exit 1; }
    if grep "SX1262:" "$LOG"; then echo "the firmware used the radio in a way that a real one does not allow"; exit 1; fi
    exit 0
fi
ELF=$(cd "$(dirname "$2")" && pwd)/$(basename "$2")
case "$1" in
    f411) SET="" ; PORT=3401;;
    f103) SET="\$uid=0x1FFFF7E8; \$port_a=3411; \$port_b=3412;"; PORT=3411;;
    nrf52840) SET="\$uid=0x10000060; \$vectors=0x26000; \$port_a=3421; \$port_b=3422;"; PORT=3421;;
    *) sed -n 2,8p "$0"; exit 2;;
esac
LOG=$(mktemp); REPL=$(mktemp -d)/board.repl
sed "s#filename: \"#&$HERE/#" "$HERE/board_$1.repl" > "$REPL"        # Renode wants absolute paths here
REPL_B=$REPL
if [ "$3" = sx1262 ]; then
    REPL_B=$(dirname "$REPL")/board_b.repl
    sed 's/SX1276/SX1262/; s/DIO0 -> gpioPortB@0/DIO1 -> gpioPortB@0\n    BUSY -> gpioPortB@5/' "$REPL" > "$REPL_B"
fi
sleep 100000 | "${RENODE:-renode}" --disable-xwt --console -e "\$elf=@$ELF; \$board_file=@$REPL; \$board_file_b=@$REPL_B; $SET logLevel 3; include @$HERE/two_nodes.resc" >"$LOG" 2>&1 &
trap '[ -n "$KEEP" ] || pkill -P $$ || true' EXIT
"${PYTHON:-python3}" "$HERE"/test_emulation.py $PORT || { tail -30 "$LOG"; exit 1; }
if grep -E "access while BUSY|FIFO ran empty|outside sleep mode" "$LOG"; then echo "the firmware used the radio in a way that a real one does not allow"; exit 1; fi
