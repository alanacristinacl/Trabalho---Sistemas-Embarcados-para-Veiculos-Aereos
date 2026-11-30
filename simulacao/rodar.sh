#!/bin/bash
# Compila o YMFC-AL_Flight_controller.ino com o ambiente simulado e roda o roteiro de sim.cpp.
# Uso: ./rodar.sh caminho/YMFC-AL_Flight_controller.ino saida.csv
set -e
INO=$1; OUT=${2:-resultado.csv}; DIR=$(cd "$(dirname "$0")" && pwd); TMP=$(mktemp -d)
PROTOS=$(grep -oE '^(void|int|byte|float|double|boolean) +[a-zA-Z_][a-zA-Z0-9_]* *\([^)]*\) *\{' "$INO" | sed 's/ *{$/;/' | grep -vE ' (setup|loop) *\(')
{ echo '#include "Arduino.h"'; echo "$PROTOS"; cat "$INO"; } > $TMP/sketch_host.cpp
g++ -m32 -O2 -w -I"$DIR/mock" "$DIR/sim.cpp" $TMP/sketch_host.cpp -o $TMP/sim
$TMP/sim > "$OUT"
rm -rf $TMP
