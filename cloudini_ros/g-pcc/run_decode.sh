#!/bin/bash
set -e  # exit on error
set -u  # treat unset variables as errors

# =============================
#   PARAMETRY
# =============================
if [ $# -lt 2 ]; then
    echo "Użycie: $0 <input.bin> <output.ply>"
    exit 1
fi

BINFILE="$1"
DECFILE="$2"

# =============================
#   KONFIGI / ŚCIEŻKI
# =============================
DECODER="./tmc3"
DEC_CFG="./decoder.cfg"

# =============================
#   NAZWY WYJŚCIOWE
# =============================
BASENAME=$(basename "$BINFILE" .bin)
#DECFILE="${BASENAME}.decoded.ply"

# =============================
#   DECODE
# =============================
echo "[DECODE] $BINFILE -> $DECFILE"
"$DECODER" --mode=1 \
           --config="$DEC_CFG" \
           --compressedStreamPath="$BINFILE" \
           --reconstructedDataPath="$DECFILE"
