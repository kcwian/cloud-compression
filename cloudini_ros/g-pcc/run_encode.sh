#!/bin/bash
set -e  # exit on error
set -u  # treat unset variables as errors

# =============================
#   PARAMETRY
# =============================
if [ $# -lt 3 ]; then
    echo "Użycie: $0 <plik_wejsciowy.ply> <positionQuantizationScale> <plik_wyjsciowy.bin>"
    exit 1
fi

SRCSEQ="$1"
PQS="$2"
BINFILE="$3"

# =============================
#   KONFIGI / ŚCIEŻKI
# =============================
ENCODER="./tmc3"
ENC_CFG="./encoder.cfg"

# =============================
#   NAZWY WYJŚCIOWE
# =============================
BASENAME=$(basename "$SRCSEQ" .ply)

# =============================
#   ENCODE
# =============================
echo "[ENCODE] $SRCSEQ -> $BINFILE"
"$ENCODER" --mode=0 \
           --config="$ENC_CFG" \
           --uncompressedDataPath="$SRCSEQ" \
           --compressedStreamPath="$BINFILE" \
           --positionQuantizationScale="$PQS"
