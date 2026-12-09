#!/usr/bin/env bash
# Konversi PDF map -> PNG texture Gazebo (rasio PDF = rasio map, jadi tidak perlu crop).
# Pakai: tools/pdf_to_texture.sh [pdf] [lebar_px]
set -e
PDF=${1:-/ws/maps/track.pdf}
W=${2:-4096}
OUT=/ws/maps/models/track/materials/textures/track
pdftoppm -scale-to-x "$W" -scale-to-y -1 -png -singlefile "$PDF" "$OUT"
echo "OK -> $OUT.png"
