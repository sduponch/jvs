#!/usr/bin/env bash
# Builds jvs_profiles.zip: every profile of profiles/ in Assets/<platform>/common/
# of each platform of profiles/platforms.txt. Unzip it at the root of the Pocket SD card.
# Usage: package_profiles.sh [output zip]   (default: jvs_profiles.zip in the current folder)
set -euo pipefail

OUT=$(realpath -m "${1:-jvs_profiles.zip}")
SRC="$(cd "$(dirname "$0")/../profiles" && pwd)"
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

grep -vE '^\s*(#|$)' "$SRC/platforms.txt" | while read -r platform; do
    mkdir -p "$TMP/Assets/$platform/common"
    cp "$SRC"/jvs_*.bin "$TMP/Assets/$platform/common/"
done

rm -f "$OUT"
(cd "$TMP" && zip -qr "$OUT" Assets)
echo "$OUT"
unzip -l "$OUT" | tail -1
