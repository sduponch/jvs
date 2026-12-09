#!/usr/bin/env bash
# Builds every JVS profile of this folder with scripts/jvs_vendor.py.
# This file is the source of the profiles: add or change one here, run it and commit the .bin files.
# scripts/package_profiles.sh packs them for every platform of platforms.txt (jvs_profiles.zip).
set -euo pipefail

cd "$(dirname "$0")"
J="python3 -I ../scripts/jvs_vendor.py"
ADAPTER="TFURY.COM; JVS Adapter V1.0"

# Default profile, loaded at startup: MAINID of the adapter to every node
$J --node all --mainid "$ADAPTER" -o jvs_vendor.bin

# Empty profile: standard JVS init, OUTPUT1 at 00 00 00, no recoil
$J -o jvs_vendor_empty.bin

# One gun on node 1 (X CH0, Y CH1), push 1 = trigger, no recoil output
$J --p1-x 1:0 --p1-y 1:1 --recoil-trigger "02 00" --dout-base "00 00 00" -o jvs_gun_p1.bin

# Time Crisis 4 (Namco NA-JV): Namco init, gun on node 1 CH0 (inverted) / CH1, solenoid on output 1, lamps A0
$J --node 1 --mainid "namco ltd.;S246;VerA;JPN" --frame "70 18 50 4C 14 40" \
   --p1-x 1:0:i --p1-y 1:1 --dout-base "00 A0 00" --dout-recoil-mask "80 00 00" -o jvs_namco_timecrisis4.bin

# Two chained SEGA 838-13683B boards: 4 guns, recoil on the LEDs 1 / 2 of each board, push 1 = trigger
$J --node all --mainid "$ADAPTER" --dout-base "00 00 00" \
   --dout-recoil-mask "01 00 00" --dout-recoil-mask-p2 "02 00 00" \
   --dout-recoil-mask-p3 "01 00 00" --dout-recoil-mask-p4 "02 00 00" \
   --recoil-trigger "02 00" --recoil-trigger-p2 "02 00" --recoil-trigger-p3 "02 00" --recoil-trigger-p4 "02 00" \
   --p1-x 1:0 --p1-y 1:1 --p2-x 1:2 --p2-y 1:3 --p3-x 2:0 --p3-y 2:1 --p4-x 2:2 --p4-y 2:3 \
   -o jvs_sega_recoil_test.bin

# Sega Initial D 5 to 8 (I/O board 837-14572): steering A/D 1, accelerator A/D 2, brake A/D 3 = CH0..2 of node 1
$J --p1-x 1:0 --p1-y 1:1 --p1-z 1:2 -o sega_initial_D_5678.bin
