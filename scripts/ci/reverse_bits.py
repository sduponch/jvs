#!/usr/bin/env python3
"""reverse_bits.py <rbf> <rbf_r>: every byte of a Quartus .rbf with its bits reversed, the order the Pocket loads."""
import sys

table = bytes(int(f"{b:08b}"[::-1], 2) for b in range(256))
with open(sys.argv[1], "rb") as src:
    data = src.read()
with open(sys.argv[2], "wb") as dst:
    dst.write(data.translate(table))
print(f"{sys.argv[2]}: {len(data)} bytes")
