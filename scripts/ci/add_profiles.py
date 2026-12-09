#!/usr/bin/env python3
"""add_profiles.py <package dir> <profiles dir>: the JVS profile library in a core's package.

For each core of <package dir>/Cores/ whose data.json has a "JVS Profile" slot, every .bin of <profiles dir> is
copied to <package dir>/Assets/<platform>/common/ (<platform>: the first of core.json's platform_ids), where the
slot reads it. Cores without the slot (no profile support) are left alone.
"""
import glob
import json
import os
import shutil
import sys

pkg, profiles = sys.argv[1], sys.argv[2]
bins = sorted(glob.glob(os.path.join(profiles, "*.bin")))
for core_dir in sorted(glob.glob(os.path.join(pkg, "Cores", "*"))):
    data = os.path.join(core_dir, "data.json")
    if not os.path.exists(data):
        continue
    slots = json.load(open(data)).get("data", {}).get("data_slots", [])
    if not any(s.get("name") == "JVS Profile" for s in slots):
        print(f"{os.path.basename(core_dir)}: no JVS Profile slot, no profile added")
        continue
    platform = json.load(open(os.path.join(core_dir, "core.json")))["core"]["metadata"]["platform_ids"][0]
    dest = os.path.join(pkg, "Assets", platform, "common")
    os.makedirs(dest, exist_ok=True)
    for b in bins:
        shutil.copy(b, dest)
    print(f"{os.path.basename(core_dir)}: {len(bins)} profiles in Assets/{platform}/common/")
