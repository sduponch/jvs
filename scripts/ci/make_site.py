#!/usr/bin/env python3
"""make_site.py <builds dir> <site dir>: the "Latest Build" download page.

<builds dir> holds what the build jobs made: <core>.zip and <core>.json (scripts/ci/build_core.sh), and
jvs_profiles.zip (scripts/package_profiles.sh). Every zip is copied to <site dir> and listed in index.html;
a core whose build failed or was skipped this time simply has no line.
"""
import html
import json
import os
import shutil
import sys
from datetime import datetime, timezone

builds, site = sys.argv[1], sys.argv[2]
os.makedirs(site, exist_ok=True)
run = {k: os.environ.get(k, "") for k in ("GITHUB_SERVER_URL", "GITHUB_REPOSITORY", "GITHUB_RUN_ID", "GITHUB_SHA")}

ORDER = ["jvs_debugger", "nes", "snes", "genesis", "neogeo", "saturn", "psx", "mirlo64"]
records = []
for f in sorted(os.listdir(builds)):
    if f.endswith(".json"):
        r = json.load(open(os.path.join(builds, f)))
        if os.path.exists(os.path.join(builds, r["core"] + ".zip")):
            records.append(r)
records.sort(key=lambda r: ORDER.index(r["core"]) if r["core"] in ORDER else len(ORDER))


def size(path):
    return f"{os.path.getsize(path) / 1e6:.1f} MB"


rows = []
for r in records:
    z = r["core"] + ".zip"
    shutil.copy(os.path.join(builds, z), os.path.join(site, z))
    src = f'https://github.com/{r["repo"]}/tree/{r["branch"]}'
    fits = "<br>".join(html.escape(s) for s in r.get("fits", []))
    rows.append(
        f'<tr><td><b>{html.escape(r["name"])}</b></td>'
        f'<td><a class="btn" href="{z}">{z}</a><br><span class="m">{size(os.path.join(builds, z))}</span></td>'
        f'<td><a href="{src}">{html.escape(r["repo"])}</a><br><span class="m">{html.escape(r["branch"])} @ '
        f'<code>{html.escape(r["commit"])}</code></span></td>'
        f'<td class="m">{html.escape(r["date"])}</td><td class="m">{fits}</td></tr>')

profiles = ""
if os.path.exists(os.path.join(builds, "jvs_profiles.zip")):
    shutil.copy(os.path.join(builds, "jvs_profiles.zip"), os.path.join(site, "jvs_profiles.zip"))
    profiles = ('<h2>JVS profiles</h2><p>One profile per cabinet, shared by every core: unzip '
                '<a class="btn" href="jvs_profiles.zip">jvs_profiles.zip</a> at the root of the SD card '
                '(<code>Assets/&lt;platform&gt;/common/</code>), then pick the cabinet in the core\'s '
                '<b>JVS Profile</b> menu.</p>')

run_link = ""
if run["GITHUB_RUN_ID"]:
    url = f'{run["GITHUB_SERVER_URL"]}/{run["GITHUB_REPOSITORY"]}/actions/runs/{run["GITHUB_RUN_ID"]}'
    run_link = f' · <a href="{url}">build log</a> · jvs <code>{run["GITHUB_SHA"][:7]}</code>'

page = f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>JVS cores for Analogue Pocket: latest builds</title>
<style>
body{{margin:0;font:15px/1.5 system-ui,sans-serif;background:#101418;color:#E9EDF0}}
main{{max-width:1100px;margin:0 auto;padding:32px 20px}}
a{{color:#FFB224}} h1{{margin:0 0 4px}} h2{{margin-top:36px}}
table{{border-collapse:collapse;width:100%}} td,th{{text-align:left;vertical-align:top;padding:10px;border-top:1px solid #2A323A}}
th{{color:#A4AEB8;font-size:12px;text-transform:uppercase;letter-spacing:.06em}}
.m{{color:#A4AEB8;font-size:13px}} code{{font-size:13px}}
.btn{{display:inline-block;background:#FFB224;color:#101418;padding:4px 10px;border-radius:6px;text-decoration:none;font-weight:600}}
</style></head><body><main>
<h1>JVS cores for Analogue Pocket</h1>
<p class="m">Latest builds of the cores with JVS support (the JVS branch of each fork), built
{datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")}{run_link}. Test builds: not released, not tried on a Pocket
before they are published here.</p>
<p>Unzip a core at the root of the Analogue Pocket's SD card. The JVS adapter goes on the Analogizer's SNAC port
(switch on <b>A</b>); select JVS in the core's Analogizer settings.</p>
<table><tr><th>Core</th><th>Download</th><th>Source</th><th>Built</th><th>Fit</th></tr>
{"".join(rows) if rows else '<tr><td colspan="5">No build.</td></tr>'}
</table>
{profiles}
</main></body></html>
"""
open(os.path.join(site, "index.html"), "w").write(page)
print(f"{site}/index.html: {len(rows)} core(s){', profiles' if profiles else ''}")
