#!/usr/bin/env bash
# Builds one Analogue Pocket core with JVS support from its fork's JVS branch and packs it for the SD card.
#   scripts/ci/build_core.sh <core> <work dir> <out dir>
#   -> <out dir>/<core>.zip (unpack at the SD card's root) and <out dir>/<core>.json (what the download page shows)
# Cores: nes snes genesis neogeo saturn mirlo64 psx (the list and the recipes are below, one function each).
# quartus_sh is taken from the PATH: Quartus itself, or scripts/ci/quartus_docker/quartus_sh (a Quartus image).
# Each core is built at the jvs submodule commit its branch pins: the core and the library are tested together there.
set -euo pipefail

CORE=$1
WORK=$(mkdir -p "$2" && cd "$2" && pwd)
OUT=$(mkdir -p "$3" && cd "$3" && pwd)
HERE="$(cd "$(dirname "$0")" && pwd)"

# ---------------------------------------------------------------- helpers
clone() {   # clone <owner/repo> <branch>: the fork's branch with its submodules, into $WORK/src
    rm -rf "$WORK/src"
    git clone -q --depth 1 --branch "$2" --recurse-submodules "https://github.com/$1.git" "$WORK/src"   # (submodules in full: their pinned commit is often not a branch tip)
    REPO=$1; BRANCH=$2
    COMMIT=$(git -C "$WORK/src" rev-parse --short HEAD)
}
rev() { python3 -I "$HERE/reverse_bits.py" "$1" "$2"; }    # rev <rbf> <rbf_r>: the Pocket's bit order
compile() {   # compile <project dir> <revision>: a full compile, then the timing check
    (cd "$1" && quartus_sh --flow compile "$2")
    summarize "$1/output_files"
}
STATS=()
summarize() {   # the fit and the timing of the last compile, for the page
    local o=$1 alms neg
    alms=$(grep -h -m1 'Logic utilization' "$o"/*.fit.summary | sed 's/.*: *//')
    neg=$(grep -h '^Slack' "$o"/*.sta.summary 2>/dev/null | awk '$3 < 0' | wc -l)
    STATS+=("$alms, $neg negative slack(s)")
}
pack() {   # pack <dist dir>: the zip of the dist folder's contents (with the JVS profiles), and the page's record
    python3 -I "$HERE/add_profiles.py" "$1" "$HERE/../../profiles"
    rm -f "$OUT/$CORE.zip"
    (cd "$1" && zip -qr "$OUT/$CORE.zip" .)
    python3 -I - "$OUT/$CORE.json" "$CORE" "$NAME" "$REPO" "$BRANCH" "$COMMIT" "${STATS[@]}" <<'EOF'
import json, sys, datetime
out, core, name, repo, branch, commit, *stats = sys.argv[1:]
json.dump({"core": core, "name": name, "repo": repo, "branch": branch, "commit": commit,
           "date": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%d %H:%M UTC"),
           "fits": stats}, open(out, "w"), indent=1)
EOF
    echo "$OUT/$CORE.zip"
}

# ---------------------------------------------------------------- the cores
build_nes() {
    NAME="NES (RndMnkIII.NES_Analogizer)"
    clone sduponch/openfpga-NES-Analogizer jvs
    cd "$WORK/src"
    for v in NTSC_SET1 NTSC_SET2 PAL_SET1 PAL_SET2; do       # generate.tcl sets the variant's parameters, then compiles
        quartus_sh -t generate.tcl "$v"
        summarize projects/output_files
        rev projects/output_files/nes_pocket.rbf "dist/Cores/RndMnkIII.NES_Analogizer/$v.rev"
    done
    pack dist
}
build_snes() {
    NAME="SNES (agg23.SNES_Analogizer)"
    clone sduponch/openfpga-SNES-Analogizer jvs
    cd "$WORK/src"
    for v in ntsc:snes_main ntsc_spc:snes_spc pal:snes_pal; do
        quartus_sh -t generate.tcl "${v%%:*}"
        summarize src/fpga/output_files
        rev src/fpga/output_files/ap_core.rbf "dist/Cores/agg23.SNES_Analogizer/${v#*:}.rev"
    done
    pack dist
}
build_genesis() {
    NAME="Genesis (ericlewis.Genesis_Analogizer)"
    clone sduponch/Analogizer_openFPGA-Genesis jvs
    cd "$WORK/src"
    compile src/fpga ap_core
    rev src/fpga/output_files/ap_core.rbf dist/Cores/ericlewis.Genesis_Analogizer/bitstream.rbf_r
    pack dist
}
build_neogeo() {
    NAME="Neo Geo (Mazamars312.NeoGeo_Analogizer)"
    clone sduponch/Analogizer_Mazamars312_Neogeo_0.8.1 jvs
    cd "$WORK/src"
    compile "src/NeoGeo Cart" ap_core
    rev "src/NeoGeo Cart/output_files/ap_core.rbf" dist_Analogizer/Cores/Mazamars312.NeoGeo_Analogizer/Core.rbf_r
    pack dist_Analogizer
}
build_saturn() {   # Quartus 25.1 and the CD block firmware (clang 22 + ld.lld for RV32I: LLVM names their directory)
    NAME="Saturn (akoaysigod.Saturn)"
    clone sduponch/pocket_saturn_core jvs
    cd "$WORK/src"
    local llvm=${LLVM:-/usr/lib/llvm-22/bin}
    # The SMPC's program is not in the repository (its README): Saturn_MiSTer's, at the commit the README names
    local mif=src/fpga/rtl/Saturn/SMPC/smpc.mif
    curl -sfL https://raw.githubusercontent.com/MiSTer-devel/Saturn_MiSTer/9aa9449/rtl/Saturn/SMPC/smpc.mif -o "$mif"
    echo "7c0737346fdeb280165cdff7fca0e86f6d7b871156df94c8c91c6cd1c7a1f28e  $mif" | sha256sum -c -
    SMPC_FW=1 CD_SRC=1 LLVM="$llvm" LD_LLD="$llvm/ld.lld" sh src/fw/cdb/build.sh
    compile src/fpga ap_core
    rev src/fpga/output_files/ap_core.rbf dist/Cores/akoaysigod.Saturn/bitstream.rbf_r
    pack dist
}
build_mirlo64() {  # Quartus 25.1, a MIPS GCC (MIPS_CC / MIPS_BIN), meson and ninja: the core's own nightly build
    NAME="Nintendo 64 (MIRLO64)"
    clone sduponch/MIRLO64 jvs-host
    cd "$WORK/src"
    QUARTUS_BIN=${QUARTUS_BIN:-$(dirname "$(command -v quartus_sh)")} tools/nightly.sh "$WORK/nightly"
    summarize projects_a2_nightly/output_files
    rm -rf "$WORK/pkg" && mkdir -p "$WORK/pkg"
    (cd "$WORK/pkg" && unzip -q "$WORK"/nightly/*.zip)
    pack "$WORK/pkg"
}

build_psx() {      # Quartus 25.1: the analogizer-jvs folder (the 0.6.2 release project + JVS), its own build.sh
    NAME="PlayStation (GuardianSoul.PlayStation, JVS variant: RGBHV 31 kHz only)"
    rm -rf "$WORK/src"
    git clone -q --depth 1 --branch jvs https://github.com/sduponch/openfpga-PlayStation.git "$WORK/src"
    REPO=sduponch/openfpga-PlayStation; BRANCH=jvs
    COMMIT=$(git -C "$WORK/src" rev-parse --short HEAD)
    git -C "$WORK/src" submodule update -q --init analogizer-jvs/jvs     # (references/ is not needed)
    "$WORK/src/analogizer-jvs/build.sh" "$WORK/psx"
    summarize "$WORK/psx/work/project/output_files"
    pack "$WORK/psx/package"
}

case "$CORE" in
    nes|snes|genesis|neogeo|saturn|mirlo64|psx) "build_$CORE" ;;
    *) echo "unknown core: $CORE" >&2; exit 2 ;;
esac
