# Builds of the JVS cores

`.github/workflows/quartus-build.yml` builds, on every push to `main` (and by hand, and every Monday):

| Job | Runner | What |
|---|---|---|
| `simulation-regression` | GitHub | the jvs library's Verilator regression |
| `quartus-build` | GitHub, Quartus 21.1 image | JVS_Debugger with this jvs branch |
| `cores` | GitHub, Quartus 23.1 image | NES, SNES, Genesis, Neo Geo, Saturn, PlayStation (`jvs` branch of each sduponch fork), MIRLO64 (`jvs-host`) |
| `profiles` | GitHub | `jvs_profiles.zip` (when the branch has `profiles/`) |
| `site` | GitHub | the download page, https://sduponch.github.io/jvs/, from `main` only |

Each core is built by `scripts/ci/build_core.sh <core> <work dir> <out dir>`, which can also be run by hand
(Quartus in the PATH): it clones the fork's branch with its submodules (the jvs commit the core pins), compiles every
variant, reverses the bitstreams' bits for the Pocket and zips the core's `dist` folder, with the JVS profile library
in `Assets/<platform>/common/` when the core has a JVS Profile slot (`scripts/ci/add_profiles.py`). A core added to the page is a
`build_<core>` function there and a line in the workflow's matrix.

The page lists the builds of its run: a core whose build failed is missing until the next good one.

## Quartus versions

GitHub's runners have no Quartus: every core is compiled in a public Docker image (`scripts/ci/quartus_docker/quartus_sh`
runs `quartus_sh` there on the workspace).

- Quartus Lite 23.1std.1 (`chriz2600/quartus-lite`, pinned by its digest, as MIRLO64's own nightly does): every core.
  They are made with 25.1, and several fill 97-99 % of the FPGA (21.1 does not fit the SNES). For the Pocket's
  Cyclone V, 23.1 places and routes as 25.1 does: the same fitter seed gives the same bitstream, so the seed a core
  records with 25.1 holds here (SNES: seed 2, PlayStation: seed 4).
- Quartus Lite 21.1 (`raetro/quartus:21.1.1`): JVS_Debugger. Both images run as root (`QUARTUS_AS_ROOT`): as another
  user Quartus does not generate the debug fabric of the cores' JTAG memory editors (`alt_sld_fab`).
- The Saturn's CD block firmware needs clang 22 and ld.lld (LLVM's apt repository: clang 20 / 21 make it too big);
  MIRLO64 needs `gcc-13-mips-linux-gnu`, meson and ninja (Ubuntu 24.04: 26.04 has no MIPS cross compiler).

No self-hosted runner is needed.
