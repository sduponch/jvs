# Builds of the JVS cores

`.github/workflows/quartus-build.yml` builds, on every push to `main` (and by hand, and every Monday):

| Job | Runner | What |
|---|---|---|
| `simulation-regression` | GitHub | the jvs library's Verilator regression |
| `quartus-build` | GitHub, Quartus 21.1 image | JVS_Debugger with this jvs branch |
| `cores` | GitHub, Quartus 21.1 image | NES, SNES, Genesis, Neo Geo: the `jvs` branch of each sduponch fork |
| `cores-quartus25` | self-hosted, Quartus 25.1 | Saturn (`jvs`), PlayStation (`jvs`) and MIRLO64 (`jvs-host`) |
| `profiles` | GitHub | `jvs_profiles.zip` (when the branch has `profiles/`) |
| `site` | GitHub | the download page, https://sduponch.github.io/jvs/, from `main` only |

Each core is built by `scripts/ci/build_core.sh <core> <work dir> <out dir>`, which can also be run by hand
(Quartus in the PATH): it clones the fork's branch with its submodules (the jvs commit the core pins), compiles every
variant, reverses the bitstreams' bits for the Pocket and zips the core's `dist` folder. A core added to the page is a
`build_<core>` function there and a line in the workflow's matrix.

The page lists the builds of its run: a core whose build failed is missing until the next good one.

## The self-hosted runner (Saturn, PlayStation, MIRLO64)

The Saturn, the PlayStation and MIRLO64 are made with Quartus 25.1 Lite, which has no public Docker image: they are built on a machine
of ours. Until the runner is set up, `cores-quartus25` is skipped (the repository variable below is not `true`).

1. **Tools on the machine:** Quartus Prime Lite 25.1std; for the Saturn's CD block firmware clang 22 and ld.lld
   (`apt install clang-22 lld-22`, or `LLVM` names their directory); for MIRLO64 a MIPS GCC
   (`apt install gcc-mips-linux-gnu binutils-mips-linux-gnu`), meson and ninja; python3, zip, git.
2. **The runner:** GitHub > sduponch/jvs > Settings > Actions > Runners > New self-hosted runner (Linux x64): follow
   the commands it gives, and at `./config.sh` add the label **`quartus25`**. Run it as a service
   (`sudo ./svc.sh install && sudo ./svc.sh start`) or with `./run.sh` when builds are wanted.
3. **The repository variables** (Settings > Secrets and variables > Actions > Variables):
   - `SELF_HOSTED_RUNNER` = `true`
   - `QUARTUS25_BIN` = Quartus' bin directory, e.g. `/home/<user>/altera_lite/25.1std/quartus/bin`
4. **Security** (this repository is public): pull requests never run the self-hosted job, but a pull request from a
   fork could change the workflow. Settings > Actions > General > *Fork pull request workflows from outside
   collaborators*: **Require approval for all outside collaborators**, and read a pull request's workflow changes
   before approving its run.
