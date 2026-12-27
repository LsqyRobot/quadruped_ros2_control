# Conan 2 for v0.0.2 external native dependencies (MuJoCo 4.2.0 + unitree_sdk2)

> **历史验证记录**：下文引用的 `docs/validation/v0.0.2/...` 等历史验证目录已从工作树移除
> （按用户要求，只保留当前 v0.0.6）；完整内容仍在 git 历史 `06b0906` 中，可用
> `git show 06b0906:docs/validation/v0.0.2/...` 查看。索引见
> [docs/validation/README.md](../docs/validation/README.md)。



> **v0.0.4 归档清理**：`conan/evidence/*.log` 已从 git 移除并被 `.gitignore` 忽略；保留的 `*.txt` / snapshot 及本 README 作为摘要证据，日志文件名仅作历史引用。

Status: **implemented, integrated as the v0.0.2 default and verified end-to-end on
WSL2 Ubuntu 22.04 x86_64** for the two external native dependencies listed below.
`scripts/setup_env.sh` calls `conan_install.sh`, `scripts/build.sh` consumes
`build/conan/conan_toolchain.cmake`, and `scripts/env.sh` activates `conanrun.sh`
automatically. After integration the full pytest suite (29/29), the 20/20 smoke
verifier, `conan_verify.sh` and a clean `setup_env.sh` → `build.sh` rebuild all
passed; see [Post-integration verification](#post-integration-verification-2026-12-26)
and `docs/validation/v0.0.2/`.

## 1. Verdict

| Question | Answer |
|---|---|
| Can Conan 2 manage MuJoCo 4.2.0 + unitree_sdk2 (incl. bundled CycloneDDS)? | **Yes, as prebuilt-binary recipes.** MuJoCo 4.2.0 is not on ConanCenter (only 3.14.0), so `conan/recipes/mujoco/4.2.0` repackages the official upstream Linux x86_64 release tarball. `conan/recipes/unitree_sdk2/2.0.0+be1afa8` repackages the GitHub archive pinned at `be1afa825809fab7b0f1ebd42db6c25a6e080cdb`, including its tracked prebuilt `libunitree_sdk2.a` and bundled CycloneDDS 0.10.2 libraries. No upstream source rebuild, no ConanCenter dependency. |
| Recommended boundary | **Native external C++ SDKs only**: `mujoco/4.2.0` and `unitree_sdk2/2.0.0+be1afa8` (plus bundled `libddsc.so.0`/`libddscxx.so.0`). Conan supplies `build/conan/conan_toolchain.cmake`, CMake configs, and `conanrun.sh`. |
| What remains apt / ROS / colcon | All ROS 2 Humble packages (`rclcpp`, `rclcpp_lifecycle`, `hardware_interface`, `pluginlib`, `backward_ros`, `ament_cmake`, `ros2_control`), and unitree_mujoco's other system libraries (`Boost.ProgramOptions`, `glfw`, `yaml-cpp`, `fmt`, X11/OpenGL headers, `python3.10-venv`). `colcon` remains the workspace build system; ROS 2 packages are still built with ament. `unitree_mujoco` remains an external pinned source tree (commit `ace9423`) built against the Conan packages — it is **not** a Conan recipe. |
| Can it replace `/opt` + `ldconfig`? | **Yes for the Conan build/runtime flow** — nothing installs into `/opt` anymore, and `scripts/env.sh` sources `build/conan/conanrun.sh` instead of prepending `/opt/{unitree_robotics,mujoco}/lib`. `ldd` resolves MuJoCo 4.2.0, `libddsc.so.0` and `libddscxx.so.0` from `~/.conan2/...` (see evidence). Existing `/opt/mujoco`, `/opt/unitree_robotics` and `/usr/local` files are left untouched; they are only avoided because `env.sh` clears those two `/opt` entries from `LD_LIBRARY_PATH`. Any process that still adds `/opt/unitree_robotics/lib` **ahead of** Conan's directories would load the legacy CycloneDDS instead — see [Runtime caveats](#5-runtime-caveats-already-found). |
| Should v0.0.2 default to Conan? | **Yes, now that `env.sh`/`build.sh`/`setup_env.sh` are integrated — but only through those scripts.** Do not mix with the old `/opt` `LD_LIBRARY_PATH` injection or a v0.0.1 build tree. The safe default sequence is `setup_env.sh` → `build.sh` → `source scripts/env.sh`. Keep `scripts/conan_env.sh` as a standalone/fallback helper for shells that did not source the updated `env.sh`. |
| What is still open after integration | Clean-machine/CI install and a machine that never had `/opt`; hardening/gating the legacy `/opt` CMake fallbacks; Linux x86_64 only; apt versions not locked. The GUI + ROS controller E2E is now verified. See [Open gaps](#8-what-is-not-verified--open-gaps). |

## 2. What is in this directory

```
conan/
├── conanfile.py                 consumer/pin bundle: mujoco/4.2.0 + unitree_sdk2/2.0.0+be1afa8
├── conan.lock                   lockfile pinning recipe revisions (generated; see §4)
├── COLCON_IGNORE                keeps colcon from discovering verify/ + recipe test_package/
├── .gitignore                   ignores test_package/build, CMakeUserPresets.json, local outputs
├── profiles/linux-x86_64-gcc11  pinned host/build profile (settings only; no cppstd forced)
├── recipes/
│   ├── mujoco/4.2.0/            prebuilt official tar recipe + conandata + test_package
│   └── unitree_sdk2/2.0.0+be1afa8/  pinned-commit binary recipe + conandata + test_package
├── verify/                      minimal CMake consumer used by scripts/conan_verify.sh
└── evidence/                    raw command outputs backing every claim in this document
```

Generated (git-ignored) outputs: `build/conan/` (`conan_toolchain.cmake`,
`mujoco-config.cmake`, `unitree_sdk2-config.cmake`, `conanrun.sh`, presets,
etc.), `build/conan_verify/` (verification consumer), and
`conan/recipes/*/*/test_package/build/` (only for `conan create` test runs).

Helper scripts (repository `scripts/`):

| Script | Purpose |
|---|---|
| `conan_install.sh` | Create/get a private Conan venv (`~/.local/venvs/conan`), `conan create` both recipes, generate/validate `conan/conan.lock`, `conan install` the consumer into `build/conan`. Idempotent. |
| `conan_env.sh` | Optional standalone helper for shells that did not source the updated `env.sh`: adds the venv to `PATH`, sources `build/conan/conanrun.sh`, removes legacy `/opt/...` entries and pins FastDDS. v0.0.2 `env.sh` already performs this activation; sourcing both is harmless but redundant. |
| `conan_verify.sh` | Rebuild/run `conan/verify` with the Conan toolchain and assert CMakeCache/ldd point into the Conan cache, not `/opt` or `/usr/local`. |
| `conan_colcon.sh` | Optional standalone wrapper: `colcon build` the v0.0.2 core closure with `-DCMAKE_TOOLCHAIN_FILE=…/conan_toolchain.cmake`. The canonical build is `scripts/build.sh` (also adds `-DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON` and the legacy-cache guard). |

## 3. Recipes and package contents

### mujoco/4.2.0
- Source: `https://github.com/google-deepmind/mujoco/releases/download/4.2.0/mujoco-4.2.0-linux-x86_64.tar.gz`
  (29,321,068 bytes; sha256 `dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152`).
- Recipe `package()` copies `include/mujoco/` (60 headers), `lib/libmujoco.so.4.2.0`
  + `libmujoco.so` symlink, upstream `lib/cmake/mujoco/*` (4 files), `lib/pkgconfig/mujoco.pc`,
  `LICENSE`, `THIRD_PARTY_NOTICES`. **Not** packaged: `libmujoco_filament.so`,
  official `simulate`/`studio` binaries and models (unitree_mujoco does not need
  them; this is the C++ physics SDK subset only).
- `package_info`: `cmake_file_name=mujoco`, `cmake_target_name=mujoco::mujoco`,
  include `include/`, lib `mujoco`, define `mjUSEPLATFORMSIMD`, system libs
  `dl m pthread rt` (mirrors upstream's `mujocoTargets.cmake`). The upstream
  relocatable `mujocoConfig.cmake` is also in the package for non-CMakeDeps users.
- Conan ref: `mujoco/4.2.0#5e62413f07f1ec25faeda030bb856d8e`, package id
  `63fead0844576fc02943e16909f08fcdddd6f44b`, package revision
  `243a910af02df56b75d3c74956269b4c`.
- `test_package` calls `find_package(mujoco 4.2.0 REQUIRED)` → `mujoco::mujoco`,
  checks `mj_versionString()=="4.2.0"`, writes a one-link MJCF, runs `mj_loadXML`/`mj_forward`.

### unitree_sdk2/2.0.0+be1afa8
- Source: `https://github.com/unitreerobotics/unitree_sdk2/archive/be1afa825809fab7b0f1ebd42db6c25a6e080cdb.tar.gz`
  (18,184,338 bytes; sha256 `408d5f073238667bc610f1198bf5b6490037b2bc20ee282ce5fa189241dcca27`),
  commit `be1afa825809fab7b0f1ebd42db6c25a6e080cdb`. Upstream tracks the x86_64
  prebuilt `lib/x86_64/libunitree_sdk2.a` and `thirdparty/lib/x86_64/libddsc*.so*`
  in git, so repackaging the pinned archive preserves the tested binaries.
- Version label `2.0.0+be1afa8` combines upstream's declared `2.0.0` with the commit.
- `package()` copies headers (`include/` + `thirdparty/include/` → same `include/`
  layout as the old `/opt/unitree_robotics/include`: 188 `.h`, 573 `.hpp`, 3 `.idl`),
  `lib/libunitree_sdk2.a`, `lib/libddsc.so`, `lib/libddsc.so.0` (symlink to
  `libddsc.so`; ELF SONAME `libddsc.so.0`), `lib/libddscxx.so`,
  `lib/libddscxx.so.0`, licenses, and a minimal native CMake config + upstream
  `unitree_sdk2Targets.cmake` for direct-prefix users. Bundled CycloneDDS is 0.10.2.
- `package_info`: `cmake_file_name=unitree_sdk2`, `cmake_target_name=unitree_sdk2`
  (un-namespaced, exactly what `hardware_unitree_sdk2` and `unitree_mujoco` link),
  alias `unitree_sdk2::unitree_sdk2`, include dirs `include` + `include/ddscxx`,
  `libs = [unitree_sdk2, ddscxx, ddsc]` in that link order, `system_libs=[pthread]`,
  `package_type="unknown"` (mixed static archive + shared DDS libs).
- **Runtime env fix**: `package_type="unknown"` makes Conan's VirtualRunEnv omit
  this package from `conanrun.sh` (the first prototype did!). The recipe therefore
  sets `self.runenv_info.prepend_path("LD_LIBRARY_PATH", <package>/lib)`, and the
  generated `conanrunenv-release-x86_64.sh` now contains both MuJoCo and SDK lib dirs.
- Conan ref: `unitree_sdk2/2.0.0+be1afa8#61277281fb47a8586d8629719406cc35`, package id
  `63fead0844576fc02943e16909f08fcdddd6f44b`, package revision
  `d72016f6d7c5c5caa634fef5b6071344`.
- `test_package` calls versionless `find_package(unitree_sdk2 REQUIRED)` and links
  the plain `unitree_sdk2` target, then runs `ChannelFactory::Instance()->Init(0,"lo")`
  / `Release()` (forces `libunitree_sdk2.a` + bundled `libddscxx.so.0`/`libddsc.so.0`).

Both recipes accept offline tarball overrides (still sha256-verified by `get()`):
`QUADRUPED_CONAN_MUJOCO_TARBALL=/abs/path.tar.gz` and
`QUADRUPED_CONAN_UNITREE_SDK2_TARBALL=/abs/path.tar.gz`. Without them, Conan
downloads from the official URLs above — verified from a completely clean
`CONAN_HOME` (`evidence/conan_install_clean_home.log`).

Both recipes only accept `os=Linux`, `arch=x86_64`; aarch64 is deliberately not
claimed (the unitree archive has aarch64 binaries, MuJoCo release handling was
not tested).

## 4. Conan version, profile, lockfile

- Conan **2.36.0** in private venv `/home/lsqy_robot/.local/venvs/conan`
  (Python 3.10.12). Installed with `conan==2.36.0` (override `QUADRUPED_CONAN_VERSION`).
  Conan home is `~/.conan2` (override with `CONAN_HOME`). `python3.10-venv` is an
  apt prerequisite and is now included in `setup_env.sh`.
- Profile `conan/profiles/linux-x86_64-gcc11`: `os=Linux`, `arch=x86_64`,
  `compiler=gcc`, `compiler.version=11`, `compiler.libcxx=libstdc++11`,
  `build_type=Release`. It deliberately does **not** set `compiler.cppstd`;
  consumers choose C++17 themselves (hardware package/unitree_mujoco use C++17).
- `conan/conan.lock` is a Conan lockfile **version 0.5** pinning recipe revisions
  (not binary package revisions):
  ```json
  "requires": [
      "unitree_sdk2/2.0.0+be1afa8#61277281fb47a8586d8629719406cc35%…",
      "mujoco/4.2.0#5e62413f07f1ec25faeda030bb856d8e%…"
  ]
  ```
  Timestamps change on regeneration; the recipe hashes are what matter.
  `scripts/conan_install.sh` uses this lock by default; `CONAN_RELOCK=1` regenerates
  it after recipe edits. Verified:
  - fresh `CONAN_HOME` + committed lock → correct packages built from GitHub
    (`evidence/conan_install_clean_home.log`), and `conan_verify.sh` passes there;
  - `CONAN_RELOCK=1` on a clean cache produces the same recipe revisions, only new
    timestamps (`evidence/conan_relock_clean_home.log`).
  - If recipes change without relocking, `conan install` fails; the script prints
    the `CONAN_RELOCK=1` hint.

Clean-cache run also showed the two package revisions are reproducible
(`243a…` and `d720…` identical in both caches).

## 5. Runtime caveats (already found)

1. **The build tree gets a `DT_RUNPATH` into the Conan cache automatically**
   (`-Wl,-rpath,<mujoco>/lib:<unitree>/lib`), because CMake links absolute paths
   from Conan. `conan/verify` and `unitree_mujoco` therefore run without sourcing
   `conanrun.sh` when `LD_LIBRARY_PATH` is clean.
2. **`colcon install` strips that RPATH** (`-- Set runtime path ... to ""`). The
   installed `libhardware_unitree_sdk2.so` had no RUNPATH and, with only ROS env
   sourced, `ldd` showed `libddsc.so.0 => /opt/unitree_robotics/lib/...` — i.e.
   the old global install wins.
   - Recommended default: `env.sh` sources `build/conan/conanrun.sh`, so Conan
     lib dirs are at the front of `LD_LIBRARY_PATH`.
   - Alternative tested: add `-DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON` to the colcon
     CMake args (now in `scripts/build.sh`). The installed plugin then gets
     `RUNPATH=<conan>/lib:/opt/ros/humble/lib` and `ldd` resolves ddsc from Conan
     without `conanrun`. **But** `LD_LIBRARY_PATH` entries still take precedence
     over `RUNPATH`, so this does not protect against a stale `/opt` injection.
3. **Order matters**: `LD_LIBRARY_PATH` is searched before `DT_RUNPATH`.
   Measured with the verify binary (`evidence/verify_runtime_precedence.txt`):
   - `LD_LIBRARY_PATH=/opt/unitree_robotics/lib:/opt/mujoco/lib` only →
     `libddscxx.so.0`/`libddsc.so.0` resolve to `/opt/…` (MuJoCo 4.2.0 still from
     Conan RUNPATH because `/opt` has no 4.2.0);
   - source `conanrun.sh` **after** that → all three resolve to Conan;
   - prepend `/opt` **after** `conanrun.sh` → ddsc goes back to `/opt`.
   Therefore: source `scripts/env.sh` (or ROS/workspace setup) **before**
   `conanrun.sh`; never re-add the legacy `/opt` entries afterwards. The updated
   `scripts/env.sh` does exactly that and also strips the two legacy entries;
   `scripts/conan_env.sh` does the same and additionally adds the venv to `PATH`
   and pins `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.
4. **Never use `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`** together with unitree_sdk2's
   bundled CycloneDDS: both expose `libddsc.so.0`/`libddscxx.so.0`. Keep FastDDS
   (`rmw_fastrtps_cpp`), as `env.sh`/`conan_env.sh` do. (ROS Humble here has no
   `rmw_cyclonedds_cpp` installed anyway.)
5. **Conan cache paths are absolute and appear in generated files / RPATH.**
   After `conan cache clean`, moving `CONAN_HOME`, or recreating packages, re-run
   `bash scripts/conan_install.sh` (and rebuild). The lock pins recipe revisions,
   but `conanrun.sh`/toolchain paths point at current cache folders.
6. Runtime env is only set for `LD_LIBRARY_PATH` (no `PATH` requirement for
   libraries). Running the ROS launch requires sourcing `env.sh` (now includes
   `conanrun.sh`) in that shell; an already-running shell from before `setup_env`
   needs to re-source it.

## 6. Reproduction

Prerequisites: Ubuntu 22.04 x86_64, ROS 2 Humble, `python3.10-venv` (now in
`setup_env.sh`'s apt list), network access to GitHub (or provide both tarball
overrides). Run from the repository root unless stated.

### 6.1 Install / regenerate the Conan environment

```bash
bash scripts/conan_install.sh
# offline/CI alternative (sha256 is still checked):
# QUADRUPED_CONAN_MUJOCO_TARBALL=/tmp/mujoco-4.2.0-linux-x86_64.tar.gz \
# QUADRUPED_CONAN_UNITREE_SDK2_TARBALL=/tmp/unitree_sdk2-be1afa825809.tar.gz \
#   bash scripts/conan_install.sh
# after editing recipes:
# CONAN_RELOCK=1 bash scripts/conan_install.sh
```

This runs `conan create` for both recipes (with their `test_package`s), creates
`conan/conan.lock` if missing/`CONAN_RELOCK=1`, and installs the consumer to
`build/conan`. Outputs include:

```
build/conan/conan_toolchain.cmake
build/conan/mujoco-config.cmake        build/conan/mujocoTargets.cmake
build/conan/unitree_sdk2-config.cmake  build/conan/unitree_sdk2Targets.cmake
build/conan/conanrun.sh                build/conan/conanrunenv-release-x86_64.sh
```

### 6.2 Minimal verification (no ROS needed)

```bash
bash scripts/conan_verify.sh
```

Expected tail: `PASS: MuJoCo 4.2.0 + unitree_sdk2 + bundled CycloneDDS loaded from
the Conan cache`. It checks `build/conan_verify/CMakeCache.txt` (`mujoco_DIR` and
`unitree_sdk2_DIR` are both `build/conan`), `readelf`, `ldd` with/without
`conanrun.sh`, then runs the model compile/step and `ChannelFactory` smoke test.

### 6.3 CMake consumer (manual)

```bash
cmake -S conan/verify -B build/conan_verify \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/build/conan/conan_toolchain.cmake" \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/conan_verify -j"$(nproc)"
source build/conan/conanrun.sh
./build/conan_verify/conan_verify
```

`conan/verify/CMakeLists.txt` mirrors real consumers:
`find_package(mujoco 4.2.0 REQUIRED)` + `target_link_libraries(... mujoco::mujoco)`;
`find_package(unitree_sdk2 REQUIRED)` + target `unitree_sdk2`.

### 6.4 colcon

```bash
# fresh checkout/copy, or remove build/ install/ log/ first (old cache cannot switch toolchains)
bash scripts/conan_install.sh
set +u; source /opt/ros/humble/setup.bash; set -u
colcon build --symlink-install \
  --packages-up-to unitree_guide_controller hardware_unitree_sdk2 keyboard_input go2_description \
  --cmake-args \
    -DCMAKE_TOOLCHAIN_FILE="$PWD/build/conan/conan_toolchain.cmake" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON
```

`bash scripts/conan_colcon.sh` is the same command with a guard that refuses to
mix toolchains in an existing cache. The integrated `scripts/build.sh` runs this
via colcon as well.

### 6.5 unitree_mujoco @ ace9423 + 4.2.0 patch

The external checkout (`~/quadruped_deps/unitree_mujoco`) with
`scripts/patches/unitree_mujoco_mujoco_4.2.0.patch` applied:

```bash
cmake -S "$HOME/quadruped_deps/unitree_mujoco/simulate" \
      -B "$HOME/quadruped_deps/unitree_mujoco/simulate/build" \
      -DCMAKE_TOOLCHAIN_FILE="$PWD/build/conan/conan_toolchain.cmake" \
      -DCMAKE_BUILD_TYPE=Release
cmake --build "$HOME/quadruped_deps/unitree_mujoco/simulate/build" --target unitree_mujoco -j"$(nproc)"
source scripts/env.sh     # now includes build/conan/conanrun.sh
```

This is what `scripts/setup_env.sh` does (it also applies the patch and configures
Go2 on `lo` / domain 1).

### 6.6 Runtime environment

```bash
source scripts/env.sh
# (conanrun.sh is already sourced by the integrated env.sh; scripts/conan_env.sh
#  remains available as a standalone helper for shells that did not use env.sh)
```

`scripts/conan_env.sh` (if used instead of the integrated env.sh) sources
`build/conan/conanrun.sh`, removes `/opt/unitree_robotics/lib` and
`/opt/mujoco/lib` from `LD_LIBRARY_PATH` (set `QUADRUPED_CONAN_KEEP_LEGACY_LD=1`
to disable), adds the conan venv to `PATH`, and defaults
`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`. Tested under `set -u` and after
`scripts/env.sh` (`evidence/conan_env_order_test.txt`).

## 7. Integration with v0.0.2 scripts and CMake

**No changes to any `CMakeLists.txt` are required.** That is a result, not a
shortcut: the recipes deliberately reproduce the existing target names and the
Conan toolchain prepends the generator folder to `CMAKE_PREFIX_PATH`.

- `hardwares/hardware_unitree_sdk2/CMakeLists.txt`:
  `find_package(unitree_sdk2 REQUIRED)` → CMakeDeps config from `build/conan`;
  `target_link_libraries(${PROJECT_NAME} unitree_sdk2)` resolves to the Conan
  target. The legacy `/opt/unitree_robotics` fallback block is still present and
  is harmless: it only appends and comes after the prepended Conan generator
  folder. Verified `unitree_sdk2_DIR=…/build/conan` in the colcon cache.
- `unitree_mujoco/simulate/CMakeLists.txt`:
  `list(APPEND CMAKE_PREFIX_PATH "/opt/unitree_robotics/lib/cmake")` was likewise
  harmless; both `mujoco_DIR` and `unitree_sdk2_DIR` resolved to `build/conan`.
- `conan/COLCON_IGNORE` is required so colcon does not discover `conan/verify`
  or the two `test_package` CMake projects as plain CMake packages. Verified with
  `colcon list`: no `conan_*` packages after adding it (before it, colcon listed
  `conan_test_mujoco`, `conan_test_unitree_sdk2`, `quadruped_conan_verify`).
- Do **not** put `conan/verify` or recipe test packages into the ROS package set.

Optional hardening (not applied here; not required for Conan to work):
1. Forbid accidental legacy fallback in `hardwares/hardware_unitree_sdk2`:
   gate the `/opt/unitree_robotics` block on a new option that defaults OFF, or
   delete it in v0.0.2 (only use `/opt` in a separate legacy checkout). The Conan
   config still wins when both exist; this is purely fail-closed.
2. In `unitree_mujoco/simulate/CMakeLists.txt`, guard
   `list(APPEND CMAKE_PREFIX_PATH "/opt/unitree_robotics/lib/cmake")` with
   `if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)` or remove it for the Conan build.
3. Keep `scripts/build.sh`'s `-DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON` if you want
   installed plugins to work with just ROS env; still source `conanrun.sh`
   (via `env.sh`) to beat any `/opt` `LD_LIBRARY_PATH`.
4. Avoid committing a root-level `conan.lock`/`conanfile.py`; the consumer lives
   in `conan/`, and `conan/COLCON_IGNORE` keeps colcon out.

Suggested/adopted wiring (for reference):
- `setup_env.sh`: after cloning/patching sources, `bash scripts/conan_install.sh`;
  build `unitree_mujoco` with `-DCMAKE_TOOLCHAIN_FILE=build/conan/conan_toolchain.cmake`.
- `build.sh`: `colcon build ... --cmake-args -DCMAKE_TOOLCHAIN_FILE=... -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON`.
- `env.sh`: remove the old `/opt/{unitree_robotics,mujoco}/lib` `LD_LIBRARY_PATH`
  loop; source `build/conan/conanrun.sh` and strip legacy `/opt` entries by default.
  The lead has implemented these in this branch; `conan_env.sh` mirrors them for
  shells that bypass the updated `env.sh`.

### Post-integration verification (2026-12-26)

After the exploratory work above, the lead integrated the Conan flow into
`scripts/env.sh`, `scripts/build.sh` and `scripts/setup_env.sh` and re-ran the real
v0.0.2 flow from the repository root:

| Check | Result |
|---|---|
| `bash scripts/setup_env.sh` → `bash scripts/build.sh` (after clearing `build/install/log`) | **PASS**: `conan create` + lock install + unitree_mujoco + 6 colcon packages built with the Conan toolchain |
| `bash scripts/run_tests.sh` (full pytest) | **29 passed** (17 static/contract + 12 MuJoCo 4.2.0 integration; runtime ~4 min 06 s); see `docs/validation/v0.0.2/README.md` |
| `bash scripts/verify_mujoco_sim.sh` | **20 / 20 PASS**, 33.4 s; see `docs/validation/v0.0.2/verify_summary.json` |
| `bash scripts/conan_verify.sh` | **PASS** (CMakeCache → `build/conan`, ldd → `~/.conan2`, runtime 4.2.0 + `ChannelFactory` on `lo`); see `docs/validation/v0.0.2/README.md` |
| `source scripts/env.sh` in bash and zsh | **PASS**: `ctypes.CDLL('libmujoco.so').mj_versionString() == 4.2.0`, `/opt` entries removed from `LD_LIBRARY_PATH` |
| Runtime linkage | `libmujoco.so.4.2.0`, `libddsc.so.0`, `libddscxx.so.0` resolve to `~/.conan2/p/b/...`; see `docs/validation/v0.0.2/runtime_linkage.txt` |

The integration also added the deterministic TROTTING start fix and per-direction
test stack restarts needed for repeatable integration tests; see the root
`README.md`, `tests/README.md` and `todo.md` for the remaining stability caveats.
The `scripts/conan_env.sh` helper is now optional; the default path is just
`source scripts/env.sh`.

## 8. What is not verified / open gaps

- **Full GUI + ROS 2 controller end-to-end with Conan-built binaries: VERIFIED
  after integration** (2026-12-26): clean `build/install/log` → `setup_env.sh` →
  `build.sh` → full pytest 29/29 (including all FSM modes, both trot directions,
  real keyboard and `ldd`/version checks) + smoke verifier 20/20 + `conan_verify`.
  Raw evidence is in `docs/validation/v0.0.2/`; per-direction logs are under
  `build/test_v002/` when regenerated.
- **Fresh machine/CI**: a clean `CONAN_HOME` and fresh workspace copy were tested
  (remote GitHub download + lock + verify). `setup_env.sh` as a whole was re-run
  successfully after integration on this machine (apt already satisfied, clean
  `build/install/log`). A completely fresh Ubuntu 22.04 image / CI run is still
  outstanding; apt package versions are not pinned.
- **Only Linux x86_64**. aarch64 untested; recipes raise `ConanInvalidConfiguration`.
- **MuJoCo payload subset**: no `libmujoco_filament.so`, `simulate`/`studio`
  binaries, models, or `bin/assets`; only C++ SDK `libmujoco` + headers + CMake
  metadata. `unitree_mujoco` needs only that subset.
- **unitree_mujoco is not packaged by Conan**; its source/patch remains external
  (pinned commit + repo patch), the Conan toolchain is injected into its CMake.
- **ConanCenter is not used**; local recipes have no `requires`. Remote
  `conancenter` may still be contacted by Conan for exact versions unless
  `--no-remote` is passed (scripts pass `--no-remote`).
- **Lock granularity**: pins recipe revisions, not package binary revisions
  (`prev`); package ids are deterministic from `os=Linux arch=x86_64` (both
  `63fead…`). If a package is missing, `--build=missing` repackages from source.
- **Absolute cache paths** in toolchain/runenv/RPATH: cache cleaning or moving
  `CONAN_HOME` requires rerunning `conan_install.sh` (and rebuilding).
- **Legacy `/opt` still exists on this machine**; `/etc/ld.so.cache` still lists
  old `libmujoco.so.3.x` and `/opt/unitree_robotics` ddsc. The Conan flow avoids
  them via `LD_LIBRARY_PATH`/RUNPATH. No `/opt` write/install is needed by the
  new flow, but a machine that has never had `/opt` installed was not separately
  tested; the clean-cache run only proves that `/opt` was not selected.
- `unitree_sdk2` native CMake config reports version `2.0.0` for direct-prefix
  users; the ConanDeps config reports `2.0.0+be1afa8`. Both are versionless from
  the current consumers' perspective.
- A package `test_package` build directory is created under the recipe folder by
  `conan create`; `conan/.gitignore` ignores it.

## 9. Evidence index (`conan/evidence/`)

| File | Shows |
|---|---|
| `environment.txt` | Ubuntu 22.04.5, GCC 11.4, CMake 3.22.1, Conan 2.36.0, profile, package refs, sha256, cache paths |
| `create_mujoco.log`, `create_unitree_sdk2.log` | `conan create` + test_package: MuJoCo 4.2.0 model step; SDK ChannelFactory init/release; package contents |
| `conan_install_clean_home.log` | **Fresh `CONAN_HOME`**, no local tarballs: downloads 29.3MB MuJoCo + 18.2MB SDK from GitHub URLs, builds both packages, uses committed lock, installs consumer |
| `conan_verify_clean_home.log` | `conan_verify.sh` passes in that clean-cache workspace (paths under `/tmp/conan_probe/conan_home_clean`) |
| `conan_verify_script.log` | `conan_verify.sh` in the repo; CMakeCache, ldd, smoke run |
| `verify_cmakecache.txt` | `mujoco_DIR` and `unitree_sdk2_DIR` = `…/build/conan`; `CMAKE_TOOLCHAIN_FILE` |
| `verify_readelf.txt`, `verify_ldd_without_conanrun.txt`, `verify_ldd_with_conanrun.txt` | `NEEDED libmujoco.so.4.2.0/libddscxx.so.0/libddsc.so.0`; RUNPATH/RUNPATH resolution into `~/.conan2`; no `/opt` or `/usr/local` |
| `verify_run_with_conanrun.log` | runtime output: version 4.2.0, `dladdr` paths, model stepped, ChannelFactory OK |
| `verify_runtime_precedence.txt` | RUNPATH vs LD_LIBRARY_PATH ordering experiments (A–F) and link line |
| `conan_env_order_test.txt` | `env.sh` then `conan_env.sh`: legacy `/opt` entries removed; `ldd` → Conan; works under `set -u` |
| `lock_create.log`, `install_consumer_with_lock.log`, `conan.lock.snapshot.txt`, `conan_relock_clean_home.log` | Lock generation/use; relock from clean cache yields same recipe revisions |
| `colcon_hardware_build.log`, `colcon_hardware_cmakecache.txt` | colcon + Conan toolchain builds `hardware_unitree_sdk2`; `unitree_sdk2_DIR=…/build/conan` |
| `colcon_hardware_readelf_build.txt`, `colcon_hardware_ldd_build.txt` | build-tree plugin has RUNPATH to Conan; ldd resolves ddsc from Conan (ROS libs need ROS env) |
| `colcon_hardware_readelf_install.txt`, `colcon_hardware_ldd_install.txt`, `colcon_hardware_ldd_install_conanrun.txt` | install strips RPATH; ROS-only env → `/opt/unitree_robotics`; ROS + conanrun → Conan |
| `colcon_hardware_dlopen.txt` | plugin `dlopen` succeeds with ROS env and with conanrun |
| `colcon_hardware_rpath_readelf.txt`, `colcon_hardware_rpath_ldd.txt` | `-DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON`: installed RUNPATH = Conan + ROS lib dirs; ldd resolves Conan without conanrun |
| `colcon_core_build.log` | core closure build via `--packages-up-to …` with Conan toolchain: **6 packages finished** |
| `conan_colcon_script.log` | `scripts/conan_colcon.sh` on a fresh workspace copy: 6 packages finished [48.8s] |
| `unitree_mujoco_420_configure.log`, `_build.log`, `_cmakecache.txt`, `_readelf.txt`, `_ldd.txt`, `_help.txt` | patched unitree_mujoco @ace9423 configures/builds with both `*_DIR=…/build/conan`; RUNPATH/ldd → Conan; `--help` prints `MuJoCo version 4.2.0` |
| `package_manifest.txt` | installed package file layout (headers, libs, symlinks, CMake metadata) |

Raw probe scripts/logs from the exploratory phase are under `/tmp/conan_probe/`.
