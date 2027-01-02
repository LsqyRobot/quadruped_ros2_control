#!/usr/bin/env bash
# Optional OCS2 / MuJoCo overlay. Keep the Go2 workspace and system packages intact.
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
root="$(realpath -m "${WHEEL_ARM_BUILD_DIR:-$PWD/build/rsi/door}")"
deps="$root/deps"
jobs="${WHEEL_ARM_JOBS:-3}"
mkdir -p "$deps"
revision=930e3f4438b9e4cb5c191e39280e7307984dbda7
sha=aaf3cbc30dc65aa582a8b0f52255563894f2934a12f8b7bb31ed8aca115b2022
export CMAKE_PREFIX_PATH="$deps/install:${CMAKE_PREFIX_PATH:-}"

if [[ ! -f "$deps/install/lib/libocs2_ddp.so" || "$(cat "$deps/built" 2>/dev/null || true)" != "$revision" ]]; then
  archive="${OCS2_ARCHIVE:-$deps/ocs2.tar.gz}"
  if [[ ! -f "$archive" ]]; then
    curl --fail --location --retry 3 --max-time 600 \
      "https://codeload.github.com/leggedrobotics/ocs2/tar.gz/$revision" -o "$deps/download.tar.gz"
    archive="$deps/download.tar.gz"
  fi
  echo "$sha  $archive" | sha256sum --check --strict
  if [[ "$archive" == "$deps/download.tar.gz" ]]; then
    mv "$archive" "$deps/ocs2.tar.gz"
    archive="$deps/ocs2.tar.gz"
  fi
  mkdir -p "$deps/source"
  tar -xzf "$archive" --strip-components=1 -C "$deps/source"
  # GCC 11 needs the defining header of std::size_t in this upstream revision.
  sed -i -e '/^#include <cassert>/a #include <cstddef>' -e 's/for (size_t k/for (std::size_t k/' \
    "$deps/source/ocs2_core/include/ocs2_core/integration/TrapezoidalIntegration.h"
  for pkg in ocs2_thirdparty ocs2_core ocs2_oc ocs2_mpc ocs2_test_tools/ocs2_qp_solver ocs2_ddp; do
    dir="$deps/build/${pkg##*/}"
    cmake -S "$deps/source/$pkg" -B "$dir" -DCMAKE_INSTALL_PREFIX="$deps/install" \
      -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_SHARED_LIBS=ON
    cmake --build "$dir" --parallel "$jobs"
    cmake --install "$dir" > "$dir/install.log"
  done
  echo "$revision" > "$deps/built"
fi

# Other isolated simulations may reuse this pinned OCS2 prefix without building AS2-W.
if [[ "${1:-}" == --deps-only ]]; then exit 0; fi

cmake -S controllers/ocs2_wheel_arm_controller -B "$root/build" \
  -DCMAKE_INSTALL_PREFIX="$root/install" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON -DBUILD_TESTING=ON \
  -Dmujoco_DIR="${mujoco_DIR:-$PWD/build/conan}"
cmake --build "$root/build" --parallel "$jobs"
cmake --install "$root/build"
touch "$root/install/.wheel_arm_built"
