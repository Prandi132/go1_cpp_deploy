#!/usr/bin/env bash
# Cross-compile and package the Go1 ARM64 controller in this workspace.
# Usage: ./build.sh
set -euo pipefail

prune_backups() {
    local record backup
    local kept=0
    find "$1" -mindepth 1 -maxdepth 1 -type d -name 'previous.??????' -printf '%T@ %p\0' |
        sort -z -nr |
        while IFS= read -r -d '' record; do
            backup="${record#* }"
            [[ "${backup##*/}" =~ ^previous\.[A-Za-z0-9]{6}$ && -f "$backup/go1_deploy/bin/go1_ctrl" ]] || continue
            if (( kept < 2 )); then
                kept=$((kept + 1))
            else
                rm -rf -- "$backup" || return 1
            fi
        done
}

if [[ "${1:-}" == "--help" ]]; then
    printf 'Usage: %s\nBuild a Linux ARM64 deployment package under dist/go1_deploy/.\n' "$0"
    exit 0
fi
if (( $# )); then
    printf 'Usage: %s\n' "$0" >&2
    exit 2
fi

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source="$root/deploy/robots/go1"
vendor="$root/deploy/thirdparty"
cmake="$root/toolchains/host-cmake/cmake/data/bin/cmake"
toolchain="$root/toolchains/aarch64--glibc--stable-2020.08-1"
sysroot="$toolchain/aarch64-buildroot-linux-gnu/sysroot"
ort="$vendor/onnxruntime-linux-aarch64-1.24.2"
build="$root/build/aarch64"
dist="$root/dist"
package="$dist/go1_deploy"

if [[ "$(uname -s)-$(uname -m)" != "Linux-x86_64" ]]; then
    printf 'This build workspace contains Linux x86_64 build tools.\n' >&2
    exit 1
fi
if [[ ! -x "$cmake" ]]; then
    cmake="$(command -v cmake)" || {
        printf 'CMake 3.18 or newer is required. See README.md.\n' >&2
        exit 1
    }
fi
if [[ ! -x "$toolchain/bin/aarch64-buildroot-linux-gnu-g++" ||
      ! -f "$vendor/unitree_legged_sdk/lib/cpp/arm64/libunitree_legged_sdk.a" ||
      ! -e "$ort/lib/libonnxruntime.so.1" ||
      ! -f "$vendor/eigen3/Eigen/Core" ||
      ! -f "$vendor/arm64/usr/include/boost/version.hpp" ||
      ! -f "$vendor/arm64/usr/lib/aarch64-linux-gnu/libboost_program_options.a" ||
      ! -f "$vendor/arm64/usr/lib/aarch64-linux-gnu/libyaml-cpp.a" ]]; then
    printf 'Build dependencies are missing. Run ./setup_deps.sh first.\n' >&2
    exit 1
fi
for direction in up down left right; do
    for name in policy.onnx config.yaml; do
        if [[ ! -s "$root/policies/$direction/$name" ]]; then
            printf 'Missing policy file: %s\n' "$root/policies/$direction/$name" >&2
            exit 1
        fi
    done
done

mkdir -p "$build" "$dist"
exec 9>"$root/build/.lock"
flock 9
"$cmake" -S "$source" -B "$build" -G "Unix Makefiles" \
    -DCMAKE_TOOLCHAIN_FILE="$root/toolchains/linux-aarch64.cmake" -DCMAKE_BUILD_TYPE=Release
"$cmake" --build "$build" --parallel "${JOBS:-$(nproc)}"

stage="$(mktemp -d "$dist/.go1_deploy.XXXXXX")"
trap 'rm -rf -- "$stage"' EXIT
chmod 755 "$stage"
install -d "$stage/bin" "$stage/lib" "$stage/config" "$stage/licenses"
install -m 755 "$build/go1_ctrl" "$stage/bin/go1_ctrl"
install -m 755 "$source/run.sh" "$stage/run.sh"
install -m 644 "$root/config/config.yaml" "$stage/config/config.yaml"
install -m 644 "$root/config/velocity_commands.yaml" "$stage/config/velocity_commands.yaml"
for direction in up down left right; do
    install -D -m 644 "$root/policies/$direction/config.yaml" "$stage/policies/$direction/config.yaml"
    install -m 644 "$root/policies/$direction/policy.onnx" "$stage/policies/$direction/policy.onnx"
done
install -m 644 "$ort/lib/libonnxruntime.so.1" "$stage/lib/libonnxruntime.so.1"
install -m 644 "$sysroot/usr/lib/libstdc++.so.6" "$stage/lib/libstdc++.so.6"
install -m 644 "$sysroot/lib/libgcc_s.so.1" "$stage/lib/libgcc_s.so.1"

install -m 644 "$root/README.md" "$root/README.zh-CN.md" "$root/LICENSE" "$stage/"
install -D -m 644 "$root/docs/DEPENDENCIES.md" "$stage/docs/DEPENDENCIES.md"
install -m 644 "$root/docs/unitree-rl-lab-license.txt" "$stage/docs/"
install -m 644 "$root/LICENSE" "$stage/licenses/project.txt"
install -m 644 "$root/docs/unitree-rl-lab-license.txt" "$stage/licenses/unitree-rl-lab.txt"
install -m 644 "$vendor/unitree_legged_sdk/LICENSE" "$stage/licenses/unitree-legged-sdk.txt"
install -m 644 "$ort/LICENSE" "$stage/licenses/onnxruntime.txt"
install -m 644 "$ort/ThirdPartyNotices.txt" "$stage/licenses/onnxruntime-third-party.txt"
install -m 644 "$vendor/arm64/usr/share/doc/libboost1.71-dev/copyright" "$stage/licenses/boost.txt"
install -m 644 "$vendor/arm64/usr/share/doc/libyaml-cpp-dev/copyright" "$stage/licenses/yaml-cpp.txt"
install -m 644 "$vendor/licenses/"*.txt "$root/docs/DEPENDENCIES.md" "$stage/licenses/"

previous=""
if [[ -e "$package" || -L "$package" ]]; then
    previous="$(mktemp -d "$root/build/previous.XXXXXX")"
    mv -T -- "$package" "$previous/go1_deploy"
fi
if ! mv -T -- "$stage" "$package"; then
    if [[ -n "$previous" ]]; then
        mv -T -- "$previous/go1_deploy" "$package"
    fi
    exit 1
fi
if ! prune_backups "$root/build"; then
    printf 'Could not remove all older deployment backups.\n' >&2
fi
printf 'Go1 ARM64 deployment package: %s\n' "$package"
if [[ -n "$previous" ]]; then
    printf 'Previous package: %s/go1_deploy\n' "$previous"
fi
