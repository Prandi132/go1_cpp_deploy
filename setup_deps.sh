#!/usr/bin/env bash
# Download build dependencies for the Linux x86_64 host and Go1 ARM64 target.
# Usage: ./setup_deps.sh
set -euo pipefail

if [[ "$(uname -s)-$(uname -m)" != Linux-x86_64 ]]; then
    printf 'Run this script on a Linux x86_64 build host.\n' >&2
    exit 1
fi

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
vendor="$root/deploy/thirdparty"
toolchain="aarch64--glibc--stable-2020.08-1"
sdk_commit="4539a6c10dfbc9781cea6fcb7d51bc6ddc6f71e1"
ort="onnxruntime-linux-aarch64-1.24.2"
ubuntu_pool="https://ports.ubuntu.com/ubuntu-ports/pool/main"
mkdir -p "$vendor" "$root/toolchains"
work="$(mktemp -d "$root/.go1-deps.XXXXXX")"
trap 'rm -rf -- "$work"' EXIT

download() {
    printf 'Downloading %s\n' "${1##*/}"
    curl --fail --location --silent --show-error --retry 3 --connect-timeout 15 "$1" -o "$2"
}

install_archive() {
    local url="$1" destination="$2" required_file="$3" checksum="${4:-}"
    [[ -e "$destination/$required_file" ]] && return 0
    local archive="$work/dependency.tar" unpacked="$work/unpacked"
    download "$url" "$archive"
    if [[ -n "$checksum" ]]; then
        printf '%s  %s\n' "$checksum" "$archive" | sha256sum --check --status
    fi
    mkdir "$unpacked"
    tar -xf "$archive" --strip-components=1 -C "$unpacked"
    if [[ ! -e "$unpacked/$required_file" ]]; then
        printf 'Unexpected archive layout: %s\n' "$url" >&2
        exit 1
    fi
    mkdir -p "$destination"
    cp -a "$unpacked/." "$destination/"
    rm -r -- "$unpacked"
}

install_archive \
    "https://toolchains.bootlin.com/downloads/releases/toolchains/aarch64/tarballs/$toolchain.tar.bz2" \
    "$root/toolchains/$toolchain" bin/aarch64-buildroot-linux-gnu-g++ \
    8ab7a2f17cb96621b048ab0a872650dd62faa54cd74c961b9902b8c04bff7dd1
install_archive \
    "https://codeload.github.com/unitreerobotics/unitree_legged_sdk/tar.gz/$sdk_commit" \
    "$vendor/unitree_legged_sdk" lib/cpp/arm64/libunitree_legged_sdk.a
install_archive \
    "https://github.com/microsoft/onnxruntime/releases/download/v1.24.2/$ort.tgz" \
    "$vendor/$ort" lib/libonnxruntime.so.1
install_archive \
    "https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz" \
    "$vendor/eigen3" Eigen/Core

install_deb() {
    local url="$1" required_file="$2"
    [[ -e "$vendor/arm64/$required_file" ]] && return 0
    download "$url" "$work/dependency.deb"
    dpkg-deb --extract "$work/dependency.deb" "$vendor/arm64"
}

install_deb \
    "$ubuntu_pool/b/boost1.71/libboost1.71-dev_1.71.0-6ubuntu6_arm64.deb" \
    usr/include/boost/version.hpp
install_deb \
    "$ubuntu_pool/b/boost1.71/libboost-program-options1.71-dev_1.71.0-6ubuntu6_arm64.deb" \
    usr/lib/aarch64-linux-gnu/libboost_program_options.a
install_deb \
    "$ubuntu_pool/y/yaml-cpp/libyaml-cpp-dev_0.6.2-4ubuntu1_arm64.deb" \
    usr/lib/aarch64-linux-gnu/libyaml-cpp.a

printf 'Go1 build dependencies are ready.\n'
