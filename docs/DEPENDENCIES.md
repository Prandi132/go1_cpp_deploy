# Build dependencies

Run `./setup_deps.sh` on the Linux x86_64 build host. Install CMake 3.18+ on the host as described in the README. The script fetches the other dependencies at these versions.

| Dependency | Version and upstream source | Local location |
| --- | --- | --- |
| Bootlin AArch64 glibc toolchain and sysroot | [stable 2020.08-1, GCC 9.3.0](https://toolchains.bootlin.com/releases_aarch64.html) | `toolchains/aarch64--glibc--stable-2020.08-1/` |
| Unitree Legged SDK | [Go1 commit 4539a6c](https://github.com/unitreerobotics/unitree_legged_sdk/tree/4539a6c10dfbc9781cea6fcb7d51bc6ddc6f71e1) | `deploy/thirdparty/unitree_legged_sdk/` |
| ONNX Runtime CPU for Linux ARM64 | [1.24.2](https://github.com/microsoft/onnxruntime/releases/tag/v1.24.2) | `deploy/thirdparty/onnxruntime-linux-aarch64-1.24.2/` |
| Boost headers and Program Options for Ubuntu Focal ARM64 | [1.71.0-6ubuntu6](https://ports.ubuntu.com/ubuntu-ports/pool/main/b/boost1.71/) | `deploy/thirdparty/arm64/` |
| yaml-cpp for Ubuntu Focal ARM64 | [0.6.2-4ubuntu1](https://ports.ubuntu.com/ubuntu-ports/pool/main/y/yaml-cpp/) | `deploy/thirdparty/arm64/` |
| Eigen headers | [3.4.0](https://gitlab.com/libeigen/eigen/-/releases/3.4.0) | `deploy/thirdparty/eigen3/` |

To install manually, use the archive URLs in `setup_deps.sh`. Unpack each archive's top-level directory into the indicated location. Extract all three ARM64 development packages into the same `deploy/thirdparty/arm64/` directory with `dpkg-deb --extract`.

The generated package includes ONNX Runtime and the toolchain's `libstdc++.so.6` and `libgcc_s.so.1`. The package's `licenses/` directory includes the license notices. See the [Bootlin source archive](https://toolchains.bootlin.com/downloads/releases/sources/) and [GCC releases](https://gcc.gnu.org/releases.html) for the corresponding GCC sources.
