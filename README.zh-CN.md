# Go1 C++ 实机部署

[English](README.md)

本项目在 Unitree Go1 的 Linux ARM64 机载电脑上运行 Go1 RL Lab 运动策略，通过 Go1 Legged SDK 的 LowLevel UDP 接口控制电机。控制器沿用 Go2 部署项目的状态机结构，使用 ONNX Runtime 推理，可用原装遥控器切换四个策略槽位。[Go2 C++ 部署项目](https://github.com/wty-yy/unitree_cpp_deploy/tree/go2)

## 1. 下载构建依赖

在 **Linux x86_64** 电脑上交叉编译。Go1 机载电脑需要运行 **Linux ARM64**，glibc 版本至少为 2.27，并使用支持 Go1 LowLevel UDP 的固件。

在编译电脑上克隆仓库并安装依赖。

```bash
git clone https://github.com/Prandi132/go1_cpp_deploy.git
cd go1_cpp_deploy
sudo apt update
sudo apt install -y ca-certificates curl cmake make util-linux dpkg bzip2 xz-utils
cmake --version
./setup_deps.sh
```

构建要求 CMake 3.18 或更新版本。如果系统提供的版本太旧，可在虚拟环境中安装，并在执行 `./build.sh` 时保持该环境激活。

```bash
sudo apt install -y python3-venv
python3 -m venv .venv
source .venv/bin/activate
python -m pip install 'cmake>=3.18,<5'
```

`setup_deps.sh` 会将 Bootlin ARM64 工具链、Go1 Legged SDK、ARM64 版 ONNX Runtime、Eigen、Boost 和 yaml-cpp 下载到仓库中。Go1 机载电脑直接使用部署包内的运行库。[依赖版本和下载来源](docs/DEPENDENCIES.md)

## 2. 放入策略并编译

将同一次导出的 `policy.onnx` 和 `config.yaml` 一起放入对应目录。仓库提供四个空槽位。如果只有一个策略，可以用同一份导出文件填充四档。

| 遥控器快捷键 | 策略目录 |
| --- | --- |
| Start + 上 | `policies/up/` |
| Start + 左 | `policies/left/` |
| Start + 下 | `policies/down/` |
| Start + 右 | `policies/right/` |

支持 Go1 RL Lab 中 `go1-flat`、`go1-mixed` 和 `go1-mixed-moe-cts` 任务的自包含 ONNX 导出。控制器读取导出的部署元数据，每 20 ms 接收一个形状为 `[1, 225]` 的 float32 观测（5 帧，每帧 45 维），并输出 12 个关节动作。

如果用同一个策略填充四档，可将下面的路径替换为你的导出目录。

```bash
export_dir="/absolute/path/to/exported"
for slot in up left down right; do
    cp "$export_dir"/{policy.onnx,config.yaml} "policies/$slot/"
done
./build.sh
```

编译完成后，整个 **`dist/go1_deploy/`** 都要复制到 Go1。它包含 ARM64 控制程序、运行库、配置、策略和启动脚本。再次构建成功后，脚本在 `build/previous.*/` 下保留最近两份旧部署包。

## 3. 复制到 Go1 并检查

打开 Go1 电源，连接编译电脑和 Go1 机载电脑。在编译电脑上，将 `GO1_ONBOARD_IP` 替换为机载电脑的 SSH 地址，然后复制部署包。

```bash
GO1_HOST="GO1_ONBOARD_IP"
scp -r dist/go1_deploy "unitree@$GO1_HOST:~/"
ssh "unitree@$GO1_HOST"
```

登录 Go1 后，检查机载系统和策略。

```bash
cd ~/go1_deploy
uname -m
getconf GNU_LIBC_VERSION
./run.sh check
```

`uname -m` 应显示 `aarch64` 或 `arm64`。离线检查会分别加载四档策略并执行一次 CPU 推理，期间不会向电机发送指令。只检查右档时可运行 `./run.sh check right`。

## 4. 启动控制并使用遥控器

首次测试时支撑 Go1，让四腿远离人员和障碍物。按固件说明将 Go1 切换到 Basic／LowLevel 模式，确保此程序独占低层 UDP 控制接口。默认电机控制板地址为 `192.168.123.10:8007`，本机监听端口为 `8090`。如果现场网络不同，在 `config/config.yaml` 中修改。复制文件和 SSH 登录使用机载电脑的地址。[Unitree Go1 SDK 和固件要求](https://github.com/unitreerobotics/unitree_legged_sdk/tree/go1)

在 Go1 中运行控制器，等终端显示 `Go1 LowState ready`。此时控制器处于 Passive。

```bash
./run.sh hardware
```

| 遥控器操作 | 功能 |
| --- | --- |
| A | 在 Passive 下起立。站立或执行策略时开始下蹲，下蹲完成后进入 Passive。 |
| B | 直接切回 Passive 阻尼模式。 |
| Start + 方向键 | 站立后进入对应策略，或在策略运行中切换。 |
| 左摇杆 | 在策略模式下控制前后速度和横移速度。 |
| 右摇杆左右 | 在策略模式下控制偏航角速度。 |
| Y | 在策略模式下启动或停止配置好的固定速度指令。 |
| 按住 RT（R2） | 使用当前档位的 Boost 范围，松开后恢复常规范围。 |

正常退出时，先松开摇杆，按 A 下蹲，等终端显示 `Passive` 后在运行控制器的终端按 Ctrl+C。如果需要在 SSH 断开后继续运行，先在 Go1 上执行 `tmux new -s go1`，再在会话中启动控制器。重新登录后用 `tmux attach -t go1` 回到控制终端。机载电脑和 Go1 电机控制板之间的连接需要保持畅通。

## 配置和目录

| 路径 | 用途 |
| --- | --- |
| `deploy/robots/go1/` | Go1 控制程序入口、LowLevel UDP 通信、策略状态和启动脚本 |
| `deploy/include/` | 共用状态机、观测处理、动作转换和推理代码 |
| `config/config.yaml` | UDP 地址、站蹲控制、固定速度指令和分档设置 |
| `config/velocity_commands.yaml` | 四档各自的常规和 RT Boost 速度范围 |
| `policies/` | 本地 ONNX 策略和对应的导出元数据 |
| `docs/DEPLOY.md` | 实机操作和配置说明，也会随部署包复制 |

默认配置关闭 CSV 记录。更换策略时，可以在机载电脑的部署目录中同时替换对应档位的 ONNX 和 YAML。调整手柄速度范围时，编辑部署目录下的 `config/velocity_commands.yaml`。改完后执行离线检查并重启控制器。如果希望下次打包保留修改，也要更新源码工作区内的对应文件。

## 来源与许可证

状态机和部署管理器移植自 wty-yy 的 Go2 部署项目，其中也使用了 Unitree RL Lab 的代码。[上游源码](https://github.com/wty-yy/unitree_cpp_deploy/tree/4f71bf3d7133f3f20f1a4830730d30bb0d63c91e) · [项目许可证](LICENSE) · [Unitree RL Lab 许可证](docs/unitree-rl-lab-license.txt) · [第三方依赖](docs/DEPENDENCIES.md)
