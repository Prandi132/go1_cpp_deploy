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

本项目使用的策略由 [go1_rl_ctsmoe](https://github.com/Prandi132/go1_rl_ctsmoe) 训练和导出。其他训练项目的策略只要符合部署接口，也可以使用同一个控制器。加载器忽略 `metadata.task`，允许省略整个 `metadata`。如果声明了 `metadata.format_version`，当前支持版本 1。

请提供自包含的 `policy.onnx`，以及包含加载器所需 `deployment_model` 字段的配套 `config.yaml`。当前控制器使用形状为 `[1, 225]` 的 float32 观测（5 帧，每帧 45 维）和机身坐标系速度指令，每 20 ms 推理一次，输出 12 个关节位置动作。

如果策略接口不同，按需调整观测项、拼接顺序、缩放与历史帧、动作到关节的映射，以及推理和控制周期。导出配置适配在 `deploy/robots/go1/src/PolicyExport.cpp`，推理循环在 `deploy/robots/go1/src/State_RLBase.cpp`。完成适配后，先做离线检查和仿真验证，再上真机。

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

`uname -m` 应显示 `aarch64` 或 `arm64`。离线检查会分别加载四档策略并执行一次 CPU 推理，期间不会向电机发送指令。只检查右档可运行 `./run.sh check right`，检查单独的导出目录可运行 `./run.sh check /path/to/export`。

## 4. 启动控制并使用遥控器

### 启动脚本前，先用原装遥控器切换模式

1. 给 Go1 开机，确认原装遥控器已连接。让 Go1 位于平坦地面，确保四腿周围没有人或障碍物，把摇杆回中。
2. 如果 Go1 正站立，按住 **L2** 再按 **A**，松开按键，等机身完全趴稳。
3. 趴稳后，同时按下 **L1 + L2 + Start**，进入允许关节级控制的 LowLevel 模式，然后松开所有按键。如果遥控器反应与说明不同，先核对该机型和固件的操作方式。[Unitree 官方 Go1 低层控制说明](https://github.com/unitreerobotics/unitree_ros_to_real#run-the-package)
4. 首次联调时，用稳定的支架或吊带承托机身，让四腿能自由活动。人员远离四腿，确认没有其他程序在发送低层指令，再启动本控制器。

电机控制板默认地址为 `192.168.123.10:8007`，本机监听端口为 `8090`。需要调整时编辑 `config/config.yaml`。SSH 登录使用机载电脑自己的地址。

在 Go1 机载电脑的部署目录中启动控制器。

```bash
./run.sh hardware
```

等待终端显示 `Go1 LowState ready`。这表示程序已经收到有效的低层反馈，并以 Passive 状态启动。如果终端一直等待 `LowState`，用 Ctrl+C 停止程序，检查机器人模式和网络。遥控器摇杆保持回中，先按 A 站立并等姿态稳定，再用 Start + 方向键选策略。先从零指令开始，确认动作正常后再轻推摇杆。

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

低层反馈超时或策略运行中检测到机身姿态异常时，控制器会回到 Passive。UDP 发包路径直接下发状态生成的关节目标和 PD 增益，SDK 功率保护与位置限幅均未启用。

## 配置和目录

| 路径 | 用途 |
| --- | --- |
| `deploy/robots/go1/` | Go1 控制程序入口、LowLevel UDP 通信、策略状态和启动脚本 |
| `deploy/include/` | 共用状态机、观测处理、动作转换和推理代码 |
| `config/config.yaml` | UDP 地址、站蹲控制、固定速度指令和分档设置 |
| `config/velocity_commands.yaml` | 四档各自的常规和 RT Boost 速度范围 |
| `policies/` | 本地 ONNX 策略和对应的导出元数据 |

在 Go1 上更换策略时，把新导出的 ONNX 和 YAML 一起替换到对应档位，离线检查后再重启控制器。若希望后续打包保留策略或配置的修改，也要同步更新源码工作区。

### 默认常规与 Boost 速度

上、下、左、右四档在 `config/velocity_commands.yaml` 中默认使用同一组范围。按住 RT（R2）使用 Boost，松开恢复常规范围。下表是机身坐标系下的速度指令范围。右档还对前后速度指令施加 1 m/s² 的加速和减速限制。

| 速度指令 | 常规范围 | RT Boost 范围 |
| --- | --- | --- |
| 前后 `vx`（m/s） | −1 到 +1 | −2 到 +2 |
| 横移 `vy`（m/s） | −1 到 +1 | −0.5 到 +0.5 |
| 偏航角速度 `wz`（rad/s） | −2 到 +2 | −1 到 +1 |

将某档的 `boost.enabled` 设为 `false`，该档按住 RT 时仍使用常规范围。修改后可用 `./run.sh check down` 查看下档生效范围，也可以把 `down` 换成其他方向。

### CSV 日志

随包配置默认关闭两类 CSV 日志。编辑部署目录中的 `config/config.yaml`，把下面的字段合并到对应档位已有的配置中，保留该档的其他设置。以下示例在下档开启两类日志。

```yaml
FSM:
  Velocity_Down:
    logging:
      enabled: true
      dt: 0.01
    inference_logging:
      enabled: true
```

要关闭某类日志，将对应的 `enabled` 设为 `false`。下档和右档关闭逐帧日志时要保留显式的 `inference_logging.enabled: false`，因为省略该设置时这两档会默认开启。修改后重启控制器。

| `policies/<档位>/logs/` 下的文件 | 记录内容 |
| --- | --- |
| `run_data_*.csv` | 目标关节角和实测关节角、关节速度、估算力矩、温度、IMU、足端力和触地标志、原始摇杆和固定指令，以及模型提供的权重和隐变量。用 `logging.dt` 设置反馈采样间隔，单位为秒。 |
| `inference_*.csv` | 每个记录到的推理帧包含实际送给策略的 `vx, vy, wz`、225 维观测、12 维模型动作、12 个关节目标，以及推理开始和首次发送时间。如果该帧的目标没被发送，首次发送时间留空。 |

用 CSV 分析关节跟踪时，先对齐关节顺序。反馈日志中的 `q_des` 按策略关节顺序排列，`q`、`dq`、`tau` 和 `temp` 按 SDK 电机顺序排列。

## 来源与许可证

状态机和部署管理器移植自 wty-yy 的 Go2 部署项目，其中也使用了 Unitree RL Lab 的代码。[上游源码](https://github.com/wty-yy/unitree_cpp_deploy/tree/4f71bf3d7133f3f20f1a4830730d30bb0d63c91e) · [项目许可证](LICENSE) · [Unitree RL Lab 许可证](docs/unitree-rl-lab-license.txt) · [第三方依赖](docs/DEPENDENCIES.md)
