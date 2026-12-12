# XT-STCAR · N10

运行在 Muse Pi Pro（SpacemiT K1）上的 RISC-V 轻量无人车程序。这个仓库从 2026 年全国总决赛实际使用的 **1 号程序**（`19c012f`）独立整理，面向 LSLIDAR N10。仓库包含 Rust 比赛控制器、ROS 2 硬件节点、网页驾驶台和闭环仿真器。

## 国赛路线

![8 × 4 米赛道的蓝线参考轨迹，标有三只锥桶、通道和停车区](docs/figures/national-final-blue.png)

图中蓝线是控制器的参考路线。以发车区所在的场地左下角为原点，沿发车方向为 x 正向，左侧为 y 正向。车辆在斑马线前停车，随后从右桶外侧绕过，经中桶下方转向左桶，进入灯区停车，放行后沿终点直道入区。

| 赛道元素 | 坐标或尺寸 |
| --- | --- |
| 外框与通道 | 场地 8.00 × 4.00 m，两端通道净宽 0.90 m |
| 斑马线 | x 为 2.800–3.097 m，白条宽度和间距均为 0.105 m |
| 右桶、中桶、左桶 | (6.0, 2.2)、(4.0, 2.0)、(2.0, 1.8) m |
| 终点直道 | 内隔板端点 (4.8, 3.1) m，终点区左下角 (7.2, 3.1) m |

[赛道坐标与尺寸图](docs/figures/national-final-field.png) · [地图参数](config/race-field-map.json) · [参考路径生成](route-engine/src/race_field_path.rs)

## 实车记录

团队使用 1 号程序获得全国总决赛**国家一等奖**，在一等奖队伍中排名第二，最终登记有效用时 **15.13 秒**。这是参赛版本的成绩。当前 N10 适配版完成了本地编译和离线验证，尚未做整车实测。

2026 年 12 月 6 日留存的第 11–15 轮记录均包含终点区停车事件。现场成绩没有对应到具体一轮。下表按控制器的 `first_pass` 和 `second_pass` 两个事件所用的雷达接收时间计算绕行分段。

| 轮次 | 右桶绕出至左桶绕出 | IMU 样本数 | 雷达收包至决策开始均值 |
| --- | ---: | ---: | ---: |
| 11 | 3.394 s | 2,122 | 1.35 ms |
| 12 | 3.493 s | 2,150 | 1.34 ms |
| 13 | 3.497 s | 2,521 | 1.34 ms |
| 14 | 3.493 s | 2,488 | 1.31 ms |
| 15 | 3.696 s | 2,406 | 1.28 ms |

五轮绕行分段平均 **3.514 s**，样本标准差 110 ms。11,687 条 IMU 样本中校验错误为 0。按扫描次数加权，雷达收包至决策开始平均 1.33 ms，这段时间不含雷达整圈采样、决策执行和舵机响应。

## 感知与控制

- **定位与绕桶**　[地图定位器](route-engine/src/race_field_map.rs)用 IMU 预测运动，用雷达的挡板、开口和锥桶观测修正位姿。雷达约束不足时，[视觉定位](route-engine/src/race_cam_loc.rs)利用可见的场地边界补充约束。
- **停车与放行**　Rust 在 CPU 上处理相机画面。[斑马线识别](route-engine/src/race_crosswalk_vision.rs)提取条纹并估计距离。[灯区控制](route-engine/src/maneuver_light.rs)结合入口挡板和灯架定位停车区，[灯珠识别](route-engine/src/traffic_lamp.rs)区分黑框内两端灯罩的亮灯状态。
- **底盘保护**　比赛程序保留 1 号的发车条件、底盘 Guard、实测车身轮廓外 8 cm 近障保护和终点端板测距回退。

### N10 接线与校准

| 项目 | 本版设置 |
| --- | --- |
| 雷达串口 | 230400 波特，58 字节单回波包，每包 16 个角度采样 |
| 设备选择 | 雷达优先使用 `/dev/xt-stcar/lidar` 或 `/dev/laser`，再按 USB 设备特征查找 |
| 整圈输出 | 每圈 360 个方位，保留原始距离与校正距离 |
| 安装修正 | 距离 −0.020 m，方位顺时针偏移 5 格 |

比赛进程和驾驶台共用 [N10 解码器](crates/robot-core/src/protocol/n10.rs) 和 [安装校准](config/lidar-calibration.json)。校准来自原车安装位。重新安装后，应在静止状态用已知距离的正面挡板核对前向与测距。更换 USB 转接板时，先检查设备链接实际指向的串口。

## 车端安装

目标环境为 K1 的 RISC-V 64 位 Linux、用户级 systemd 和安装在 `/opt/ros/humble` 的 ROS 2 Humble（Fast DDS）。驾驶台使用 Python 3、OpenCV 和 NumPy，系统需提供 `ip`、`fuser` 和 `taskset`。普通用户需要串口与视频设备访问权限。请先确认底盘、IMU、N10 和 USB 相机可用，且没有其他服务占用这些设备或 8081 端口。

从 [Releases](https://github.com/kxkxkxa767/XT-STCAR-N10/releases) 下载 `xt-stcar-n10-k1.tar.gz` 和 `SHA256SUMS.txt`，在车端同一目录下执行。

```sh
sha256sum -c SHA256SUMS.txt
tar -xzf xt-stcar-n10-k1.tar.gz
cd xt-stcar-n10-k1
python3 install-n10.py --verify-only
python3 install-n10.py
systemctl --user daemon-reload
systemctl --user enable --now xt-stcar-n10-console.service
export PATH="$HOME/.local/bin:$PATH"
```

安装器将程序放入 `~/xt-stcar-n10/releases/`，通过 `current` 切换版本，在 `~/.local/bin/` 创建入口。安装过程不发车。更新后执行 `systemctl --user restart xt-stcar-n10-console.service` 让驾驶台使用新版。驾驶台默认锁定，端口为 8081。仅在可信网络使用，保管好车端 `~/xt-stcar-n10/access.json` 中的访问码。

### 静态检查

```sh
start --show
~/xt-stcar-n10/current/route-engine peripherals
start --check-only
```

`--show` 查看所选程序、地图及校准。`peripherals` 显示各外设实际节点。`--check-only` 在后台执行一轮锁定检查，不解锁底盘。检查期间驾驶台暂时让出设备，完成后自动恢复。用以下命令查看本轮进度和最近的结果。

```sh
start --status
journalctl --user -u xt-stcar-n10-race.service -n 40 --no-pager
```

每轮在 `~/xt-stcar-n10/n10-trial*` 下单独保存记录。`helper-result.json` 汇总启动、退出与驾驶台恢复情况，`run/summary.json` 记录比赛进程结果，`run/feedback.jsonl` 可用于复查传感器与控制回执。

### 发车

**以下命令会让车辆在满足原有发车条件后自动起步。** 请先确认静态检查已结束、车辆摆放正确、赛道清空并备好遥控接管。

```sh
start
```

运行中可用 `start --stop` 请求停止本轮。关闭终端不会停止后台任务。

## 在开发机上验证

仓库通过 [rust-toolchain.toml](rust-toolchain.toml) 固定 Rust 1.97.1。以下命令在仓库根目录执行。串口自测只使用临时伪终端，分别验证内置校准、随程序安装的校准和显式配置。

```sh
cargo test --release --locked --workspace
cargo test --release --locked --manifest-path route-engine/Cargo.toml
cargo test --release --locked --manifest-path tools/scan-geometry/Cargo.toml --all-targets
cargo build --release --locked --bin vehicle-bridge
python3 scripts/check-n10.py
```

### 闭环仿真

```sh
mkdir -p work
cargo run --release --locked --manifest-path tools/scan-geometry/Cargo.toml \
  --example surface_sim -- config/national-final-sim.json work/run-01
```

每次使用新的输出目录。`summary.json` 记录是否完成各阶段、停车位置和接触情况，`decisions.jsonl` 和 `steering.jsonl` 可用于逐条比较控制输出。

默认场景完成了三桶蓝线和各处停车，未报告接触。用相同输入对照参赛控制器，10 组仿真的决策和转向记录逐条相同。严重缺束和噪点条件下仍有未完成的场景，实车表现需要结合安装位置与现场环境复核。

### 从源码交叉编译

构建机需要 `cargo-zigbuild 0.23.4`、`Zig 0.15.2`、目标板 ROS 2 Humble 的头文件、库与 IDL，以及 `rosidl` 和 `rosidl_rust` 源码。生成接口使用 `empy 3.3.4` 和 `lark 1.2.2`。本次使用的源码版本分别为 `02a3de8` 和 `19d5781`。

将 `ROS_PREFIX` 指向目标板 sysroot 内的 Humble 安装目录，`ROSIDL_SRC` 和 `ROSIDL_RUST_SRC` 分别指向两个源码目录。确认 `cargo-zigbuild` 和 `zig` 在 `PATH` 中。

```sh
python3 scripts/ros2-generate-rust.py \
  --ros-prefix "$ROS_PREFIX" --rosidl "$ROSIDL_SRC" \
  --rosidl-rust "$ROSIDL_RUST_SRC" --output work/interfaces
python3 scripts/build-ros2-race.py \
  --ros-prefix "$ROS_PREFIX" --interfaces work/interfaces
```

脚本检查控制器、驾驶台桥接程序的 RISC-V ELF、动态库依赖和 glibc 版本，生成 `dist/xt-stcar-n10-k1.tar.gz` 和逐文件哈希清单。
