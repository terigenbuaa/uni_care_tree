# Go2 EDU：深度相机识别灭火器、接近并连续绕行

## 当前里程碑

`v0.2.0-m1` 已在 Go2 EDU 实机上连续两次完成带底层避障的灭火器双圈绕行：累计 `710.5°`，遇到底层避障压停时自动朝已记住的目标转向，然后继续绕行，最后发送零速度退出。

- [M1 双圈实机里程碑记录](docs/milestones/M1_TWO_LAP_AVOIDANCE_ORBIT.md)
- [上机操作与排错说明](docs/OPERATIONS.md)
- [版本变更记录](CHANGELOG.md)

当前推荐的简单实机入口位于机器狗 `/home/unitree/unitree-simple-orbit`：

```bash
cd /home/unitree/unitree-simple-orbit
bash scripts/run_observe.sh eth0
# 确认识别与距离后按 Ctrl+C，再运行：
./scripts/run_simple_orbit.sh --interface eth0
```

默认 `complete_angle_deg=710.0`，即两圈验收配置。简单入口使用原厂 `ObstaclesAvoidClient`，并在启动时确认底层避障为开启状态。

本项目使用 Go2 EDU 前部 Intel RealSense D435i 的彩色画面识别红色柱状目标，并使用与彩色画面对齐的深度图测量目标距离。机器狗先接近到灭火器前方约 0.60 米，再以切向运动为主完成配置的绕行角度（当前为两圈）。轨迹不要求是严格圆形；目标短暂离开相机视野时，程序使用 Go2 的 `rt/lf/sportmodestate` 位姿和已锁定的目标 `odom` 坐标继续预测。

当前版本不使用雷达，也不包含仿真输入。默认是安全的**观察模式**：只读取 D435i、输出识别/测距日志并保存标注图，不初始化运动接口。

## 原有完整控制器（保留）

以下观察/真实运动模式是项目原有的完整、安全门控制器说明，继续保留用于调试。M1 里程碑实机验收使用的是上面的 `run_simple_orbit.sh` 简单入口。

### 观察模式（先运行）

```bash
cd /home/unitree/unitree-simple-orbit
bash scripts/run_observe.sh eth0
```

观察模式会：

- 打开 D435i 彩色流和深度流（640×480、30 FPS）；
- 把深度图对齐到彩色图；
- 在最大红色柱状轮廓内部取深度，并进行多帧稳定性检查；
- 每秒输出一次 `STATUS`，每秒更新 `runtime/latest_annotated.jpg`；
- 只计算“假如允许运动时”的速度，不创建运动客户端，不发送运动指令；真实绕行需要运动模式下的 Go2 位姿订阅。

按 `Ctrl+C` 退出。

正常启动包含六个阶段：

```text
[1/6] 检查 Python、依赖和网卡
[2/6] 检查运动安全门
[3/6] 按需初始化 Unitree DDS（观察模式会跳过）
[4/6] 启动 D435i 彩色/深度线程
[5/6] 初始化红色目标检测器
[6/6] 进入实时循环
```

关键状态字段：

```text
mode=OBSERVE        当前不会运动
target=True         红色目标已经过连续帧确认
raw_target=True     当前这一帧看见目标
target_depth=1.23m  相机到红色目标表面的深度
depth_pixels=...    本次测距使用的有效目标像素数
front_gap=...       估算的机器狗最前端到目标净距离
cmd=(vx=...,vy=...,yaw=0)  前进、横移和转向控制量
```

### 真实运动模式（完成校验后才能运行）

```bash
cd /home/unitree/unitree-simple-orbit
bash scripts/run_motion.sh eth0
```

真实运动模式使用连续控制：接近阶段同时输出前进与横移速度；绕行阶段根据锁定的灭火器 `odom` 坐标生成切向速度和径向边界修正，并通过 yaw 让相机尽量朝向目标。普通状态切换不会调用 `StopMove`，每个速度分量都经过变化率限制。

目标短时丢失时，程序按配置的时间门限分级处理：短时继续预测绕行，较长时间减速重捕获，超过最终门限才安全停车。完成一周后按相对目标累计有向角达到约 360° 判断，不要求轨迹为标准圆。

## 运动前必须完成的两个测量

### 1. 用卷尺校验深度

让机器狗保持不动，在相机正前方分别把灭火器放在两个已知距离，例如距 D435i 前玻璃约 0.8 米和 1.5 米。运行观察模式，对比日志中的 `target_depth` 与卷尺读数。

建议两处误差都不超过 5 厘米，并确认 `depth_pixels` 足够稳定。校验通过后，才把配置中的：

```json
"depth_distance_verified": true
```

### 2. 测量相机到机器狗最前端的偏移

`camera_to_robot_front_m` 是沿前进方向从 D435i 测距平面到机器狗外壳最前端的距离。外壳最前端在相机前方时填正数。

```text
机器狗前端净空 = 相机测得的目标距离 - camera_to_robot_front_m
```

例如偏移是 0.12 米，希望前端净空为 0.50 米，则程序会在相机测得约 0.62 米时停车。填好实际值后设置：

```json
"camera_offset_measured": true
```

## 开启真实运动的安全门

配置文件是 `config/go2_red_target.json`。真实运动必须同时满足：

1. 已用卷尺校验深度，`depth_distance_verified=true`；
2. 已实测相机偏移，`camera_offset_measured=true`；
3. 确认 `orbit.enabled=true`，并校验横移、转向符号和相机安装偏移；
4. 设置 `motion_enabled_in_config=true`；
5. 启动命令包含 `--enable-motion`；
6. 手动输入确认文字 `ENABLE_GO2_MOTION`。

首次试跑配置允许在卷尺校验前使用 0.10 米的相机前端偏移估算，并会在日志中明确警告。当前绕行最长运行时间为 120 秒；单帧识别或深度失败不会立即停车，目标持续丢失超过门限、位姿失效或通信异常时才安全停车。

首次运动前请做到：

- 机器狗与灭火器之间是平整空旷区域，横移方向两侧也无障碍；
- 灭火器位于机器狗前方且能被稳定识别，且场地允许绕行一周；
- 人员站在机器狗侧后方，行进路线内无人；
- 遥控器始终在手中，准备随时接管；
- 先运行一次观察模式并检查最新标注图；首次实机先从 30°、90° 小角度环绕开始。

## 日志与标注图

```text
runtime/logs/run_YYYYMMDD_HHMMSS.log
runtime/logs/events_YYYYMMDD_HHMMSS.jsonl
runtime/latest_annotated.jpg
```

若启动失败，从日志中第一条 `ERROR` 开始排查。标注图会显示红色轮廓、中心误差、深度和有效深度像素数；运动日志还会显示视觉/预测控制来源、目标丢失时间、目标世界坐标、机器人位姿、绕行进度和限幅后的速度。

## 环境与测试

机器狗项目内的 `.venv` 当前链接到 `/home/unitree/unitree/.venv`，其中已安装 ARM64 版 `pyrealsense2`。脚本会自动激活该虚拟环境。

仅检查环境：

```bash
PYTHONPATH=src .venv/bin/python -m unitree_red_target \
  --config config/go2_red_target.json \
  --interface eth0 \
  --check-only
```

运行核心测试：

```bash
PYTHONPATH=src .venv/bin/python -m unittest discover -s tests -v
```

配置中的 `lidar.enabled=false`，本流程不会订阅点云或开启雷达。雷达相关代码保留作未来备用，但不参与本次识别、测距或绕行控制。
