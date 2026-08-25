# Go2 EDU：深度相机识别红色灭火器并停车

本项目使用 Go2 EDU 前部 Intel RealSense D435i 的彩色画面识别红色柱状目标，并使用与彩色画面对齐的深度图测量目标距离。机器狗先通过左右横移把目标对准画面中心，再向前接近，并在机器狗最前端距灭火器约 0.50 米时停车。

当前版本不使用雷达，也不包含仿真输入。默认是安全的**观察模式**：只读取 D435i、输出识别/测距日志并保存标注图，不初始化运动接口。

## 两种运行模式

### 观察模式（先运行）

```bash
cd /home/unitree/unitree
bash scripts/run_observe.sh eth0
```

观察模式会：

- 打开 D435i 彩色流和深度流（640×480、30 FPS）；
- 把深度图对齐到彩色图；
- 在最大红色柱状轮廓内部取深度，并进行多帧稳定性检查；
- 每秒输出一次 `STATUS`，每秒更新 `runtime/latest_annotated.jpg`；
- 只计算“假如允许运动时”的速度，不创建运动客户端，不发送运动指令。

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
cd /home/unitree/unitree
bash scripts/run_motion.sh eth0
```

当前版本不自动转向。灭火器偏离画面中心超过约 30% 时，机器狗停止前进，以 0.30 m/s 横移粗略纠正；进入宽松中心区域后停止横移并继续向前。

`lateral_sign=-1.0` 是在本机 Go2 停稳后用 0.30 m/s 横移通过画面误差闭环实测得到的方向。程序还会监测横移后的误差：方向反了或 8 秒内没有明显改善时立即停车退出。

前进和横移互相切换时会先调用 `StopMove` 并等待 2 秒，避免前进惯性干扰横移方向判断。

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
3. 保持 `control.allow_yaw=false`，并设置 `control.allow_lateral=true`；
4. 设置 `motion_enabled_in_config=true`；
5. 启动命令包含 `--enable-motion`；
6. 手动输入确认文字 `ENABLE_GO2_MOTION`。

首次试跑配置允许在卷尺校验前使用 0.10 米的相机前端偏移估算，并会在日志中明确警告。实机测试表明低于 0.30 m/s 时无法持续行走，因此三段前进速度和横移速度均为 0.30 m/s，单次运动最多 60 秒。任何一帧丢失目标、深度无效或数据过期，都会立即请求停车。达到 0.50 米后停车状态会锁存，不会自行再次前进。

首次运动前请做到：

- 机器狗与灭火器之间是平整空旷区域，横移方向两侧也无障碍；
- 灭火器位于机器狗前方且能被稳定识别；
- 人员站在机器狗侧后方，行进路线内无人；
- 遥控器始终在手中，准备随时接管；
- 先运行一次观察模式并检查最新标注图。

## 日志与标注图

```text
runtime/logs/run_YYYYMMDD_HHMMSS.log
runtime/logs/events_YYYYMMDD_HHMMSS.jsonl
runtime/latest_annotated.jpg
```

若启动失败，从日志中第一条 `ERROR` 开始排查。标注图会显示红色轮廓、中心误差、深度和有效深度像素数。

## 环境与测试

项目使用 `/home/unitree/unitree/.venv`，并已安装 ARM64 版 `pyrealsense2`。脚本会自动激活该虚拟环境。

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

配置中的 `lidar.enabled=false`，本流程不会订阅点云或开启雷达。雷达相关代码保留作未来备用，但不参与本次识别、测距或停车。
