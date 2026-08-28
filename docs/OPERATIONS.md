# Go2 灭火器绕行操作说明

本说明对应 `v0.2.0-m1` 里程碑，默认任务是使用带底层避障的 Move 绕红色灭火器两圈。

## 1. 连接与目录

Mac 通过网线连接机器狗，机器狗地址为 `192.168.123.18`。登录后进入：

```bash
ssh unitree@192.168.123.18
cd /home/unitree/unitree-simple-orbit
```

项目内 `.venv` 链接到已经安装好 D435i 和 SDK2 依赖的环境。启动脚本会自动设置 CycloneDDS 环境和 `PYTHONPATH`。

## 2. 每次运行前先观察

```bash
bash scripts/run_observe.sh eth0
```

至少确认连续数秒出现：

```text
target=True
raw_target=True
target_depth=...
depth_pixels=...
```

建议起始 `front_gap` 约为 `0.5–0.7 m`。观察模式不会初始化运动客户端，也不会让机器狗移动。按 `Ctrl+C` 退出。

## 3. 启动双圈任务

```bash
./scripts/run_simple_orbit.sh --interface eth0
```

这个简单入口没有确认字符串和倒计时，执行后会直接初始化运动接口。当前配置会完成约 `710°`。

正常状态顺序：

```text
WAIT_TARGET -> APPROACH -> ALIGN_TANGENT -> ORBIT -> COMPLETE
```

遇到避障压停时可能插入：

```text
ORBIT -> TURN_TO_TARGET -> ORBIT
```

## 4. 关键日志怎么看

### 指令持续发送正常

```text
sent=...
cmd=(vx=0.350,wz=...)
```

`sent` 每秒应增加约 25。若持续增加，说明相机和日志没有阻塞运动续发线程。

### 底层避障疑似压停

```text
AVOIDANCE_SUSPECTED | phase=ORBIT | cmd=(vx=0.350,...) | actual=(speed=0.000,...)
```

表示上层仍在要求前进，但机器狗实际速度已经接近零。

### 自动恢复

```text
OBSTACLE_RECOVERY | count=1 | action=TURN_TO_TARGET | progress=...
```

机器狗会停止前进，朝已记住的灭火器位置转向，对准后返回 ORBIT。恢复不要求相机持续看见目标。

### 正常完成

```text
简单绕行完成 | progress=710.xdeg
运动发送线程已结束并发送零速度
```

## 5. 停止任务

终端按 `Ctrl+C`。程序会结束 25 Hz 发送线程并发送零速度。

检查是否有残留进程：

```bash
pgrep -af 'simple_orbit_app|motion_probe|run_observe'
```

无输出表示相关进程已经结束。

## 6. 日志位置

```text
/home/unitree/unitree-simple-orbit/runtime/logs/run_YYYYMMDD_HHMMSS.log
/home/unitree/unitree-simple-orbit/runtime/logs/events_YYYYMMDD_HHMMSS.jsonl
```

文本日志适合直接阅读；JSONL 事件日志适合后续统计状态切换、实际速度和恢复次数。

机器狗当前系统时钟可能不准确。比较多次测试时，应同时记录实际测试日期与日志文件名。

## 7. 常见问题

### 看见目标但不开始

检查 `pose=OK`、目标是否连续稳定，以及目标位置样本的 `spread` 是否超过 `0.12 m`。

### 目标离开视野

锁定完成后这是允许的。只要 `pose=OK`，程序仍会使用冻结目标坐标继续绕行。

### 机器狗停下但程序没有退出

先找 `AVOIDANCE_SUSPECTED`。当前策略会在持续约 `0.8 s` 后进入 `TURN_TO_TARGET`。同时确认 `sent` 仍在增长。

### 一直处于 TURN_TO_TARGET

检查实际 `wz` 是否接近零。如果命令 `wz=0.450` 但实际角速度长期接近零，说明底层避障也抑制了原地旋转。此时用遥控器接管或按 `Ctrl+C` 停止，再调整位置。

### 改成一圈

在 `config/go2_red_target.json` 中设置：

```json
"complete_angle_deg": 350.0
```

双圈里程碑值是 `710.0`。

## 8. 回归测试

Mac 或机器狗项目目录内运行：

```bash
python3 -m unittest discover -s tests -v
```

机器狗也可以只运行简单绕行测试：

```bash
source .venv/bin/activate
python -m unittest tests.test_simple_orbit -v
```
