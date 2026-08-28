# Go2 灭火器简单绕行方案

## 目标

机器狗正对空旷场地中的红色灭火器启动，复用项目现有的 HSV 检测、D435i 深度和目标三维定位：

1. 锁定灭火器在 `odom` 坐标系中的位置；
2. 前进到灭火器表面约 `0.6 m` 处；
3. 用“持续前进 + 持续转向”绕灭火器；当前验收配置为约两圈；
4. 目标离开相机视野后仍按已记住的位置继续；
5. 底层避障压停时，先朝已记住的目标转向，然后继续绕行；
6. 达到配置角度后发送零速度并退出。

本入口不设置确认字符串、配置开关、启动倒计时或最长运动时间。执行脚本即会初始化真实运动接口。程序退出、异常和 `Ctrl+C` 时仍会发送零速度，避免遗留上一条运动命令。

## 借鉴的控制端

参考项目：[`orisharabi/unitree-go2-follow-system`](https://github.com/orisharabi/unitree-go2-follow-system)

只借鉴两点：

- 使用原厂 `ObstaclesAvoidClient`，初始化后调用 `UseRemoteCommandFromApi(True)` 和 `SwitchSet(True)`；
- 用独立线程每 `0.04 s`（25 Hz）重复发送最后一条 `Move(vx, 0, wz)`，运动发送不受相机推理和日志写入耗时影响。

不引入参考项目的 UWB、YOLO、跟随模式、目标框跟踪和行为字典。现有项目的红色检测与 RGB-D 测距已经工作稳定，继续直接复用。

## 最小数据流

```text
D435i RGB-D -> 现有红色检测/测距 -> 冻结灭火器 odom 坐标
                                      |
Go2 odom ----------------------------> 简单绕行/恢复状态机 -> 最新 vx/wz
                                                               |
                                           独立 25 Hz 线程 -> ObstaclesAvoidClient.Move
```

## 状态与动作

| 状态 | 动作 | 转移条件 |
| --- | --- | --- |
| `WAIT_TARGET` | 零速度，累计 5 个稳定目标坐标样本 | 目标坐标冻结后进入 `APPROACH` |
| `APPROACH` | 固定 `vx=0.30 m/s`，用目标方位误差调 `wz` | 到达目标中心半径后进入 `ALIGN_TANGENT` |
| `ALIGN_TANGENT` | 原地以 `0.45 rad/s` 转到圆周切线方向 | 连续 3 次朝向误差小于 `0.10 rad` |
| `ORBIT` | 固定 `vx=0.35 m/s`，前馈曲率加轻量航向修正 | 达到完成角度，或压停后进入恢复 |
| `TURN_TO_TARGET` | 停止前进，以 `0.45 rad/s` 朝冻结目标转向 | 连续 3 帧误差小于 `0.12 rad` 后返回 `ORBIT` |
| `COMPLETE` | 零速度并退出 | 任务结束 |

当前双圈完成角度为 `710°`。没有搜索旋转：本任务假设启动时机器狗正对灭火器。没有横移、视觉重捕获、视觉/里程计融合、分段盲行降速、复杂速度平滑器和多层安全状态。

## 遇障恢复

当前固件没有提供可靠的显式避障介入标志，因此程序比较命令平移速度与 `sportmodestate` 实际速度。当 ORBIT 中持续发送前进命令、实际速度连续约 `0.8 s` 接近零时：

1. 输出 `AVOIDANCE_SUSPECTED`；
2. 进入 `TURN_TO_TARGET` 并输出 `OBSTACLE_RECOVERY`；
3. 使用冻结的目标 `odom` 坐标计算目标方位；
4. 原地朝目标转向；
5. 对准后恢复 ORBIT。

恢复过程不要求目标仍在相机视野内。该策略已连续两次完成 `710.5°` 实机双圈验证。

## 路径计算

期望绕行半径按机器狗基座到灭火器中心计算：

```text
R = 机体中心到前端 + 前端到灭火器表面的期望间距 + 灭火器近似半径
  = 0.35 + 0.60 + 0.07
  = 1.02 m
```

进入绕行时先让机身朝向该圆的切线。绕行期间保持固定前进速度：

```text
vx = 0.35 m/s
wz_feedforward = direction * vx / 当前半径
```

再用当前 `odom` 位姿计算理想切线方向。半径偏大时让朝向略偏向圆心，半径偏小时略偏离圆心，最终转向命令为：

```text
wz = clamp(wz_feedforward + K_heading * heading_error, -0.8, 0.8)
```

这里只修正角速度，不降低前进速度。因此不会重现旧方案因距离带、目标丢失和重捕获状态反复降低 `vx` 而产生的顿挫。

## 目标离开视野

目标锁定后，圆心坐标立即冻结。`ORBIT` 状态完全不读取视觉结果，只使用：

- 冻结的灭火器 `odom` 坐标；
- 机器狗当前 `odom` 位置与航向。

所以灭火器可以在切向对齐后离开相机视野。完成判据也不是目标重新出现，而是机器人相对冻结圆心的有向极角累计到配置值；当前双圈配置是 `710°`。

## 代码结构

- `src/unitree_red_target/simple_orbit.py`：绕行状态、遇障恢复、绕行几何、25 Hz 运动发送线程。
- `src/unitree_red_target/simple_orbit_app.py`：相机、里程计、避障运动客户端和日志的最小运行入口。
- `src/unitree_red_target/unitree_io.py`：新增 `AvoidMotionClient` 封装。
- `config/go2_red_target.json`：新增独立 `simple_orbit` 参数组。
- `scripts/run_simple_orbit.sh`：无确认、无倒计时的真实运动启动脚本。
- `tests/test_simple_orbit.py`：目标冻结、脱离视觉绕行、完成判据和固定频率发送测试。

## 日志与判断依据

控制台和 `runtime/logs/run_*.log` 每秒输出：

```text
SIMPLE_STATUS | phase=ORBIT | pose=OK | target=false | depth=... |
target_world=(...) | progress=123.4deg | recoveries=1 | sent=... |
cmd=(vx=0.350,wz=...) | reason=前进主导的里程计绕行
```

排查时重点看：

- `sent` 是否每秒约增加 25：确认指令发送线程持续运行；
- `cmd.vx` 在 `ORBIT` 是否始终为 `0.350`：确认上层没有主动降速；
- `pose=OK` 和 `progress` 是否持续增加：确认里程计有效且机器狗实际移动；
- 若 `sent` 增加、`cmd.vx=0.350`，但 `progress` 不变，则问题位于原厂运动/避障执行层，而不是本控制状态机。

## 上机执行

机器狗直面灭火器、脚本和依赖已同步后，在机器狗 Ubuntu 中执行：

```bash
cd ~/unitree-simple-orbit
./scripts/run_simple_orbit.sh --interface eth0
```

网卡名与机器狗实际连接不同时替换 `eth0`。脚本没有二次确认，运行后会直接初始化运动接口；按 `Ctrl+C` 会结束发送线程并下发零速度。
