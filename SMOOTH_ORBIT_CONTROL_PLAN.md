# Go2 红色灭火器绕行方案：方案1与方案2

# 方案1：松弛轨迹的视觉—里程计平滑绕行

## 1. 目标与设计结论

任务流程：

1. D435i 识别红色灭火器；
2. 机器狗平滑接近；
3. 机器狗最前端到灭火器表面约 `0.60 m`；
4. 围绕灭火器完成一周环绕，轨迹不要求是严格圆形；
5. 灭火器短时离开视野约数秒时不中断运动；
6. 重新识别后平滑修正轨迹；
7. 完成一圈后减速并停车。

方案1采用“视觉 + 里程计融合”的闭环方案：

- 目标可见时，D435i 修正目标位置、距离和朝向；
- 目标暂时不可见时，保存灭火器在里程计坐标系中的位置，利用 Go2 位姿继续预测；
- 视觉重新出现时渐进融合新测量，不能让控制命令瞬间跳变；
- 状态切换不调用 `StopMove`，正常运动始终发送连续、限加速度的 `Move(vx, vy, vyaw)`；
- 只有任务完成、数据长期失效、通信故障或用户中止时才真正停车。

方案1不要求灭火器始终精确位于画面中心，也不强制机器狗保持固定绕行半径。目标可见时只需保持合理安全距离并持续产生同一方向的环绕进度；短时不可见时由里程计接管。完成条件是机器狗相对灭火器的累计方位角达到一周，而不是轨迹拟合成标准圆。

## 2. 成功标准

第一版实机验收建议采用以下宽松指标：

- 接近结束时，机器狗前端到灭火器表面为 `0.60 ± 0.08 m`；
- 环绕过程中不要求严格保持 `0.60 m`，但机器狗前端到灭火器表面应大致位于 `0.50～0.80 m` 的软距离带内；
- 不得进入 `0.45 m` 的硬最小安全距离；
- 目标连续丢失 `2～3 s` 时不产生急停或明显顿挫；
- 重新识别后，速度方向在 `0.5～1.0 s` 内平滑修正；
- 绕行累计角度达到 `360°` 后正常完成；
- 正常阶段没有“横移—停车—前进—停车”的阶梯式动作；
- 控制循环中不因单帧识别失败、单帧深度失败或普通状态切换调用 `StopMove`。

## 3. 系统结构

```text
D435i 彩色与深度
        ↓
红色目标检测与三维位置估计
        ↓
目标世界坐标估计器 ←── Go2 里程计位置和 IMU yaw
        ↓
接近/绕行连续控制器
        ↓
速度变化率限制与平滑融合
        ↓
Move(vx, vy, vyaw)
```

模块职责：

- **目标检测器**：判断目标是否可见，输出目标深度、水平偏角和相对三维位置；
- **机器人状态读取器**：订阅 `SportModeState`，输出里程计位置、IMU 航向、速度和数据时间戳；
- **目标状态估计器**：保存静止灭火器的世界坐标，在视觉可用时校正，在视觉丢失时预测；
- **轨迹控制器**：生成接近速度、环绕切向速度、越界距离修正速度和转向速度；
- **命令平滑器**：限制线速度和角速度的变化率；
- **任务状态机**：管理锁定、接近、进入圆周、绕行、短时预测和完成，但不直接制造停车顿挫。

## 4. 坐标与距离定义

### 4.1 坐标系

控制器内部统一使用：

```text
机器人坐标：x 向前，y 向左，yaw 逆时针为正
里程计坐标：固定在任务启动时的局部平面坐标
```

D435i 光学坐标通常是 `X 向右、Y 向下、Z 向前`，必须通过相机外参转换到机器人坐标系。

### 4.2 0.6 m 的含义

方案1规定：

```text
nominal_clearance_m = 接近结束时的名义距离 = 0.60 m
preferred_clearance_m = 环绕软距离带 = 0.50～0.80 m
hard_min_clearance_m = 不得越过的硬下限 = 0.45 m
```

目标可见时，继续沿用当前项目的直接测距方式：

```text
front_gap = target_surface_depth - camera_to_robot_front_m
```

如果 `camera_to_robot_front_m=0.10 m`，则目标位于正前方时，D435i 期望测得的表面深度约为 `0.70 m`。

目标不可见、只依赖里程计环绕时，使用机器人基座参考点到灭火器中心的名义距离带：

```text
nominal_base_radius =
    base_to_robot_front_m
    + nominal_clearance_m
    + extinguisher_radius_m
```

因此需要增加两个可测量配置：

- `base_to_robot_front_m`：Go2 里程计参考点到机器狗最前端的距离；
- `extinguisher_radius_m`：灭火器圆柱半径的近似值。

这两个量只需大致准确。它们用于短时视觉丢失时维持环绕方向，不用于强制拟合标准圆；视觉可见时继续用实际表面距离纠偏。

## 5. 目标位置估计

### 5.1 目标可见时

检测器从红色区域内部取得稳定深度，并使用 D435i 内参反投影：

```text
Z = 红色区域稳定深度
X = (目标中心像素 u - 主点 cx) × Z / fx
```

将相机测量转换到机器人坐标后得到：

```text
target_body = [target_forward, target_left]
```

结合机器人里程计位置 `P` 和航向 `yaw`，得到灭火器世界坐标测量：

```text
target_world_measurement = P + R(yaw) × target_body
```

D435i 测得的是灭火器可见表面。为了估计圆柱中心，可以沿视线方向增加一个灭火器半径：

```text
target_center ≈ target_surface + unit_view_direction × extinguisher_radius_m
```

### 5.2 世界坐标滤波

灭火器静止不动，因此目标估计器维护一个固定的 `target_world_estimate`。视觉测量通过低通方式更新：

```python
target_world_estimate = (
    (1.0 - beta) * target_world_estimate
    + beta * target_world_measurement
)
```

建议：

```text
正常连续可见：beta = 0.10～0.25
刚重新识别：beta 从较小值逐步恢复
明显偏离预测门限的测量：拒绝，不立即跳到新位置
```

重新识别的目标位置必须满足以下近似条件才接受：

- 与预测目标方向相近；
- 与预测目标距离相近；
- 红色轮廓面积和柱状形状合理；
- 深度稳定且有效像素足够。

这样可以防止重新识别时把其他红色物体误当成原目标。

### 5.3 目标短时不可见时

灭火器是静止目标，因此冻结：

```text
target_world_estimate = 最后一次可靠估计
```

继续读取机器狗位置和航向，计算预测的目标相对位置：

```python
dx = target_world_x - robot_x
dy = target_world_y - robot_y

predicted_range = hypot(dx, dy)
predicted_bearing = wrap(atan2(dy, dx) - robot_yaw)
```

视觉丢失并不立即导致控制数据无效。需要把以下概念分开：

- `visible`：当前帧是否看见红色目标；
- `estimate_valid`：保存的世界坐标和机器人里程计是否仍可用于短时控制；
- `confidence`：随着无视觉时间和无视觉行走距离逐步下降的置信度。

## 6. 任务状态机

### 6.1 `WAIT_TARGET`

- 等待连续多帧红色目标和稳定深度；
- 收集目标世界坐标样本；
- 目标位置稳定后进入 `APPROACH`。

### 6.2 `APPROACH`

- 同时控制 `vx` 和 `vy`，斜向接近；
- 暂时保持 `vyaw=0`，减少初期参数耦合；
- 不再使用“先横移、停车 2 秒、再前进”的逻辑；
- 达到 `0.60 ± 0.05 m` 且目标大致居中后进入 `ORBIT_ENTRY`。

### 6.3 `ORBIT_ENTRY`

- 不调用 `StopMove`；
- 在约 `1.0 s` 内把切向速度从 0 平滑提升到绕行速度；
- 同时逐步启用朝向控制；
- 记录绕行起始角度和起始位置；
- 完成速度融合后进入 `ORBIT_VISIBLE`。

### 6.4 `ORBIT_VISIBLE`

- 视觉表面距离优先用于半径修正；
- 视觉目标偏角用于朝向修正；
- 里程计目标坐标用于计算切向轨迹和累计绕行角度；
- 视觉短暂丢失时直接进入 `ORBIT_PREDICTED`，保持连续速度，不停车。

### 6.5 `ORBIT_PREDICTED`

- 使用保存的灭火器世界坐标和 Go2 里程计继续绕行；
- 继续累计目标中心极角；
- 保留上一帧速度并通过平滑器逐渐调整；
- 视觉恢复后进入 `REACQUIRE_BLEND`；
- 目标不可见时间过长或估计置信度过低时进入 `REACQUIRE_SLOW`。

### 6.6 `REACQUIRE_BLEND`

- 新视觉目标首先通过预测门限验证；
- 在约 `0.5～1.0 s` 内逐渐增加视觉测量权重；
- 控制器使用融合后的目标位置，不突然替换目标坐标；
- 速度命令继续经过同一个变化率限制器；
- 融合稳定后返回 `ORBIT_VISIBLE`。

### 6.7 `REACQUIRE_SLOW`

- 平滑降低切向速度，但不急停；
- 根据预测方向转动或调整身体，使目标重新进入前置相机视野；
- 重新看到目标后进入 `REACQUIRE_BLEND`；
- 超过最终失效门限才停车退出。

### 6.8 `COMPLETE`

- 绕行角度达到一圈；
- 在 `0.5～1.0 s` 内平滑把所有速度降到零；
- 速度接近零后调用一次 `StopMove`；
- 保持停车并结束任务。

## 7. 接近控制器

接近阶段使用距离控制前进、画面偏差控制横移：

```python
distance_error = front_gap - 0.60

vx_raw = clamp(k_approach * distance_error, 0.0, max_approach_speed)
vy_raw = clamp(lateral_sign * k_lateral * center_error,
               -max_approach_lateral,
               +max_approach_lateral)

forward_scale = clamp(1.0 - abs(center_error), 0.25, 1.0)
vx_raw *= forward_scale
vyaw_raw = 0.0
```

建议初值：

```text
max_approach_speed       = 0.30 m/s
max_approach_lateral     = 0.18～0.20 m/s
k_approach               = 0.45～0.60
k_lateral                = 0.45～0.70
center_error_deadband    = 0.08～0.12
```

目标短暂丢失时，不立即发送零速度。先使用保存的目标世界坐标继续计算接近方向；若尚未建立可靠世界坐标，则在约 `0.3 s` 内平滑降速。

## 8. 松弛轨迹环绕控制器

### 8.1 世界坐标环绕速度

令：

```text
C：灭火器中心世界坐标
P：机器狗基座世界坐标
q = P - C
r = |q|
```

目标指向机器狗的径向单位向量：

```python
e_radial = q / r
```

围绕目标的切向单位向量：

```python
e_tangent = orbit_sign * [-e_radial_y, e_radial_x]
```

方案1不持续把机器人拉回一个固定半径，而是使用“安全距离带”。只有距离越过软边界时才添加径向修正：

```python
if r < preferred_radius_min:
    # 太近：向外修正。
    v_radial = k_boundary * (preferred_radius_min - r) * e_radial
elif r > preferred_radius_max:
    # 太远：向内修正。
    v_radial = -k_boundary * (r - preferred_radius_max) * e_radial
else:
    # 位于宽松距离带内：不为追求标准圆而反复修正。
    v_radial = [0.0, 0.0]

v_world_raw = v_radial + orbit_speed * e_tangent
```

切向分量保证机器狗持续绕到目标的另一侧；径向分量只负责防止过近或离得过远。因此实际轨迹可以是椭圆、圆角多边形或轻微波动的闭合环路，不会为了追求圆形不断左右修正。

目标可见时，优先用直接测得的 `front_gap` 判断是否越过 `0.50～0.80 m` 的软距离带；目标不可见时，自动使用世界坐标中的基座距离带。若直接深度小于 `0.45 m` 的硬下限，必须立即生成强向外速度；只有继续逼近或数据失效时才硬停车。

### 8.2 转换为机器人速度

根据机器人当前航向，把世界速度转换为机器人自身速度：

```python
v_body_raw = R(-robot_yaw) @ v_world_raw
vx_raw = v_body_raw.x
vy_raw = v_body_raw.y
```

因此 `vx` 和 `vy` 可以同时变化，不需要在运动轴之间切换和停车。

### 8.3 身体和相机朝向

正常情况下让相机大致朝向预测的目标位置：

```python
yaw_target = atan2(target_y - robot_y, target_x - robot_x)
yaw_error = wrap(yaw_target - robot_yaw)
vyaw_raw = clamp(k_yaw * yaw_error,
                 -max_yaw_rate,
                 +max_yaw_rate)
```

目标无需严格居中。可使用宽松分级：

```text
|bearing| < 10°       正常速度
10°～25°              增强朝向修正，轻微降低切向速度
>25°                  明显降低切向速度，优先恢复视野
视觉暂时丢失           使用预测 bearing，继续平滑绕行
```

### 8.4 建议环绕参数

第一版建议：

```text
orbit_speed_mps            = 0.16～0.18
max_orbit_speed_mps        = 0.22
max_radial_speed_mps       = 0.12～0.15
max_yaw_rate_rps           = 0.40～0.45
k_boundary                 = 0.45～0.70
k_yaw                      = 1.0～1.8
control_rate_hz            = 15
```

先从 `0.12 m/s` 验证符号和环绕方向，再提升到 `0.16～0.18 m/s`。由于不追求严格圆形，控制器不需要持续计算固定的 `orbit_speed / radius`；角速度主要用于让相机大致朝向目标，并由偏角反馈连续调整。

## 9. 目标丢失策略

为了兼顾速度和连续性，建议按时间与无视觉行走距离共同处理：

### 丢失 `0～1.0 s`

- 继续使用里程计目标位置；
- 保持原计划速度；
- 不切换为零速度；
- 不调用 `StopMove`。

### 丢失 `1.0～3.0 s`

- 继续完成圆周控制；
- 切向速度限制为正常值的 `70%～85%`；
- 根据预测目标方向增强朝向修正；
- 置信度随时间和行走距离下降。

### 丢失 `3.0～5.0 s`

- 进入 `REACQUIRE_SLOW`；
- 平滑降低切向速度到约 `0.05～0.08 m/s`；
- 优先让相机朝向预测目标；
- 仍不做瞬时急停。

### 丢失超过 `5.0 s` 或里程计失效

- 在约 `0.5 s` 内把速度平滑降到零；
- 调用 `StopMove`；
- 记录目标丢失时间、无视觉行走距离、最后目标坐标和机器人位姿。

这些时间应配置化。若实机测试表明 Go2 里程计在该场地非常稳定，可以适度延长；不能无限使用旧目标位置。

## 10. 重新识别后的平滑融合

重新识别时最容易出现顿挫：新测得的目标位置与预测位置存在差异，若立即替换，径向速度和转向速度会突变。

处理方法：

1. 检查新测量是否位于预测目标附近；
2. 保存旧估计 `target_old` 和新测量 `target_new`；
3. 在 `blend_duration_s` 内插值：

```python
alpha = smoothstep(elapsed / blend_duration_s)
target_fused = (1.0 - alpha) * target_old + alpha * target_new
```

4. 使用 `target_fused` 计算控制命令；
5. 最终速度仍经过变化率限制。

建议：

```text
reacquire_position_gate_m = 0.30～0.50
reacquire_bearing_gate_rad = 0.40～0.60
blend_duration_s           = 0.6～1.0
```

## 11. 速度平滑与避免卡顿

### 11.1 使用变化率限制，不用频繁 `StopMove`

每个周期限制命令变化：

```python
vx = slew_limit(previous_vx, vx_raw, max_linear_accel * dt)
vy = slew_limit(previous_vy, vy_raw, max_lateral_accel * dt)
vyaw = slew_limit(previous_vyaw, vyaw_raw, max_yaw_accel * dt)
```

建议初值：

```text
max_linear_accel_mps2  = 0.40～0.60
max_lateral_accel_mps2 = 0.35～0.50
max_yaw_accel_rps2     = 0.80～1.20
```

只使用变化率限制通常比叠加很重的低通滤波响应更快。如果实机仍有高频抖动，再加入较轻的指数滤波。

### 11.2 不在普通状态切换时停车

以下切换都不得调用 `StopMove`：

```text
APPROACH → ORBIT_ENTRY
ORBIT_ENTRY → ORBIT_VISIBLE
ORBIT_VISIBLE ↔ ORBIT_PREDICTED
ORBIT_PREDICTED → REACQUIRE_BLEND
REACQUIRE_BLEND → ORBIT_VISIBLE
```

状态仅改变目标速度的计算来源，最终命令由同一个平滑器连续输出。

### 11.3 感知容错

- 连续确认目标后，不应因单帧 `raw_found=False` 立即停车；
- 深度缺失一两帧时，短暂使用最近一次可靠目标世界坐标；
- 视觉帧、深度帧和里程计都必须带时间戳；
- 不能重复使用无限过期的数据；
- 检测器的确认和丢失阈值应按时间而不是只按帧数表达。

### 11.4 避免控制循环阻塞

- 标注图片写盘放到独立线程；
- 普通文本状态日志降低到 `2～5 Hz`；
- 高频控制数据写入缓冲 JSONL 或 CSV，不要每帧同步刷新磁盘；
- `Move` 命令发送与图片保存分离；
- 监控每次控制循环耗时和实际控制频率。

## 12. 一周环绕完成判断

使用机器人相对灭火器世界坐标的极角判断是否真正从目标四周走过，而不检查轨迹是不是圆。为了防止视觉融合造成目标中心轻微移动影响进度，进入环绕时保存一个缓慢更新或固定的 `progress_center`，专门用于累计角度：

```python
theta = atan2(robot_y - progress_center_y,
              robot_x - progress_center_x)
delta_theta = wrap(theta - previous_theta)
accumulated_angle += delta_theta
```

完成条件建议同时满足：

```text
|accumulated_angle| ≥ 2π
实际绕行时间达到合理下限
累计移动距离达到合理下限，排除原地旋转
环绕方向在大部分时间保持一致
任务未发生长时间目标失效
```

这样可以允许不规则环路，同时防止原地旋转或目标坐标抖动被误判为完成一周。

完成后不要立即从绕行速度调用硬停车：

```text
0.0～0.8 s：切向速度和角速度平滑降到零
速度接近零：调用一次 StopMove
保持停车：任务成功结束
```

## 13. 配置建议

建议新增独立配置段：

```json
{
  "orbit": {
    "enabled": true,
    "nominal_clearance_m": 0.60,
    "preferred_clearance_min_m": 0.50,
    "preferred_clearance_max_m": 0.80,
    "hard_min_clearance_m": 0.45,
    "extinguisher_radius_m": 0.07,
    "base_to_robot_front_m": 0.35,
    "direction": "clockwise",
    "laps": 1.0,
    "entry_ramp_s": 1.0,
    "orbit_speed_mps": 0.16,
    "max_orbit_speed_mps": 0.22,
    "max_radial_speed_mps": 0.12,
    "max_yaw_rate_rps": 0.42,
    "boundary_gain": 0.60,
    "yaw_gain": 1.4,
    "visible_bearing_soft_rad": 0.18,
    "visible_bearing_hard_rad": 0.45,
    "full_speed_blind_s": 1.0,
    "reduced_speed_blind_s": 3.0,
    "final_blind_stop_s": 5.0,
    "reacquire_blend_s": 0.8,
    "reacquire_position_gate_m": 0.40,
    "max_linear_accel_mps2": 0.50,
    "max_lateral_accel_mps2": 0.45,
    "max_yaw_accel_rps2": 1.0,
    "max_mission_runtime_s": 120.0
  }
}
```

示例中的 `base_to_robot_front_m` 和 `extinguisher_radius_m` 必须实测后替换，不能直接当作本机准确值。

## 14. 项目代码改造清单

### `models.py`

- 增加 `RobotPose`、`TargetEstimate`、`OrbitProgress`；
- 增加 `ORBIT_ENTRY`、`ORBIT_VISIBLE`、`ORBIT_PREDICTED`、`REACQUIRE_BLEND`、`REACQUIRE_SLOW`、`COMPLETE`；
- 运动命令同时保存原始值和平滑后值。

### `realsense_io.py`

- 输出彩色相机内参；
- 保留每帧精确时间戳；
- 支持把目标像素和深度反投影为相机三维点。

### `detector.py`

- 输出目标中心像素、偏角和三维表面位置；
- 目标被画面边缘裁切时仍允许基于红色区域跟踪；
- 目标丢失按持续时间判断，不让单帧失败直接清空目标状态。

### 新增 `robot_state_io.py`

- 订阅 `rt/sportmodestate`；
- 输出位置、速度、IMU yaw 和数据年龄；
- 对 yaw 做跨 `±π` 展开；
- 检测里程计数据过期或重置。

### 新增 `target_estimator.py`

- 把视觉目标转换到里程计坐标；
- 保存和滤波灭火器世界坐标；
- 目标不可见时维持预测；
- 管理置信度、重识别门限和平滑融合。

### `controller.py`

- 删除横移与前进互斥逻辑；
- 删除方向切换 2 秒暂停；
- 实现接近控制、松弛轨迹环绕控制和朝向控制；
- 实现速度变化率限制；
- 实现一圈角度累计和完成减速。

### `app.py`

- 同时读取视觉和机器人位姿；
- 不在正常状态切换时调用 `StopMove`；
- 图片保存和高频日志改为非阻塞方式；
- 输出视觉/预测控制来源、盲走时间和绕行进度。

### `config/go2_red_target.json`

- 停车距离改为 `0.60 m`；
- 增加 `orbit` 配置段；
- 最长任务时间提高到约 `120 s`；
- 所有丢失时间、速度、增益和变化率限制均配置化。

## 15. 日志设计

为了判断动作是否连续，状态日志至少输出：

```text
phase
control_source=VISION/PREDICTED/BLENDED
target_visible
target_lost_s
target_confidence
visual_front_gap
predicted_radius
visual_bearing
predicted_bearing
robot_x, robot_y, robot_yaw
orbit_progress_deg
raw_cmd=(vx,vy,vyaw)
smooth_cmd=(vx,vy,vyaw)
control_loop_ms
```

重要事件单独记录：

```text
target_locked
orbit_started
vision_lost
prediction_started
target_reacquired
blend_completed
orbit_completed
stop_reason
```

## 16. 实机验证顺序

### 阶段一：只计算不运动

- 机器狗静止；
- 手动移动灭火器或短暂遮挡；
- 检查目标世界坐标是否在遮挡期间保持稳定；
- 检查预测 bearing 是否随机器狗位姿变化方向正确。

### 阶段二：平滑接近

- 只启用 `APPROACH`；
- 验证 `vx+vy` 同时输出；
- 验证没有 2 秒方向切换暂停；
- 验证在 0.6 m 附近平滑减速。

### 阶段三：短角度绕行

- 只绕 `30°`；
- 从 `0.12 m/s` 开始；
- 确认顺/逆时针、半径修正和 yaw 符号；
- 再提高到 `0.16 m/s`。

### 阶段四：短时遮挡

- 绕行过程中遮挡目标约 `1 s`、`2 s`、`3 s`；
- 检查命令是否连续；
- 检查重新识别时是否没有明显方向突变；
- 检查世界目标坐标是否被错误测量拉走。

### 阶段五：完整一圈

- 先完成 `90°`、`180°`；
- 最后启用 `360°`；
- 检查累计角度、路径长度和最终停车；
- 根据日志逐步调整速度与增益。

## 17. 单元测试清单

- 目标世界坐标变换方向正确；
- yaw 跨 `+π/-π` 时角度累计连续；
- 目标短时丢失时命令不中断；
- 超过盲走门限后能平滑减速；
- 重新识别坐标偏差过大时会拒绝；
- 合法重识别在设定时间内平滑融合；
- 只有越过距离带时才做径向修正，位于距离带内不追求固定半径；
- 顺时针与逆时针切向方向正确；
- 状态切换不会调用 `StopMove`；
- 速度变化不超过配置的加速度限制；
- 仅原地旋转不能满足一圈完成条件；
- 完成一圈后先减速，再调用 `StopMove`。

## 18. 最终推荐

方案1不要求目标一直精确居中，不要求轨迹是标准圆，也不应在每次视觉抖动时停车。最终控制原则是：

```text
视觉可见：视觉持续修正目标坐标、距离和朝向
短时不可见：里程计基于固定目标坐标继续绕行
重新可见：在 0.5～1.0 s 内平滑融合，不跳变
所有阶段：连续发送限加速度的 Move(vx, vy, vyaw)
普通状态切换：不调用 StopMove
真正结束或长期失效：平滑降速后 StopMove
```

这一设计能在目标偶尔离开视野数秒时保持运动连续，同时利用重新识别不断消除里程计漂移。它以“绕过目标一周”为目标，不浪费动作去修正并不重要的圆度，更适合当前空旷场地中的快速、平滑绕行任务。

# 方案2：目标3D定位、FSM与近圆轨迹控制

## 19. 方案2定位

方案2将整个任务明确拆成四个核心模块：

1. 视觉感知与目标三维定位；
2. 有限状态机（FSM）；
3. 运动轨迹和速度规划；
4. Unitree SDK2 或 ROS 2 底层运动接口。

方案2倾向于先得到灭火器在 `base_link` 或 `odom` 坐标系中的位置，再执行相对标准的接近和圆弧绕行。相比方案1，它更强调几何半径、圆弧速度关系和清晰的阶段划分。

## 20. 方案2系统架构与数据流

```text
[D435i RGB-D]
       ↓
[YOLO 自定义模型 / HSV 红色分割]
       ↓
[目标像素 + 深度反投影]
       ↓
[相机外参 / TF 坐标变换]
       ↓
[目标3D坐标：base_link / odom]
       ↓
[任务状态机 FSM]
       ↓
[接近控制 / 圆弧速度规划 / 里程计进度]
       ↓
[SportClient.Move(vx, vy, vyaw) 或 ROS 2 速度接口]
```

## 21. 方案2目标检测选择

### 21.1 当前项目优先使用 HSV

当前环境空旷、目标颜色明确，而且现有 HSV 红色分割已经通过实机识别。第一版继续使用：

```text
HSV 红色阈值
+ 形态学开闭运算
+ 最大连通域
+ 面积、高宽比和连续帧确认
```

它启动快、计算量小，也不需要收集训练数据。

### 21.2 YOLO需要自定义模型

标准 COCO 80 类的预训练 YOLO 模型**没有** `fire extinguisher` 类别；其 0 起始类别 77 是 `teddy bear`，不是灭火器。官方类别表见 [Ultralytics COCO 配置](https://github.com/ultralytics/ultralytics/blob/main/ultralytics/cfg/datasets/coco.yaml)。

因此如果采用 YOLO，应选择以下一种方式：

- 使用本机环境采集的灭火器图片微调轻量 YOLO 模型；
- 使用包含 `fire extinguisher` 的更大数据集预训练权重，再用本机图片微调；
- YOLO负责检测候选框，HSV红色比例和深度负责二次确认。

对当前单一场景，YOLO是后续增强项，不是方案2落地的前置条件。

## 22. 方案2视觉感知与3D定位

### 22.1 像素与深度

检测器输出目标框或红色轮廓中心像素：

```text
(u_c, v_c)
```

深度不能只取中心单像素，应在目标内部腐蚀后的区域取中位数或稳健百分位数，得到 `Z`。

### 22.2 像素反投影

利用相机内参：

```text
X_c = (u_c - c_x) × Z / f_x
Y_c = (v_c - c_y) × Z / f_y
Z_c = Z
```

得到目标表面点在相机光学坐标系中的位置：

```text
P_camera = [X_c, Y_c, Z_c]
```

### 22.3 外参或TF变换

利用相机到机器狗基座的外参：

```text
P_base = T_base_camera × P_camera
```

结合机器狗里程计位姿，可进一步得到：

```text
P_odom = T_odom_base × P_base
```

如果项目不启动完整 ROS 2 TF 树，也可以在 Python 中用配置矩阵完成相同的刚体变换。方案2需要至少测量相机相对基座的前后、左右偏移以及水平安装偏角。

## 23. 方案2有限状态机

| 状态 | 进入条件 | 核心动作 | 退出条件 |
|---|---|---|---|
| `STATE_SEARCH` | 初始启动或尚未锁定目标 | 原地低速旋转扫描，建议 `|vyaw|≤0.30 rad/s` | 连续多帧目标与深度有效 |
| `STATE_APPROACH` | 已锁定目标 | `vx + vyaw` 或 `vx + vy` 闭环接近 | 前端距离约 `0.60m` 且角度误差可接受 |
| `STATE_ORBIT_ENTRY` | 到达绕行起点 | 平滑提升圆弧速度，记录目标世界坐标与起始极角 | 速度达到设定值 |
| `STATE_ORBIT` | 进入绕行 | 执行近圆轨迹或视线锁定圆周运动 | 里程计累计目标中心极角达到 `2π` |
| `STATE_STOP` | 完成一圈或任务失效 | 平滑减速后 `StopMove` | 任务结束 |

即使方案2使用清晰状态机，也不应在 `APPROACH → ORBIT_ENTRY → ORBIT` 的正常切换中硬停车。状态转换应通过速度插值完成。

## 24. 方案2接近控制

设灭火器在机器狗坐标系中的水平位置为 `(X_r, Y_r)`：

```python
distance = hypot(X_r, Y_r)
bearing = atan2(Y_r, X_r)
```

使用比例控制：

```python
distance_error = front_gap - 0.60

vx_raw = clamp(k_dist * distance_error, 0.0, 0.30)
vy_raw = 0.0
vyaw_raw = clamp(k_yaw * bearing, -0.45, 0.45)
```

也可以利用 Go2 的全向能力，把部分偏角修正分配给 `vy`。但方案2的基础版本使用“前进 + 转向”，便于随后平滑接入机头切向绕行。

进入绕行的条件建议为：

```text
|front_gap - 0.60| < 0.05～0.08 m
|bearing| < 0.10～0.15 rad
条件持续 0.3～0.5 s
```

## 25. 方案2两种绕行模式

### 25.1 模式A：机头沿切线前进

机器狗身体朝圆周切线方向，主要用前进速度和角速度走圆弧：

```python
vx = orbit_speed
vy = 0.0
vyaw = orbit_sign * orbit_speed / orbit_radius
```

使用任务名义半径 `R=0.60m`、速度 `v=0.20m/s` 时：

```text
|vyaw| = v / R = 0.20 / 0.60 ≈ 0.333 rad/s
理论一圈时间 = 2πR / v ≈ 18.85 s
```

优点：

- 主要向前行走，步态自然；
- 指令形式简单；
- 理论速度和时间容易计算。

缺点：

- 前置相机中的灭火器会逐渐移动到身体侧面并离开视野；
- 必须依赖锁定的目标世界坐标和里程计；
- 单纯固定 `vx` 和 `vyaw` 是开环圆弧，落脚滑动会导致半径漂移；
- 工程版本仍应根据里程计位置加入半径和航向反馈。

### 25.2 模式B：机头朝向目标、横移绕行

让相机大致朝向灭火器，使用横移速度产生切向运动：

```python
vy = orbit_sign * orbit_speed
vx = clamp(k_radius * radius_error,
           -max_radial_speed,
           +max_radial_speed)
vyaw = clamp(k_bearing * bearing + yaw_feedforward,
             -max_yaw_rate,
             +max_yaw_rate)
```

近似转向前馈为：

```python
yaw_feedforward ≈ -vy / orbit_radius
```

优点：

- 大部分时间能看见目标；
- 可直接使用深度维持表面距离；
- 视觉能不断修正里程计误差。

缺点：

- 横移与转向耦合，参数不合适时会摆动；
- 为维持较严格圆形可能频繁做径向修正；
- 对目标检测连续性要求更高。

## 26. 方案2一圈进度

生产实现不应只积分命令角速度：

```python
accumulated_yaw += commanded_yaw_rate * dt
```

因为实际角速度可能与命令不同。应使用机器人位置相对目标世界坐标的极角：

```python
theta = atan2(robot_y - target_y, robot_x - target_x)
delta = wrap(theta - previous_theta)
accumulated_orbit_angle += delta
```

达到 `2π`，且实际移动距离和最短任务时间均合理时，才判定完成一圈。

## 27. 方案2核心伪代码

```python
class MissionController:
    def step(self, observation, robot_pose, dt):
        if self.state == "SEARCH":
            if observation.confirmed:
                self.lock_target_world(observation, robot_pose)
                self.transition("APPROACH")
            else:
                raw_cmd = Command(0.0, 0.0, 0.25)

        elif self.state == "APPROACH":
            target = self.target_in_robot_frame(robot_pose)
            distance_error = observation.front_gap - 0.60
            bearing = atan2(target.y, target.x)

            if self.approach_condition_stable(observation, bearing):
                self.start_orbit_progress(robot_pose)
                self.transition("ORBIT_ENTRY")
            else:
                raw_cmd = Command(
                    vx=clip(k_dist * distance_error, 0.0, 0.30),
                    vy=0.0,
                    vyaw=clip(k_yaw * bearing, -0.45, 0.45),
                )

        elif self.state == "ORBIT_ENTRY":
            raw_cmd = self.ramp_to_orbit_command(dt)
            if self.entry_ramp_finished():
                self.transition("ORBIT")

        elif self.state == "ORBIT":
            # 模式A或模式B，并加入里程计反馈。
            raw_cmd = self.compute_circle_tracking_command(
                observation, robot_pose
            )
            self.update_orbit_angle(robot_pose)
            if abs(self.accumulated_orbit_angle) >= 2 * pi:
                self.transition("STOP")

        elif self.state == "STOP":
            raw_cmd = Command(0.0, 0.0, 0.0)

        smooth_cmd = self.slew_limit(raw_cmd, dt)
        self.sport.Move(smooth_cmd.vx,
                        smooth_cmd.vy,
                        smooth_cmd.vyaw)

        if self.state == "STOP" and self.command_is_zero():
            self.sport.StopMove()
```

## 28. 方案2工程注意事项

- 模式A中目标离开视野是预期行为，必须在进入绕行前稳定保存目标 `odom` 坐标；
- 模式B中目标短时丢失时，也应使用里程计预测，不能立即回到 `SEARCH`；
- 接近目标时仍建议使用 `0.60m`，不要把示例中的 `0.50m` 直接用于首次实现；
- 标准圆弧的理论 `vyaw=v/R` 只能作为前馈，不能替代里程计反馈；
- 相机外参错误会直接导致目标世界坐标和圆心错误；
- `STATE_SEARCH` 的原地旋转要使用连续确认，防止刚看到目标就立刻切换、随后又丢失；
- 不应使用 `StandUp()` 代替停止运动，停止阶段应平滑输出零速度并调用 `StopMove()`；
- 控制、图像保存和高频日志必须分线程或采用非阻塞队列。

# 方案1与方案2对比

## 29. 核心差异

| 对比项 | 方案1：松弛轨迹环绕 | 方案2：近圆轨迹控制 |
|---|---|---|
| 核心目标 | 只要安全地围绕目标完成一周 | 尽量按给定半径和圆弧运动 |
| 轨迹形状 | 可为椭圆、不规则闭环或轻微波动 | 接近圆形 |
| 距离控制 | 只在越过宽松距离带时修正 | 持续减小半径误差 |
| 完成判断 | 相对目标累计方位角达到 `2π` | 相对目标累计方位角达到 `2π`，并跟踪半径 |
| 目标短时丢失 | 原生支持里程计接管与平滑重识别 | 需要额外加入里程计接管，否则状态容易震荡 |
| 动作连续性 | 较好，修正少，状态切换不停车 | 参数合适时平滑；严格修圆可能增加摆动 |
| 行进速度 | 可以更积极，因为不浪费速度修圆 | 受半径和角速度关系约束更明显 |
| 标定要求 | 目标世界坐标大致准确即可 | 相机外参、目标中心和基座半径需要更准确 |
| 实现复杂度 | 目标估计与重识别逻辑较多 | 基础圆弧简单，可靠闭环版本仍有一定复杂度 |
| 演示效果 | 能完成任务，但轨迹不一定漂亮 | 轨迹更规则、展示性更好 |
| 当前任务适用性 | **更高** | 可作为后续增强或对照方案 |

## 30. 方案1相比方案2的优势

1. **更符合真实任务要求**：任务只要求绕行完成，不需要证明轨迹是圆。
2. **动作更顺滑**：位于安全距离带内不做径向纠偏，减少左右摆动和速度方向反复变化。
3. **通常更快**：更多速度用于持续绕到目标另一侧，而不是不断修正半径。
4. **对标定误差更宽容**：相机外参、灭火器中心和里程计有小误差时，仍能形成有效环绕。
5. **短时丢标处理更完整**：目标可见、预测、重识别融合属于同一个连续控制流程，不需要停车重启状态。
6. **更适合腿式机器人**：允许落脚滑动和步态造成的轨迹波动，不与这些自然误差持续对抗。

## 31. 方案1相比方案2的劣势

1. **轨迹不够规整**：从上方观察可能呈椭圆或不规则闭环。
2. **距离变化更大**：虽然受安全距离带约束，但不会始终保持在 `0.60m`。
3. **完成进度依赖目标中心估计**：必须正确处理极角展开和目标坐标缓慢更新。
4. **不适合需要固定半径的数据采集**：例如环绕摄影、三维重建或严格重复轨迹。
5. **调试评价不如圆轨迹直观**：方案2可以直接画半径误差，方案1更应关注是否完成一周、最小距离和动作连续性。

## 32. 最终选择建议

当前项目优先实现**方案1**：

```text
接近到约 0.60m
→ 持续产生同一方向切向速度
→ 只在过近或过远时修正
→ 短时丢标使用里程计继续
→ 重识别后平滑融合
→ 相对目标累计方位角达到 360°即完成
```

方案2保留为后续增强：当需要更漂亮、更可重复的圆形轨迹，或者需要进行环绕摄影和数据采集时，再收紧距离带并启用严格半径闭环。
