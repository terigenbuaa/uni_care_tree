# 宇树机器狗自主环绕灭火器方案

> 版本：安全环带绕行版  
> 更新日期：2026-08-27  
> 核心目标：冻结灭火器圆心，在安全环带内以切向运动为主连续绕行；仅在靠近环带边界时做径向纠偏，并以累计有向角达到 \(2\pi\) 判定完成一圈。

## 1. 项目目标与边界

机器人识别红色灭火器后，应自主完成以下过程：

1. 检测并定位灭火器；
2. 将目标位置转换到稳定的 `odom` 坐标系；
3. 多帧滤波后冻结灭火器圆心；
4. 平滑进入允许的绕行区域；
5. 沿指定方向连续绕灭火器一圈；
6. 累计有向角达到 \(2\pi\) 后平滑退出或停止；
7. 在定位、姿态、通信或距离异常时减速并进入安全状态。

本方案不要求机器人严格跟踪某个几何圆。允许轨迹呈轻微椭圆、螺旋或不规则圆弧，只要同时满足：

- 灭火器被完整环绕；
- 机器人机身中心与灭火器中心的距离不越过绝对安全边界；
- 绕行方向保持一致，反向运动会从进度中扣除；
- 运动连续、无明显停顿、急转或命令突变；
- 在安全与稳定前提下尽可能缩短完成时间。

核心控制目标由原来的：

\[
\text{严格跟踪 } d=R
\]

改为：

\[
\boxed{
\text{冻结圆心}
+\text{安全环带约束}
+\text{切向速度优先}
+\text{边界径向纠偏}
+\text{累计有向角达到 }2\pi
}
\]

## 2. 设计原则

### 2.1 保留的能力

以下能力仍是系统基础，不因放宽圆轨迹要求而删除：

- 红色灭火器目标识别与持续跟踪；
- RGB-D、双目或激光辅助的目标深度定位；
- 目标坐标由相机系转换到 `base_link`，再转换到 `odom`；
- 多帧滤波、一致性检查和圆心冻结；
- 里程计与 IMU 融合得到机器人二维位姿；
- 通过 Unitree 高层运动接口连续发送 `vx、vy、wz`；
- 对速度、加速度、角加速度和 jerk 进行限制；
- 使用累计有向角判定完整绕行；
- 完整的超时、失联、越界、姿态异常和急停机制；
- 全程日志记录与离线回放分析。

### 2.2 新的控制优先级

控制器按以下优先级工作：

1. **硬安全约束**：不可撞近灭火器，不可跑出允许区域；
2. **姿态与步态稳定**：roll、pitch、滑移和命令饱和必须受控；
3. **保持正确绕行方向**：避免停住或反向；
4. **最大化安全切向速度**：主要控制能力用于推进绕行进度；
5. **舒适带内弱纠偏或不纠偏**：不追求厘米级固定半径。

## 3. 系统架构

```text
相机 / 深度传感器
        │
        ▼
灭火器检测与跟踪 ──► 目标三维定位 ──► odom 坐标变换
                                         │
                                         ▼
                                  多帧滤波与圆心冻结
                                         │ C=(xc,yc)
                                         ▼
里程计 + IMU ──► 状态估计 P=(x,y), ψ ──► 状态机
                                         │
                                         ▼
                         安全环带极坐标矢量场控制器
                                         │ Vd, wz
                                         ▼
                    坐标变换 + 约束投影 + 平滑限幅器
                                         │ vx, vy, wz
                                         ▼
                              Unitree 高层运动接口
                                         │
                                         ▼
                                      机器狗
```

建议的 ROS 2 节点划分：

| 节点 | 主要职责 |
|---|---|
| `extinguisher_detector` | 目标检测、类别与置信度输出 |
| `target_localizer` | 深度估计、三维点计算、异常深度剔除 |
| `target_lock_manager` | `odom` 坐标滤波、稳定性判断、圆心冻结与解锁 |
| `state_estimator` | 里程计/IMU 融合、位姿与健康状态输出 |
| `orbit_supervisor` | 状态机、超时、安全规则、一圈完成判定 |
| `annulus_orbit_controller` | 安全环带内的切向与径向速度计算 |
| `command_limiter` | 速度包络、加速度、角加速度和 jerk 限制 |
| `unitree_motion_bridge` | 将 `vx、vy、wz` 持续发送到机器人高层接口 |
| `orbit_logger` | 记录轨迹、角度进度、距离、姿态和控制饱和信息 |

## 4. 坐标系、目标定位与圆心冻结

### 4.1 坐标系约定

- `camera_link`：相机坐标系；
- `base_link`：机器狗机身坐标系；
- `odom`：本次任务使用的局部稳定坐标系；
- \(P=[x,y]^T\)：机器狗机身中心在 `odom` 下的位置；
- \(C=[x_c,y_c]^T\)：冻结后的灭火器中心在 `odom` 下的位置；
- \(\psi\)：机器狗机身偏航角。

绕行期间所有距离、方向和累计角都必须使用同一个稳定坐标系计算。不要直接使用每帧相机坐标中的目标中心做控制，否则检测框和深度噪声会造成圆心抖动、方向反复修正和速度下降。

### 4.2 目标定位

检测到灭火器后，在检测框内部选择稳健的深度区域，例如中心区域的中位数，而不是使用单个像素。得到相机坐标系下的目标点后，通过时间同步的 TF 变换到 `odom`：

\[
C_i^{odom}=T_{odom\leftarrow camera}(t_i)C_i^{camera}
\]

每个候选点至少经过以下检查：

- 类别与置信度满足阈值；
- 有效深度像素比例满足阈值；
- 深度位于传感器可靠范围；
- 相邻帧位置跳变不超过阈值；
- TF 时间戳有效且外推误差受控；
- 目标尺寸与距离关系基本合理。

### 4.3 多帧稳定与冻结

可对最近 \(N\) 帧目标位置使用中位数、截尾均值或卡尔曼滤波。满足以下条件后冻结圆心：

\[
\operatorname{trace}(\Sigma_C)<\sigma^2_{lock}
\]

并且：

- 连续有效检测达到 `lock_min_frames`；
- 稳定持续时间达到 `lock_stable_duration`；
- 机器人到候选目标的距离合理；
- 候选中心没有明显单向漂移。

冻结后，控制器始终使用固定的 \(C_{lock}\)。视觉仍可在后台运行，用于健康监测和发现目标被人为移动，但不能把每帧检测结果直接写回控制圆心。

建议仅在以下情况解锁并停止本次绕行：

- 目标疑似被移动，且偏差持续超过时间阈值；
- `odom` 重置或定位发生跳变；
- 操作员重新开始任务；
- 当前任务已安全结束。

单纯的短时视觉丢失不应立即改变冻结圆心；只要 `odom` 仍健康，可以继续短时绕行。

## 5. 安全环带模型

定义机器人相对灭火器的位置向量：

\[
r=P-C
\]

实际半径：

\[
d=\|r\|
\]

径向单位向量指向远离灭火器的方向：

\[
\hat r=\frac{r}{d}
\]

安全区域使用三层边界，而不是单一目标半径：

| 层级 | 范围 | 作用 |
|---|---|---|
| 绝对边界 | \([R_{abs,in},R_{abs,out}]\) | 最终不可突破；触发急减速或停车 |
| 安全边界 | \([R_{safe,in},R_{safe,out}]\) | 强径向纠偏并明显降低切向速度 |
| 舒适环带 | \([R_{comf,in},R_{comf,out}]\) | 正常高速绕行区；内部不要求固定半径 |

应满足：

\[
R_{abs,in}<R_{safe,in}<R_{comf,in}
<R_{comf,out}<R_{safe,out}<R_{abs,out}
\]

`preferred_radius` 只作为可选软参考，用于抑制长时间慢漂移，绝不是必须跟踪的标准圆。

所有半径默认是**机器人机身中心到灭火器中心**的距离。配置前必须根据机器狗外形包络、灭火器半径、定位误差和制动余量换算，不能把机身中心距离误当作外壳净间距。

## 6. 状态机

```text
IDLE
  │ start
  ▼
SEARCH ──► LOCK_TARGET ──► APPROACH_ORBIT ──► ORBIT ──► EXIT ──► DONE
  ▲              │                │              │          │
  └──────────────┴────────────────┴──────────────┴──────────┘
                         recoverable failure

任意运动状态 ── unrecoverable fault / emergency ──► SAFE_STOP
```

### 6.1 `IDLE`

- 不发送运动命令或保持零速度；
- 等待任务启动；
- 检查传感器、定位、通信和急停状态。

### 6.2 `SEARCH`

- 低速原地转动或按小范围搜索策略寻找红色灭火器；
- 只有检测与深度连续有效才进入 `LOCK_TARGET`；
- 搜索超时则回到 `IDLE` 或报告失败。

### 6.3 `LOCK_TARGET`

- 将目标观测转换到 `odom`；
- 收集多帧样本并评估位置协方差；
- 满足稳定条件后冻结圆心；
- 冻结失败或候选目标丢失则返回 `SEARCH`。

### 6.4 `APPROACH_ORBIT`

该状态取代原来的 `APPROACH → MERGE`。机器人不再寻找严格圆周入口点，而是同时完成：

- 以受限径向速度进入舒适环带；
- 从零逐渐建立正确方向的切向速度；
- 将机身航向平滑调整到当前切线方向；
- 根据距离边界的余量动态限速。

轨迹可以自然形成平滑弧线或螺旋线。进入 `ORBIT` 的建议条件：

- \(d\) 位于舒适环带或规定的进入环带内；
- 航向误差绝对值小于阈值；
- 有向角速度方向正确且大于最小值；
- 位置、姿态和通信健康；
- 上述条件连续稳定一段时间。

切换到 `ORBIT` 的时刻记为 \(t_0\)，并清零累计有向角。接近阶段产生的角度不计入正式一圈。

### 6.5 `ORBIT`

- 以切向速度为主连续运动；
- 舒适环带内不做强制半径跟踪；
- 靠近边界时增加径向纠偏并降低切向速度；
- 实时累计围绕冻结圆心的有向角；
- 达到 \(2\pi\) 加可选余量后进入 `EXIT`。

### 6.6 `EXIT`

- 不瞬间把 `vx、vy、wz` 置零；
- 沿当前切向方向逐渐降低切向速度和偏航角速度；
- 可按任务要求平滑停在安全环带内，或沿切线离开；
- 速度降至停止阈值后进入 `DONE`。

### 6.7 `SAFE_STOP`

- 普通故障先按最大安全减速度平滑制动；
- 即将碰撞、姿态严重异常或急停触发时立即调用机器人安全停止能力；
- 故障未解除前禁止自动恢复高速运动。

## 7. 安全环带极坐标控制器

### 7.1 切向方向

定义绕行方向：

\[
s=\begin{cases}
+1,&\text{逆时针}\\
-1,&\text{顺时针}
\end{cases}
\]

则期望切向单位向量为：

\[
\hat t=s
\begin{bmatrix}
-\hat r_y\\
\hat r_x
\end{bmatrix}
\]

其中切向速度标量 \(v_t\ge0\)，径向速度 \(v_r>0\) 表示远离灭火器。

期望世界坐标速度为：

\[
V_d=v_t\hat t+v_r\hat r
\]

### 7.2 舒适环带死区与边界纠偏

基础的分段径向控制为：

\[
v_r=
\begin{cases}
k_{r,in}(R_{comf,in}-d),
& d<R_{comf,in}\\[4pt]
0,
& R_{comf,in}\le d\le R_{comf,out}\\[4pt]
-k_{r,out}(d-R_{comf,out}),
& d>R_{comf,out}
\end{cases}
\]

并限制：

\[
|v_r|\le v_{r,max}
\]

符号含义：

- 太靠内时 \(v_r>0\)，把机器人向外推；
- 太靠外时 \(v_r<0\)，把机器人向内拉；
- 舒适环带内 \(v_r=0\)，不为追求固定半径而频繁横移。

实际实现应在舒适带边缘使用 `smoothstep`、双曲正切或一阶滤波，避免分段函数造成控制量斜率突变。进入安全边界外侧区域后，可提高径向增益，但仍需经过速度、加速度和 jerk 限制。

如果实测发现舒适带内长期单向漂移，可加入很弱的软参考：

\[
v_{r,soft}=-k_{soft}(d-R_{pref}),
\qquad k_{soft}\ll k_{r,in},k_{r,out}
\]

该项应设置上限，且不能重新演变为严格圆跟踪。

### 7.3 世界速度转换到机身速度

高层运动接口通常接收机身坐标下的速度命令。将世界速度变换为：

\[
\begin{bmatrix}
v_x\\v_y
\end{bmatrix}
=R(-\psi)V_d
\]

高速时应限制侧向速度占比，优先让机身朝向切线，通过前进与偏航完成绕行，而不是长时间大幅横移。

### 7.4 航向与偏航控制

切线期望航向为：

\[
\psi_t=\operatorname{atan2}(\hat t_y,\hat t_x)
\]

航向误差：

\[
e_\psi=\operatorname{wrap}(\psi_t-\psi)
\]

由于半径允许变化，偏航前馈必须使用当前实际半径 \(d\)，而不是固定参考半径：

\[
\omega_{ff}=s\frac{v_t}{\max(d,d_\epsilon)}
\]

偏航命令可写为：

\[
\omega_z=\omega_{ff}+k_\psi e_\psi
\]

再经过角速度、角加速度和 jerk 限制。当航向误差较大时，切向速度应自动下降，防止机器人在机身尚未对准时高速横移。

### 7.5 基于实际半径的切向速度上限

对当前实际半径 \(d\)，切向速度的物理上限为：

\[
v_{cap}(d)=\min\left(
v_{t,max},
\omega_{max}d,
\sqrt{a_{lat,max}d}
\right)
\]

三项分别对应：

- 最大可用平移速度；
- 最大偏航角速度；
- 最大允许等效横向加速度，因为 \(a_{lat}=v_t^2/d\)。

最终切向速度建议为：

\[
v_t=v_{cap}(d)\,q_d\,q_\psi\,q_r\,q_{pose}\,q_{sat}
\]

其中各缩放因子均属于 \([0,1]\)：

- \(q_d\)：越靠近安全边界，速度越低；
- \(q_\psi\)：航向误差越大，速度越低；
- \(q_r\)：径向纠偏需求越大，速度越低；
- \(q_{pose}\)：roll、pitch 或滑移风险增大时降速；
- \(q_{sat}\)：组合命令接近机器人能力边界时降速。

可用距离安全余量构造 \(q_d\)：

\[
m(d)=\min(d-R_{safe,in},\ R_{safe,out}-d)
\]

当 \(m\le0\) 时进入强降速区；当 \(m\ge m_{full}\) 时允许全速，中间用平滑函数插值。

### 7.6 组合命令约束

不能同时把 `vx`、`vy` 和 `wz` 都推到各自最大值。可使用椭球包络投影：

\[
\left(\frac{v_x}{V_x}\right)^2+
\left(\frac{v_y}{V_y}\right)^2+
\left(\frac{\omega_z}{\Omega}\right)^2\le1
\]

然后依次限制：

\[
|\dot v_x|\le a_{x,max},\quad
|\dot v_y|\le a_{y,max},\quad
|\dot\omega_z|\le\alpha_{max}
\]

以及：

\[
|\ddot v_x|\le j_{x,max},\quad
|\ddot v_y|\le j_{y,max},\quad
|\ddot\omega_z|\le j_{\omega,max}
\]

控制循环建议从稳定的 20–50 Hz 起步，重点保证状态时间戳、延迟和发送周期稳定。运动期间连续发送速度命令，避免“走一步、停一下、再走一步”的 stop-and-go 模式。

## 8. 一圈完成判定

轨迹不再是严格圆，因此不能把以下量作为主要完成条件：

- 固定运行时间；
- 行驶路程达到 \(2\pi R\)；
- 经过一串圆形航点；
- 单独使用“回到起点附近”。

### 8.1 累计有向角

在 `ORBIT` 入口时保存：

\[
r_0=P_0-C
\]

相邻两个有效控制周期：

\[
r_{k-1}=P_{k-1}-C,\qquad r_k=P_k-C
\]

角度增量使用叉积与点积计算，避免直接对两个 `atan2` 结果相减时发生 \(\pm\pi\) 跳变：

\[
\Delta\theta_k=operatorname{atan2}
\left(
r_{k-1,x}r_{k,y}-r_{k-1,y}r_{k,x},
r_{k-1}\cdot r_k
\right)
\]

累计有向角：

\[
\Theta_k=\Theta_{k-1}+\Delta\theta_k
\]

将指定方向统一为正进度：

\[
\Gamma_k=s\Theta_k
\]

无论顺时针还是逆时针，完成条件统一为：

\[
\Gamma_k\ge2\pi+\theta_{margin}
\]

反方向运动会产生负进度并自动抵消此前累计值，因此不会把来回摆动误判成完整一圈。

### 8.2 有效性门控

只在以下条件满足时接受角度增量：

- `odom` 与 IMU 状态有效；
- 两帧时间间隔位于合理范围；
- \(d>d_\epsilon\)；
- 单帧位移和 \(|\Delta\theta_k|\) 未超过物理可达阈值；
- 冻结圆心未变化；
- 没有定位重置或时间戳倒退。

异常样本应丢弃并计数，而不是直接加入进度。连续异常超过阈值则减速或停止。

### 8.3 推荐完成条件

```python
directional_progress = orbit_direction * signed_angle_sum

completed = (
    directional_progress >= 2.0 * math.pi + angle_margin
    and absolute_inner_radius < distance < absolute_outer_radius
    and localization_healthy
    and not safety_fault
)
```

可选增加“当前位置接近 `ORBIT` 起点”的视觉效果条件，例如距离小于 0.30 m，但它不能替代累计有向角，也不建议作为默认硬条件。

## 9. 控制主循环伪代码

```python
while task_active:
    now = clock.now()
    pose = state_estimator.pose_at(now)       # x, y, yaw
    health = safety_monitor.check(now)

    if health.emergency:
        state = SAFE_STOP

    if state == SEARCH:
        cmd = search_controller.update()
        if detector.has_stable_candidate():
            state = LOCK_TARGET

    elif state == LOCK_TARGET:
        target_lock.add(localizer.target_in_odom())
        cmd = zero_command()
        if target_lock.ready():
            center = target_lock.freeze()
            state = APPROACH_ORBIT

    elif state in (APPROACH_ORBIT, ORBIT):
        r = vec2(pose.x, pose.y) - center
        d = norm(r)
        r_hat = r / max(d, distance_epsilon)
        t_hat = orbit_direction * vec2(-r_hat.y, r_hat.x)

        radial_speed = radial_controller.update(d)
        speed_cap = min(
            max_tangential_speed,
            max_yaw_rate * d,
            sqrt(max_lateral_accel * d),
        )

        tangent_heading = atan2(t_hat.y, t_hat.x)
        heading_error = wrap(tangent_heading - pose.yaw)

        tangential_speed = speed_cap * (
            distance_scale(d)
            * heading_scale(heading_error)
            * radial_scale(radial_speed)
            * posture_scale(health)
            * saturation_scale()
        )

        if state == APPROACH_ORBIT:
            tangential_speed *= entry_ramp.update(now)

        world_velocity = (
            tangential_speed * t_hat
            + radial_speed * r_hat
        )
        vx, vy = rotate_world_to_body(world_velocity, pose.yaw)
        wz = (
            orbit_direction * tangential_speed / max(d, distance_epsilon)
            + heading_gain * heading_error
        )

        cmd = capability_envelope.project(vx, vy, wz)

        if state == APPROACH_ORBIT and orbit_entry_stable():
            angle_accumulator.reset(r, now)
            state = ORBIT

        elif state == ORBIT:
            angle_accumulator.update_if_valid(r, now)
            if completion_conditions_met():
                exit_ramp.start(cmd, now)
                state = EXIT

    elif state == EXIT:
        cmd = exit_ramp.update(now)
        if exit_ramp.finished():
            state = DONE

    elif state in (DONE, IDLE):
        cmd = zero_command()

    elif state == SAFE_STOP:
        cmd = safety_stop_controller.update(health)

    cmd = acceleration_and_jerk_limiter.update(cmd, now)
    unitree_bridge.send_move(cmd.vx, cmd.vy, cmd.wz)
```

安全监控应独立于主状态机运行；即使感知或控制节点阻塞，也要有看门狗使运动命令超时失效。

## 10. 初始参数建议

以下数值仅用于第一轮低速实机调试，必须结合具体 Unitree 型号、步态、地面摩擦、机身尺寸、灭火器尺寸、定位精度和高层接口能力重新标定。

```yaml
task:
  orbit_direction: 1              # +1: CCW, -1: CW
  control_frequency_hz: 50.0
  orbit_angle_margin_deg: 3.0
  max_task_duration_s: 60.0

target_lock:
  detection_confidence: 0.70
  lock_min_frames: 15
  lock_stable_duration_s: 0.50
  max_position_std_m: 0.04
  max_candidate_jump_m: 0.15
  moved_target_threshold_m: 0.20
  moved_target_hold_s: 0.50

orbit_band:
  absolute_inner_radius_m: 0.50
  absolute_outer_radius_m: 1.50
  safety_inner_radius_m: 0.60
  safety_outer_radius_m: 1.40
  comfort_inner_radius_m: 0.80
  comfort_outer_radius_m: 1.25
  preferred_radius_m: 1.00       # 可选软参考，不是严格目标

orbit_entry:
  max_heading_error_deg: 20.0
  min_signed_angular_rate_rad_s: 0.10
  stable_duration_s: 0.30

controller:
  radial_gain_inner: 1.0
  radial_gain_outer: 1.0
  radial_soft_gain: 0.0          # 初始关闭；发现慢漂移后再小幅开启
  max_radial_speed_mps: 0.20
  heading_gain: 1.5
  distance_epsilon_m: 0.10

speed_limits:
  max_tangential_speed_mps: 0.30
  max_body_lateral_speed_mps: 0.15
  max_yaw_rate_rad_s: 0.80
  max_lateral_accel_mps2: 0.60
  max_linear_accel_mps2: 0.40
  max_linear_decel_mps2: 0.60
  max_yaw_accel_rad_s2: 1.00
  max_linear_jerk_mps3: 1.50
  max_yaw_jerk_rad_s3: 3.00

safety:
  odom_timeout_s: 0.20
  imu_timeout_s: 0.20
  command_watchdog_s: 0.20
  max_roll_deg: 15.0
  max_pitch_deg: 15.0
  hard_stop_roll_deg: 25.0
  hard_stop_pitch_deg: 25.0
  max_single_position_jump_m: 0.20
  max_single_angle_step_deg: 15.0
```

若用户给出的 0.5–1.5 m 是外壳到灭火器表面的净间距，而不是中心距，以上半径必须先加上机器狗半宽、灭火器半径和定位误差余量。

## 11. 安全机制

### 11.1 距离安全

- 进入安全边界外的缓冲区：增强径向纠偏，降低切向速度；
- 接近绝对边界：切向速度降至低值，优先朝安全方向运动；
- 越过绝对边界或预测将在制动距离内越界：触发安全停止；
- 使用预测距离而不只看当前距离：

\[
d_{pred}=\left\|r+V_dT_{look}\right\|
\]

### 11.2 定位与感知安全

- `odom`、IMU 或 TF 超时：立即降速，超过恢复窗口则停止；
- `odom` 跳变：冻结角度累计并停止，不允许带着旧圆心继续跑；
- 冻结后短时看不到灭火器：若定位健康，可继续限定时间；
- 视觉持续显示灭火器被移动：停止并重新执行搜索与锁定，不在线追随移动圆心。

### 11.3 姿态与运动安全

- roll、pitch 接近阈值时连续降速；
- 达到硬阈值、跌倒状态或足端接触异常时立即安全停止；
- 横移、前进和偏航组合接近能力包络时整体缩放；
- 持续命令饱和说明当前速度不可执行，应自动降级而不是继续积分纠偏；
- 监测实际有向角速度，长时间低于阈值视为卡住。

### 11.4 通信与软件安全

- 高层运动命令设置独立看门狗；
- 控制线程不得被日志、视觉推理或磁盘写入阻塞；
- 安全监控与运动控制采用不同执行线程或进程；
- 状态切换、圆心冻结、解锁、越界和急停均写入事件日志；
- 实机调试必须保留操作员物理急停和清晰的安全区域。

## 12. 提速策略

提速不能只增加 `max_tangential_speed`。应按以下顺序逐级进行，每一级只有在连续多次通过安全与稳定标准后才进入下一级。

### 12.1 先减少不必要纠偏

- 确保圆心冻结在 `odom`，避免视觉框抖动进入控制闭环；
- 舒适环带内关闭强径向控制；
- 降低高速下的侧向 `vy`，主要依靠切向前进和偏航；
- 检查航向与坐标变换符号，消除系统性振荡；
- 保持固定控制周期并测量端到端延迟。

### 12.2 再提高可执行速度

建议用参数扫描寻找“最小安全稳定半径 + 对应最大稳定速度”：

```text
软参考半径：0.8、1.0、1.2 m
切向速度：0.25、0.30、0.35、0.40 ... m/s
方向：顺时针与逆时针分别测试
地面：按实际使用地面分别标定
```

每组至少记录：

- 一圈完成时间；
- 最小和最大实际半径；
- 超出舒适环带的时间比例；
- 最大 roll、pitch 与偏航角速度；
- 实际与命令速度偏差；
- 命令饱和比例；
- 反向角度、滑移、停顿和故障次数。

### 12.3 理解半径与时间的关系

若近似以半径 \(d\) 匀速运行，一圈时间为：

\[
T(d)\approx\frac{2\pi d}{v_{cap}(d)}
\]

而：

\[
v_{cap}(d)=\min\left(v_{t,max},\omega_{max}d,
\sqrt{a_{lat,max}d}\right)
\]

因此：

- 受平移速度限制时，小半径通常更快；
- 受最大偏航角速度限制时，不同半径的一圈时间可能接近；
- 受横向加速度、步态稳定或摩擦限制时，过小半径会导致侧滑和姿态恶化。

不能直接假设 0.5 m 或 1.5 m 最快，必须通过实测选择最优工作区。

### 12.4 分级自动提速

可以在离线评估后实现保守的分级调参：

1. 连续 \(N\) 圈无安全事件；
2. 绝对边界零越界；
3. 姿态峰值与命令饱和比例低于阈值；
4. 有向角效率接近 1；
5. 将局部速度上限提高 5%–10%；
6. 任一指标恶化则退回上一个已验证参数。

不建议在首次实机测试中在线自动探索极限速度。

## 13. 验收指标

严格半径误差 RMS 不再是核心指标。建议按以下指标验收：

| 类别 | 指标 | 建议标准 |
|---|---|---:|
| 完成性 | 指定方向累计有向角 | \(\ge2\pi\) 加设定余量 |
| 完成性 | 一圈成功率 | 低速验证阶段 100% |
| 方向性 | 绕行方向反转次数 | 0 |
| 安全 | 最小中心距 | \(\ge R_{abs,in}\) |
| 安全 | 最大中心距 | \(\le R_{abs,out}\) |
| 安全 | 碰撞、跌倒、急停 | 0 |
| 稳定 | 最大 roll/pitch | 不超过设定安全阈值 |
| 连续性 | 中途完全停止次数 | 0 |
| 连续性 | 超加速度或 jerk 的命令突变 | 0 |
| 控制质量 | 超出舒适环带时间比例 | 越低越好，建议初期 < 10% |
| 控制质量 | 命令饱和时间比例 | 越低越好，建议初期 < 5% |
| 效率 | 一圈完成时间 | 在全部安全约束满足时越短越好 |
| 鲁棒性 | 短时视觉丢失 | 不引起圆心抖动或方向反转 |

定义有向绕行效率：

\[
\eta=\frac{|\Theta(T)|}{\int_0^T|\dot\theta(t)|dt}
\]

理想情况下 \(\eta\) 接近 1；频繁正反摆动会使分母增加、效率下降。若任务恰好在 \(|\Theta|\approx2\pi\) 完成，也可用 \(2\pi\) 作为分子近似。

## 14. 测试与开发路线

### 阶段 1：离线与仿真验证

- 对坐标变换、切向方向和径向符号做单元测试；
- 用圆形、椭圆形、螺旋形和带噪轨迹验证累计有向角；
- 注入 \(\pm\pi\) 跨越、时间戳异常和位置跳变；
- 验证顺时针、逆时针和短时倒退时的进度符号；
- 检查边界控制的连续性与限幅效果。

### 阶段 2：静态目标定位与冻结

- 机器人静止，重复检测不同距离和角度的灭火器；
- 评估圆心均值、标准差、离群率和冻结时间；
- 移动相机但不移动灭火器，验证 `odom` 下圆心保持稳定；
- 模拟短时遮挡，确认冻结中心不被清空或更新。

### 阶段 3：低速接近与绕行

- 初始切向速度 0.25–0.30 m/s；
- 舒适带从较宽范围开始；
- 分别测试不同初始方位和初始距离；
- 验证 `APPROACH_ORBIT → ORBIT` 无停顿、无突变；
- 验证一圈完成后 `EXIT` 平滑。

### 阶段 4：故障注入

- 临时遮挡灭火器；
- 暂停或延迟里程计消息；
- 注入目标位置跳变；
- 模拟命令链路超时；
- 将机器人引导至安全边界附近；
- 验证每种异常都进入预期降速或停车路径。

### 阶段 5：实机提速与参数标定

- 每次只调整一个主参数；
- 顺、逆时针分别标定；
- 使用统一日志和重复的起始条件；
- 以安全约束为硬门槛，以完成时间为优化目标；
- 保存每个地面和步态下最后通过验收的参数集。

## 15. 建议日志字段

控制频率下至少记录：

```text
timestamp
state
target_center_x, target_center_y, target_locked
robot_x, robot_y, robot_yaw
distance_d
radial_speed_cmd, tangential_speed_cmd
vx_raw, vy_raw, wz_raw
vx_limited, vy_limited, wz_limited
heading_error
delta_signed_angle, signed_angle_sum, directional_progress
roll, pitch, measured_yaw_rate
distance_scale, heading_scale, radial_scale, posture_scale
command_saturated
localization_healthy, perception_healthy, communication_healthy
safety_event
```

建议额外生成每次任务的摘要：完成状态、一圈时间、半径范围、舒适带外时间比例、姿态峰值、饱和比例、有向效率和安全事件。

## 16. 建议项目目录

```text
unitree_extinguisher_orbit/
├── README.md
├── config/
│   ├── detector.yaml
│   ├── target_lock.yaml
│   ├── orbit_controller.yaml
│   └── safety.yaml
├── launch/
│   ├── perception.launch.py
│   └── orbit_system.launch.py
├── src/
│   ├── extinguisher_detector/
│   ├── target_localizer/
│   ├── target_lock_manager/
│   ├── orbit_supervisor/
│   ├── annulus_orbit_controller/
│   ├── command_limiter/
│   ├── unitree_motion_bridge/
│   └── orbit_logger/
├── test/
│   ├── test_angle_accumulator.py
│   ├── test_radial_controller.py
│   ├── test_command_limiter.py
│   └── test_state_machine.py
├── scripts/
│   ├── plot_orbit_log.py
│   └── summarize_trial.py
└── logs/
```

## 17. 最终方案摘要

本方案不再生成并严格追踪一条固定圆轨迹，而是把任务直接表达为环绕约束：

\[
\boxed{
R_{abs,in}<d<R_{abs,out},
\quad V_d=v_t\hat t+v_r\hat r,
\quad \Gamma=s\sum_k\Delta\theta_k\ge2\pi
}
\]

其中：

- 圆心在 `odom` 中经多帧稳定后冻结；
- 切向速度承担主要绕行任务；
- 径向速度只在舒适环带外或边界附近明显介入；
- 偏航前馈与速度上限都使用当前实际半径 \(d\)；
- 一圈由累计有向角判定，而不是固定路径长度或回到某个航点；
- 所有输出都经过组合能力包络、加速度、角加速度与 jerk 限制；
- 安全监控可以随时覆盖普通控制命令。

这套结构比严格圆轨迹跟踪更符合“只需安全、顺滑、快速地绕目标一圈”的真实目标，也能减少无意义的半径纠偏，为提高切向速度保留更多控制余量。
