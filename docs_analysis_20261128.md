# Embuddy 工作区导航程序问题全量分析报告

- **分析时间**：2026-11-28
- **目标设备**：T800 Pro（Jetson AGX Orin，`ubuntu@192.168.137.158`）
- **分析范围**：`/home/ubuntu/embuddy_ws` 导航源码、配置文件、Nezha 底层运控配置、实时 ROS2 运行状态、以及 2026-11-28 全量 38 次任务（`data/navigation_missions/`）与 4 次真机试验（`data/navigation_trials/`）日志。

---

## 一、导航系统现状总览

当前 `embuddy_ws` **并未在真机上使用 Nav2 做控制**（`scripts/nav2_shadow.py` 仅在 `ROS_DOMAIN_ID=79` 隔离域做离线影子测试），而是采用自研点到点执行栈：

```text
ODIN2 驱动 (odin_ros_driver_rev1 + post_process_node)
   └─► 3D 点云定位 (embuddy_mapping / map_localizer)
          ├─► 预览节点 (scripts/navigation_preview.py)
          └─► 导航执行器 (scripts/navigation_executor.py)
                 └─► 控制器层 (PointFollower / AttendedPointTrial / SmoothPointTrial / GuidedPointTrial / PursuitTourPoint / ContinuousRoute)
                        └─► /motion/body_vel_cmd ──► Nezha 底层运控 (rl_basic)
```

实测统计（`data/navigation_missions/` 38 次任务 + `data/navigation_trials/` 4 次试验）：
- 38 次任务中，18 次为无运动预检（`READY`），真机运动执行共 20 次：仅 **5 次成功**，其余 **15 次中途 `STOPPED` 失败**；
- 最近 4 次专项真机试验中：**1 次成功、2 次 `STOPPED`、1 次 `ABORTED`**（`writer_or_controller_deadline`）。

共排查出 **18 项问题**，按严重程度与所属层级汇总如下。

---

## 二、问题清单

### （一）底层运控与动力学耦合问题（最核心物理根因）

#### 1. 底层 `rl_basic` 的 `0.1 Hz` 低通滤波与 `0.2` 死区导致 1.05~1.20m 超长滑行及短距死区
- **证据**：
  - Nezha（`192.168.0.163`）`rl_basic/default.yaml` 配置了：
    - `enable_remote_command_lpf: true`
    - `remote_command_cut_off_frequency: 0.1`
    - `command_deadband: 0.2`
  - `config/t800pro_stopping_evidence.json` 记录的 4 次实测归零停机残余滑行距离分别为 **1.185m、1.047m、1.146m、1.201m**（峰值速度 0.885 m/s）。
- **后果**：
  - 常规 `PointFollower` 速度上限（`0.12 m/s`）低于实测迈步门槛（`~0.20 m/s`），根本无法起步；
  - 执行器被迫采用 `0.95` 高脉冲起步 + 提前 `1.15~1.42m` 切断归零滑行的“开环掷骰子”式停点；
  - **0.4m ~ 1.0m（或 1.5m）区间形成不可补走死区**：一旦滑行停偏在到点容差（0.2~0.4m）外、又小于最小起步距离（1.0~1.5m），任务直接失败（实测多次报 `Stopped too close for a verified gait restart and outside arrival tolerance`、`Saved target must be within arrival tolerance or 1.5..6m away for the measured gait`、`Stopped outside position tolerance; explicit new goal required`）。

#### 2. 底层自动摇头 (`head_shake_enable: true`) 与上层头腰冻结门控直接冲突
- **位置**：Nezha `rl_basic/default.yaml` vs `scripts/motion_jog_guard.py`（L50-57）
- **问题**：底层启用了 `head_shake_enable: true`（涉及 `J41_HEAD_PITCH`、`J42_HEAD_YAW`）；而上层 `inhibit()` 强制要求头/腰指令绝对值 `<= 0.03 rad` 且关节实测偏差 `<= 0.03 rad`（`commissioning` 模式仅放宽腰部 `J12` 到 `0.10 rad`，头部仍锁 `0.03 rad`）。
- **后果**：任意轻微点头/摇头都会触发 `head_or_waist_not_neutral` 或 `head_or_waist_changed` 立即中止导航。

#### 3. 正式导航验收体系未闭合，真机长期运行在临时试运行分支
- **位置**：`config/t800pro_stopping_evidence.json`、`scripts/navigation_executor.py`（L24-35, L90-98）
- **问题**：
  - `t800pro_stopping_evidence.json` 中 `"commissioned": false`，机器上无已验收的真机 `profile`，`route_execution.py` 只能靠 `--saved-point --guided-tour` 绕过 `validate_profile()`；
  - 当前实时检查 `/motion/motion_state` 无消息输出，而 `inhibit()` 强依赖 `/motion/motion_state` 新鲜度 `<= 0.7s` 且状态为 `rl_basic`。

---

### （二）规划、轨迹跟踪与状态机缺陷（实测最高频故障）

#### 4. 行进中完全无动态避障 / 无重规划，遇障即死停
- **位置**：`scripts/smooth_point_trial.py`（L139-150）
- **问题**：路径仅在 `WAITING_FOR_CLEARANCE` 阶段一次性生成（三次贝塞尔曲线或静态 A* 折线）。进入 `PRETURNING` / `CURVING` / `COASTING` 后不再做任何局部避障或重规划，只要 `curve_clear()` 检测到任意一点被挡即立刻 `STOPPED`。
- **实测证据**：`1795867564374757500_leg_execute.json` 在距终点仅 `0.398m` 时因 `Curved trial corridor blocked` 直接停车失败。

#### 5. 曲线跟踪与预转向硬阈值在大延迟下极易超限中断
- **位置**：`scripts/smooth_point_trial.py`（L160-178）
- **历史 38 次任务失败统计**：
  | 失败原因 | 出现次数 | 代码硬阈值 / 根因 |
  |---|---:|---|
  | `Curved trial heading limit exceeded` | 3 | 航向误差写死 `0.35 rad`（~20°），0.1Hz 滤波滞后下极易超限 |
  | `Continuous initial turn deadline reached` | 3 | `PRETURNING` 需同时满足误差/预测/角速度/指令四项收敛（L166），死区与滤波下反复拉扯至 45s 超时 |
  | `Curved trial cross-track limit exceeded` | 2（+多次触发 recovery） | 横向偏差写死 `0.25 m`，双足左右摆动 + 转向延迟轻易突破 |
  | `Initial turn translated beyond 0.15m` | 1 | 原地转向伴随小幅平移，`SmoothPointTrial` 仅允许 `0.15m`（仅 `GuidedPointTrial` 放宽至 `0.45m`） |

#### 6. 转向预测模型硬编码不对称经验系数，与底层滤波及测速滞后失配
- **位置**：`scripts/predictive_turn.py`（L27, L63）、`scripts/smooth_point_trial.py`（L92, L99）、`scripts/continuous_route.py`（L20, L27）、`scripts/navigation_executor.py`（L225）
- **问题**：
  - 硬编码左转 `0.55~0.6`、右转 `0.9` 的非对称增益，以及固定 `0.9s` 指令积分窗和 `0.3s` 角速度外推；
  - `navigation_executor.py` 用 `0.6s` 历史差分计算线/角速度，本身引入 `~0.3s` 相位滞后，叠加底层 `0.1Hz` 低通滤波（时间常数 `~1.6s`），预测航向与真实航向持续失配，导致转向过冲或震荡。

#### 7. `COASTING` 滑行期走廊外延检查过严，无动态障碍也会误判受阻
- **位置**：`scripts/smooth_point_trial.py`（L65-78）、`scripts/guided_point_trial.py`（L61-64）
- **问题**：`curve_clear()` 会沿 `approach_yaw` 将终点再向前外延 `max(0.35, position_tolerance + margin)`（约 `0.55m`）。即使终点本身安全且前方无动态障碍物，只要终点后方 `0.55m` 扫到静态地图未知区或膨胀边界就会直接拉停。
- **实测证据**：20:58 的 `1795870690404364600_goal_execute.json` 报 `Goal stopping corridor blocked during coast`，但 `clearance_debug` 为 `{"nearby_high_points": 0, "height_range_m": []}`。

#### 8. `StopEnvelope` 刹车预测模型样本极少，存在起步盲区与外推迫停
- **位置**：`scripts/gait_feedback.py`（L52-65）、`scripts/guided_point_trial.py`（L66-74）
- **问题**：
  - 仅依赖 4 条样本做逆距离加权拟合，速度超过 `0.965 m/s`（`0.885 + 0.08`）即强制置 `force_coast = True` 迫停（实测已触发 `Motion outside measured stopping envelope; explicit new goal required`）；
  - `not self.response.confirmed` 时 `stopping_distance()` 返回 `0.0`，起步确认期（0.25~3.5s）无刹车距离保护；一旦确认则瞬间跳变到 `1.15~1.42m`，短距离极易过冲或突停。

#### 9. 多点连续路线 `ContinuousRoute` 恢复脆弱，且存在多套割裂的导航控制器
- **位置**：`scripts/continuous_route.py`（L39, L85-98）、`scripts/route_execution.py`（L109, L125）
- **问题**：
  - 恢复重试仅覆盖 2 种偏差且最多 1 次；`RECOVERY_SETTLING` 期间仍用**偏差前的旧曲线**调用 `curve_clear()`，容易直接报 `Recovery corridor blocked`；
  - 单站传 `--seconds 120`，但预转（45s）+ 行走（18s）+ 终转（45s）+ 停稳（4.5s）极易撞上 120s 超时；
  - 工作区并存 `PointFollower`、`AttendedPointTrial`、`SmoothPointTrial`、`GuidedPointTrial`、`PursuitTourPoint`、`ContinuousRoute`、`RouteMission`（未接入）、`nav2_shadow.py` 以及 20:45~20:58 跑过的 `goal_seeking` 临时版本（现已不在仓库中），代码割裂、行为难以统一。

---

### （三）实时性、并发与工程实现 Bug

#### 10. 控制 / 写入线程撞死线，实测触发 `ABORTED: writer_or_controller_deadline`
- **位置**：`scripts/navigation_executor.py`（L270-274, L298-299）
- **实测证据**：20:46 的 `1795869997577719400_goal_execute.json` 直接因 `writer_or_controller_deadline` 中止，日志显示 `planner` 周期从 `0.100s` 劣化到 **`0.156s ~ 0.167s`**。
- **根因**：`writer()` 要求自身周期 `<= 80ms`、指令年龄 `<= 250ms`；而 `planner()` 在同一 Python 进程内每 100ms 执行点云变换 + 全图距离变换 + JSON 序列化 + **每帧同步写盘**（`progress.tmp -> progress.json`），叠加 Python GIL 争抢与高 CPU 负载，极易超时中止。

#### 11. 每帧（10Hz）对整张地图跑 `distance_transform_edt`，无缓存、无 ROI 裁剪
- **位置**：`scripts/navigation_geometry.py`（L46-50）
- **问题**：每次 `update()` 都对完整二维栅格重算全图欧氏距离变换，未缓存静态地图距离场，也未按机器人周围局部窗口裁剪，直接造成 CPU 飙升与周期抖动。

#### 12. `navigation_executor.py` 存在多线程无锁数据竞争（Race Condition）
- **位置**：`scripts/navigation_executor.py`（L150, L199, L217-299）
- **问题**：
  - `report` 字典在 `planner()` 线程和 `writer()` 线程（`emit()` 修改 `motion_commands`/`nonzero_command_count`/`peak_command`，超时时 `report.update(...)`）间**无锁并发读写**；
  - `odom_history` 在 ROS 回调 `odom()` 中 `append`，却在 `planner()` 中无锁遍历 `list(odom_history)`。

#### 13. `navigation_readiness.py` 硬编码旧款 25 维 T800，在 43 维 T800 Pro 上失效
- **位置**：`scripts/navigation_readiness.py`（L13, L38-40）
- **问题**：硬编码加载 `t800_head_chain.json` 且判断 `len(positions) == 25`（索引 `12/23/24`），在当前 43 维的 `t800pro` 上会直接跳过关节链与头腰检查。

---

### （四）感知、避障与坐标标定问题

#### 14. 缺少自车点云过滤（Self-Filter），粗暴忽略 0.25m 以下障碍物带来双向风险
- **位置**：`config/navigation_obstacles.json`、`scripts/navigation_geometry.py`（L15）、`scripts/navigation_preview.py`（L72）
- **问题**：
  - 未对自身躯干/手臂/腿部点云做自滤波，直接配置 `ignore_low_obstacles: true, ignore_below_m: 0.25`，导致**台阶、门槛、线缆、脚边低矮障碍及负障碍（坑洞）完全不可见**；
  - 同时 `obstacle_cells()` 仅需**单帧 2 个点**（无多帧时间滤波）即判障碍，手臂摆动或偶发噪点（`>= 0.25m`）会瞬间拉停导航（如 `1795867564374757500` 仅 4 个 `0.26~0.31m` 的点就中止任务）。

#### 15. 预览节点与执行节点的坐标系、膨胀半径、障碍时间窗不一致
- **位置**：`scripts/navigation_preview.py` vs `scripts/navigation_executor.py`
- **差异对比**：
  | 维度 | `navigation_preview.py`（Web 预览） | `navigation_executor.py`（真机执行） |
  |---|---|---|
  | 规划位姿 | ODIN 传感器位姿 (`odin_imu`) | 反算机体底座位姿 (`LINK_BASE`) |
  | 膨胀半径 | `0.45 m` | `0.45 + res * 0.71 ≈ 0.486 m` |
  | 动态障碍 | 2 秒多帧累积 (`self.tracks`) | 单帧即时点云（无时间窗） |
- **后果**：Web 预览显示路径畅通，真机点击执行却可能报起点净空不足或通道被挡；反之亦然。

#### 16. 物理外参未标定、点位全为草稿坐标、关节时间戳为 0 靠接收时刻配对
- **位置**：`src/embuddy_perception/config/t800pro_head_chain.json`、`scripts/navigation_executor.py`（L134-136, L188）
- **问题**：
  - `t800pro_head_chain.json` 明确标注 `"status": "official_reference_not_verified_on_this_hardware"`（理论 URDF 参数，未做实机标定）；
  - `/hardware/joint_state` 的 header 时间戳为 0，只能用本机 `time.monotonic()` 接收时刻做最近邻配对（阈值 `80ms`），运动及高负载下会引入 `base_to_imu` 反算误差；
  - 所有任务均标记 `"draft_coordinates_used": true`。

---

### （五）定位与整机资源问题

#### 17. 无初值全局定位不稳定，定位瞬时跳变或掉帧直接中止导航
- **位置**：`src/embuddy_mapping/embuddy_mapping/map_localizer.py`（L283-284）、`scripts/navigation_pose_guard.py`（L13-19）
- **问题**：无初值全局搜索存在超时问题；局部 ICP 连续失败 3 次即 `invalidate` 退回全局搜索；而 `pose_step_fault()` 只要单步地图校正 `> 0.12m` 或 `> 0.10 rad`、或源时间间隔 `> 0.4s`，执行器即刻 `ABORTED`。

#### 18. 常驻进程 CPU 长期高负载且无资源隔离，挤压实时控制线程
- **实测数据**（12 核 Orin，`load average: 4.57, 6.39, 6.78`）：
  - `post_process_node`：**205% CPU**
  - `web_console.py`：**47.4% CPU**
  - `teach_points_node.py`：**47.3% CPU**
  - `map_localizer`：**42.3% CPU**
  - `odin_ros_driver_node`：**35.2% CPU**
  - `navigation_preview.py`：**21.3% CPU**
  - `ros2 bag record`：**12.2% CPU**
- **后果**：导航执行期间，非必要的预览与采点进程仍在全速抢占 CPU，直接加剧问题 10 的控制周期超时。

---

## 三、建议修复优先级

| 优先级 | 聚焦方向 | 对应问题编号 | 核心动作 |
|---|---|---|---|
| **P0（治本）** | 底层运控参数 & 实时性 | #1, #2, #3, #10, #11, #12, #18 | 核实并调整 Nezha `rl_basic` 滤波/死区/自动摇头；优化 `clearance_grid`（静态缓存+局部 ROI）；移除每帧同步写盘；修复 `report`/`odom_history` 锁竞争；导航执行时降频或暂停预览/采点进程 |
| **P1（治控）** | 规划、跟踪与停点闭环 | #4, #5, #6, #7, #8, #9 | 引入行进中局部重规划/避障；解耦或修正 `COASTING` 终点后外延误杀；基于调优后的底层动力学重新标定速度/转向/刹车模型，消除 0.4~1.5m 短距死区；收敛统一控制器架构 |
| **P2（补齐）** | 感知、一致性与标定 | #13, #14, #15, #16, #17 | 增加自车点云过滤与多帧障碍确认；统一 preview 与 executor 的位姿/半径/障碍窗口；修复 `navigation_readiness.py` 的 43 维适配；补做实机外参标定与定位抗跳变优化 |
