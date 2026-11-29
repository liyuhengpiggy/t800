# T800-PRO / Embuddy 开发工作空间

2026-11-28目标收敛控制：新增实时目标纠偏、粗转衔接行走及停车扫掠检查，独立实验开关不再因偏离参考线25cm直接中止。两轮实机尚未到站；已修复计算耗时，并继续修订起步短时侧向运动预测。最终修订纯计算与11项ROS检查通过，尚待实机到点验收，网页默认未切换。见[目标收敛开发与测试记录](docs/GOAL_CONVERGENCE_20261128.md)。

2026-11-28后续实机复测：新实验完成双向转动和实际行走，但左转目标因障碍中止，多站任务首段又因横向偏差及停车过程静态地图净空中止，未完成新整路线验收。现场确认停稳无异常，结束速度发布者0；默认开关保持关闭。下一步优先改善行走跟踪与停车包络，见[响应证据复测记录](docs/LEG_RESPONSE_EVIDENCE_20261128.md)。

2026-11-28响应证据改进：手柄与关节对照后新增姿态摆动预测抑制，以独立实验开关完成一次2m/右偏30°实机点到点，停稳误差29.71cm/9.20°，全程未接管。网页默认仍用既有稳定行为，待多站与双向复测后再启用新开关。见[响应证据与单目标实测](docs/LEG_RESPONSE_EVIDENCE_20261128.md)。

2026-11-28后续平滑衔接实验：软件隔离检查通过，实机仍中止，未完成新的整路线验收。机器人已恢复此前完整跑通版本，研究源码保留在本地，未作为实机改进验收。见[衔接实验与恢复记录](docs/ENTRY_HANDOFF_20261128.md)。

2026-11-28连续导览实测：一次启动完成2→3→4→5，全程未操作手柄，各站均在40cm/15°内停稳；3号点途中自动停车重规划一次。已部署连续站序执行、速度自适应前视转向、到站事件及从指定站开始的网页入口。单轮通过，平滑性与重复稳定性仍需继续验证。见[连续路线记录](docs/CONTINUOUS_ROUTE_20261128.md)。

2026-11-28路线实测：跳过1号点，2—5号点已逐站实际到达并停稳，按导览40cm/15°通过。4号点一次通过，2、3、5号点经过中止及补充验收；连续整路线稳定运行仍待完善。见[逐站实测记录](docs/ROUTE_2_TO_5_TRIAL_20261128.md)。

2026-11-28最新：新导览闭环后端已部署，2m缓弯目标实机完成，停稳误差8.28cm/6.63°，现场确认实际行走、转弯不明显且无异常。网页支持导览40cm/15°或保存点位精度；Nav2规划/RPP仅在隔离域完成无运动检查，多站与讲解联动仍待验收。见[导览改进与实测](docs/GUIDED_TOUR_IMPLEMENTATION_20261128.md)。下方早期状态按对应日期理解。

2026-11-27建图后续：已修复完整地图100万点截断及全图保存阻塞接收的问题，部署磁盘分块与独立处理；两张受影响地图已重建为`recovered_v1`新版本。验证与恢复数据见[容量修复记录](docs/MAPPING_CAPACITY_FIX_20261127.md)。

2026-11-27运动后续：Pro独立标定入口已实现ROS实际迈步，现场确认停稳无异常；左右转向有响应。原厂速度参数保留，但起步输入及零速后的停止余量仍需重复标定，自动导航保持关闭。见[实机运动记录](docs/PRO_MOTION_TRIALS_20261127.md)。下方部分状态表为此前阶段记录。

用于众擎机器人导览项目的 ROS2 工作空间，包括 Odin2 点云建图采集、三维地图重定位、二维地图、网页路线管理、静态/动态障碍模拟，以及独立的实验点动工具。

2026-11-27已部署至T800 Pro `192.168.137.158` 的同名工作空间，工作台为[8088页面](http://192.168.137.158:8088/)，手机连接机器人热点时访问[热点页面](http://192.168.0.162:8088/)。新增43维Pro参考链及草稿采点支持；真实采集保存和带初值ICP已验证，后续地面约束全局搜索已实机通过并持续跟踪，详见[定位升级](docs/LOCALIZATION_GLOBAL_UPGRADE_20261127.md)。实机通行路径尚未通过验收，自动导航未开放。

后续已加入独立单点导航执行层：机体位置规划、目标朝向控制、实时障碍门控及100Hz原厂速度输出，默认只预演；真实输出需本机运控验收记录。按用户要求先完成执行层，地图和实机行走验收后续开展，工作台自动导航仍关闭。实际底层发现及入口见[执行层说明](docs/NAVIGATION_EXECUTION.md)。

## 当前交付范围

| 模块 | 状态 |
|---|---|
| 点云地图、原始录包、二维底图 | T800实机验证；当前建图不包含回环优化 |
| 三维全局重定位、二维显示 | T800实机验证；真实移动和重启稳定性仍需验收 |
| 地图绑定路线、遥控示教采点 | 已实现；点位仍为待验证草稿 |
| 原网页内逐站模拟、障碍插入与行人横穿 | 已实现；软件模拟不代表实机避障能力 |
| 独立单次点动 | 已向T800发送受限速度脉冲及零速；尚未确认有效迈步/转向，不是自动导航 |
| T800 Pro适配 | 已完成43维接口只读审计，关节映射/时间戳/控制权及机体模型仍待适配 |
| 自动路线行走、讲解、动作编排、中英文对话 | 尚未形成实机闭环 |

首版导航约束是头腰相对机体固定，包括行走和到点讲解阶段；目前尚未完成保持行为的实机验收。

本仓库保留原项目的 `embuddy_*` 包名。仓库名中的PRO表示项目目标，不表示当前代码已完成Pro实机适配。当前机器人连接地址为 `192.168.137.89`，本次读取的产品标识为 `t800`；此前 `192.168.137.53` 的 `t800pro` 审计见[新旧机对比](docs/NEW_T800_MOTION_COMPARISON.md)。IP可能随网络改变，操作前须确认实际机型。

## 获取与构建

在机器人现有Ubuntu 22.04 / ROS2 Humble环境中使用。依赖原厂 `interface_protocol` 和Odin2驱动，不在本仓库重新分发或替换它们。

```bash
git clone https://github.com/RiseBun/T800-PRO.git ~/embuddy_ws
cd ~/embuddy_ws
source /app/applications/install/bringup/ros_env.sh
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
bash scripts/build_global_registration.sh
```

已有 `~/embuddy_ws` 时应先备份并在单独目录检查代码差异，不覆盖原厂工作空间或运行配置。除ROS包依赖外，网页和地图脚本需要NumPy、SciPy、PyYAML、Pillow；全局配准辅助程序需要g++、PCL 1.12和Eigen3开发包。构建依赖应先在目标环境核对，地图、数据和编译产物不随源码上传。

## 常用入口

| 目的 | 入口 / 说明 |
|---|---|
| 网页控制台 | `bash scripts/web_console.sh`；8088端口，详见[网页说明](docs/WEB_CONSOLE.md) |
| 建图采集 | `bash scripts/mapping.sh`；详见[操作指南](docs/ROS_MAPPING_GUIDE.md) |
| 定位显示 | `bash scripts/localize.sh`；详见[定位说明](docs/LOCALIZATION_DISPLAY.md) |
| 路线模拟 | 原网页“路线”页；详见[模拟边界](docs/NAVIGATION_SIMULATION.md) |
| 单次点动 | `bash scripts/motion_jog.sh forward`默认不发速度；详见[点动说明](docs/MANUAL_JOG.md)，25维版本不适用于Pro |

## 不控制实机的软件检查

在具备上述Python依赖的Linux环境运行：

```bash
export PYTHONPATH="$PWD/src/embuddy_mapping:$PWD/src/embuddy_perception${PYTHONPATH:+:$PYTHONPATH}"
python3 scripts/validate_motion_jog.py
python3 scripts/validate_navigation_simulation.py
python3 scripts/validate_route_simulation.py
python3 scripts/validate_route_obstacles.py
python3 scripts/validate_web_console.py
```

发布前已知问题：通用模拟中的正弦移动障碍场景仍会触发机器人与障碍重叠断言（`validate_navigation_simulation.py`）。独立的保存路线、脚本行人横穿测试已通过；不能据此声明所有动态障碍均已可靠避开。详情见[发布检查](docs/RELEASE_CHECK.md)。

这些检查使用纯逻辑、二维模拟或FakeBridge，不发送真实ROS运动指令。`*_ros.py`、`*_live.py`检查具有不同的环境和现场条件，按脚本和对应文档使用，不应直接批量执行。原始现场证据、录包、地图和运行日志保留在开发机/机器人，`docs/evidence/`和`data/`不纳入Git；文档中的证据路径表示本地留存位置。

## 历史部署与实现说明

主部署位置：T800 Orin `/home/ubuntu/embuddy_ws`。Ubuntu 22.04 / ROS2 Humble / ARM64。

底层行走接口的只读核验见[MOTION_INTERFACE_AUDIT.md](docs/MOTION_INTERFACE_AUDIT.md)，后续独立点动工具见[MANUAL_JOG.md](docs/MANUAL_JOG.md)。自动路线尚未接入运动执行。

**网页控制台：[http://192.168.0.162:8088](http://192.168.0.162:8088)**。连接原有robot热点后直接访问；原厂页面默认端口80保留。支持建图实时二维预览、停止后自动生成底图、地图导入导出、自动定位，以及“新建路线→逐站遥控采点→完成保存”和路径预览。点位仍为草稿，尚未连接自动行走。开发Wi-Fi备用地址为[http://192.168.137.43:8088](http://192.168.137.43:8088)，详情见[WEB_CONSOLE.md](docs/WEB_CONSOLE.md)。后台已配置自动启动。

本地目录为源码副本，机器人目录为运行与数据采集环境。建图、定位与网页流程不发送机体速度、关节或音频控制；独立点动工具只有显式传入`--execute`才创建速度发布者。

**首轮操作入口：[ROS_MAPPING_GUIDE.md](docs/ROS_MAPPING_GUIDE.md)。**

MobaXterm 开启 X11-forwarding 后，一键建图与 RViz：

```bash
bash ~/embuddy_ws/scripts/mapping.sh
```

按 Ctrl+C 结束采集并保存，等待显示地图文件路径后再离开。原有采集正在运行时不会接管。

二维底图已加入，查看：`bash ~/embuddy_ws/scripts/view_map.sh`。
自动三维重定位与二维位置显示：`bash ~/embuddy_ws/scripts/localize.sh`，无需点击初始位置。人工初值退路：追加 `--manual`。
操作与参考坐标说明见 [LOCALIZATION_DISPLAY.md](docs/LOCALIZATION_DISPLAY.md)。
导航输入预览：`bash ~/embuddy_ws/scripts/navigation_preview.sh`，定位后使用RViz的2D Goal Pose选目标，查看候选路径与实时障碍。此入口不控制运动；范围和限制见 [NAVIGATION_PREVIEW.md](docs/NAVIGATION_PREVIEW.md)。
遥控示教点位与路线：同一预览入口已启动采点节点，另一个终端使用`bash ~/embuddy_ws/scripts/teach.sh record --draft --name "入口"`。当前为机体参考位姿草稿，不自动行走，详见 [TEACHING_POINTS.md](docs/TEACHING_POINTS.md)。

已保存路线可直接在原网页“路线”页点击“模拟所选路线”，查看全部站间路径与虚拟机器人逐站到达、转向；支持暂停/继续/退出，不需要另开页面。详见[NAVIGATION_SIMULATION.md](docs/NAVIGATION_SIMULATION.md)。
详见 [NAVIGATION_MAP.md](docs/NAVIGATION_MAP.md)。该入口只显示保存的地图和录制轨迹，不表示实时定位或导航已通过。

建图服务：`/embuddy/mapping/start`、`save`、`stop`、`new_session`；状态：`/embuddy/mapping/status`。
命令行入口：`python3 scripts/mapping_control.py start|save|stop|new_session|status`。
启动：`ros2 launch embuddy_bringup mapping.launch.py`。已有节点时不要重复启动。
加载地图：`ros2 launch embuddy_bringup localization.launch.py map_path:=<会话目录或PCD>`。
默认等待初始传感器位姿，连续匹配且质量通过后才输出有效定位；掉流、时间回跳会失效。

## 包结构

| 包 | 当前功能 |
|---|---|
| embuddy_perception | 只读检查 Odin2 点云、IMU、里程计和相机的接收频率与时间域 |
| embuddy_mapping | 建图会话、原始录包、PCD/轨迹保存、三维全局搜索与局部跟踪 |
| embuddy_bringup | 统一启动感知检查与点云采集；默认不另启原厂驱动 |

注意：建图没有回环优化。默认脚本优先进行地面约束的整图位置/朝向搜索，无法可靠使用地面时回退FPFH/RANSAC，再经完整三维ICP及连续新点云确认；歧义时不输出有效位置，原低层launch仍默认人工初值。仍需移动数据与真实重启验收。PCD 不是二维可导航地图。当前复用 Odin2 的里程计世界点云；不对 cloud/slam 再次应用里程计。定位输出为传感器位姿，机体坐标与跨板时间适配仍待验证。

## 构建

```bash
source /opt/ros/humble/setup.bash
cd ~/embuddy_ws
colcon build --symlink-install
source install/setup.bash
```

## 连接当前实机传感器

```bash
source /app/applications/install/bringup/ros_env.sh
source ~/embuddy_ws/install/setup.bash
ros2 run embuddy_perception odin_inspector --ros-args \
  -p output_dir:=/home/ubuntu/embuddy_ws/data/live_health
```

原厂 Odin2 驱动已经运行时，不要重复启动。现有域69及 CycloneDDS eth1 绑定来自原厂环境脚本；不要用仿真设置覆盖原厂配置。

## 保存局部点云

```bash
ros2 run embuddy_mapping cloud_accumulator --ros-args \
  -p cloud_topic:=/manifold/ODIN2/device0/cloud/slam \
  -p expected_frame:=device0/odom \
  -p output_dir:=/home/ubuntu/embuddy_ws/data/live_capture_001
```

默认累计15秒，最多200,000个4cm体素。输出目录必须是尚不存在的目录，避免覆盖历史采集。没有收到点云或坐标不匹配时返回失败；不得用放宽坐标检查掩盖数据问题。

## 隔离离线验证

使用 `scripts/validate_offline.sh`：只在ROS域79、本机通信下回放已有的规范化短录包，运行点云累计节点。它不会启动原厂驱动、不会更改机器人运动状态。

已有测试数据位于 `~/t800_dev/odin_test_20261126_145531`，不复制进源码仓库。其规范化数据仅将时间轴平移到主机接收时间附近，不等价于PTP同步。

## 启动入口

```bash
ros2 launch embuddy_bringup mapping_capture.launch.py \
  output_dir:=/home/ubuntu/embuddy_ws/data/capture_001
```

此入口默认复用已运行的 Odin2 驱动，只启动我们自己的只读消费者。`start_driver:=true` 仅用于确认原驱动尚未启动的情况。

## 建图路线

1. 已完成：原厂传感器取数、坐标语义研究、离线时间域与TF验证。
2. 当前项目：建图会话服务、原始录包、PCD/轨迹保存、地图加载与有初值的局部 ICP 定位。
3. 下一步：人工遥控短路线采集、地图质量与真实重启定位验收；传感器与T800腰/颈/躯干坐标适配。
4. 实验选择：优先确认兼容的厂商回环/地图保存包；完全开源路线另行评估GLIM。二维slam_toolbox作为对比基线，不能直接把世界系点云当原始扫描输入。
5. 通过移动建图、回环、保存和重启定位验收后，再开发定点导航。

固定约束：不覆盖 `/opt/ros/humble` 和原厂用户工程；不自动切换步态；不发布运动控制；不在未验证兼容性时升级固件。

## 时间与头部安装分析工具

```bash
source /app/applications/install/bringup/ros_env.sh
source ~/embuddy_ws/install/setup.bash
ros2 run embuddy_perception head_mount_audit
ros2 run embuddy_perception time_domain_audit
```

两者只输出计算/观测结果，不发布TF或调整系统时钟。完整设计与未验证项见 `docs/TIME_AND_TF_DESIGN.md`。头部参考外参已明确，实时跨板同步与动态转头验证尚未完成。
