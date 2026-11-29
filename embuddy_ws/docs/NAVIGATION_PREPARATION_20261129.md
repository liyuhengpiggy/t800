# 新机不行走阶段的导航准备

后续Nav2更新：采用私有目录下载解包运行时，未执行系统安装/升级，已运行真实Smac/RPP与独立发令、机体估计的隔离合成闭环。网络恢复后取回最终8项场景全部通过的记录，包括发令故障同步暂停任务。实验源码已同步到工作台目录，不切换生产后端；真实模式仍idle、传感器/地图/本机响应待验证。当前结果、环境说明与实机前缺口见[NAV2_CLOSED_LOOP_20261129.md](NAV2_CLOSED_LOOP_20261129.md)。

后续更新：独立C++命令发令进程与租约协议的**隔离版本**已实现，11项合成ROS故障检查通过；没有生产物理输出或旧执行器切换。实现、发布间隔证据及进程挂起限制见[独立发令记录](INDEPENDENT_WRITER_20261129.md)。下文“独立发令待实现”具体指生产门控与控制器整合。

目标：在192.168.137.205保持当前模式时，先建立可验证的机体状态接口、Nav2隔离入口和后续验收边界。新代码不接管网页导航，不继承旧机停车标定。实机导航配置保持disabled，25cm回波忽略保持false。

## 本轮实现

- `scripts/body_motion_state.py`：输入Odin连续里程计中的传感器位姿及参考头腰链，计算机体参考位姿。以源时间窗口稳健拟合平面速度及偏航角速度，保留前进/后退/侧移方向；不读取地图定位，所以地图纠正不进入速度差分。输出拟合残差、观测支持时间段和配对方式。时间回退、掉流、错误刚体变换、突跳及过远关节接收配对使结果失效并重建窗口。
- `scripts/body_motion_observer.py`：只订阅Odin里程计与实际关节，发布诊断状态及参考里程计。没有速度、运控模式、关节或TF发布者，不自动启动雷达。25/43维按明确机型选择对应参考链。非零关节header也不被当作硬件同步；当前仍标记接收时刻配对未验证。
- `scripts/navigation_preflight.py`：只读取部署配置、环境及Nav2依赖，列出物理证据和实现缺口；即使依赖齐全也不会宣告实机就绪。
- `scripts/nav2_shadow.py`：保留ROS79/localhost隔离，修正为`map→odom→base_link`链，控制器期望速度使用`/embuddy/nav2_shadow/cmd_vel`，里程计使用独立测试话题。它依然是固定起点、固定地图的集成检查，不是闭环模拟或实机精度验收。

只读话题：

| 话题 | 内容 |
|---|---|
| `/embuddy/navigation/body_motion_status` | 数值估计、时效、配对和未验证项 |
| `/embuddy/navigation/reference_body_odometry` | `device0/odom`中的机体参考位姿、平面机体速度；child为`embuddy/reference_base` |

`valid=true`只表示当前计算窗口有效。`control_ready`始终false，参考外参、采样时刻关系和物理姿态尚未标定。里程计使用大占位协方差，不把拟合残差冒充位置精度或置信区间。不得直接将该话题改名接管Nav2真实底盘输入；必须先完成本机实测。关节活动也不代表足底接触。

## 已验证与环境缺口

纯计算检查覆盖前后/侧移符号、机体系转换、±π角度展开、接收抖动与源时间分离、摆腰补偿、掉流及突跳。隔离ROS检查覆盖端到端机体速度、摆腰补偿、掉流失效、错误frame拒绝、恢复重新预热，并检查没有运动/TF发布者。这些均非实机行走验收。

新机已有ROS Humble及Python依赖，但缺Nav2 map_server、planner、controller、Smac、RPP、BT navigator、behaviors及msgs。2026-11-29 apt安装预演提出45个新增包及11个现有系统库升级，后者涉及bz2、Kerberos、ncurses、lcms及sodium。安装前检查拒绝了该方案，未实际安装或升级软件包。保留完整apt预演；下一步可准备独立环境或与机器人软件维护方确认兼容的依赖组合，不能声称Nav2端到端已经通过。

## 后续实现顺序

1. 保持网页与原定位不变，补齐Nav2隔离运行环境。在合成地图、冻结真地图上验证路径、期望速度、取消与清理；临时输出不连接机体速度话题。
2. 雷达出流且机器人静止时核验参考机体位置、头腰动态补偿、时间配对、点云高度分类。通过后再决定接入真实`odom→base_link`，防止两套TF发布者冲突。
3. 行走模式恢复后，先建立新机完整起步、直行、左右转、前进加转向、归零余行和手柄接管记录；整次试验划分拟合与留出数据。确认速度输入尺度和控制权，不直接继承旧机0.95输入、左右增益或停车范围。
4. 实现T800运动适配及独立C++发令进程。上层期望物理速度与底层接口输入明确区分；模型不支持的慢速或小幅修正应暂停说明，不将所有小速度强制抬高。发令进程独占控制权，自行检查手柄/运控/反馈，单调时钟命令租约250ms，失联归零；100Hz为目标频率，须实测发布间隔，不能宣称硬实时。
5. Nav2承担通路和任务框架，控制器根据可执行速度范围及延迟适配连续转弯，加入实际停车包络检查。普通参考线偏离用于引导；障碍、反馈无效、控制超时和模型超范围分别给出原因。默认轮式运动模型不直接作为T800实测模型。
6. 验证停靠与障碍等待恢复，再通过同版本重复点到点/整路线验收。先重复达到40cm/15°并停稳1.5s；进一步精度依赖实测能力，用独立地面测量核对。未经验证的短距补步保持禁止。

现阶段尚未实现：新的独立发令进程、本机响应模型、生产Nav2接入、完整等待恢复与实机精度验收。不能将准备工具的通过记录解释为上述能力完成。

## 验证命令

```bash
source /app/applications/install/bringup/ros_env.sh
source /home/ubuntu/embuddy_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1
python3 scripts/navigation_preflight.py
python3 scripts/validate_body_motion_state.py
# 以下合成测试只可在隔离域运行；不要把测试环境用于真实控制。
(unset CYCLONEDDS_URI; export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1; python3 scripts/validate_body_motion_observer_ros.py)
```

只读观察器未加入工作台自启。需要观察实际传感器时显式指定机型和链：

```bash
python3 scripts/body_motion_observer.py --product t800pro \
  --chain src/embuddy_perception/config/t800pro_head_chain.json
```

开发机证据位于`.work/robot205_preparation_*/`；系统依赖预演位于`.work/robot205_nav2_install_17959289084554445900/`。机器人只运行过隔离合成观察测试，未发运动指令，原工作台保持active。
