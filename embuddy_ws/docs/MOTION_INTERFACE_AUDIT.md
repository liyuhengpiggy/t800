# T800 行走接口核验与接入约束

核验时间：2026-11-26 23:38—23:41（北京时间）。连接 Orin `192.168.137.89`，使用原厂 ROS 环境和实际部署协议。范围为只读图查询、参数列表、接口定义及12秒消息采样；没有发送速度（包括零速度）、状态切换或关节指令，没有启停原厂服务。尚未接入行走执行层。

## 接入结论

导航输出应通过独立适配器送到 `/motion/body_vel_cmd`，复用原厂行走控制器，不接管腿部关节或重写步态。首版采用头腰相对机体固定，包含行走、到点停靠及讲解阶段；整体转向由机体完成。这是后续执行约束，本轮尚未实施锁定控制。

实机当前是 `rl_basic`。先核验该模式原有头腰保持行为，避免为了锁头直接切换 `lower_body_balance` 或给颈部套用手臂覆盖参数。仅靠“不发送头部命令”不能证明头部不会动。

## 实测接口

| 用途 | 话题、消息 | 本轮结果 |
|---|---|---|
| 前后、侧移、转向 | `/motion/body_vel_cmd`，`interface_protocol/msg/BodyVelCmd` | 0发布者，1订阅者 `locomotion_interface_node`；订阅 BEST_EFFORT / VOLATILE / KEEP_LAST(1) |
| 运动状态 | `/motion/motion_state`，`MotionState` | 收到60帧，约5Hz，全部为 `rl_basic` |
| 状态切换 | `/motion/set_motion_state`，`MotionStateRequest` | 请求字段 `target_motion_name`；接收端 RELIABLE / VOLATILE / KEEP_LAST(1)，本轮无请求 |
| 实际关节反馈 | `/hardware/joint_state`，自定义 `JointState` | 5851帧，约490.84Hz，位置数组25维 |
| 运控指令反馈 | `/hardware/joint_command_feedback`，`JointCommand` | 5823帧，约488.53Hz；这是目标/控制量，不是实际停止证明 |
| 手柄反馈 | `/hardware/gamepad_keys`，`GamepadKeys` | 596帧，约50Hz；末帧在线、按键与摇杆中立 |
| 关节覆盖 | `/motion/joint_override_command`，`JointOverrideCommand` | 0发布者、1订阅者，BEST_EFFORT / KEEP_LAST(1)，本轮未调用 |
| 动作规划 | `/motion/joint_motion_plan/request`、`state` | 状态约50Hz；末帧 request_id=-1 / status=0 / progress=0，本轮未请求动作 |

`BodyVelCmd` 的已安装定义与本地源码字段一致：`header`、`float64[] linear_velocity`、`float64 yaw_velocity`。数组按 `[vx, vy]` 填两项。前向为机体X，左向为Y；偏航正方向为逆时针，单位m/s、rad/s，`frame_id="body"`。[官方速度接口](https://engineai.com.cn/open/docs/t800/ros2-interface/04?entry=home)

当前可切换列表为 `passive`、`pd_stand`、`rl_mimic_stance_to_supine`、`rl_mimic_stance_to_sitdown`、`lower_body_balance`。这是采样时返回的动态列表，不能硬编码为固定状态图；后续也不自动切换模式。[官方状态机](https://engineai.com.cn/open/docs/t800/ros2-interface/02?entry=home)

## 已发现的版本与行为缺口

1. **速度范围与频率冲突。** 本地用户工程README写X±0.5m/s、Y±0.2m/s、偏航±0.5rad/s、至少5Hz；当前官网写三项±1、推荐100Hz/最低50Hz。节点参数只暴露通用QoS与use_sim_time，没有可读取的限幅/超时参数。上述数值均不能当成本机实测能力。适配器设计采用100Hz，实际运行限幅与最低可行走速度要现场标定。
2. **部署协议不完整。** DDS图有 `/motion/body_locomotion_cmd`，类型为 `BodyLocomotionCmd`，同样由 `locomotion_interface_node` 订阅；但Orin安装包缺少对应msg文件和Python类型，`ros2 interface show`失败。不能猜测字段、发布该类型或覆盖整个原厂协议包。首版只使用已核验的 `BodyVelCmd`。
3. **ROS图没有显示完整控制权。** 手柄在线，但没有作为ROS速度发布者出现。不能据此认定不存在手柄或内部链路竞争；手柄优先级、并发速度源和人工接管仍需验证。
4. **停止机制尚未实测。** 官网描述显式零速和2秒接收超时；本轮只读核验不能证实本机实现、停止耗时或距离。停发消息、切换 `idle`、关闭 `manager_node` 都不能当作正常导航停车方式。尤其 `idle` 是下使能状态，不能用于导航软停车。
5. **关节时间域尚未证明对齐。** 采样末帧的Orin ROS接收时钟减关节header约0.851秒。该值包含跨板时钟差和传输/调度，不能直接叫作网络延迟；后续须验证同步，不能直接按原始header与Odin位姿拼接。

## 头腰固定的实测依据与边界

按已有官方参考模型暂将12/23/24对应腰偏航、头俯仰、头偏航，尚未逐关节验证本机映射。12秒窗口中实际位置范围为：

| 参考索引 | 最小/最大角度（rad） |
|---|---|
| 12 | 0 / 0 |
| 23 | 0.00634765625 / 0.00634765625 |
| 24 | -0.00079345703125 / 0 |

运控指令反馈首帧在这三项的目标位置均为0、刚度均为100；末帧可在原始JSON中核对。该观察支持先调查原有姿态保持，不代表行走中锁头或零位标定已验收。不要把这些观察值复制成新的控制增益。

官方覆盖接口要求 `lower_body_balance`，索引和增益随硬件核对；同页存在简写话题及标准JointState说明，与实机自定义消息不一致。本项目以实测全名、已安装定义为准。[官方关节覆盖接口](https://engineai.com.cn/open/docs/t800/ros2-interface/06?entry=home)

## 下一步实现与验收顺序

1. 先做默认禁止输出的速度适配器：导航速度输入 → 新鲜度/定位/障碍/头腰/控制权检查 → 限幅 → 原厂速度消息；与模拟路径隔离。
2. 以当前经验证可用的步态为前置条件，禁止自动站起、切换模式或发关节控制。首版仅前进及机体转向，侧移/倒退待感知覆盖与步态验证后启用。
3. 记录头腰目标与实际反馈；确认原步态在行走和到点时保持固定，超出经标定容差或反馈过期时请求停车。约束是相对机体关节角固定，不能消除走路造成的整机俯仰/振动。
4. 上游超时、定位失效、传感器过期或头腰异常时，本项目独占控制期间持续输出零速；人工接管时按照实测控制权协议交还，不能与手柄抢发。自身进程崩溃仍依赖下层看门狗，应单独验收；不能用回调里的零速覆盖这一故障。
5. 先隔离验证消息、门控及故障处理，再现场测前进/转向响应、零速制动、掉流/退出、手柄接管。到点同时检查位置、朝向与实际停止，不能以指令反馈为0替代停止测量。

当前阶段的完成标准为“接口、差异和待测项有证据”，并非“已能自主行走”。

## 复核

新增只读工具 `scripts/audit_motion_interfaces.py` 已在本机完成语法与CLI检查，并在Orin运行成功。工具没有运动发布器和服务调用器；某消息类型不可加载时记录错误并继续，因此请检查报告errors及definitions返回码，不能只看进程退出码。观测频率是该订阅者收到的回调频率。

```bash
source /app/applications/install/bringup/ros_env.sh
python3 ~/embuddy_ws/scripts/audit_motion_interfaces.py --seconds 12 --output /tmp/motion_audit_new.json
```

该命令在工具复制到工作空间后可用；本轮仅将工具上传到临时目录运行，没有更新运行服务。输出路径必须不存在。

证据位于 `docs/evidence/motion_interface/`：`audit.json`保存接口定义与哈希、图端点、消息首末帧和参考关节范围；`graph.txt`保存独立CLI核验；`node_details.txt`、`installed_definitions.txt`、`control_references.txt`保存补充检查。`BodyLocomotionCmd`加载失败为明确记录的协议差异。
