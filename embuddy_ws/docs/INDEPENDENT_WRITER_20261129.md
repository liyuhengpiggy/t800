# 独立发令进程：隔离实现与验证

本轮完成独立C++ ROS2发令进程及命令租约协议，并在192.168.137.205的Ubuntu/Humble/ARM64上构建和进行11项合成故障测试。**当前仅实现ROS79/localhost隔离运行，不能驱动机器人，也没有替换旧导航执行器内的发令线程。** 新机网页导航仍关闭。

## 计算与发令的边界

控制算法每次完成新的有效计算后，交付`CommandLease`：会话、单调递增序号、计算时刻、有效期、三个底层输入量和ready标志。发令端不规划路径、不运行Python控制逻辑，只在本进程维护的反馈门控和命令租约均有效时持续发布，目标频率100Hz。

协议的`issued_monotonic_ns`使用同一主机的`CLOCK_MONOTONIC`纳秒；不能跨主机使用，也不能写入ROS header冒充传感器时间。租约最大250ms，从本次控制工作开始所记录的时间计算，不能在耗时计算结束后重置为“现在”。`command_lease_client.py`拒绝已过期结果、重复计算续租、未来时刻和非有限/超范围命令。它没有自动续租线程；保活线程不断重盖时间戳会掩盖控制器失联，因此不提供这种行为。

三个输入量明确为下层运动接口输入，不认定等于实际m/s或rad/s。当前测试范围x/y绝对值≤1、yaw≤0.5，仅是协议数值限幅，不是本机验收范围。物理适配器仍须建立有效输入与实际响应的映射。

## 状态和独立门控

- `WAITING`：未拿到有效命令和反馈，持续发布测试零速。
- `ACTIVE`：有效会话、命令和自身反馈条件就绪，发布当前租约输入。
- `FAULT`：首次故障原因锁定，持续测试零速。后续恢复反馈或继续发命令均不能重新武装，需显式重启进程和新会话。

发令端自行订阅合成手柄、运控模式、43维关节与指令反馈、里程计、点云和定位有效标记，检查时效、有限值、头腰中立和单速度发布者/单命令源。上层`controller_ready`不能代替这些检查。命令重放、过期、未来时间、越界、手柄输入、运控改变、反馈丢失、定位失效和发令循环间隔超过80ms触发故障锁定。

这些只是隔离协议门控：生产侧的地图版本、传感器源时间配对、外参校验、完整控制源仲裁及停止包络尚未接入，不能把此实现用于真实域。

## 强制隔离

环境必须是`ROS_DOMAIN_ID=79`、`ROS_LOCALHOST_ONLY=1`且未设置原厂`CYCLONEDDS_URI`。输出固定为`/embuddy/command_shadow/body_vel_cmd`，输入为同前缀`lease`，状态为同前缀`status`。速度输出/租约/状态重映射被拒绝。测试验证了域69启动拒绝和将输出映射到`/motion/body_vel_cmd`的拒绝。代码不存在生产模式参数。

编译时仅链接原厂`interface_protocol`的C++ type-support target，避免其导出配置中Python生成器的交叉编译sysroot路径；未编辑原厂文件或创建系统库替代链接。

## 验证结果

在11个正常运行窗口中，最大接收间隔约10.37ms；各窗口仅约0.6秒有效采样，不能替代长期地图/规划高负载时序验收。

| 注入场景 | 结果 |
|---|---|
| 控制器停止续租 | 约245ms内观察到故障并归零，原因`lease_expired` |
| 手柄接管 | 故障锁定，归零 |
| 运控离开rl_basic | 故障锁定，归零 |
| 点云、关节反馈分别停止 | 过期后故障锁定，归零 |
| 定位失效、腰部非中立 | 故障锁定，归零 |
| 序号重放、未来命令时间、越界输入 | 拒绝并故障锁定 |
| SIGSTOP暂停C++进程约120ms再恢复 | 恢复后识别约125ms发布间断，归零并锁定 |

每项均验证恢复正常输入后仍保持零速，不自动重启。测试前后真实域69均为0个`/motion/body_vel_cmd`发布者，工作台active。纯计算另验证租约构造的7类约束。

必须说明限制：发令进程本身被挂起、杀死或机器断电时，它无法主动发送零速；上述暂停测试只证明**进程恢复后**不会继续发旧非零命令。真实系统仍必须核验底层接收端断流watchdog，不能声称单靠本进程保证任何情况下250ms停车。归零也不等于机体立刻停稳，停车距离仍须实测。

## 代码与复现

- `src/embuddy_navigation_interfaces/msg/CommandLease.msg`
- `src/embuddy_command_writer/src/command_writer.cpp`
- `scripts/command_lease_client.py`
- `scripts/validate_command_writer_ros.py`

```bash
source /app/applications/install/bringup/ros_env.sh
# 在独立工作空间构建上述两个包；不要连接真实控制链。
colcon build --packages-select embuddy_navigation_interfaces embuddy_command_writer
source install/setup.bash
python3 scripts/validate_command_lease_client.py
(unset CYCLONEDDS_URI; export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1; \
 python3 scripts/validate_command_writer_ros.py --output /tmp/writer_validation_new)
```

开发机证据：`.work/robot205_writer_1795929702524734100/validation.json`，包括正常间隔及各故障时延。未加入工作台自启，未修改原厂模式或步态参数。

下一步依次为生产反馈合同/时间配对、T800响应模型、独立发令与目标收敛控制器的隔离端到端连接、底层断流行为验证，之后才可考虑物理输出。Nav2依赖与实时地图接入仍是独立未完成项。
