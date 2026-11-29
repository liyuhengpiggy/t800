# Odin2 遥控建图采集

这版进行里程计建图，不包含闭环优化、持久重定位或自动行走。地图不作为已验收导航地图使用。

## 开始前

- 由现场人员确认机器人、遥控器和活动区域安全，调整观察方向；不要求机器人为采集执行未经验证的动作。
- 第一轮固定头、腰，缓慢走小范围路线，避免长时间只看到地面或自身腿部。
- 软件不会使机器人走路、停止走路、切换步态或改变遥控器控制权。采集stop只停止采集，不停止物理机器人。

## 会话服务

加载环境：

```bash
source /app/applications/install/bringup/ros_env.sh
source ~/embuddy_ws/install/setup.bash
```

启动节点：

```bash
ros2 run embuddy_mapping mapping_session
```

等待 `/embuddy/mapping/status` 显示 READY 后：

```bash
ros2 service call /embuddy/mapping/start std_srvs/srv/Trigger '{}'
ros2 service call /embuddy/mapping/save std_srvs/srv/Trigger '{}'
ros2 service call /embuddy/mapping/stop std_srvs/srv/Trigger '{}'
ros2 service call /embuddy/mapping/new_session std_srvs/srv/Trigger '{}'
```

start成功且原始录包正常启动后，再遥控移动。首次建议小范围、缓慢转向、返回起点，约2–3分钟。完成后先用原遥控器让机器人停稳，再结束采集。

## 可视化

复用机器人原有Foxglove页面：`http://192.168.137.43:8090/webviz/`，桥接地址 `ws://192.168.137.43:8765` 或同源 `/bridge`。

3D面板选择固定显示坐标 `embuddy_mapping_odom`，添加：

- `/embuddy/mapping/cloud`：累计地图，最多预览60,000点，不影响完整地图保存。
- `/embuddy/mapping/path`：传感器轨迹，不是机器人骨盆轨迹。
- `/embuddy/mapping/status`：状态、点数和输出目录。

预览消息使用主机发布时刻，避免原始启动时钟阻碍显示；这不是传感器时间同步实现。源时间戳保存在原始录包和trajectory.csv中。

## 保存内容

`~/embuddy_ws/data/mapping/<会话时间>/`：

- map.pcd：带颜色的二进制PCD，4cm体素；默认最多1,000,000体素，达到上限后status记录capacity_drops。
- trajectory.csv：原始设备时间的传感器位置/姿态。
- session.json：配置、状态、帧数和异常。
- raw_bag/：原始点云、SLAM点云、IMU、位姿、双目压缩图像、CameraInfo、TF和关节状态；按512MiB分文件，使用MCAP压缩。
- recorder.log、recording_qos.yaml：录制诊断。

每30秒自动保存地图检查点。默认15分钟自动结束，剩余磁盘不足10GiB时结束；源数据中断超过10秒、时钟回跳或位姿突跳会报错并保存已有结果。

出现ERROR时，先由操作者停止机器人运动，然后检查软件；不能继续向旧地图追加。在结束并成功保存后，new_session 创建下一轮独立目录，不删除旧地图。

完整的建图、地图加载和有初值的局部重定位步骤见 [ROS_MAPPING_GUIDE.md](ROS_MAPPING_GUIDE.md)。
