# D1 机械臂网页控制

同一套网页可以控制 **Gazebo/RViz 仿真** 和 **真实 D1-550**。实机协议与 `dds_bridge` 保持不变。

## 仿真

```bash
# 如模型有改动，先编译工作空间
cd /home/wangjunjie/d1_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select d1_550_description

/home/wangjunjie/桌面/D1_SDK/start_sim.sh
```

浏览器打开 http://localhost:8080 ，页面顶部应显示「仿真模式」。  
可用顶部「仿真模式 / 真实设备」按钮切换指令目标，无需改代码或手动重启服务。  
真实设备网卡可留空（DDS 默认网卡）；切换到真实设备只会改指令去向，不会让机械臂自动运动。  
若仿真未启动，或真实机械臂没有反馈，切换会失败并保持原模式。  
先上电、使能，再拖动关节。Gazebo 中的手臂会动，RViz 通过 `/joint_states` 同步显示。

无头（虚拟机 Gazebo 窗口打不开时）：

```bash
GUI=false RVIZ=false /home/wangjunjie/桌面/D1_SDK/start_sim.sh
```

不要同时再开 `display.launch.py` 的 `joint_state_publisher_gui`，否则会和仿真关节状态抢 `/joint_states`。

## 实机

```bash
/home/wangjunjie/桌面/D1_SDK/start_real.sh eth0
# 或
cd /home/wangjunjie/桌面/D1_SDK/web
python3 server.py --real eth0
```

把 `eth0` 换成连接机械臂的网卡名。

## 仅 Mock（无仿真、无实机）

```bash
cd /home/wangjunjie/桌面/D1_SDK/web
python3 server.py
```

## 录制抓取训练数据

机械臂页有「训练数据录制」。开始后会按约 10Hz 同步保存：

- Go2 前置相机画面（Mock 下为示意预览图）
- 当前关节角 `qpos`
- 关节速度 `qvel`，由相邻 `qpos` 差分得到
- 网页下发的目标角 `action`；卸力拖动时 `action` 等于当前关节角

成功回合保存在 `web/recordings/episode_时间/`，包含 `frames/*.jpg`、`samples.jsonl` 和 `meta.json`。失败回合请点「丢弃」。

实机录制前先编译相机桥：

```bash
cd /home/wangjunjie/桌面/D1_SDK/build
cmake ..
make go2_camera_bridge dds_bridge
```

狗和机械臂需要在同一网段。录制时让狗停稳，头部不要转。

## 仿真 ACT 数据与采集代码

仓库里同时保存了仿真抓取数据和对应代码：

- `data/go2_d1_act/`：20 条成功回合，HDF5 含 `qpos`、`qvel`、图像和 `action`
- `ros2_ws/src/`：Go2、D1-550 和组合抓取仿真包
- `scripts/collect_go2_d1_act_data.sh`：采集成功回合
- `scripts/start_go2_d1_demo.sh`：启动一次仿真抓取演示

这些脚本里仍写着本机路径 `/home/wangjunjie/...`。换机器后需要改路径，或设置 `D1_WS`、`GO2_D1_ACT_DATA`。
