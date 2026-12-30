# Go2 + D1 抓取仿真说明

本文说明启动脚本 `/home/wangjunjie/start_go2_d1_demo.sh`，以及它启动后自动完成的功能。

这套程序只控制仿真里的 Go2 和 D1-550，不会连接真实机器狗或真实机械臂。

## 1. 这个脚本是干什么的

`start_go2_d1_demo.sh` 用来一键启动组合仿真，并自动执行一次抓取放置任务：

1. 让机器狗靠近目标并停下
2. 识别红色方块
3. 机械臂抓起方块
4. 把方块放到指定位置
5. 机械臂回到零位

脚本默认打开 Gazebo 窗口。流程成功后会保持最终姿态，方便查看。按 `Ctrl+C` 结束。

## 2. 怎么运行

启动带界面的仿真：

```bash
/home/wangjunjie/start_go2_d1_demo.sh
```

如果 Gazebo 窗口不稳定，可以不打开界面：

```bash
GUI=false RVIZ=false /home/wangjunjie/start_go2_d1_demo.sh
```

如果要同时打开 RViz：

```bash
GUI=true RVIZ=true /home/wangjunjie/start_go2_d1_demo.sh
```

运行日志在：

```bash
/tmp/go2_d1_demo.log
```

识别用到的图像会保存为：

```bash
/tmp/go2_d1_detect.png
```

不要同时运行单独的 D1 仿真：

```bash
/home/wangjunjie/桌面/D1_SDK/start_sim.sh
```

两个 Gazebo 不能同时开。启动组合仿真时，脚本会先关掉已经在运行的 Gazebo。

## 3. 脚本启动时做了什么

脚本按下面顺序执行：

1. 检查 ROS 2 Humble 是否已安装。
2. 检查 Go2 模型是否完整，包括 URDF、网格，以及 12 个腿部关节。
3. 如果已有 Gazebo 在运行，先停止它。
4. 编译 `go2_description`、`d1_550_description` 和 `go2_d1_bringup`。
5. 调用 `build_combined_urdf.py`，把 Go2 和 D1 拼成一个模型。
6. 根据站立姿态计算机器狗的放置高度，让脚落在地面附近。
7. 启动 Gazebo，加载抓取场景，并放入组合模型。
8. 等待关节状态出现。
9. 启动 `demo_sequence.py`，自动执行抓取流程。
10. 成功后保持最终姿态，直到手动停止。

相关文件：

| 文件 | 作用 |
| --- | --- |
| `/home/wangjunjie/start_go2_d1_demo.sh` | 一键启动脚本 |
| `/home/wangjunjie/d1_ws/src/go2_description` | 官方 Go2 模型 |
| `/home/wangjunjie/d1_ws/src/d1_550_description` | D1-550 机械臂模型 |
| `/home/wangjunjie/d1_ws/src/go2_d1_bringup/scripts/build_combined_urdf.py` | 拼接 Go2 和 D1 |
| `/home/wangjunjie/d1_ws/src/go2_d1_bringup/urdf/go2_d1.urdf` | 拼接后的组合模型 |
| `/home/wangjunjie/d1_ws/src/go2_d1_bringup/worlds/pick_place.world` | 仿真场景 |
| `/home/wangjunjie/d1_ws/src/go2_d1_bringup/launch/demo.launch.py` | 启动 Gazebo 并放入模型 |
| `/home/wangjunjie/d1_ws/src/go2_d1_bringup/scripts/demo_sequence.py` | 自动抓取流程 |
| `/home/wangjunjie/d1_ws/src/go2_d1_bringup/scripts/kinematics.py` | 正运动学和逆运动学 |

## 4. 仿真场景里有什么

场景文件是 `pick_place.world`，里面主要有：

- 地面
- 一张放置红色方块的桌子
- 红色方块 `red_cube`
- 绿色放置垫 `place_pad`
- 固定场景相机 `scene_camera`
- 组合机器人 `go2_d1`：Go2 背上固定安装 D1-550

组合模型里：

- Go2 保留 12 个腿部关节
- D1 的关节名前面加了 `d1_`，避免和狗的关节重名
- 机身前方保留官方 `front_camera` 位置，并加了仿真相机
- 夹爪末端增加了 `d1_grasp_frame`，用来判断抓取位置

## 5. 自动流程怎么实现

自动流程在 `demo_sequence.py` 里。

### 5.1 靠近并停下

狗从起点 `x=-0.55, y=0` 移动到停止点 `x=0.18, y=0`。

当前实现不是真实四足步态。腿保持站立姿态，程序把机器狗整体平移到停止点。停下并确认位置误差足够小之后，才开始动机械臂。

### 5.2 识别红色方块

狗停稳后，程序读取相机图像，优先使用场景相机，必要时再看机身前方相机。

识别方法是颜色判断：

1. 找出红色明显强于绿色和蓝色的像素
2. 红色区域太小，就认为没有看到方块
3. 计算红色区域的中心，得到方块在图像中的位置

识别成功后，程序再从 Gazebo 读取方块的三维坐标。后面机械臂移动使用这个三维坐标。

如果相机没有认出方块，但 Gazebo 里能读到方块位置，程序会使用这个仿真坐标，并在日志里标明这是备用方案。

### 5.3 机械臂抓起

抓取顺序是：

1. 左右夹爪张开
2. 用逆运动学计算关节角，先移到方块上方约 8 厘米
3. 下降到方块附近
4. 夹爪闭合
5. 检查夹爪中心和方块中心的距离
6. 距离小于 0.13 米时，认为抓住
7. 手臂抬高约 12 厘米

当前抓取是仿真附着：夹爪闭合且足够靠近后，方块跟着夹爪移动。这不是靠真实摩擦和碰撞夹住。原因是当前关节按角度直接摆动，这台虚拟机里的接触抓取不稳定。

抬起后，程序会检查方块是否离开原位置、高度是否上升。没有带走方块，就判定抓取失败。

### 5.4 放到指定位置

放置点写在程序里，世界坐标约为：

```text
x = 0.50
y = 0.30
z = 0.21
```

放置顺序是：

1. 把放置点换算成相对机器狗的位置
2. 手臂移到放置点上方
3. 下降到放置高度
4. 取消方块附着
5. 把方块放到放置点
6. 夹爪张开

最后检查方块是否在放置点附近。水平误差超过 8 厘米，就判定放置失败。

### 5.5 手臂回零

放置完成后，D1 的 6 个关节和两个夹爪关节回到 0，并保持该姿态。程序再读取关节反馈。最大偏差超过约 0.15 弧度，就判定回零失败。

全部成功后，日志会写出：

```text
DEMO SUCCESS
```

## 6. 成功时日志里应看到什么

一次成功运行通常会依次出现这些检查结果：

- 组合模型已经放入场景
- 12 个腿部关节和 D1 关节已经发布
- 狗到达停止点
- 识别到红色方块
- 方块被抬起并跟着机械臂移动
- 方块落到放置点附近
- 手臂回到零位附近
- `DEMO SUCCESS`

如果中途失败，脚本会打印失败原因，并提示查看 `/tmp/go2_d1_demo.log`。

## 7. 当前限制

- 机器狗靠近目标时是整体平移，不是真实走路步态。
- 识别使用红色阈值，不是 YOLO 模型。
- 抓取是夹爪靠近后附着，不是真实接触夹取。
- 放置结束时，程序会把方块放到目标点。
- 机身前方相机在模型被移动后，Gazebo 里可能出现空画面，所以识别优先使用场景相机。
- 这套流程只在仿真中运行，还没有接到真实 Go2、Orin 或 D1。
