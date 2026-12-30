# Go2 + D1 桌面抓取 ACT 仿真数据

本目录保存可用于 ACT 训练的成功回合。当前共有 20 个成功回合：`episode_000.hdf5` 到 `episode_019.hdf5`。数据来自 Gazebo Classic 桌面抓取仿真，不是地面物体，也不是实机采集。

## 采集内容

每个成功回合一个 HDF5 文件，路径形如：

`episodes/episode_000.hdf5`

同名 `episode_000.json` 是附属说明。只保存成功回合。失败尝试不会进入训练集。

成功条件与当前演示相同：

1. 手指接触夹住红色方块
2. 方块随手臂抬起
3. 方块被放到绿色放置垫上
4. 手臂回到接近零位

机器狗靠近桌子的过程是仿真里的底座平移，不是真实步态。采集成功回合时机器狗直接停在桌前，记录的是随后的抓取和放置。ACT 回合从手臂开始抓取之前的短暂静止开始，记录闭合、抬起、搬运、放置、松开，直到手臂回到接近零位。单次演示脚本仍保留原来的靠近动作。

## HDF5 字段

| 字段 | 形状 / 类型 | 含义 |
| --- | --- | --- |
| `/observations/qpos` | `(T, 8)` `float32` | 当前关节位置，单位弧度 |
| `/observations/qvel` | `(T, 8)` `float32` | 关节速度。手臂为 rad/s，手指为 m/s。由相邻 `qpos` 和时间戳差分得到，第 0 帧为 0 |
| `/observations/images/scene` | `(T, 240, 320, 3)` `uint8` | 固定场景相机 RGB 图像，主训练图像 |
| `/observations/images/front` | `(T, 240, 320, 3)` `uint8` | 机器狗头部相机 RGB 图像 |
| `/action` | `(T, 8)` `float32` | 同一时刻发给手臂和手指的关节目标，单位弧度 |
| `/timestamps` | `(T,)` `float64` | 采样时刻，Unix 时间，单位秒 |
| `/observations/cube_pose` | `(T, 7)` `float32` | 方块位姿 `[x, y, z, qx, qy, qz, qw]`，单位米。这是额外元数据，不是 ACT 必需观测 |

相机配置为约 10 Hz。这台软件渲染虚拟机上，实际采样间隔大约 0.15 秒，也就是大约 6 到 7 Hz。`T` 是连续时间序列，不是几张关键帧快照。HDF5 属性里的 `fps` 是名义值 10，真实间隔以 `/timestamps` 为准。

## 关节顺序

`/observations/qpos` 和 `/action` 的 8 维顺序固定为：

1. `d1_Joint1`
2. `d1_Joint2`
3. `d1_Joint3`
4. `d1_Joint4`
5. `d1_Joint5`
6. `d1_Joint6`
7. `d1_Joint_L`
8. `d1_Joint_R`

前 6 维是 D1 手臂，后 2 维是左右手指。手指 `0.0` 为张开，约 `0.011` 为闭合夹取 4 cm 方块。

## 相机

- 主图像：固定场景相机，话题 `/go2_d1/scene_camera/image_raw`
- 第二路图像：头部相机，话题 `/go2_d1/front_camera/image_raw`
- 两路都是 320×240 RGB，约 10 Hz
- 图像按 RGB 存储，通道顺序是高度 × 宽度 × 3
- 仿真里把头部相机向下俯仰约 0.90 rad，否则狗停在桌前后镜头主要看到地平线，看不到桌面方块

这些是仿真渲染图，分辨率低于常见实机相机。实机部署前需要按真实相机重新采集或做域适配。

## 场景与随机化

当前场景是桌面抓取：红色方块在取物台上，绿色垫是放置目标。方块初始位置每次随机：

- `x`：0.575 到 0.640 m
- `y`：-0.05 到 0.05 m
- `z`：0.201 m

随机种子写在 HDF5 属性和 sidecar JSON 的 `seed` 字段中。

## 文件属性

HDF5 属性包含 `success`、`seed`、`fps`、`joint_names`、`scene_topic`、`front_topic`、`cube_start_pose`。sidecar JSON 还记录方块结束位姿和随机范围。

已有回合如果缺少 `/observations/qvel`，可执行：

```bash
python3 /home/wangjunjie/go2_d1_act_data/add_qvel.py
```

## 如何继续采集

先确保没有另一份 Gazebo 在跑，然后执行：

```bash
ACT_TARGET_EPISODES=20 /home/wangjunjie/collect_go2_d1_act_data.sh
```

脚本会无界面启动仿真，只保留成功回合。采集结束后 Gazebo 会停止。

## 使用限制

- 图像是 320×240 的仿真图
- 当前任务是桌面物体，不是地面物体
- 靠近桌子的底座运动没有作为 ACT 动作
- 本数据用于模仿学习训练准备，采集脚本本身不会训练 YOLO 或 ACT
