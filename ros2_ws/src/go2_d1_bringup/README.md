# Go2 + D1-550 pick-and-place simulation

One command:

```bash
/home/wangjunjie/start_go2_d1_demo.sh
```

Headless if the Gazebo window is unstable:

```bash
GUI=false RVIZ=false /home/wangjunjie/start_go2_d1_demo.sh
```

GUI viewing:

```bash
GUI=true /home/wangjunjie/start_go2_d1_demo.sh
```

The existing D1-only simulation is unchanged:

```bash
/home/wangjunjie/桌面/D1_SDK/start_sim.sh
```

Do not run both Gazebo demos at the same time.

ACT data collection, headless, successful episodes only:

```bash
/home/wangjunjie/collect_go2_d1_act_data.sh
```
