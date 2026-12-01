# ur3e-lab-pick-place

ENPM662 Project 2 的真机版本：UR3e 用自己的 IK 规划抓取轨迹，通过 UR ROS 2 驱动在实验室真机上运行。
只包含真机需要的两个 ROS 2 包；仿真、报告和 CAD 文件不在这里。

| 包 | 内容 |
|---|---|
| `ur3e_kinematics` | UR3e 的 DH 正运动学、逆运动学，Hand-E TCP 偏移 156.5 mm |
| `ur3e_pick_place` | 抓放规划和 ROS 2 节点，向 `scaled_joint_trajectory_controller` 发 `FollowJointTrajectory` |

真机配置在 `ur3e_pick_place/config/`：

- `lab_stapler_dryrun.yaml`：空跑版，整条路径比正式版高 5 cm，第一次先跑它，不放物体。
- `lab_stapler.yaml`：正式版，平放的订书钉盒，夹 35 mm 宽的两侧。
- 标了「现场必测」的值，到实验室用示教器实测后再填。

## 实验室步骤

在实验室电脑上，容器外：

```bash
cd ~/rosPackages/ENPM662_mrc && git checkout . && git pull
cd ~/rosPackages/ENPM662_mrc/src && git clone https://github.com/huayuzhang1528/ur3e-lab-pick-place.git
```

示教器开机、松刹车，用自由驱动实测后，改
`~/rosPackages/ENPM662_mrc/src/ur3e-lab-pick-place/ur3e_pick_place/config/lab_stapler.yaml`，
空跑版的 `table_z` 同步改成正式版加 0.05。

启动容器并编译：

```bash
cd ~/rosPackages/ENPM662_mrc/docker
docker compose -f humble-enpm662_ur3e-compose.yml run --rm enpm662_ur3e-docker
cd ~/enpm662_ws && colcon build --symlink-install && source install/setup.bash
```

在 tmux 的不同窗格里，每个窗格先 `source ~/enpm662_ws/install/setup.bash`：

```bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=192.168.77.22
```

示教器运行 Programs → URCaps → External Control → `Control_by_MRC_ur3e_pc`，然后检查：

```bash
ros2 control list_controllers
```

`scaled_joint_trajectory_controller` 是 active 后，滑条调到 20% 左右，手放急停，先空跑：

```bash
ros2 run ur3e_pick_place pick_place --ros-args -p config:=$HOME/enpm662_ws/src/ur3e-lab-pick-place/ur3e_pick_place/config/lab_stapler_dryrun.yaml -p gripper:=stub -p use_sim_time:=false
```

节点启动后的第一段会从当前位置走到程序的 HOME。空跑确认位置后，放上物体，把命令里的
`lab_stapler_dryrun.yaml` 换成 `lab_stapler.yaml`。

结束：各窗格 Ctrl+C，示教器停止程序、回 Home、关机，`exit` 退出容器，然后删除本仓库：

```bash
rm -rf ~/rosPackages/ENPM662_mrc/src/ur3e-lab-pick-place
```

## 离线测试

```bash
python3 -m pytest ur3e_kinematics/test ur3e_pick_place/test
```
