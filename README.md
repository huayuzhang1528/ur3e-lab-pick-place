# ur3e-lab-pick-place

ENPM662 Project 2 的真机版本，Group 12。实验室用课程工具 [ur3e_traj_tools](https://github.com/rishimehta17/ur3e_traj_tools)
回放我们在 Gazebo 里录下的抓放动作：先在 Gazebo 里播放，再在真机 UR3e 上播放。

## 实验室运行：回放 csv/group12.csv

`csv/group12.csv` 是在 Gazebo 里录下的完整抓放动作，只含 6 个机械臂关节角，不含夹爪：
564 行，28.1 s，最大关节速度 0.86 rad/s，法兰高度 0.167 到 0.694 m，课程的三项安全检查全部通过。
已用下面第 3 步的命令在课程容器的 Gazebo 里实测：`Done, error code 0`，最后停在 HOME。

下面的命令按实验室电脑 manip6 的实际情况写：课程仓库在 `~/rosPackages/enpm662_mrc`，文件夹名是**小写**。

### 1. 下载，在电脑终端运行，容器外

```bash
cd ~/rosPackages/enpm662_mrc/src
git clone https://github.com/rishimehta17/ur3e_traj_tools.git
wget https://raw.githubusercontent.com/huayuzhang1528/ur3e-lab-pick-place/main/csv/group12.csv
```

提示 `ur3e_traj_tools` 已经存在就跳过 `git clone`。两样东西放在 `src` 里，进容器后也能看到。
不要运行课程 README 里的 `git checkout .`，它会丢掉这台电脑上别人的改动。

### 2. 启动容器，编译，开 tmux

```bash
cd ~/rosPackages/enpm662_mrc/docker
xhost +local:docker
export XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}; touch "$XAUTHORITY"
docker compose -f humble-enpm662_ur3e-compose.yml run --rm enpm662_ur3e-docker
```

提示符变成 `enpm662_docker` 开头，就是进了容器。然后：

```bash
cd ~/enpm662_ws && colcon build --symlink-install && source install/setup.bash && tmux
```

按 `Ctrl+A`，松开，再按 `v`，分成左右两个窗格；`Ctrl+A` 后按 `h` 或 `l` 切换。新窗格里找不到包，就先运行
`source ~/enpm662_ws/install/setup.bash`。

### 3. 先在 Gazebo 里播放

左窗格：

```bash
ros2 launch enpm662_gazebo enpm662_ur3e_cubes.launch.py
```

等机械臂出现，右窗格：

```bash
ros2 run ur3e_traj_tools play_trajectory --ros-args -p use_sim_time:=true -p file:=src/group12.csv
```

它先打印检查结果，再等你按 **Enter**；然后慢慢移到第一行，播放整段。成功标志是 `Done, error code 0 (0 = OK)`。

播放完，左窗格按 `Ctrl+C` 关掉 Gazebo，再确认已经没有 `/controller_manager`，**仿真和真机不能同时开**：

```bash
ros2 node list --no-daemon
```

### 4. 真机播放

1. **TA 在场**，一个人守着急停，机械臂周围清空。
2. **看末端装的是什么工具。** 检查只看法兰高度：法兰最低 0.167 m，没装工具很安全；
   装了 156.5 mm 的 Hand-E，指尖在 t ≈ 13 s 和 t ≈ 22 s 只离台面约 1 cm 和 2 cm，先问 TA 再播放。
3. 示教器开机：电源键，再按两次机械臂按钮，第一次上电，第二次松刹车。页脚速度滑块拖到 **20%**。
4. 左窗格启动驱动：

   ```bash
   ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=${UR_IP}
   ```

   实验室电脑上没有 `ur3e_mrc.yaml` 标定文件，这样启动就行，calibration 不匹配的报错可以忽略。

5. 示教器：Programs → URCaps → External Control → `Control_by_MRC_ur3e_pc`，按播放。
   左窗格必须出现 `Ready to receive control commands.`。**每次重启驱动都要再按一次播放。**之后不要再用示教器的移动页面和自由驱动。
6. 右窗格，第一次用半速：

   ```bash
   ros2 run ur3e_traj_tools play_trajectory --ros-args -p file:=src/group12.csv -p speed:=0.5
   ```

   真机**不加** `use_sim_time`。按 Enter 前看清路径：机械臂会先从当前姿态移到第一行，第一行是竖直朝上的姿态；
   开始时已经是示教器的 Home，也就是竖直朝上，这一段几乎不动。

动作不对就**立刻按急停**，`Ctrl+C` 停不住机械臂。

### 5. 收尾

1. 示教器停止程序，各窗格按 `Ctrl+C`。
2. 示教器移动页面点 Home，按住到位，关机。
3. 每个窗格运行 `exit`，直到退出容器。
4. 删除下载的文件，退出浏览器里的账号：

   ```bash
   rm ~/rosPackages/enpm662_mrc/src/group12.csv
   ```

   `ur3e_traj_tools` 如果是你克隆的，也删掉：`rm -rf ~/rosPackages/enpm662_mrc/src/ur3e_traj_tools`。

## 仓库里的两个包

下面的包是旧方案用的：在实验室测台面和盒子位置，直接运行自己的 IK 和抓放程序。现在实验室改为回放 CSV，
平时用不到，留作备用。

| 包 | 内容 |
|---|---|
| `ur3e_kinematics` | UR3e 的 DH 正运动学、逆运动学，Hand-E TCP 偏移 156.5 mm |
| `ur3e_pick_place` | 抓放规划和 ROS 2 节点，向 `scaled_joint_trajectory_controller` 发 `FollowJointTrajectory` |

### 两个包怎么配合：只运行一个程序

两个包不是分别运行的。真正运行的只有 `ur3e_pick_place` 里的 `pick_place` 节点，附录第 12 步的命令；
`ur3e_kinematics` 是被它调用的函数库，不单独运行。

```
附录第 8 步：UR 驱动，窗格 1，课程提供，一直开着
          ▲  FollowJointTrajectory 轨迹
          │
附录第 12 步：pick_place 节点，窗格 2，你的代码
          │  读 lab_stapler.yaml，知道台面、盒子、放置点在哪
          │  调用 ur3e_kinematics 的 IK，把每个目标位姿换成关节角
          ▼
          planner 生成整段平滑的关节轨迹，逐段发给驱动
```

所以运行时一共两个窗格：窗格 1 是驱动，窗格 2 是你的程序。

抓取对象：平放的订书钉盒，长 68 mm、宽 35 mm、高 14 mm，夹 35 mm 宽的两侧。
配置文件：`ur3e_pick_place/config/lab_stapler.yaml`。

## 附录：旧方案，直接运行 pick_place，14 步

现在不用这套。路径已按实验室电脑改成小写的 `enpm662_mrc`。真正需要动脑的只有第 4、5 步，其他照着复制命令、按按钮。

### 第一段：电脑终端，容器外

**1. 看课程仓库状态**，不要运行 `git checkout .`，它会丢掉别人的改动：

```bash
cd ~/rosPackages/enpm662_mrc && git status
```

**2. 下载本仓库**到课程仓库的 `src` 里，不用登录：

```bash
cd ~/rosPackages/enpm662_mrc/src && git clone https://github.com/huayuzhang1528/ur3e-lab-pick-place.git
```

### 第二段：示教器

**3. 开机**：按电源键，再按两次机械臂按钮，第一次上电，第二次松刹车。

**3a. 看末端工具和 TCP，只看不改**。示教器开机后不会恢复出厂设置，而是加载这台机器人上次保存的安装设置，
所以要现场看它现在是什么：

1. 看实物：机械臂末端装的是不是 Robotiq Hand-E，两根平行手指的夹爪。
2. 在示教器上点「安装设置」→「常规」→「TCP」，记下当前 TCP 的 Z 值。出厂默认是 X、Y、Z 全为 0，表示 TCP 就在法兰中心。

| 看到的情况 | 怎么办 |
|---|---|
| 装的是 Hand-E，TCP 的 Z 约 156.5 mm | 不用改，第 4 步直接读数 |
| 装的是 Hand-E，TCP 的 Z 是 0 | 不用改；第 4 步读到的是法兰位置，z 要再减 156.5，x、y 不变 |
| 装的是 Hand-E，Z 是其他值 | 不用改；第 4 步读到的 z 再减去 156.5 与这个 Z 值之差 |
| 装的不是 Hand-E | 停，不要运行。本代码按 Hand-E 的 156.5 mm 计算，工具长度不同会撞台面或抓空，先问助教要工具长度 |

不改示教器设置的原因：这是公用机器人，改安装设置会影响下一组；用换算就能得到同样的结果。

**4. 测三个点**：按住示教器背面的自由驱动键，用手把指尖分别碰到下面的位置。读数前做到三点：
夹爪竖直朝下，两根指尖同时碰到；轻碰即停，不要压；先松开自由驱动键再读数。
在「移动」页面把坐标系选成 **Base**，读工具位置，单位 mm：

| 指尖碰哪里 | 记下 |
|---|---|
| 台面 | z |
| 盒子顶面正中心 | x、y |
| 盒子长边的两端 | 两组 x、y，用来算方向 |
| 放置点 | x、y |

注意：选 Base，不要选 Tool；z 按第 3a 步的表换算。

### 第三段：电脑

**5. 填数**：打开配置文件：

```bash
gedit ~/rosPackages/enpm662_mrc/src/ur3e-lab-pick-place/ur3e_pick_place/config/lab_stapler.yaml
```

示教器的 mm 除以 1000 变成 m 再填，比如 −4.0 mm 填 `-0.0040`：

| 文件里的项 | 填什么 |
|---|---|
| `table_z` | 台面的 z |
| `instrument` 的 `x`、`y` | 盒子中心的 x、y |
| `instrument` 的 `yaw` | 长边方向，单位度：atan2(y2 − y1, x2 − x1)；长边沿 y 轴就填 90 |
| `place` 的 `x`、`y`、`yaw` | 放置点和放下后的方向 |

### 第四段：电脑终端，启动容器

**6. 启动容器并编译**，分两次复制，中间要等：

6a. 在电脑终端复制这一整行，回车，进入容器：

```bash
cd ~/rosPackages/enpm662_mrc/docker && docker compose -f humble-enpm662_ur3e-compose.yml run --rm enpm662_ur3e-docker
```

等终端开头变成 `enpm662_docker ~ $`，说明已经进入容器，再复制下一行。

6b. 在容器里编译：

```bash
cd ~/enpm662_ws && colcon build --symlink-install && source install/setup.bash
```

**7. 开 tmux，分两个窗格**：输入 `tmux` 回车；先按 `Ctrl+A`，松开，再按 `v`，屏幕分成左右两个窗格。左边是窗格 1，右边是窗格 2；先按 `Ctrl+A` 松开，再按 `h` 或 `l`，可以在左右窗格之间切换。
每个新窗格先运行：

```bash
source ~/enpm662_ws/install/setup.bash
```

**8. 窗格 1 启动驱动**：

```bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=192.168.77.22
```

**9. 示教器运行 External Control**：

1. 先调速度：示教器屏幕最下面一条是页脚，任何页面都有。页脚中间有一个带百分比的横向滑块，默认多是 100%；
   用手指按住滑块往左拖，显示 20% 左右松手。页脚右边是播放、单步、停止按钮。
2. 选程序：Programs → URCaps → External Control → `Control_by_MRC_ur3e_pc`。
3. 按页脚右边的播放。
窗格 1 出现 `Ready to receive control commands` 就是连上了。之后不要再碰示教器的触控操作。

**10. 窗格 2 检查控制器**，必须显示 `state='active'`：

```bash
ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers | grep -oE "name='scaled_joint_trajectory_controller', state='[a-z]+'"
```

正常输出是 `name='scaled_joint_trajectory_controller', state='active'`。
课程 README 里的 `ros2 control list_controllers` 在这个课程镜像里不能用，会报 `invalid choice: 'control'`。

### 第五段：运行

**11. 确认页脚的速度滑块是 20% 左右，一只手放在急停上。**
运行中也可以拖滑块：拖到 0 机器人会停在路径上，不会偏离；真正紧急时按急停。
程序启动后第一段会从当前位置走到程序的 HOME，机械臂会马上动。

**12. 窗格 2 运行**。两条命令只差最后用哪个配置文件：

| | 配置文件 | 做什么 |
|---|---|---|
| 12a 空跑，可选 | `lab_stapler_dryrun.yaml` | 不放盒子，整条路径比正式版高 5 cm，在空中检查夹爪停的位置 |
| 12b 正式抓取 | `lab_stapler.yaml` | 放好盒子，真正抓起来、放过去 |

**12a 空跑，可选**。先打开 `lab_stapler_dryrun.yaml`，把 `table_z` 改成正式版的值加 0.05，再运行：

```bash
ros2 run ur3e_pick_place pick_place --ros-args -p config:=$HOME/enpm662_ws/src/ur3e-lab-pick-place/ur3e_pick_place/config/lab_stapler_dryrun.yaml -p gripper:=stub -p use_sim_time:=false
```

**12b 正式抓取**，放好盒子后运行：

```bash
ros2 run ur3e_pick_place pick_place --ros-args -p config:=$HOME/enpm662_ws/src/ur3e-lab-pick-place/ur3e_pick_place/config/lab_stapler.yaml -p gripper:=stub -p use_sim_time:=false
```

### 第六段：结束

**13.** 各窗格按 `Ctrl+C`；示教器上停止程序，在「移动」页面回 Home，关机。

**14.** `exit` 退出容器，删除本仓库：

```bash
rm -rf ~/rosPackages/enpm662_mrc/src/ur3e-lab-pick-place
```

## 离线测试

```bash
python3 -m pytest ur3e_kinematics/test ur3e_pick_place/test
```
