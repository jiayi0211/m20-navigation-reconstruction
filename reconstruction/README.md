# M20 定位导航算法逆向与离线仿真

本目录提供可执行的算法重建、静态逆向证据和可复现的仿真结果。已贯通带噪声传感器、定位、地形判障、全局规划、局部轨迹选择、运动执行、丢失停车与恢复。局部规划直接读取原包的 **4,641 条运动模板**，测试使用资料内的真实栅格地图和三维点云。

**这是依据交付物重建的算法工程，尚未完成原厂全部算法的等价还原。** 导航闭环是 SE(2) / 平地 2.5D 仿真；另有独立可运行的 6DoF 点到面 ICP、IMU 传播、点云去畸变和位姿图融合内核。原厂联合速度/偏置/重力估计、完整 BBS3D、IKFoM、地图分块和部分状态机仍存在差异，详见 [逆向报告](逆向报告.md)。没有运行原厂 ARM64 程序，没有连接机器人。

## 运行

在资料根目录执行；使用 Python 3。当前环境已有依赖，运行不需要下载。

```bash
# 四个导航场景：静态避障、动态障碍、雷达中断、原始栅格地图
bash reconstruction/run_sim.sh --scenario all

# 单个场景
bash reconstruction/run_sim.sh --scenario dynamic

# 三维原始点云配准、6DoF 融合、重定位、建图和地形演示
PYTHONPATH=reconstruction python3 -m m20_navsim.demos

# 几何、失效、恢复和原始三维地图的独立验证
PYTHONPATH=reconstruction python3 -m unittest discover -s reconstruction/tests -v

# 使用保存的原始传感器输入重放定位，检查确定性
bash reconstruction/run_sim.sh --replay reconstruction/results/loss/sensors.npz
```

其他环境的依赖列在 [requirements.txt](requirements.txt)。默认输出在 `reconstruction/results/`；`--output /tmp/m20-results` 可更换位置，`--seed` 更换噪声种子，`--max-steps` 限制时长。未到达目标或碰撞计数非零时，导航 CLI 返回非零退出码。

## 已生成结果

| 场景 | 可查看内容 |
|---|---|
| 静态障碍 | [轨迹与定位误差图](results/baseline/trajectory.png)、[指标](results/baseline/metrics.json) |
| 动态障碍，11–24 秒存在 | [仿真动画](results/dynamic/replay.gif)、[轨迹与误差图](results/dynamic/trajectory.png)、[指标](results/dynamic/metrics.json)；控制器可等待障碍消失后继续 |
| 雷达在 17–22 秒中断 | [停车、恢复与误差图](results/loss/trajectory.png)、[指标](results/loss/metrics.json) |
| 原始地图 | [8 米路线结果](results/realmap/trajectory.png)、[指标](results/realmap/metrics.json) |
| 原始三维点云 | [6DoF 配准前后](results/kernels/registration3d.png) |
| 传感器建图 | [重建栅格地图](results/kernels/mapping.png)、[地图数据](results/kernels/rebuilt_map.npz) |
| 坡面与障碍 | [高程、粗糙度和障碍层](results/kernels/terrain.png) |
| 统一验证 | [汇总](results/验证结果.md)、[内核指标](results/kernels/metrics.json) |

每个导航场景保存 `trajectory.npz`、`sensors.npz` 和 `metrics.json`。传感器文件只有扫描点、里程计增量、陀螺增量、时间戳和指定初值，定位重放不读取真值。

## 模块与接入接口

| 模块 | 实现与主要接口 |
|---|---|
| 坐标与运动学 | `geometry.py`：SE2 合成、相对变换、四足全向速度积分 |
| 地图 | `maps.py`：原始 PGM/YAML、PCD 读取、矩形足迹碰撞检测、射线激光仿真 |
| 建图 | `mapping.py`：`LidarMapper.update(scan, odom_delta, imu_delta_yaw)`，扫描配准与 log-odds 建图 |
| 定位与重定位 | `localization.py`：`Localizer.update(scan, odom_delta, imu_delta_yaw, timestamp)`；`relocalize(scan, bounds)` |
| 三维内核 | `registration3d.py`：`PointToPlaneICP`、`InertialState`、`deskew3d`、`PoseGraph6D`、`Localizer6D` |
| 地形 | `terrain.py`：`ElevationTraversability.build(points_xyz, resolution, origin, shape)` |
| 全局与局部规划 | `planning.py`：`HybridAStar.plan(start, goal)`；`TemplatePlanner.command(pose, path, obstacles, dt)`；`LinePlanner` |
| 仿真 | `simulation.py`：带噪声传感器与独立真值评估、状态保护、输入记录与重放 |

坐标单位为米、角度为弧度；二维位姿为 `[x,y,yaw]`，三维位姿为 4×4 `T_map_body`。局部控制输出为机体系 `[vx,vy,wz]`，保留四足横移能力。原始模板中的速度和采样坐标直接读取，评分和碰撞实现的差异在报告中说明。

若后续接 Gazebo / Isaac Sim / ROS 2，向这些接口提供仿真传感器并将三轴速度交给仿真模型即可；本次已验证的是自带的离线仿真器，未建立或验证外部仿真器插件。
