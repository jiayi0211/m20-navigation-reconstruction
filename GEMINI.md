# Gemini 工程交接

## 任务和当前状态

目标是在已有 M20 定位导航算法重建工程上继续修改。当前可执行的是 SE2 / 平地 2.5D 离线导航闭环，附 6DoF ICP、惯性传播、去畸变与位姿图内核。它不是已经完成的原厂源码恢复，不能将原厂接口/参数、推断、仿真设计选择和运行观测混为一谈。

优先阅读：

1. `README.md` 和 `reconstruction/README.md`
2. `reconstruction/逆向报告.md`
3. `reconstruction/results/验证结果.md`
4. `reconstruction/m20_navsim/simulation.py`
5. 目标模块与 `reconstruction/tests/test_algorithms.py`

## 代码入口

| 文件 | 作用 |
|---|---|
| `maps.py` | 地图/PCD读取，激光射线仿真和足迹检测 |
| `geometry.py` | 坐标变换和四足全向运动学 |
| `localization.py` | 二维 ICP、BBS、固定窗口优化、定位监控 |
| `registration3d.py` | 三维 ICP、IMU 状态、去畸变、6DoF 位姿图和融合 |
| `mapping.py` | 扫描到地图配准和 log-odds 建图 |
| `terrain.py` | 高程/坡度/粗糙度/台阶/凸起和未知区域 |
| `planning.py` | Hybrid A*、原始模板局部规划和直线状态机 |
| `simulation.py` | 传感器、控制闭环、数据记录和重放 |
| `demos.py` | 真实 PCD 的合成扰动配准及其他内核演示 |

所有上述文件位于 `reconstruction/m20_navsim/`。从仓库根目录运行，保持 `opt/...` 与 `var/...` 相对位置；`maps.ROOT` 依赖这个结构。

## 接口约定

- 米、秒、弧度；SE2 位姿 `[x,y,yaw]`。
- SE3 矩阵为 `T_map_body`。
- 控制速度为机体系 `[vx,vy,wz]`，包含四足横向运动，不要改成只有前进和转向的差速模型。
- 真值只用于仿真环境与误差评估，不得作为估计器或控制器输入。
- `pathList.ply` / `path_end.ply` 虽然后缀为 PLY，实际是无表头纯文本数值表。分别为 46410×4 和 4641×8，不要用通用 PLY 头解析器读取。
- `full_cloud.pcd` 是二进制 PCD，不能作为普通文本改写。
- 原厂 YAML 中 `1e-4` 可能被 PyYAML 解析为字符串，数值使用前需显式转换。
- 地形未知区域不能默认为安全。原配置的坡度模式切换阈值不是最大可通行坡度。
- `auto_reloc: false` 是原配置事实；仿真不应偷偷改成无限自动重定位。

## 验证命令

```bash
python3 -m pip install -r reconstruction/requirements.txt
PYTHONPATH=reconstruction python3 -m unittest discover -s reconstruction/tests -v
bash reconstruction/run_sim.sh --scenario all
PYTHONPATH=reconstruction python3 -m m20_navsim.demos
bash reconstruction/run_sim.sh --replay reconstruction/results/loss/sensors.npz
```

需要时用 `--output /tmp/m20-results` 隔离新的结果。当前基线为 9 个独立测试、4 个成功导航场景、零碰撞、丢失/恢复期间零非零运动命令；389 帧 loss 输入重放的位姿差异为零。修改导致轨迹或指标变化时应解释原因，而不是直接更新数字使测试通过。

动态障碍仅在仿真 11–24 秒存在，静态轨迹图穿过障碍标记可能发生在障碍消失后；检查时序或 GIF。三维 PCD 验证是同地图采样加噪声的扰动恢复测试，不能宣称毫米级实机定位精度。

## 尚待完成的工作

- 原厂联合速度/IMU 偏置/重力状态的完整图优化与正确边缘化；现有图固定窗口边界，只是位姿级近似。
- 三维体素 hash/buckets 的 BBS3D，包含 roll/pitch 和全图范围；当前是二维平移 BBS + yaw 枚举。
- IKFoM 完整状态与测量更新、标定、回环和原始传感器同步。
- 原厂地图分块、LRU、unmappable 指标与完整异常/恢复 episode 状态机。
- Hybrid A* 的原厂前后搜索协调、精确代价与闭集规则。
- 原厂模板评分、四层 correspondences 索引和更精确的扫掠碰撞；当前复用了模板本身，碰撞与评分为重建。
- Gazebo / Isaac Sim / ROS 2 适配器及真实 ARM64/rosbag 的同输入对照。

按用户下一条任务选择其中一项，不要一次重写全部模块。保留原始证据来源；报告的地址与哈希对应未随仓库上传的二进制，不能伪造新的反编译或运行证据。

## 交付修改

给出可审查的文件改动或 patch、修改目的、实际运行的测试和剩余限制。若无法执行测试，明确标注未运行。不要引入机器人 IP、相机口令、API token 或其他凭据。

Gemini 网页的 GitHub 导入是只读快照，不会自动同步仓库更新，也不能直接写回 GitHub。请输出用户可应用的 patch 或修改后的文件，不要声称已经推送提交。仓库更新后需重新导入。参考：[Gemini 官方说明](https://support.google.com/gemini/answer/16176929?hl=zh-Hans)。
