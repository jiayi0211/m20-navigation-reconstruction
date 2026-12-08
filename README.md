# M20 定位导航算法重建与仿真

这是从 M20 交付物的接口、配置、符号和反汇编证据出发构建的 Python 仿真工程，便于在 GitHub 管理并交给 Gemini 或其他开发工具继续修改。

已实现带噪声激光/IMU/里程计、平面定位、重定位、建图、地形判障、Hybrid A* 和 4,641 条原始局部轨迹模板的闭环导航，另有 6DoF 配准与融合内核。四个导航场景均到达目标且碰撞计数为零，9 项独立测试通过。**完整原厂等价逆向仍未完成**，不能把仿真精度当作实机精度。

## 快速开始

在仓库根目录运行，建议 Python 3.10 或更新版本：

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r reconstruction/requirements.txt

PYTHONPATH=reconstruction python3 -m unittest discover -s reconstruction/tests -v
bash reconstruction/run_sim.sh --scenario baseline
bash reconstruction/run_sim.sh --scenario all
PYTHONPATH=reconstruction python3 -m m20_navsim.demos
```

CI 配置使用 Python 3.10 和相同的 `reconstruction/requirements.txt`。本地原验证环境的具体版本记录在 `reconstruction/results/run_metadata.json`。远程 CI 需首次推送后才能确认运行状态。

## 交给 Gemini 继续修改

首先阅读 [GEMINI.md](GEMINI.md)，其中包含工程结构、真实实现边界、修改后的验证要求和待办。也提供 [GEMINI_CONTEXT.txt](GEMINI_CONTEXT.txt)，汇集源码与交接说明，便于作为后续会话上下文。二进制地图和轨迹数据仍以仓库文件为准。

在 Gemini 的“导入代码”窗口输入 `https://github.com/jiayi0211/m20-navigation-reconstruction`。私有仓库需要按提示关联拥有访问权限的 GitHub 账号 `jiayi0211`。Gemini 的 GitHub 导入是只读快照，仓库后续更新不会自动同步，且不能直接写回 GitHub；请让它输出 patch 或修改后的文件，再应用、测试并提交。来源：[Gemini 官方导入说明](https://support.google.com/gemini/answer/16176929?hl=zh-Hans)。

可使用以下任务说明：

> 请先阅读 GEMINI.md、reconstruction/逆向报告.md 和 reconstruction/results/验证结果.md，在现有工程上继续开发。先确认接口和证据边界，保持估计器不读取仿真真值。完成修改后运行独立测试与相关仿真场景，给出实际修改文件或可应用的 patch，并明确仍未完成的原厂等价实现。

## 工程入口

- [详细运行说明](reconstruction/README.md)
- [逆向证据与差异报告](reconstruction/逆向报告.md)
- [验证汇总](reconstruction/results/验证结果.md)
- [动态障碍动画](reconstruction/results/dynamic/replay.gif)
- 源码：`reconstruction/m20_navsim/`
- 独立测试：`reconstruction/tests/`
- 原始配置与参考头文件：`opt/robot/share/`
- 实验地图：`var/opt/robot/data/maps/map-20261020-104032/`

## 数据范围

此仓库包含运行所需的配置、两份轨迹模板、地图、参考头文件及静态证据。未包含设备连接/相机脚本、账号凭据、原厂可执行文件、共享库或 244MB 的原始轨迹碰撞加速表。原始资料中的实现和数据来源见逆向报告；本次整理未赋予这些资料新的开源许可。建议先保存在私有仓库。

`reconstruction/evidence/artifact_manifest.json` 记录的是本地分析过、但未随仓库上传的原厂二进制身份，不是仓库附件清单。仓库交付文件清单见 `EXPORT_MANIFEST.json`。
