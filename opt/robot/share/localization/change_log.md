# localization

## v3.5.15.1

### 对内：

- [!] scripts: 将 `TimeoutStopSec=10`、`KillMode=mixed` 同步到 `postinst.in`，使 DRDDS 打包生成的 postinst 生效（此前仅改了源码树中的 `postinst`，实际打包不使用）

### 对外：

- [!] systemd 停服超时与混合杀进程配置在 DRDDS deb 安装后真正生效



## v3.5.15

### 对内：

- [!] 合入已单独发出的 v3.5.14（CPU 过高抑制、`ght` 原点 fallback 移除、drdds 默认关闭 `auto_reloc`）与本地 v3.5.13（2 核线程预算、配准 H/b 累加、INFO 诊断回溯等）；此前发出的 14 未包含 13 内容，本版本为完整合包
- [!] localization_node (DDS): `exit()` 中 `localization_.reset()` 挪到全部 DDS channel 析构之后，避免定位对象仍在回调时 channel 已释放导致异常析构
- [!] scripts: `start_dds.sh` 对 `localization_ddsnode` 使用 `exec`，使进程成为 systemd 主进程，便于正确收信号与停止
- [!] scripts: `postinst` 为 localization.service 增加 `TimeoutStopSec=10`、`KillMode=mixed`，缩短停服等待并混合杀进程组

### 对外：

- [!] 在已发 v3.5.14 基础上补齐 v3.5.13 全部能力（线程预算、里程计配准可配、INFO 级异常诊断与 CSV 落盘等）
- [!] DDS 退出析构顺序修正，降低停服/重启时异常崩溃风险
- [!] systemd 停服更干净：主进程可被正确信号终止，超时 10s 后混合清理



## v3.5.14

### 对内：

- [+] conf/drdds: `bbs_reloc_params.yaml` 新增 `bbs_reloc_node.cpu_suppress`（默认 `soc_id=106`，`core_ids=[6,7]`）
- [+] 3d_bbs_relocal: BBS 搜索期间发布 `/cpu_core_suppress_cmd`，搜索结束自动释放 CPU 过高故障抑制
- [-] conf/drdds: `bbs_reloc_params.yaml` 移除 `ght` 地图原点 fallback；GPS hint 仅使用地图目录 `.projected_origin` / `.o`
- [!] conf/drdds: `params.yaml` / `params.yaml.update` 将 `monitor.auto_reloc` 设为 `false`，关闭自动 BBS 重定位（升级时强制覆盖用户旧值）

### 对外：

- [+] 重定位 CPU 搜索期间，外部模块可订阅 `/cpu_core_suppress_cmd` 临时关闭 CPU 过高故障
- [!] 地图无原点文件时不再误用固定 yaml 原点做 GPS hint，将回退为全图搜索
- [!] drdds 默认关闭自动重定位，丢失后不再自动触发 BBS（仍可手动初值）



## v3.5.13



### 对内：

- [!] conf: `common.max_thread_num` / 两路配准 `num_threads` 默认改为 `2`（2 核预算）
- [!] graph_loc: 启动时落实 OMP 硬顶（`omp_set_num_threads` / `omp_set_dynamic(0)` / `omp_set_max_active_levels(1)`）与 `Eigen::setNbThreads(1)`；超配钳制并 WARN；去畸变并行绑 `max_thread_num`
- [!] voxel_block_map: `VoxelMap` 增加 `num_threads` / `setNumThreads`，`getCorrespondPlane`/`addPoints` 等不再裸跑默认 OMP
- [!] increment_icp / offline_icp: 点到面 ICP 改为按线程直接累加 H/b，去掉 N×6 `matA` 带宽路径；`OfflineMap::loadChunks` 绑 `num_threads`_
- [!] conf: 新增 `lidar_odom_registration`（`num_threads` / `max_iterations` / `convergence_thresh_rot` / `convergence_thresh_trans`；初值曾为 4/20/1e-4，现默认随 2 核预算为 2/20/1e-4）
- [!] graph_loc: 雷达里程计（`increment_icp`）从 yaml 读取上述参数，不再硬编码
- [!] increment_icp: 暴露 `getFinalIterations()`，记录实际迭代次数
- [!] increment_icp: 新增 `AlignTiming` / `getLastAlignTiming()`，统计 align 分步耗时（重置/变换/约束/雅可比/Hessian/求解/协方差地图）
- [!] graph_loc: 雷达里程计配准 debug 日志增加「迭代 n/max」与「有效点数 valid/total」
- [!] graph_loc: 全局配准先验插入/拒绝 debug 日志增加「有效点数 valid/total」
- [!] graph_loc: 单帧处理耗时（debug）与超时（warn）日志附带雷达里程计分步耗时
- [!] 3d_bbs_relocal / localization_node (DDS): BBS 服务端、客户端与测试工具网口由 `eth0`/`eth0/eth1` 扩展为 `eth0/eth1/eno1`
- [!] docs: `localization_config_guide.md` 补充 `lidar_odom_registration` 说明，并在各参数表增加统一默认值列
- [!] graph_loc: 新增 `DiagnosticFrameRecord` 内存环缓（约 80 帧），逐帧记录 IMU 预积分、全局/局部配准初解与结果、图优化初解与结果及耗时
- [!] graph_loc (fixed_lag_smoother): `insertImuFactor` 可选返回预积分诊断（Δt、采样数、deltaP/V/R）
- [!] graph_loc (monitor): 异常时整窗 flush（`诊断窗口明细` ERROR + 诊断 CSV）；触发含硬丢失、单帧超时、Recovery 超时、匹配窗口异常、局部支撑超限、重定位耗尽
- [!] graph_loc (monitor): Mode2 匹配硬丢失仍保留原 DEBUG 抑制日志，另打 WARN 并落盘诊断窗口，保证 INFO 模式可见
- [!] graph_loc (monitor): 「定位正常运行中」由约 10 s 改为约 2 s，字段补齐匹配三元组、耗时、准入 streak、局部支撑
- [!] graph_loc (monitor): Mode2 `pushLocalModeSupportFrame` INFO 仅在全局↔局部切换或局部累计首次达阈值 80%；常态约 1 s 心跳降为 DEBUG
- [!] graph_loc (monitor): 丢失/诊断 CSV 目录优先 `/var/opt/robot/log/localization/error_data/`（DDS），否则回退 ROS1 路径；自动建目录
- [!] docs: `logging_guide.md` 新增第 7 节「出事后怎么查」；生产建议 `rootLogger=INFO`，DEBUG 本轮不删改
- [!] docs: Mode2 短日志触发条件与级别说明同步至 `logging_guide.md` / `localization_status_guide.md`



### 对外：

- [!] 2 核平台默认线程预算：`max_thread_num=2`，全局/里程计配准各 `num_threads=2`（串行共用，不超订阅）
- [!] 雷达里程计与全局配准改为 H/b 直接累加，降低配准带宽与帧间耗时抖动
- [!] 雷达里程计配准线程数、最大迭代次数与收敛阈值可配置，便于按平台平衡精度与 CPU
- [!] 日志可直接观察里程计 ICP 实际迭代次数、有效点数，以及配准分步耗时，便于调参与性能排查
- [!] DDS 模式下 BBS 兼容 `eno1` 网口，适配更多板端网卡命名
- [!] 生产可用 INFO 级日志追因：常态约 2 s 健康摘要 + 异常时自动落盘前后窗口解算链条（IMU/配准/优化），无需日常开 DEBUG；Mode2 短状态不再每秒刷 INFO
- [!] 丢失相关 CSV 在 DDS 板端写入 `/var/opt/robot/log/localization/error_data/`，与主日志目录一致



## v3.5.12



### 对内：

- [!] 3d_bbs_relocal: `bbs_reloc_ddsnode`、`test_reloc_client`、`test_reloc_cancel_client` 添加 `INSTALL_RPATH`（`/opt/robot/share/localization/lib`），与 `localization_ddsnode` 一致，修复 user + `systemd-run` 下缺库
- [!] scripts: `start_dds.sh` 移除重复 BBS 启动行与 `ld.so --library-path` workaround，仅保留单一 `systemd-run` 启动
- [!] 3d_bbs_relocal: `TryAcceptCancel()` 不再校验 `caller_id`；status=0/4 时任意 caller 均可取消或幂等重入（ROS/DDS 共用基类逻辑）
- [!] 3d_bbs_relocal: `test_reloc_cancel_client` 新增第三参数 `cancel_caller_id`，支持验证「触发 id ≠ 取消 id」



### 对外：

- [!] 板端以普通用户通过 `systemd-run` 启动 `bbs_reloc_ddsnode` 时不再因缺库崩溃
- [!] `/BBS_RELOCALIZE_CANCEL` 的 `caller_id` 保留兼容，服务端忽略；任意模块均可中止执行中的 BBS 搜索



## v3.5.11



### 对内：

- [!] graph_loc (monitor): 新增 `hasValidReferencePose()`，与 localization_node 一致以 `last_normal_state_.header.stamp > 0` 判定参考位姿是否有效
- [!] graph_loc (monitor): Recovery 超时触发 BBS 时，无有效参考位姿（重启/init 等）直接进入 `WithoutReference`，只触发 1 次无初值 BBS；`WithReference` 失败且无有效参考位姿时直接 `Exhausted`，不再重复无初值重定位
- [!] graph_loc (monitor): 新增 `bbs_succeeded_in_episode`_；BBS 成功（`notifyAutoRelocResult(true)`）后若 Recovery 仍超时，本轮不再自动触发 BBS；`reset()` 保留该标志
- [!] graph_loc (monitor): 补充 `monitor_test`（init 无初值单次 BBS、BBS 成功后 Recovery 超时不再触发、有初值失败后无初值重试等）



### 对外：

- [!] 重启定位位置不对时，自动 BBS 由最多 2 次无初值降为 1 次；BBS 已成功但 Recovery 仍未通过时，本轮不再自动重定位，需人工 `/initialpose` 或等待自然恢复

期间发布CPU故障抑制指令 ￼

ganzhi@123 authored 1 week ago

7df1ce01

￼

Jul 28, 2026

￼

Merge branch 'xk_dev_for_1.0_rtk' into feature/bbs_reloc_cancel

刘锡堃 authored 1 week ago

## v3.5.10



### 对内：

- [!] graph_loc (monitor): 单次定位丢失 episode 内最多触发「有初值 → 无初值」两轮 BBS；无初值完成且（BBS 失败或 Recovery 未通过）后标记耗尽，不再按 `reloc_retry_interval` 重试；仅 Recovery 通过后允许下次丢失再次自动重定位
- [!] graph_loc (monitor): 新增 `notifyAutoRelocResult` API，由 localization_node 在 `/reloc_success` 回调时通知 BBS 成败以驱动两阶段状态机
- [!] graph_loc (monitor): `monitor_->reset()`（BBS 成功应用位姿后）保留丢失 episode 状态，避免 init Recovery 超时后再次误触发 BBS
- [!] conf: `reloc_loss_time` / `reloc_loss_again_time` / `reloc_retry_interval` 标注 deprecated（单次丢失 episode 策略下不再生效）



### 对外：

- [!] 定位丢失后自动 BBS 不再原地无限重试；每轮丢失最多尝试有初值与无初值各一次，失败后需等定位恢复或人工 `/initialpose`



## v3.5.9



### 对内：

- [!] graph_loc: 在线 Registration 传入 yaml `static_map_registration.lru_cache_size`（默认 150）
- [!] graph_loc: RTK 全局配准初解/先验位姿改为 RTK 位置+yaw 与 IMU 预测 pitch/roll 组合；先验协方差仅约束 position+yaw（pitch/roll 置大）
- [!] graph_loc: 因子图 JSON 导出新增 `gnss_pose_prior` 因子记录（RTK 先验插入/拒绝及 measurement/cov）
- [!] graph_loc: 修复 RTK 初解姿态合成未调用 `.toRotationMatrix()` 的问题
- [!] graph_loc (monitor): 自动重定位回调返回值语义改为「请求是否被下游接收」；条件不满足跳过时不再丢弃参考位姿
- [!] localization_node (DDS): 订阅 `/MOTION_INFO`，仅在 RL 控制（state=17）时触发自动重定位；非 RL 状态返回 true 跳过
- [!] localization_node (ROS1): 订阅 `/robot_basic_state`，仅在状态 2/3/4/16 时触发自动重定位；否则返回 true 跳过



### 对外：

- [!] 地图 chunk LRU 缓存容量可配置，降低默认内存占用（150，原 300），可按平台调参
- [!] RTK 作为全局配准初解/先验：位置与航向取 RTK，俯仰/横滚取 IMU 预测，提升坡道/俯仰场景初解合理性
- [!] 因子图可视化支持 RTK 先验因子展示
- [!] 非站立/RL 控制等运动状态下不触发自动重定位（趴姿不重定位），避免异常姿态下误触发 BBS



## v3.5.8



### 对内：

- [!] offline_icp: `OfflineMap` chunk LRU 缓存容量 yaml 可配，默认 150（原硬编码 300）
- [!] conf: `static_map_registration.lru_cache_size` 参数（drdds/ros1 默认 150）
- [!] graph_loc: 全局配准先验协方差支持 `global_registration_cov_scale` / `global_registration_cov_max` 参数化缩放与对角上限（默认 1.0 / 0.05）
- [!] conf: `params.yaml` 新增 `global_registration_cov_scale`、`global_registration_cov_max`；标注 `fixed_global_registration_cov` 已废弃
- [!] offline_icp: 全局配准优化内点距离阈值支持开关 `opt_inlier_distance_thresh_schedule_enable`（默认 false 回退 v3.5.7 固定 0.667m）；开启后按 `opt_inlier_distance_thresh_schedule` 迭代递减（默认 1.0/0.9/0.8/0.6m）；评估口径 `eval_inlier_*` 不变
- [!] conf: `static_map_registration.registration.opt_inlier_distance_thresh_schedule_enable` / `opt_inlier_distance_thresh_schedule` 参数（drdds/ros1 默认 false / [1.0, 0.9, 0.8, 0.6]）
- [!] offline_icp: 新增可配置 `chunk_size`（单 chunk 空间范围 = 0.1×16×chunk_size 米），预处理写入/校验 `info.txt`，在线配准从 `info.txt` 加载 `MapGeometryConfig`；默认 10（16m/chunk）保持兼容
- [!] conf: `static_map_registration.chunk_size` 参数（drdds/ros1 默认 10）；修改后需重新预处理地图
- [!] graph_loc: 预处理与在线配准传递 yaml `chunk_size`；地图 chunk 更新回调改用动态 chunk 分辨率
- [!] offline_icp: `processChunks` 重构——大/小 chunk 分离（200 万点阈值）+ 自定义线程池 + 局部 0.05m 体素滤波；支持 `num_threads` / `big_chunk_threads` 控制并发与内存峰值
- [!] graph_loc: 因子图 JSON 导出补充 `opt_inlier_distance_thresh_schedule`
- [!] localization_node (DDS/ROS): 取消 yaml 配置原点（`gnss_origin` / `cgcs2000_projected_origin`）向地图目录 `.o` / `.projected_origin` 的覆盖写入，避免运行时改写地图缓存原点
- [!] localization_node (DDS/ROS): IMU 延时告警阈值统一为 `IMU_DELAY_WARN_MS=15ms`（原 6ms）；移除每帧 debug 延时日志，仅超阈 warn
- [!] localization_node (DDS/ROS): 首帧 IMU 自动判定时间戳为单调时间或基准时间，延时计算与告警基准与之对齐（`imu_use_system_time` 时仍用系统时间）
- [!] 更新 `docs/localization_strategy_intro.md`，补充 IMU 数据异常导致误恢复的场景说明



### 对外：

- [!] 全局配准先验约束强度支持参数调节，便于按场景平衡全局配准与里程计权重
- [!] 全局配准优化迭代内点距离阈值支持开关：默认沿用 v3.5.7 固定口径，可按场景开启逐轮收紧
- [!] 地图 chunk 尺寸可配置，调大可降低核外点占比（需重新预处理地图）
- [!] 地图预处理降低内存峰值并提升处理效率
- [!] yaml 配置 RTK/CGCS2000 原点不再覆盖写入地图目录，避免误改建图原点
- [!] IMU 延时日志降噪，告警阈值放宽至 15ms；自动适配 IMU 时间戳类型



## v3.5.7



### 对内：

- [!] offline_icp: 配准质量评估与优化迭代解耦，新增 `eval_inlier_distance_thresh`（严口径，仅影响报告指标，不影响优化迭代）
- [!] offline_icp: 评估内点距离支持动态阈值（`eval_inlier_dynamic_enable` / `eval_inlier_z_range_coeff` / `eval_inlier_max_distance_thresh`），按 body 系 |z|×range 放宽，兼顾坡道/远距离点
- [!] offline_icp: 新增 `unmappable_point_ratio`（无地图/区块未加载/核心外点占本帧点数比例）；内点率改为基于 `frame_point_composition` 的匹配内点率；可视化开启时输出单点分类与 `inlier_ratio_check` / `frame_point_composition` 统计
- [!] graph_loc: 全局配准准入门槛重构——移除 `valid_point_ratio` / `min_valid_inlier_count`，改用内点率（0.80）+ RMSE（0.25）+ `unmappable_ratio`（0.5）三项判定
- [!] graph_loc (monitor): 匹配异常检测新增 `unmappable_ratio_th`（0.3）；Recovery 新增 `recovery_unmappable_ratio_th`（0.3）
- [!] graph_loc (monitor): `inlier_ratio_th` 调整为 0.80；`recovery_inlier_ratio_th` 保持 0.90；`recovery_matching_error_th` 与正常 `matching_error_th` 对齐为 0.25
- [!] graph_loc (monitor): 新增 `pose_jump_instant_enable`（默认 true），帧间位姿跳变单帧超阈即 `odom_error=2`（false 则恢复 1s 窗口占比判定）
- [!] graph_loc (monitor): 丢失/Recovery/恢复日志补充 `formatStatusContextLog` 上下文（坐标、航向、分项状态等）
- [!] graph_loc: Recovery 日志与因子图导出补充 `unmappable_point_ratio`、`inlier_ratio_check`、`frame_point_composition` 字段
- [!] localization_node (DDS): 调用 `/BBS_RELOCALIZE` 前增加 `bbs_reloc_client`_ 空指针保护
- [!] conf: `local_odom_max_duration_s` 从 1200s（20min）缩短至 120s（2min）
- [!] 3d_bbs_relocal: 地图原点优先从地图文件（`.projected_origin` / `.o`）读取，yaml 作 fallback
- [!] 3d_bbs_relocal: GPS hint 增加搜星数判断，`gps_min_satellites` yaml 可配置（默认 >5）
- [!] 3d_bbs_relocal: `/RELOC_STATUS` 支持成功（2）与失败（3）状态；地图与源点云降采样统一为 PCL VoxelGrid
- [!] 3d_bbs_relocal: 修正 BBS 重定位耗时日志单位
- [!] conf: `bbs_reloc_params.yaml` 缩小 GPS hint 搜索窗口（m20/drdds: 15m，x30/ros1: 5m）；BBS `timeout_msec` 提升至 900000（15min）以支持全图重定位
- [!] scripts: `bbs_reloc_ddsnode` CPUQuota 从 120% 提升至 180%；`bbs_reloc_rosnode` 使用 taskset 绑定 CPU 4/5
- [+] 新增 `docs/localization_status_guide.md`（Mode2 测试/联调版状态说明）
- [!] 更新 `docs/localization_strategy_intro.md`，同步不可匹配点比例、动态内点阈值与单帧跳变判定
- [!] factor_graph_viz.html: 支持不可匹配点比例、内点率分项、点分类高亮与全局配准点云 ROI 可视化增强
- [+] 新增 `tools/backend_visualization/render_node_video.py`（因子图逐帧回放视频导出，支持相机预览与 ffmpeg 编码）



### 对外：

- [!] 全局配准准入内点率门槛调整为 0.80，丢失判定保持 0.80，并引入不可匹配点占比约束，减少低质量先验插入
- [!] 帧间位姿跳变改为单帧触发，更快发现里程计异常跳变
- [!] 评估内点率支持远近点动态距离阈值，提升坡道/远距离场景统计准确性
- [!] Mode2 局部模式最长支撑时间从 20 分钟缩短至 2 分钟，更快触发硬丢失
- [!] 修复重定位 client 未初始化时可能触发的崩溃
- [!] BBS 重定位：GPS hint 需有效且搜星数达标；局部搜索窗口缩小提升效率，全图搜索超时延长至 15 分钟
- [!] `/RELOC_STATUS` 区分成功与失败状态，便于上游判断重定位结果
- [+] 新增面向测试/联调的 Mode2 状态说明文档
- [+] 新增因子图回放视频导出工具



## v3.5.6



### 对内：

- [!] graph_loc (monitor): 新增 **Recovery 监测恢复**机制（`recovery_enable` 等参数）；硬丢失或初始化后须零速/运动一致且高标准全局配准连续达标方可恢复，loss 分项清 0 **不**提前恢复
- [!] graph_loc (monitor): 新增 IMU 运动/静止一致性检测（`motion_static_speed_th`），支持「动而不动」类丢失判定
- [!] graph_loc (monitor): 重定位触发改为 **Recovery 超时后**首次触发 BBS，取消 `reloc_loss_time` 作为首次自动重定位条件；失败后按 `reloc_retry_interval` 重试
- [!] graph_loc (monitor): Recovery 期间每帧输出监测日志（耗时、运动、配准、窗口达标率；Mode2 含全局约束帧数）
- [!] graph_loc (monitor): `resetAll()` / 首次先验位移过大 reset 时同步 `monitor_->reset()`，进入 init Recovery
- [!] graph_loc (monitor): 初始化 `total_status` 改为 **7**（`kTotalStatusInit`）；init 期间若发生硬丢失，`recovery_entry_status` 可升级至 3/5
- [!] graph_loc (monitor): 补充 `monitor_test`（Recovery 超时、auto_reloc 开关、init 超时升级等）
- [!] localization_node (ROS): `/location_status` 恢复 `total_status > 2 ? 1 : 0` 映射（init=7 时简化话题为 1，detail/DDS 仍为 7）
- [!] graph_loc: mode2 下零速边缘化时保留 `valid_prior_flag`_ 与 `mode2_reg_success_streak`_，避免停驻后重复积累全局配准准入帧
- [!] graph_loc: 全局配准质量门槛未达标时补充 debug 日志（内点率/误差/有效点比例/内点数及来源）
- [+] conf: `params.yaml` 新增 `recovery_*` 参数组；默认 `recovery_timeout: 10.0`，`recovery_required_global_frames: 1`
- [+] 新增 `docs/localization_strategy_intro.md`，说明定位丢失判定、Recovery 恢复与状态上报



### 对外：

- [!] 定位丢失后须通过 Recovery 监测连续达标才可报正常，避免分项短暂恢复导致误报
- [!] 初始化状态 detail/DDS 报 **7**，简化 `/location_status` 通过 `>2` 规则阻塞上游任务
- [!] 自动重定位仅在 Recovery 超时仍无法恢复时触发，减少误触发 BBS
- [!] reset / 手动初姿后进入初始化 Recovery，稳定后才允许任务继续
- [!] mode2 下短暂停驻不再清空全局配准准入进度，恢复运动后无需重新等待连续成功帧



## v3.5.5



### 对内：

- [!] graph_loc: 自动重定位首次使用参考位姿，失败后后续尝试禁用参考位姿（`use_reference`），定位恢复后重置
- [!] graph_loc: `resetAll()` 中 `registration_odom_->resetMap()` 改为异步释放，新建对象替换旧对象，旧对象在独立线程中释放，避免阻塞主线程
- [!] graph_loc (monitor): 新增 mode2 局部模式支撑检测策略，`pushLocalModeSupportFrame` 接口追踪全局/局部模式切换与里程计累计距离
- [!] graph_loc (monitor): mode2 下匹配误差超限不再直接上报硬丢失（status=2），降级为软异常（status=1），避免局部模式下匹配率波动导致定位状态跳变
- [!] graph_loc (monitor): `LossStatus` 新增 `local_odom_error` 字段（局部模式里程计独自支撑超限）；`ExecStatus.mode` 含义改为运行时定位模式（0:全局, 1:局部）
- [!] graph_loc (monitor): 定位丢失/持续丢失/正常运行日志附加局部支撑距离和时间信息（mode2 场景）
- [!] 3d_bbs_relocal: 用 `ros::Timer` 替换心跳后台线程，修复 ROS1 跨线程 publish 竞态导致 `/RELOC_STATUS` 无数据问题
- [!] localization_node (DDS/ROS): 状态发布增加 `local_odom_error` 字段；重定位回调适配 `use_reference` 参数
- [!] scripts/start_dds.sh: bbs_reloc_ddsnode CPU 配额从 70% 提升到 120%
- [+] conf: params.yaml 新增 `local_odom_loss_enable`、`local_odom_max_distance_m`、`local_odom_max_duration_s` 参数配置



### 对外：

- [!] mode2（局部模式）下匹配率波动不再导致定位状态跳变为丢失，提升局部模式运行稳定性
- [!] 修复 `/RELOC_STATUS` 话题偶发无数据问题
- [!] 自动重定位首次使用历史参考位姿，失败后放宽约束再试，提升重定位成功率
- [!] 重置操作不再阻塞主线程，降低 reset 时的处理延迟



## v3.5.4



### 对内：

- [!] graph_loc: 降采样逻辑优化，新增 `cloud_downsampled`_ 点云成员，降采样结果保存到独立点云，不再覆盖 `cloud_undistorted`_
- [!] graph_loc: 全局配准与雷达里程计改用降采样后的点云 `cloud_downsampled`_ 作为输入，降低配准计算量
- [!] graph_loc: `cloudPubCallback` 使用降采样后的点云发布对齐点云
- [!] graph_loc: `bodyCloudPubCallback` 仍发布去畸变后、降采样前的完整原始点云
- [!] increment_icp: 内点比例计算逻辑优化，`total_inlier_count` 改为所有输入点数量，`final_inlier_frac`_ 改用 `distance_filtered_inlier_count` 计算
- [!] offline_icp: 内点比例计算逻辑优化，新增 `distance_filtered_inlier_count` 统计距离小于有效约束距离的内点数，点到点约束也参与距离统计，`final_inlier_frac`_ 改用 `distance_filtered_inlier_count` 计算



### 对外：

- [!] 优化配准内点比例计算方式，提升匹配率统计准确性
- [!] 降采样后的点云用于配准，降低 CPU 占用；对外发布的 body 点云仍为完整去畸变点云



## v3.5.3



### 对内：

- [!] localization_node (DDS): 完成外部重定位 service 调用逻辑，替换 TODO 占位；实现 /BBS_RELOCALIZE client（含5次重试）、/LOC_APPLY_RELOC server、/RELOC_STATUS subscriber
- [!] localization_node (ROS): 完善重定位 service 接口，填充 reference_pose，增加 is_success 判断
- [!] use_reference 改为动态判断：只有记录到上一次定位正常时的位姿才设为 true 并填充参考位姿，否则设为 false
- [!] reloc_status 回调只在状态变化时打印日志
- [!] 完善两个 service（/BBS_RELOCALIZE、/LOC_APPLY_RELOC）的请求与响应参数日志
- [!] BbsRelocate.srv 添加 geometry_msgs/PoseWithCovarianceStamped reference_pose 字段
- [!] LocApplyReloc.srv force_apply 改为 is_success
- [!] graph_loc: 增加 reloc_retry_interval 参数，实现重定位失败后间隔再试机制；修复重定位线程中 reloc_status 未重置问题
- [!] 根 CMakeLists.txt 添加 3d_bbs_relocal 及其依赖编译
- [!] start_dds.sh 启动脚本增加 bbs_reloc_ddsnode 启动
- [!] start_ros1.sh 启动脚本增加 bbs_reloc_rosnode 启动
- [+] 新增 conf/drdds/bbs_reloc_params.yaml 配置文件
- [+] 新增 conf/ros1/bbs_reloc_params.yaml 配置文件



### 对外：

- [!] 外部重定位接口正式可用（DDS/ROS 双版本）
- [!] use_reference 只在有历史有效位姿时启用，避免向外部服务传递无效参考位姿
- [!] 重定位失败后增加间隔重试机制，避免高频无效触发
- [+] 新增 bbs_reloc_ddsnode 节点启动配置



## v3.5.2



### 对内：

- [!] VigProcessor 取消首个有效 GNGGA 自动作为 ENU 原点的逻辑；必须先通过 setGnssOrigin 或 setCgcs2000ProjectedOrigin 显式设置原点，否则 insertRtkOriginGngga 不输出绝对定位结果
- [!] 配准误差监测调用位置前移到配准循环内每次配准之后，不再依赖最佳配准筛选（pushMatchingErrorData / matchingErrorPubCallback）
- [!] graph_loc 暴露 setRelocCallback 接口，支持外部节点注入重定位回调；移除核心库构造函数中硬编码的 relocWait 回调
- [!] localization_node（ROS/DDS）添加外部重定位 service client 占位，自动重定位触发后通过回调调用外部 service（TODO：待补充具体 service 调用逻辑）



### 对外：

- [!] RTK 原点不再使用首个 RTK 点自动初始化，需要通过 .o / .projected_origin 缓存文件或 YAML（gnss_origin / cgcs2000_projected_origin）显式配置
- [!] postinst.in 中 polkit 规则配置改为可选增强，未安装 polkit 时不再导致包安装失败



## v3.5.1



### 对内：

- [!] 话题名改为从参数获取（fibo_fusion_pose、fibo_fusion_state、fibocom_rtk_gngga、fibocom_rtk_heading）
- [!] pubState 输出 body 系速度和 IMU 角速度
- [!] 移除 rtk 有效性判断中对 fusion_state 的依赖
- [!] ROS 节点 IMU 延迟检查改为 steadyNow 计时
- [!] 定位丢失/持续丢失/正常运行日志附加实时坐标、航向角、匹配误差/内点率
- [!] 图优化结果日志附加航向角
- [!] IMU 数据量过少诊断日志区分"无数据"与"时间不同步"
- [+] 增加雷达与 IMU 时间同步前置检查（500ms 阈值）
- [+] 增加雷达延迟检查（>500ms warn）
- [+] Subscriber 增加 getBackTime() 接口



### 对外：

- [!] 优化定位日志输出信息，异常日志附加坐标与航向角
- [!] fibo 融合与 rtk 相关话题名改为从参数配置获取
- [+] 增加雷达与 IMU 时间同步异常检测
- [+] 增加 IMU 数据量过少根因诊断（区分未收到/时间不同步）
- [!] 地图预处理 divideIntoChunks 加入 yield 避免单核跑满
- [!] 地图预处理 processChunks 进度锁改为原子变量 + CAS，调度改为 static
- [+] 地图预处理 writeToFile 增加存储空间前置检查
- [+] 地图预处理增加失败中断链路（writeToFile → processChunk → processChunks → preProcess）



## v3.5.0



### 对内：

- [!] 全局及局部配准协方差计算逻辑调整：不再依赖收敛状态
- [!] 内点比例计算方式调整：使用valid_count，增加以单帧点数为分母的比例计算
- [!] 回退用于定位丢失判断的匹配率计算方式
- [!] 修改有效点距离阈值：0.66米 → 0.33米 → 恢复0.66米
- [!] 提高有效点比例阈值到0.7
- [!] 改skip_num为3，降低CPU占用
- [!] 更新IMU配置参数(acc_cov/gyr_cov/bias_cov等)
- [!] 优化undistort去畸变：零拷贝、OpenMP并行、修复首段泄漏、快速Exp路径
- [!] 更新全局配准准入条件，去除全局配准成功时里程计因子不添加的设计
- [!] 添加点云以狗为中心范围切割(box_filter)，去除动态物体
- [!] 添加重置条件：全局因子与当前位置距离超过阈值时触发reset
- [!] 修复systemd服务下localization_ddsnode动态库加载失败问题(postinst.in添加LD_LIBRARY_PATH + INSTALL_RPATH)
- [!] 支持DRDDS_SERVICE_AS_USER选项，使用postinst.in模板生成postinst
- [!] DDS网卡配置增加eno1支持
- [!] 更新参数配置：mode改为0，lidar_type改为速腾雷达
- [+] 发布配准链对齐点云(/regis_aligned_points话题)供外部累积观测
- [+] 支持wgs84经纬高转为cgcs2000投影坐标
- [+] 支持按照cgcs2000投影坐标系计算相对坐标
- [+] 支持CGCS2000投影原点配置持久化(从.projected_origin文件读取/写入)
- [+] 添加ecef坐标发布
- [+] 增加可视化json输出，可视化未添加的因子
- [+] 新增因子图导出配置(factor_graph_export)
- [+] 新增可视化html工具(factor_graph_viz.html)



### 对外：

- [!] 优化定位整体稳定性，降低CPU占用
- [!] 修复systemd服务下动态库加载失败问题
- [!] 支持更多网卡类型(eno1)
- [+] 增加cgcs2000投影坐标系支持，支持rtk使用cgcs2000投影坐标原点
- [+] 增加ecef坐标发布
- [+] 增加配准链对齐点云发布供外部累积观测
- [+] 增加可视化调试工具



## v3.4.0



### 对内：

- [!] 修改静态全局地图的预处理方法与配准方法
- [!] 静态全局地图的预处理增加校验机制
- [!] 定位时使用静态全局地图配准的协方差
- [!] 修复cpu负载较大等情况下偶发的程序崩溃问题
- [!] 修改绑定的核心为6、7(dds)
- [!] 修改点云数据dds话题channel接口



### 对外：

- [!] 增加地图预处理结果的校验机制
- [!] 优化提升了定位的整体稳定性
- [!] 修复一些偶发的程序崩溃问题



## v3.3.5

- [!] 增加部分异常捕获机制



## v3.3.4

- [!] 回退对配准算法做的协方差相关的更新，因其对匹配率计算有改动
- [+] 栅格地图发布增加多张的id接口



## v3.3.3

- [!] 合并3.3.1临时的dds初始化网口绑定和imu话题名修改
- [!] 修改广和通数据有效性判断逻辑
- [!] 修复匹配误差判断失效问题，修改判断阈值



## v3.3.2

- [!] 使用全局配准给出的协方差结果
- [!] 修复广和通适配中的部分bug，修改部分相关参数



## v3.3.1.3

- [!] 程序绑定在四个大核上
- [!] 地图pcd不存在时，不进行预处理流程，避免程序崩溃
- [!] 配合广和通切换为fastdds，修改域id为0
- [!] [hotfix] 修复匹配率过低时定位状态仍然上报正常的问题
- [!] [hotfix] 修改匹配率阈值
- [!] [hotfix] 进程收到中断或杀死信号时，先析构dds
- [!] [hotfix] 调整dds初始化顺序



## v3.3.0

- [!] 重构优化部分代码逻辑
- [+] 融合外部里程计数据
- [+] 融合rtk数据



## v3.2.3

- [!] [dds]增加tf发布
- [!] [ros]适配x30启动脚本等逻辑
- [!] 修复匹配率过低时不会被判断为定位丢失的问题
- [!] 修复无法通过参数文件设置初始定位的问题
- [!] 修复地图预处理过程中被打断后，重启无法重新生成地图的问题
- [!] 修复计算耗时异常升高的问题
- [!] 修改部分日志打印
- [!] 增加身体中心点云发布



## v3.2.2

- [!] 适配dds接口修改
- [!] 修改rviz配置文件
- [!] 修改地图路径



## v3.2.1

- [+] 增加匹配误差数据发布



## v3.2.0

- [+] 增加静态全局栅格地图发布功能



## v3.1.2

- [!] 修复速度估计错误及定位丢失问题



## v3.1.1

- [!] 修改dds版本启动加载动态库的路径
- [!] 增加ros2 rviz配置内容
- [!] 修复定位丢失状态频繁重置的问题
- [!] 修改部分dds话题名
- [!] 修改部分参数
- [+] 增加全局栅格地图dds发布接口



## v3.1.0

- [+] 增加融合rtk功能
- [+] 增加dds接口

