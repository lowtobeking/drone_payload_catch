# 论文推进总进度与 AI 协作验收清单（PROGRESS_PLAN.md）

> **论文题目**：通信受限与未知变质量条件下的双旋翼延迟鲁棒空中载荷交接框架
> **唯一理论基准**：[`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)
> **工程架构铁律**：[`AGENTS.md`](AGENTS.md) ｜ **参数与模块看板**：[`BOARD.md`](BOARD.md)
> **目标投稿定位**：优先冲刺 **Phase 3 期刊达标线**（稳投 AST / CEP / JINT / Mechatronics / 国内顶刊《自动化学报》《机器人》《航空学报》，亦可冲 IEEE RA-L）；Phase 4（$500\text{ g}$ 重载 + INDI）作为选做加分项，不阻塞投稿。

---

## 0. AI 推进强制执行协议（每次新对话必遵）

任何接手本工程的 AI 助手在帮助推进任务时，**必须严格遵守以下 5 条进度契约**：
1. **开工必读**：开始干活前必须先读取本文件 `PROGRESS_PLAN.md` 与 `BOARD.md`，确认当前处于哪个步骤（第一个未勾选的 `[ ]`），禁止脱离当前进度自由发挥。
2. **按验收标准交付**：执行任一步骤时，必须逐条核对并满足该步骤下的 **“AI 职责”** 与 **“硬性验收标准（DoD）”**；**未通过验收命令或缺少对应产出文件时，严禁把该步骤改为 `[x]`**。
3. **完工必回写**：完成任一步骤或子项后，必须立即更新本文件的勾选状态、顶部进度总览表，并同步更新 `BOARD.md` 中的实测真值与下一步动作。
4. **纯算法与测试守卫**：凡涉及 `payload_catch/` 或 `tools/` 改动，完工前必须运行 `bash tools/run_checks.sh --quick` 确认 `FAIL=0`。
5. **实机安全红线**：严禁未经用户当次明确授权擅自 SSH 登录 Jetson、推送部署、修改持久引脚/服务、解锁飞控或输出真实 PWM；实机硬件动作只提供经过验证的脚本与操作清单，由用户在现场授权执行。

---

## 1. 当前总体进度总览（约 75% 已完成）

> **一句话现状**：**Stage 1–4 与 Stage 5 · S6（单机 B 软网接载）+ S7（单机 A 三档质量 RLS、失重前馈、前倾脱离与平飞下洗流标定，共 13 架次实飞、归档与出图）已全部验收收口**；剩余约 **25%** 集中在**双机主消融/外部基线与盲测（S8–S9）$\to$ 实飞出图定稿投稿（S10–S12）**。

| 阶段 | 阶段名称 | 完成度 | 当前状态 | 关键产出 / 剩余阻塞项 |
| :--- | :--- | :---: | :---: | :--- |
| **Stage 1** | 论文定稿、仓库清理与唯一基准配置 | **100%** | ✅ 已完成 | `docs/PAPER_SPEC.md`、`AGENTS.md`、`BOARD.md`、仓库清理 |
| **Stage 2** | 核心纯算法层、44 B 数传桥与 A/B 动作链改造 | **100%** | ✅ 已完成 | `keepout.py`、`coord_cert.py`、`mass_estimator.py`、`telemetry_codec.py`、`telemetry_bridge_node.py`、`a_node.py`、`b_node.py`、`M7_paper_cylinder_net`、52/52 自检通过 |
| **Stage 3** | 论文仿真扫参、5 组期刊矢量图、中英文精修初稿与 S1 SITL 闭环 | **100%** | ✅ 已完成（含 2026-12-04 审稿级大修） | 5 组 300 dpi 矢量图、`paper_sim_tables.md`、5 组同工况 Gazebo 配对物理闭环（`report/gz_paired/` + `fig_gz_matrix_comparison`）、统一 360° 舵机口径与定理 1–4 严谨化修订版 `manuscript_cn.md` / `manuscript_ieee.pdf`（0 Errors）、离线自检 **53/53 PASS** |
| **Stage 4** | **实验室硬件改机与地面台架标定（Phase 1）** | **100%** | ✅ **已完成（S2–S5 全部验收）** | 数传 `6000/6000`（$d_{\max}=3.67\text{ ms}$）+ 舵机 `30/30`（$\bar{\tau}_{\text{servo}}=0.811\pm 0.050\text{ s}$）+ 软网 Ø50 cm 10/10 + 载荷 `97/191/282 g` + 物理 DDS 隔离本机监督与 B 机免电池门禁改造（**53/53 PASS**）并已同步编译至 A/B 机，B 机 uXRCE-DDS（RTT `0.32 ms`）+ EKF2 全绿，正式进入 Stage 5 |
| **Stage 5** | **单机与双机 $100\text{--}300\text{ g}$ 实飞刷数据（Phase 2–3）** | **60%** | 🔄 **进行中（S6、S7 全部完结归档 $\to$ 进入 S8 双机联飞）** | ✅ S6 单机 B 软网接载 6/6 完结；✅ S7 单机 A 全套 13 架次实飞完结归档（`97/191/282 g` `noff 4.85/7.23/12.00 cm → proposed 1.65/0.00/1.43 cm` 降幅 `66%/100%/88%`，悬停 RLS 均值 RMSE `13.11 g`，前倾脱离 `-6.52°/+0.70 m`，`vx=0.60 m/s` 三档平飞拟合落盘 `config/aero_calib_real.json` 与 2 组 300 dpi 矢量图）；⏳ 推进 S8 双机主消融/外部基线与 S9 盲测 |
| **Stage 6** | **实飞数据自动出图、回填初稿与正式投稿** | **0%** | ⏳ 待开始 | 实飞日志解析脚本、Fig. 3–6 实飞图、填完 `manuscript` 占位框、2 分钟演示视频与定稿投稿（S10–S12） |
| **Stage 7** | *(选做冲顶)* $400\text{--}500\text{ g}$ 重载与固件级 INDI（Phase 4） | **0%** | ⚪ 选做不阻塞 | 完成 Stage 6 主刊投稿后再视时间决定是否推进 |

---

## 2. 已完成步骤归档（Stage 1–3）

* [x] **S0-1 论文思路定稿与文档入库**：完成 [`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)（含 6 项硬伤修正与分轴椭球 CBF 推导），配置 [`AGENTS.md`](AGENTS.md) 与 [`BOARD.md`](BOARD.md)，清理 50+ 冗余历史报告与 24 个无用旧脚本。
* [x] **S0-2 纯算法与双机动作链全面升级**：升级 `keepout.py`、`coord_cert.py`、`a_node.py`、`b_node.py`，新增 `mass_estimator.py`、`telemetry_codec.py`、`telemetry_bridge_node.py`、`tools/test_paper_algorithms.py`、`tools/sim_baselines/run_paper_comparison.py`，通过 `bash tools/run_checks.sh --quick` **50/50 PASS**。
* [x] **S0-3 SITL `MODE=paper` 参数透传与仿真图表生成**：更新 `launch/catch_stack_launch.py` 与 `run_m6_sitl.sh`；运行 `tools/sim_baselines/generate_paper_sim_assets.py` 生成 4 组期刊矢量图（`report/paper_figures/fig_sim_*.{png,pdf}`）与汇总表（`report/paper_sim_tables.md`）。
* [x] **S0-4 中英文完整期刊初稿撰写、版面精修与仿真回填**：完成 [`docs/paper_draft/manuscript_cn.md`](docs/paper_draft/manuscript_cn.md)（含 T1–T4 严格数学证明与 21 篇真实参考文献）和 [`docs/paper_draft/manuscript_ieee.tex`](docs/paper_draft/manuscript_ieee.tex)（TeX Live 2026 双遍编译 11 页 PDF：**0 Errors / 0 Warnings / 0 Overfull / 0 Undef**）；新增出版级系统架构矢量总图 `fig_system_architecture.{png,pdf}`（`tools/make_system_arch_figure.py`），将 4 组仿真图拆为独立跨双栏大图（`Fig. 2–5`）并消除图表漂移与孤儿尾页，补强 $100\text{ g}$ 轻载下洗流消偏定量对比与相对撞击速度/满载净空口径。

---

## 3. 待完成步骤与 AI 推进验收要求（按顺序推进）

### Stage 3 收尾（可选，不阻塞硬件标定）

#### [x] S1：排查本机 SITL 起飞门禁并跑通一轮 `MODE=paper` 完整 Gazebo 飞行（已完成）
* **根因与修复（不改 PX4 源码、不弱化真机安全门禁）**：
  1. `tools/preflight_params.py` 增大 UDP `SO_RCVBUF` 并补齐标准 MAVLink 丢失索引 `param_request_read_send` 重传，18570/18571 全量稳定读齐 1015 项参数；
  2. `tools/preflight_check.py` 修复 `probe_params()` 误读 `it['status']`（实为 `it['level']`）的 bug，且 SITL 探测窗设为 5s 防 1 Hz 话题帧不足；
  3. `payload_catch/fcu_params.py` 将 4 项实机 failsafe 严格判据收归 `indoor`/`outdoor` 分支，保留 `4001_gz_x500` SITL 防 time-jump 误触；
  4. `payload_catch/{preflight_health,safety_runtime,safety_supervisor,px4_iface}.py` + `launch/catch_stack_launch.py` 仅针对 SITL 磁力计模式增加 `sitl_ground_mag` 地面航向对齐放行与起飞 `heading_reset_counter` 豁免。
* **硬性验收标准（DoD）核验通过**：
  1. `MODE=paper bash run_m6_sitl.sh 70` 自检 `fail=0`，双机同步起飞→对正→释放→温和下潜→`STACK CAPTURED`（`horiz=0.036 m`、`rel_v=3.085 m/s`、`min_relA=1.601 m`、`caught=True`），双机 PX4 零 `failsafe`；
  2. `bash tools/run_checks.sh --quick` **PASS=52, FAIL=0**。

---

### Stage 4：实验室硬件改机与地面台架标定（Phase 1，当前最高优先级）

> **理论与仿真封顶声明（2026-11-29 审校确认）**：截至当前进度，**论文理论体系（C1–C5 架构、定理 T1–T4 完整数学证明与边界数值校验）、核心纯算法库、两层仿真验证（7 方法蒙特卡洛基准 + PX4-1.16/Gazebo 物理闭环）以及中英文投稿初稿（`manuscript_cn.md` & 11 页零警告 `manuscript_ieee.pdf`）均已 100% 完善封顶**。当前**无需再补充或修改任何理论公式**，全部剩余工作均为**硬件台架标定与分步实飞实验（S3–S12）**。

#### [x] S2：编写地面台架自动化标定脚本（AI 可直接先行完成！）
* **目标**：在装机上电前，准备好一键采集论文“实验一”真实数据并直接绘制 Fig. 3 矢量图的工具脚本。
* **已完成交付**：
  1. `tools/bench_servo_latency.py`：支持 `--mock` / `--input-csv` / `--live-listen --allow-hardware`（默认严格禁止输出真机 PWM），统计 $\ge 30$ 次脱扣延迟均值 $\bar{\tau}_{\text{servo}}$、标准差 $\sigma_{\tau,\text{servo}}$、99% 上界、推荐 `payload_servo.yaml` 参数片段，并生成 300 dpi PNG + PDF 矢量图；
  2. `tools/bench_telemetry_radio.py`：复用 `telemetry_codec.py`（44 B + CRC16 + 串口帧同步提取器 + `BurstRedundancySender` + `IdempotentReceiver`），支持 `--mock` / `udp-loopback` / `serial-{tx,rx,loopback}` / `--input-csv`，自动读取 `chronyc tracking` 偏移、统计单向延迟直方图与 $P_{99}=d_{\max}$、评估 $K=1/3/5$ 事件可靠到达率并核算闭式 `required_release_lead`；
  3. `tools/fit_aero_table.py` + `payload_catch/coord_cert.py`（新增 `AeroCalibrationTable.to_dict/from_dict/from_file/save`）：联合最小二乘执行下洗流均值-方差正交分解，导出可直接被 `AeroCalibrationTable.from_file()` 加载的 JSON/YAML 标定文件并生成双联矢量图；
  4. `tools/test_bench_calibration.py`：补齐全部单测与安全门禁测试。
* **硬性验收标准（DoD）核验通过**：
  1. 三个脚本均以 `--mock` 跑通，产出有效 JSON/YAML 与 300 dpi PNG/PDF 预览图（归档在 `report/bench_mock/`，与后续 S4 实测产物隔离，且已逐图视觉核验零遮挡）；
  2. `bash tools/run_checks.sh --quick` **PASS=51, FAIL=0**。

#### [x] S3：硬件改装与机械净空硬检（已完成定型与配置同步）
* **实机定型与机械验收**：
  1. **A 机释放机构**：沿用实机 Pin 33 360° 连续舵机机械爪（`1700 us`、`timed` 模式，C2 闭式提前量显式吸收实测 $\bar{\tau}_{\text{servo}}=0.8106\pm 0.0504\text{ s}$）；
  2. **B 机接收机构**：顶部支架 + 锥底软网（开口直径 `50 cm` / $r=0.25\text{ m}$、网深 `8 cm`、网底距飞控 `19 cm`、网口上沿距飞控 `27 cm`，`net_lever_arm_ned=[0,0,-0.27] m`），**高处手抛 10/10 不弹飞且稳定回心**；
  3. **变配重短粗载荷**：3 档实称 `97 g / 191 g / 282 g`（对应标称 `100 / 200 / 300 g`）。
* **配置同步与自检**：已将实测参数写入 `config/payload_servo.yaml`（`release_delay_s=0.8106, max_output_s=1.35`，保持 `enabled: false` 门禁）、`config/mocap_b.solo_flight.yaml`、`launch/catch_real_launch.py`、`tools/paper_flight_presets.py` 与 `BOARD.md`，离线自检 **PASS=53, FAIL=0**。

#### [x] S4：双链路物理隔离与地面台架标定数据采集（已完成验收，产出论文实验一全部真值）
* **已完成验收（双机并发隔离、Chrony 对时、数传与舵机标定全部落盘）**：
  - **双机 Wi-Fi 动捕私有隔离 + 并发**：A 机（`192.168.1.7/101`，序列号 `1612425621719`，`planeA`）与 B 机（当前 Wi-Fi DHCP `192.168.1.5`，历史曾为 `.4`/`.3`，Mesh `192.168.1.103`，序列号 `1612425620180`，`planeB`）并发稳定转发至各自飞控；两机持久化 `payload-catch-dds-isolate.service` 屏蔽 UDP `7400:7600`，零跨机 DDS 泄露；
  - **双机 Chrony 对时**：A 机锁定 B 机 `192.168.1.103`，`System time < 0.2 ms`、`RMS offset < 0.35 ms`（$< 1\text{ ms}$）；
  - **44 B 点对点数传 5 分钟真实标定（`report/calib_radio.json`）**：USB Mesh 电台 `300 s @ 20 Hz = 6000 帧` 实测，收包 **`6000/6000`（丢包 `0.00%`，`bad_crc=0`）**，`mean = 0.85 ms`、**`P99 (d_max) = 3.67 ms`**，已产出 `report/paper_figures/fig_real_radio_latency.{png,pdf}`；
  - **360° 舵机机械爪 30 次跨质量真实脱扣标定（`report/calib_servo.json`）**：定高声学零反光点实测（`H = 85.9 cm`，`97 / 191 / 282 g` 各 10 次，`30/30` 有效，SNR `5.0x–24.8x`）：**$\bar{\tau}_{\text{servo}} = 0.811\text{ s}$、$\sigma_{\tau,\text{servo}} = 0.050\text{ s}$、$P_{99} = 0.893\text{ s}$**（分组：`97 g: 0.800±0.056 s`、`191 g: 0.824±0.055 s`、`282 g: 0.808±0.040 s`），跨质量高度一致，闭式提前量核算通过（原生链路 `release_lead ≥ 1.05 s`，注入 $d=0.20\text{ s}$ 时 `≥ 1.25 s`），已产出 `report/calib_servo_raw.csv`、`report/calib_servo.json` 与 300 dpi 矢量图 `report/paper_figures/fig_real_servo_latency.{png,pdf}`。
* **用户实操项**（经用户现场授权运行）：
  1. 地面双机通电核验 Wi-Fi 动捕单播私有隔离（A 仅收 `planeA`、B 仅收 `planeB`）、`chronyc tracking` 偏移 $< 1\text{ ms}$；
  2. 运行 `tools/bench_servo_latency.py` 采 $\ge 30$ 次机械爪真实脱扣延迟；
  3. 运行 `tools/bench_telemetry_radio.py` 采 5 分钟真实 44 B 数传原生延迟与丢包率。
* **AI 职责**：解析实测日志，自动校验闭式提前量 $\text{release\_lead} > d_{\max} + \max(\bar{\tau}_{\text{servo}}, T_{\text{burst}}) + T_{\text{margin}}$，回填 `BOARD.md` 真值表与论文 `[实测数据占位框 1]`。
* **硬性验收标准（DoD）**：`report/calib_servo.json` 与 `report/calib_radio.json` 落盘；数传静置丢包 $< 2\%$；`BOARD.md` 标定表更新完毕。

#### [x] S5：真机双机启动脚本与部署配置对齐（已完成验收，正式进入 Stage 5 实飞）
* **已完成真机与软件对齐**：
  - `telemetry_codec.py` / `telemetry_bridge_node.py` 已补全 A↔B 全双工回传（`MSG_B_STATUS`/`MSG_B_EVENT`）、串口 CRC 滑动寻帧与 ROS 时钟统一；
  - `a_node.py` / `b_node.py` / `catch_stack_launch.py` 已接入 `aero_calib_file` 参数；
  - `launch/catch_real_launch.py` 已接入 `paper_mode:=true` 双链路物理隔离启动（拉起 `telemetry_bridge`、B 机禁用跨机 `relnav_node`、透传全套论文参数），并通过 `tools/test_telemetry_bridge_and_launch.py`、`check_fleet_launch.py`、`check_servo_launch.py` 与 `run_checks.sh --quick`（**52/52 PASS**）；
  - **2026-12-04 真机地面全链路验收通过**：A/B 双机已部署并启用开机自启 `payload-catch-dds-isolate.service`（持久化屏蔽 `wlP1p1s0`/`enx+` UDP `7400:7600`，同 `ROS_DOMAIN_ID=0` 零跨机话题泄露）；最新论文代码已同步并编译至 A/B 机 `~/payload_catch_paper_ws`；双机 `telemetry_bridge` 经 USB Mesh（`192.168.1.101:15002 ↔ 192.168.1.103:15001`）完成全双工实测（A→B `STATE/INTENT/COMMIT/RELEASED/ABORT` `rx=75, bad_crc=0, dup_event=36` 幂等去重；B→A `ready/caught` `rx=21, bad_crc=0, dropped=0`）；双机动捕→PX4 EKF2 视觉融合全 `valid=true`。
* **2026-12-06 真机参数对齐、同步编译与地面体检**：
  - `config/payload_servo.yaml`、`launch/catch_real_launch.py`（`paper_mode` 自动按 C2 闭式下界计算 `release_lead` 并同步 `servo_delay_mean_s=0.8106 / sigma_tau_servo=0.0504`）与 `tools/paper_flight_presets.py` 已完成对齐，离线自检 **53/53 PASS**；
  - 已同步最新包并 `colcon build --packages-select payload_catch --symlink-install` 至 A（`192.168.1.7`）与 B（当前 Wi-Fi `192.168.1.5`，原 `192.168.1.4`）机 `~/payload_catch_paper_ws`，双机机载 `test_real_flight_toolchain.py` & `test_telemetry_bridge_and_launch.py` 全绿 PASS，DDS 零跨机泄露，Chrony 对时 `< 0.5 ms`；
  - **物理 DDS 隔离本机监督与 B 机免电池硬件适配（2026-12-06）**：
    - `preflight_health.py`、`safety_supervisor.py`、`px4_iface.py`、`catch_real_launch.py`、`paper_flight_presets.py`、`live_probe.py`、`preflight_params.py`、`preflight_check.py` 已升级支持物理 DDS 隔离下的单机本机独立 `safety_supervisor` 与 `TakeoffGate`（默认双机/全电池兼容 100% 保留；`paper_mode` 下 A 机独立监督 `d0` 并强制 $\ge 40\%$ 电池，B 机独立监督 `d1` 并按硬件无电流计关闭电池门禁）；全仓离线自检 **PASS=53, FAIL=0**，已同步编译至 A/B 双机 `~/payload_catch_paper_ws` 且双机机载测试全绿；
    - **B 机实机在线验证**：修复 `/dev/ttyACM0` 残留帧导致的 `11.3 ms` timesync 死循环（清缓冲 + 先 Agent 后 Client 拉起，RTT 降至 `0.26–0.33 ms`，53 话题全通、`fmu_a_leaks=0`），`live_probe.py --drone 1 --no-battery --seconds 6` 32/33 全绿（EKF2 `xy_valid/z_valid/v_valid/heading_good_for_control` 全 `true`），唯一剩余项为 PX4 SD 卡历史崩溃日志（`Crash dumps present on SD`）及起飞前遥控器 Kill Switch 复位；
    - **A 机实机在线验证**：`preflight_check.py --role a --live` 电池 `15.21 V / 62%`、`PX4 pre_flight_checks_pass`、`tilt/yaw`、56 话题与 `px4_1_leaks=0` 全绿，移入动捕可见区即可恢复 `planeA` 融合。
* **硬性验收标准（DoD）**：隔离 ROS 启动测试通过，无跨机 Wi-Fi 话题泄露，离线自检 100% PASS，且已填入 S3/S4 实测参数。

---

### Stage 5：分步实飞采集论文核心数据（Phase 2–3 期刊达标线）

#### [x] S6：单机 B 软网接载闭环验证（已完成两组 6 架次实飞对比与论文回填）
* **目标**：在不承担双机碰撞风险的前提下，先验证锥底软网自定心与触网导纳 + $+\hat{m}_p g$ 推力前馈掉高控制（`No-FF` vs `Proposed`）；完整自由落体 $z_{B0}=1.80\text{ m}$ 净空底线（$z_{B,\min}\ge 0.80\text{ m}$）与 `a_dive=1.6 m/s²` 直接并入 S8/S9 双机实飞一并验收（经 2026-12-09 确认，免除冗余单机 `1.20 m` 手抛）。
* **已完成验收（2026-12-07 ~ 2026-12-09）**：
  - B 机已远程清理 SD 卡故障日志并恢复服务，`live_probe.py` **33/33 全绿**；PX4 完成防“颠勺”垂向限幅（`MPC_ACC_DOWN_MAX=2.6`, `MPC_ACC_UP_MAX=3.2`, `MPC_Z_VEL_MAX_UP=1.3`）与遥控器手动接管/起飞调优；
  - **第一组（`0.40 m`, `mode=noff`, 门限 `3.5 m/s²`）** 归档至 `report/s6_real/s6_noff_040m_archive_20261209.tar.gz` & `s6_noff_040m_summary.{csv,json}`：**`97 g`**（掉高 `2.7 cm` / 倾角 `1.88°`）、**`191 g`**（掉高 `4.0 cm` / 倾角 `3.83°`）、**`282 g`**（掉高 `8.1 cm` / 倾角 `6.48°`），3/3 零弹飞；
  - **第二组（`0.40 m`, `mode=proposed`, 门限 `8.0 m/s²`）** 归档至 `report/s6_real/s6_proposed_040m_archive_20261209.tar.gz` & `s6_proposed_040m_summary.{csv,json}`：3/3 悬停零误触、零弹飞，掉高由 `2.7/4.0/8.1 cm` 压降至 **`1.0/3.1/6.1 cm`**（降幅 **`63.0%/22.5%/24.7%`**），`191/282 g` 峰值倾角降至 **`2.92°/5.06°`**（即使 `282 g` 承受 `58.77 m/s²` 冲击）；
  - 已通过 `tools/make_s6_real_figure.py` 生成 300 dpi 矢量图 `report/paper_figures/fig_real_s6_solo_b_catch.{png,pdf}` 并回填至 `manuscript_cn.md`（表 3/表 4/图 8）与 `manuscript_ieee.tex/pdf`（Table V/Table VI/Fig. 8，14 页 0 Errors / 0 Warnings），全仓离线自检 **PASS=54, FAIL=0**。
* **AI 职责（已履行）**：提供 `s6_solo_b`、rosbag 自动切片与 `calibrate_b_hover_thrust.py`，输出各质量触网掉高与倾角对比并完成出图回填。
* **硬性验收标准（DoD，已达标收口）**：`97/191/282 g` 均稳定接住不弹飞（6/6）、`No-FF` vs `Proposed` 对照成立且留存完整 rosbag；$z_{B,\min}\ge 0.80\text{ m}$ 满载净空与 `MPC_THR_HOVER` 实测写入并入 S8 双机联飞前同步核验。

#### [x] S7：单机 A 质量辨识、失重前馈、前倾脱离与下洗流网格标定（已完成全套 13 架次实飞、归档、下洗流拟合与出图验收）
* **目标**：验证 A 机 RLS 在线辨识精度、失重上窜抑制与前倾脱离，并采集真实下洗流标定表。
* **已完成验收（2026-12-10 ~ 2026-12-11）**：
  - 新增并部署 S7 单机 A 完整套件：`payload_catch/s7_solo_a_node.py`、`launch/s7_solo_a_launch.py`、`tools/{run_s7_trial.sh,run_s7_auto_trial.sh,s7_auto_seq.py,extract_s7_bag_to_csv.py,compute_aero_drop_offset.py,make_s7_real_figure.py,test_s7_solo_a.py}`、`config/fastrtps_udp_only.xml`；全仓离线自检 **PASS=55, FAIL=0**；
  - 攻克 7 项实机底层坑并已全部同步编译至 A 机（`192.168.1.7`）：① `passive:eno1` 旁路全量读参；② 单机 `safety_supervisor` 降落 `KeyError: 1`；③ 30 Hz `/fmu/out/battery_status` 功率推力映射（实测空载 `P_0 = 281.5 ± 2.0 W`，等效空重 `m0_kg = 2.55`）；④ root `payload_servo` FastRTPS UDPv4 通信与 `1.5 s` 延迟启动；⑤ `attempt_record` 迁至 `/dev/shm` 消除 ext4 `fsync` 101 ms 卡顿；⑥ 解耦 `action_duration_s = 1.20 s`（`max_output_s = 1.50 s`，保持 `release_delay_s = 0.8106 s`）；⑦ `weight_loss_ff_s = 1.00 s` 覆盖物理脱扣瞬间，前倾脱离 `0.70 m/s × 1.0 s + 0.70 m/s` 爬升；
  - **全套 13 架次自动化实飞归档**（原始 rosbag 压缩包 `report/s7_real/s7_97g_real_archive_20261211.tar.gz` + `s7_191_282_cruise_real_archive_20261211.tar.gz`、完整摘要 `s7_full_summary_20261211.json`、`manual_drop_coords.csv`、`aero_drop_samples.csv`）：
    - **三档失重上窜抑制（`noff` vs `proposed` 1.0 s 临界窗）**：**`97 g`** `4.85 ± 0.23 cm → 1.65 cm`（**-66.0%**）、**`191 g`** `7.23 cm → 0.00 cm`（**-100%**）、**`282 g`** `12.00 cm → 1.43 cm`（**-88.1%**，无前馈已突破 10 cm 门槛，前馈后三档全部压至 `< 1.7 cm`）；
    - **RLS 稳态精度（10 架次悬停均值）**：总体稳态 RMSE **`13.11 g`**（`97 g: 12.75 g`、`191 g: 12.12 g`、`282 g: 15.16 g`，脱扣实测峰值精度如 `191 g → 188.6 g`、`282 g → 283.9 g`，满足 `< 20 g`）；
    - **前倾拉升脱离（`97 g`, `185740`）**：脱扣瞬间前倾低头 **`-6.52°`**（`forward_escape_ok = True`，零抬头急刹）、爬升 **`+0.70 m`**、前飞 `+0.35 m`；
    - **下洗流均值-方差正交分解实测标定（`N = 10` 组干净样本：悬停 7 组 + `vx = 0.60 m/s` 三档平飞 3 组）**：已通过 `tools/fit_aero_table.py` 拟合落盘 **`config/aero_calib_real.json`** 与 **`config/aero_calibration.yaml`**（回读校验 100% 通过），拟合结果：`97 g`（$c_\mu=-0.324\text{ s}, \sigma_{\text{aero}}=0.73\text{ cm}, R^2=0.989$）、`191 g`（$c_\mu=-0.317\text{ s}, \sigma_{\text{aero}}=1.11\text{ cm}, R^2=0.981$）、`282 g`（$c_\mu=-0.211\text{ s}, \sigma_{\text{aero}}=2.18\text{ cm}, R^2=0.841$），静态偏置 `b_0 = (-1.33, +0.40) cm`（注：平飞 `--no-escape` 实测进一步印证了脱扣刹车抬头吹风 + 触地滑移对轻载漂移的放大效应）；
    - **300 dpi 期刊矢量图产出与论文回填**：`report/paper_figures/fig_real_s7_solo_a_rls_ff.{png,pdf}` 与 `report/paper_figures/fig_real_aero_calibration.{png,pdf}` 均经视觉自检零遮挡，且全部 S7 数据与图表已回填至 `manuscript_cn.md`（摘要、表 3/表 5、图 9–10、结论）与 `manuscript_ieee.tex/pdf`（Abstract、Table V/VII、Fig. 9–10、Conclusion，双遍编译 **16 页，0 Errors / 0 Warnings**）。
* **AI 职责（已履行）**：完成 13 架次日志解析、Y-Up/VRPN 坐标核验、RLS/超调/脱离统计、下洗流表拟合落盘与期刊级出图。
* **硬性验收标准（DoD，全部达标）**：RLS 收敛曲线图与下洗流标定表 JSON（`config/aero_calib_real.json`）均已落盘；`proposed` 三档脱扣高度超调 `0.00–1.65 cm`（远 `< 0.10 m`）且前倾脱离无抬头急刹；`bash tools/run_checks.sh --quick` **PASS=55, FAIL=0**。

#### [ ] S8：双机 $100\text{--}200\text{ g}$ 主消融与 3 组外部基线实飞对照（论文核心胜负手）
* **目标**：在真实数传原生延迟 + FIFO 注入 $d = 0.20\text{ s}$ 下，实飞对比 `Full_Proposed` vs `Abl_StateOnly` vs `Abl_NoAeroDebias` vs `Ext1_PureBallisticMPC` vs `Ext2_UndelayedSphericalCBF` vs `Ext3_FixedPID`，并录 1 组断数传/卡钩触发 `ABORT` 熔断演示。
* **AI 职责**：提供一键切换各对照模式的启动参数预设与自动统计脚本（从动捕离线真值计算真实捕获率、Wilson 95% CI、脱靶 RMSE、最小机间距离 $\min\|\mathbf{r}\|$ 与 CBF 违约率）。
* **硬性验收标准（DoD）**：各核心对照组完成实飞（每组 $\ge 5\text{--}10$ 架次）+ 1 组完整 `ABORT` 保护视频与 rosbag；实飞数据体现 `Full_Proposed` 在高延迟下对基线的显著优势且零碰撞。

#### [ ] S9：同外观 $100 / 200 / 300\text{ g}$ 盲测与丢包/偏心鲁棒性统计（Phase 3 投稿达标线）
* **目标**：不改控制器参数，随机盲挂同外观 $100 / 200 / 300\text{ g}$ 短粗圆柱连续完成 $15\text{--}25$ 次全自主双机空中交接，辅以 $10\text{--}18\text{ cm}$ 偏心落点测试与 $15\%\text{--}20\%$ 人为数传丢包压力测试。
* **AI 职责**：统计分组盲测成功率、网篮 2D 落点散点与 95% Rice 理论置信圆覆盖率验证。
* **硬性验收标准（DoD）**：连续盲测统计表与 2D 散点数据完整落盘，验证端到端成功率符合理论保证且 $20\%$ 丢包下 $K=5$ 突发冗余可靠触发。

---

### Stage 6：实飞出图、回填论文与正式投稿

#### [ ] S10：编写实飞统一出图脚本并生成全套期刊级实飞矢量图
* **AI 职责**：编写 `tools/make_real_paper_figures.py`，直接从实飞动捕真值与 rosbag 导出统一期刊配色（白底 300 dpi PNG + PDF 矢量）的实飞版 Fig. 3（标定直方图与尾流场）、Fig. 4（主消融与外部基线时域对比）、Fig. 5（RLS 收敛 + 失重超调 + 触网掉高）与 Fig. 6（落点 2D 散点 + 95% Rice 圆），并逐图视觉自检零缺字、零遮挡。
* **硬性验收标准（DoD）**：全部实飞矢量图落盘 `report/paper_figures/fig_real_*.{png,pdf}` 且经视觉核验合格。

#### [ ] S11：回填全部实飞数据与图表到中英文初稿并完成定稿润色
* **AI 职责**：
  1. 将 S4/S6/S7/S8/S9 的全部真实数值与 S10 矢量图回填至 [`docs/paper_draft/manuscript_cn.md`](docs/paper_draft/manuscript_cn.md) 与 [`docs/paper_draft/manuscript_ieee.tex`](docs/paper_draft/manuscript_ieee.tex)，清零所有 `[待填]` / `[TBD]` 占位符；
  2. 核对全文公式编号、图表编号、参考文献引用、术语与符号 100% 一致；
  3. 针对最终选定目标期刊（如 AST / CEP / JINT / RA-L 或《自动化学报》/《机器人》）完成语言润色与排版微调。
* **硬性验收标准（DoD）**：文稿内零 `[待填]` / `[TBD]`；LaTeX 环境与引用零报错；中英文数据完全一致。

#### [ ] S12：演示视频剪辑与投稿提交
* **用户 + AI 配合**：剪辑 2 分钟高质量实飞演示视频（含连拍封面图、标称/盲测交接、高延迟对比与断链 `ABORT` 演示），打包稿件、矢量图、Cover Letter 与 Highlights 正式提交目标期刊。
* **硬性验收标准（DoD）**：稿件与补充视频通过期刊系统格式检查并成功提交。

---

### Stage 7（选做冲顶扩展 · 不阻塞主刊投稿）

#### [ ] S13（选做）：Phase 4 重载 $400\text{--}500\text{ g}$ 盲测 + 双向 DShot / 固件级 INDI 增强
* **触发条件**：仅在 Stage 6 主刊数据已稳妥锁定或明确冲刺 IEEE T-ASE / TCST 重载长文时启动；禁止提前启动拖慢主刊进度。
