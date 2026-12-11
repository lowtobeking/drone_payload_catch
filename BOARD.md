# 项目施工进度看板（BOARD.md）

> **权威论文总纲**：[`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)（一切算法公式、通信协议、硬件约束与实验基线的唯一真值源）
> **硬性开发铁律**：[`AGENTS.md`](AGENTS.md)
> **使用规则**：每次新对话开工前先读本文件确认当前阶段；每次完成里程碑、改完代码或测出新硬件参数后，必须同步更新本文件。

---

## 1. 当前总进度

* **当前阶段**：**Stage 5 · S6 & S7 全部完结归档 $\to$ 正式进入 S8 双机主消融与外部基线联飞！**
* **核心发表目标（务实期刊优先）**：先完成 **Phase 3 达标线**（$100\text{--}300\text{ g}$ 同外观圆柱实飞 + 现有 PX4 内环 + 锥底软网自定心 + 44 B 数传原生延迟 + C1–C5 全消融与 3 组外部基线），即可正式投稿 AST / CEP / JINT / Mechatronics / 国内顶刊（或 RA-L）；Phase 4（$500\text{ g}$ + 双向 DShot INDI）作为后续选做冲顶项，不阻塞主刊投稿。

---

## 2. 硬件与物理标定真值表（实测后持续填入）

| 标定项 | 论文目标 / 推荐范围 | 当前实测值 | 状态 |
| :--- | :--- | :--- | :---: |
| **A 机释放机构（360° 连续舵机机械爪，按实机硬件）** | 实机沿用 Pin 33 360° 连续舵机（`1700 us`、`timed` 模式），C2 闭式提前量显式吸收实测 $\bar{\tau}_{\text{servo}}$ | **实测达标（定高声学 `H=85.9 cm`，`30/30` 有效）**：总均值 $\bar{\tau}_{\text{servo}}=0.811\text{ s}$、标准差 $\sigma_{\tau,\text{servo}}=0.050\text{ s}$、中位数 `0.814 s`、$P_{99}=0.893\text{ s}$（分组：`97 g: 0.800±0.056 s`、`191 g: 0.824±0.055 s`、`282 g: 0.808±0.040 s`，跨质量高度不变）；已产出 `report/calib_servo.json` & `fig_real_servo_latency.{png,pdf}` | ✅ |
| **B 机接收机构（顶部支架 + 锥底软网）** | 开口 $30\text{--}50\text{ cm}$，下垂 $10\text{--}18\text{ cm}$，满载距桨 $\ge 5\text{ cm}$ | 实测：网口直径 `50 cm`（$r=0.25\text{ m}$）、网深 `8 cm`、网底距飞控 `19 cm`（网口上沿距飞控 `27 cm`，净空充裕）；**高处手抛 10/10 验收通过** | ✅ |
| **变配重短粗载荷（尺寸近似一致）** | 近似圆柱/块状（直径 $\approx 6\text{ cm}$，高 $6\text{--}8\text{ cm}$），$100/200/300\text{ g}$（可选 $400/500\text{ g}$） | 实称 `97 g` / `191 g` / `282 g`（对应标称 `100 / 200 / 300 g` 三档） | ✅ |
| **B 机网口杆臂 $\mathbf{r}_{\text{net}}$** | 动捕刚体原点 $\to$ 网口中心精确三维偏置 | 实测回填：动捕≈飞控 `[0, 0, 0]`；网口中心 `net_lever_arm_ned = [0, 0, -0.27] m`（正上方，网底 `-0.19 m`） | ✅ |
| **Wi-Fi 动捕单播隔离 + Chrony 对时** | 仅私有自定位，帧率抖动 $<2\text{ Hz}$，$|\Delta t_{\text{clk}}| < 1\text{ ms}$ | 双机已通：A（`192.168.1.7/101`，`planeA`）与 B（当前 Wi-Fi DHCP `192.168.1.5`，Mesh `192.168.1.103`，`planeB`）并发稳定；A/B 双机 `payload-catch-dds-isolate.service` 已 `enabled+active` 持久化屏蔽 `wlP1p1s0`/`enx+` UDP `7400:7600`；B→A 局域网 `chrony` 对时 `System time=0.018 ms / RMS=0.059 ms`（$<1\text{ ms}$） | ✅ |
| **44 B 点对点数传原生延迟 $d_{\max}$** | $115200\text{ bps}$，$15\text{--}20\text{ Hz}$，静置丢包 $<2\%$ | **实测达标（USB Mesh 电台 `192.168.1.101→103`，300 s @ 20 Hz）**：`6000/6000` 帧（丢包 `0.00%`，`bad_crc=0`），`mean=0.85 ms`、`median=0.49 ms`、`P95=2.35 ms`、`P99 (d_max)=3.67 ms`、`max=10.24 ms`，闭式提前量核算通过（`report/calib_radio.json` & `fig_real_radio_latency.{png,pdf}`） | ✅ |
| **下洗流均值 $\boldsymbol{\mu}_{\text{aero}}$ 与方差 $\sigma_{\text{aero}}$** | $100/200/300\text{ g} \times v_A$ 动捕实测标定表 | **实测拟合完成（`N=10`：悬停 7 + 平飞 `0.60 m/s` 3，`config/aero_calib_real.json` & `config/aero_calibration.yaml`）**：`97 g`: $c_\mu=-0.324\text{ s}, \sigma=0.73\text{ cm}$ ($R^2=0.989$)；`191 g`: $c_\mu=-0.317\text{ s}, \sigma=1.11\text{ cm}$ ($R^2=0.981$)；`282 g`: $c_\mu=-0.211\text{ s}, \sigma=2.18\text{ cm}$ ($R^2=0.841$)；`b_0=(-1.33,+0.40) cm`；矢量图 `fig_real_aero_calibration.{png,pdf}` 已核验 | ✅ |

---

## 3. 代码增量改造状态（对应 `docs/PAPER_SPEC.md` 第 6 节）

* [x] `payload_catch/keepout.py`：已升级为**最大有效状态年龄 $\tau_{\text{age}}^{\max}=d_{\max}+(k_{\max}+1)T_s$ + 速度前向预测 + 分轴各向异性椭球延迟鲁棒 CBF + 超龄悬停退避**（$\mathbf{P}=\operatorname{diag}(1/a^2,1/a^2,1/c^2)$、二阶界 $\rho_E$、$\Delta_h=2\rho_E+\rho_E^2$、分轴 $\Delta_{\dot{h}}$、室内 6 平面围栏）及单元测试。
* [x] `payload_catch/coord_cert.py`：已接入下洗流均值-方差正交分解表 `AeroCalibrationTable`、两层物理 $\sigma_m(\hat{m}_p, v_A)$ 与 `use_abs_sigma` 消融开关。
* [x] `payload_catch/mass_estimator.py`（新增）：已实现带遗忘因子 RLS 在线质量辨识、自适应垂向间距 $\Delta z(\hat{m}_p)$、双向推力前馈与变导纳参数映射。
* [x] `payload_catch/telemetry_codec.py` & `payload_catch/telemetry_bridge_node.py`（新增并在 `setup.py` 注册）：已实现 44 B 定长二进制协议（`struct` + CRC16）、A↔B 全双工桥接（含 `MSG_B_STATUS` / `MSG_B_EVENT` 回传 `/drone_b/ready`、`/formation/*`、`/payload/caught`）、事件帧 `K=5` 连发冗余、`seq_id` 幂等去重、CRC 滑动寻帧（伪帧头 `0xAA55` 不丢真帧）、ROS 时钟对齐及软件 FIFO 延迟/丢包注入器。
* [x] `payload_catch/a_node.py`：已接入 RLS 在线质量估计 $\hat{m}_p$、下洗流均值消偏意图广播（支持 `aero_calib_file` 加载实测标定表）、两层物理证书闸、释放前 $0.2\text{ s}$ 平飞窗口、脱扣 $-\hat{m}_p g$ 失重前馈、前倾加速拉升脱离及自适应高度 $z_{A0}(\hat{m}_p)$。
* [x] `payload_catch/b_node.py` + `config/catch_scenarios.yaml`：已接入 `ellipsoid_cbf`（含 `tx_period_s=0.05` 状态年龄界、平飞对正加速度界与动态 `v_b_bound` 防下压死锁）+ 6 平面室内围栏、无动捕载荷纯弹道+均值消偏拦截（`blind_ballistic_intercept` + `aero_calib_file`）、`RELEASED` 超时熔断、先验质量整定温和下潜与触网导纳前馈，并新增 `M7_paper_cylinder_net` 场景。
* [x] `launch/catch_real_launch.py` & `tools/test_telemetry_bridge_and_launch.py`（S5 软件侧提前对齐）：已接入 `paper_mode:=true` 双链路物理隔离启动（自动拉起 `telemetry_bridge`、B 机禁用跨机 `relnav_node`、透传 `ellipsoid_cbf` / `blind_ballistic_intercept` / `a_dive=1.6` / `aero_calib_file`），同时 100% 兼容既有 `check_fleet_launch.py` 与 `check_servo_launch.py` 安全门禁；全仓离线自检 **53/53 PASS**。
* [x] `tools/sim_baselines/run_paper_comparison.py` & `generate_paper_sim_assets.py` & `run_gz_paired_validation.py` & `tools/test_paper_algorithms.py`（新增/升级）：已修正 `Abs-Sigma` 假想 RMSE 与截止时间送达口径并重出 4 组矢量图与汇总表；新增 5 组同工况配对 PX4-1.16 + Gazebo 物理闭环验证（原始日志与汇总归档于 `report/gz_paired/`，已重绘 `fig_gz_matrix_comparison.{png,pdf}` 并回填表 IV）。
* [x] `launch/catch_stack_launch.py` & `run_m6_sitl.sh`（**S1 已完成验收**）：已接入 `MODE=paper` 论文全特性预设并修复 SITL 地面磁力计 `heading_good_for_control`、18570/18571 参数丢包重传与 `preflight_check.py` 解析 bug；`MODE=paper bash run_m6_sitl.sh 70` 完整跑通 `STACK CAPTURED`（`horiz=0.036 m`，`rel_v=3.085 m/s`，`min_relA=1.601 m`，零 `failsafe`），全仓离线自检 **52/52 PASS**。
* [x] `docs/paper_draft/manuscript_cn.md` & `docs/paper_draft/manuscript_ieee.tex/pdf`（已完成审稿级理论与口径大修并重编 PDF）：已统一 360° 连续舵机（`timed` 模式）硬件口径，修复定理 1（保守包络、两类风险分离、入网口概率界定）、C2（`t_timeout` 补齐 $T_{\text{burst}}$ 与重发保原时间戳）、定理 2–4（$\tau_{\text{age}}^{\max}$ 状态年龄界、超龄悬停退避、前向不变性限定于速度层模型、截止时间一致的端到端下界）、表 III（清除 `Abs-Sigma` 假想 RMSE 并拆分放行/接获率）、图 5（截止时间前 $\ge 99.6\%$ 实测交付）、500 g 降级为模型压力工况、回填实测网口与 6000 帧数传数据，并修正文献 [6] 页码及补齐相关工作。
* [x] `tools/bench_servo_latency.py` & `tools/bench_telemetry_radio.py` & `tools/fit_aero_table.py` & `tools/test_bench_calibration.py`（新增，S2 完成）：已就绪论文实验一地面台架自动化标定与 Fig. 3 矢量出图工具链，同时在 `coord_cert.AeroCalibrationTable` 补齐 JSON/YAML `from_file`/`save` 序列化接口；三脚本 `--mock` 预览产出归档于 `report/bench_mock/`，全仓离线自检 **51/51 PASS**。
* [x] `tools/paper_flight_presets.py` & `tools/run_paper_flight.sh` & `tools/analyze_solo_flight.py` & `tools/analyze_dual_experiments.py` & `tools/make_real_paper_figures.py` & `tools/test_real_flight_toolchain.py`（新增，Stage 5/6 实飞工具链）：已封装 S6–S9 一键实验预设（含单机 B/A、6 组消融/外部基线、盲测/丢包与 `ABORT`、`--dry-run` 默认防误触）、S6/S7 单机日志解析、S8/S9 双机统计（Wilson 95% CI / Rice 95% 覆盖率）与 S10 Fig. 3–6 期刊矢量出图框架（`--mock` 预览归档 `report/real_mock/`）；全仓离线自检 **53/53 PASS**，并已同步部署至 A/B 双机 `~/payload_catch_paper_ws/src/payload_catch/tools/` 且双机本地实测通过。
* [x] `config/payload_servo.yaml` & `config/mocap_{a,b}.solo_flight.yaml` & `launch/catch_real_launch.py` & `tools/paper_flight_presets.py`：已回填实测 360° 舵机 `release_delay_s=0.8106 s`、`sigma_tau_servo=0.0504 s`、`max_output_s=1.35 s`、C2 闭式 `release_lead` 与网口杆臂 `[0,0,-0.27] m`，并已同步编译至 A/B 双机 `~/payload_catch_paper_ws`（机载自检全绿，`enabled: false` 门禁保留）。
* [x] `payload_catch/s6_solo_b_node.py` & `payload_catch/px4_iface.py` & `launch/s6_solo_b_launch.py` & `tools/run_s6_trial.sh` & `tools/extract_s6_bag_to_csv.py` & `tools/calibrate_b_hover_thrust.py` & `tools/make_s6_real_figure.py` & `tools/test_s6_solo_b.py` & `tools/preflight_params.py`（2026-12-09 S6 低空 `0.40 m` `noff` 门限 `3.5` + `proposed` 门限 `8.0` 两组 6 架次实飞对比全通过、导出归档并已出图回填论文）：已将 `contact_imu_thresh` 调至 `8.0 m/s²` 并同步编译至 B 机；完成 `0.40 m` `noff`（掉高 `2.7/4.0/8.1 cm`）与 `proposed`（掉高 `1.0/3.1/6.1 cm`，降幅 `63.0%/22.5%/24.7%`；`191/282 g` 峰值倾角 `2.92°/5.06°`）两组共计 6/6 零弹飞零误触实飞，完整 rosbag 已拉回本机 `report/s6_real/s6_{noff,proposed}_040m_archive_20261209.tar.gz`，对比矢量图 `report/paper_figures/fig_real_s6_solo_b_catch.{png,pdf}` 及数据表已回填中英文初稿并重编 `manuscript_ieee.pdf`（14 页，0 Errors / 0 Warnings）；离线自检 **54/54 PASS**。
* [x] `payload_catch/{s7_solo_a_node,px4_iface,safety_supervisor,payload_servo,payload_servo_node,servo_pwm}.py` & `config/{payload_servo.yaml,fastrtps_udp_only.xml,aero_calib_real.json,aero_calibration.yaml}` & `launch/s7_solo_a_launch.py` & `tools/{run_s7_trial.sh,run_s7_auto_trial.sh,s7_auto_seq.py,extract_s7_bag_to_csv.py,compute_aero_drop_offset.py,fit_aero_table.py,make_s7_real_figure.py,preflight_params.py,test_s7_solo_a.py}`（2026-12-10 ~ 2026-12-11 **S7 单机 A 全套 13 架次实飞圆满验收收口**）：实飞三档质量原位对照达成 **`97 g: 4.85±0.23 → 1.65 cm (-66.0%)`**、**`191 g: 7.23 → 0.00 cm (-100%)`**、**`282 g: 12.00 → 1.43 cm (-88.1%)`**；10 架次悬停 RLS 稳态 RMSE 均值 **`13.11 g`**；前倾脱离 **`-6.52° / +0.70 m`**（`forward_escape_ok=True`）；`N=10`（悬停 7 + `vx=0.60 m/s` 平飞 3）拟合落盘 `config/aero_calib_real.json` 与 `config/aero_calibration.yaml`；双压缩包（`s7_97g_real_archive_20261211.tar.gz` + `s7_191_282_cruise_real_archive_20261211.tar.gz`）、全量汇总 `s7_full_summary_20261211.json` 与双联/三联 300 dpi 矢量图 `fig_real_s7_solo_a_rls_ff.{png,pdf}` & `fig_real_aero_calibration.{png,pdf}` 已落盘并通过视觉核验，且已完整回填至 `manuscript_cn.md` 与 `manuscript_ieee.tex/pdf`（16 页，0 Errors / 0 Warnings）；全仓离线自检 **55/55 PASS**。
* [ ] *(Phase 4 可选)* `indi_attitude_ctrl`：双向 DShot + 1 kHz INDI 姿态内环（专攻 $500\text{ g}$ 极端偏心）。

---

## 4. 近期下一步（Next Actions）

1. **Stage 5 · S8（当前最高优先级，双机主消融与 3 组外部基线联飞）**：
   - 双机联飞前准备：① 将最新代码与 `config/aero_calib_real.json` 同步编译至 A（`192.168.1.7`）与 B（`192.168.1.5`）机 `~/payload_catch_paper_ws`（注意 A 机收尾电量 `64.0% / 15.26 V`，开飞前双机检查满电）；② B 机在 $1.80\text{ m}$ 悬停写入实测 `MPC_THR_HOVER` 并单次验证 `a_dive=1.6 m/s²`；③ 地面复检双机 USB Mesh `telemetry_bridge`（44 B 全双工）+ Chrony 对时 `< 1 ms` + Wi-Fi 动捕私有隔离零跨机泄露。
   - 依序推进 S8 实飞对比（原生延迟 + FIFO 注入 `d = 0.20 s`）：`Full_Proposed` vs `Abl_StateOnly` vs `Abl_NoAeroDebias` vs `Ext1_PureBallisticMPC` vs `Ext2_UndelayedSphericalCBF` vs `Ext3_FixedPID`，并录 1 组断链 `ABORT` 熔断演示。
   - **动捕坐标备忘**：动捕推送给飞控的 VRPN 流（`/payload/mocap/a/raw_sample`）为 Z-Up，而动捕软件 GUI 界面默认显示 Y-Up（第 2 个数为高度，第 3 个数为 `-y_vrpn`），人工抄 GUI 坐标换算 NED 沿用 `x_ned=-Z_gui/1000, y_ned=+X_gui/1000, z_ned=-Y_gui/1000`。
2. **Stage 5 · S9 & Stage 6 · S10–S12**：完成 $97/191/282\text{ g}$ 同外观盲测与丢包/偏心鲁棒性统计，随后由 `make_real_paper_figures.py` 统一出图并将 S7/S8/S9 实测数据全量回填至 `manuscript_cn.md` 与 `manuscript_ieee.tex/pdf` 定稿投稿。
