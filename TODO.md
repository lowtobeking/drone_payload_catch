# 项目进度速览（TODO.md）

> 详细验收清单见 [`PROGRESS_PLAN.md`](PROGRESS_PLAN.md)，硬件标定真值与模块状态见 [`BOARD.md`](BOARD.md)，唯一理论真值源见 [`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)。

## 当前进展
- **总进度约 72%**（Stage 1–3 完成 100% 且已完成一轮顶刊审稿级理论/仿真/手稿大修，Stage 4 完成 ~60%）。
- **审稿级大修与同工况 Gazebo 配对闭环已完成（2026-12-04）**：
  - 纯算法与协议层：`keepout.py` 升级最大有效状态年龄 $\tau_{\text{age}}^{\max}=d_{\max}+(k_{\max}+1)T_s$ 与超龄零速悬停退避；`telemetry_codec.py` 补齐 `required_released_timeout_offset`（含 $T_{\text{burst}}$）与截止时间送达概率；`b_node.py` 接入 `tx_period_s=0.05` 并修复平飞对正阶段加速度界与 `v_b_bound` 防下压死锁；全仓离线自检 **53/53 PASS**；
  - 仿真口径与图表：`run_paper_comparison.py` / `generate_paper_sim_assets.py` 清除 `Abl_AbsSigma` 假想 RMSE、拆分放行/接获/总完成率，并按截止时间预算重出图 5（$K=5$ 在 0–30% 丢包实测 $\ge 99.6\%$）；
  - 同工况 Gazebo 物理闭环配对（`tools/sim_baselines/run_gz_paired_validation.py`，原始日志归档 `report/gz_paired/`）：统一 `MODE=paper` ($d=0.20\text{ s}$) 跑完 5 组方法，`Full_Proposed` 盲接捕获（`11.2 cm`，$\min\|\mathbf{r}\|=1.587\text{ m}$，$z_{B,\min}=1.440\text{ m}$，零 failsafe），`Ext2_UndelayedSphericalCBF` 放行脱靶（`Missed`），`Abl_AbsSigma` 安全拒投（`Refused T=0`），已重绘 `fig_gz_matrix_comparison.{png,pdf}`；
  - 中英文手稿与总纲同步定稿：统一 **360° 连续舵机（`timed` 模式）** 口径，修正定理 1（保守包络、逐点/平均风险分离、限定入网口概率）、定理 2–4（$\tau_{\text{age}}^{\max}$、速度层前向不变性界定、截止时间一致端到端下界）、500 g 降级为模型压力工况、回填实测网口与 6000 帧数传数据、修正文献 [6] 页码并补齐相关工作，`manuscript_ieee.pdf` 双遍编译 0 Errors。
- **无人机 B 单机实飞验证通过**：MAVLink 软重启恢复 uXRCE-DDS 后，完成 `0.60 m` 爬升→悬停（高度误差 `1.0 cm`）→`+0.30 m` 平移→返回→自动降落上锁（落点偏差 `7.6 cm`，零 `failsafe`，日志归档于 B 机 `b_hover_test_1796370008.json`）。
- **S4 双机通信隔离、Chrony 对时与 44 B 数传真实标定已完成**：
  - A（`192.168.1.7/101`，`planeA`）与 B（`192.168.1.4/103`，`planeB`）并发动捕转发正常；双机 `payload-catch-dds-isolate.service` 已开机自启持久化屏蔽 `wlP1p1s0`/`enx+` UDP `7400:7600`，实现零跨机 DDS 泄露；
  - B→A 局域网 `chrony` 对时 `System time = 0.018 ms / RMS = 0.059 ms`（`< 1 ms`）；A 机已补齐 `ch341.ko` + 去 `brltty` + `pyserial 3.5`；
  - 经双机 USB Mesh 电台完成 `300 s @ 20 Hz` 真实对测：`6000/6000` 零丢包、零 CRC 错误、`mean = 0.85 ms`、`P99 (d_max) = 3.67 ms`，已产出 `report/calib_radio.json` 与 `fig_real_radio_latency.{png,pdf}`；
  - B 机锥底软网高处手抛 10/10 验收通过（`net_lever_arm_ned = [0, 0, -0.27] m`，网口直径 `50 cm`）；
  - **S5 真机地面联调打通**：双机 `telemetry_bridge` 经 USB Mesh 完成全双工实测（零 `bad_crc`、幂等去重正常）；双机动捕→PX4 EKF2 视觉融合全 `valid=true`。

## 待办
1. **Stage 4 · S3/S4 收口**：沿用 A 机现有 Pin 33 360° 连续舵机（`1700 us`、`timed` 模式），通过动捕台架采 $\ge 30$ 次脱扣延迟落盘 `report/calib_servo.json`；备齐同外观 `100/200/300 g` 圆柱载荷。
2. **Stage 4 · S5 → Stage 5（S6–S9 实飞）**：将 `calib_radio.json`、`calib_servo.json` 与网口杆臂写入真机配置，依次完成单机 B 软网接载（S6）、单机 A 辨识/脱离/下洗流标定（S7）、双机主消融与外部基线对照（S8）、`100/200/300 g` 盲测与 `ABORT` 演示（S9）。
3. **Stage 6（S10–S12 定稿投稿）**：实飞出图回填全部 `[TBD]` / `[待填]` 占位框、填写作者/单位/基金、剪辑 2 分钟演示视频并投稿。

## 遗留问题
- **实飞数据占位**：`manuscript_ieee.tex`（表 V 剩余 3 处实飞 `[TBD]`）与 `manuscript_cn.md`（实测占位框）待 S4 360° 舵机标定及 S6–S9 实飞完成后统一回填；同步至 A/B 机时需将本次 `keepout.py` / `telemetry_codec.py` / `b_node.py` 修复一并更新到机载工作空间。
- **B 机电池话题核验**：地面联调时 `/px4_1/fmu/out/battery_status` 无输出（疑为当前非动力电池供电），实飞接上动力电池前需确认电量上报 $\ge 40\%$。
