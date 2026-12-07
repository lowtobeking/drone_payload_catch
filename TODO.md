# 项目进度速览（TODO.md）

> 详细验收清单见 [`PROGRESS_PLAN.md`](PROGRESS_PLAN.md)，硬件标定真值与模块状态见 [`BOARD.md`](BOARD.md)，唯一理论真值源见 [`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)。

## 当前进展
- **总进度约 78%**（Stage 1–4 全部 100% 完成：**S2–S5 地面基建、台架标定与双机部署体检已全部验收收口**，正式进入 Stage 5 实飞采集）。
- **Stage 4 · S3/S5 实机参数对齐、DDS 隔离监督改造与双机体检完成（2026-12-06）**：
  - 将 S4 30 次跨质量舵机实测真值（$\bar{\tau}_{\text{servo}}=0.8106\pm 0.0504\text{ s}$）与网口杆臂 `[0, 0, -0.27] m` 回填至 `config/payload_servo.yaml`、`launch/catch_real_launch.py`（`paper_mode` 自动按 C2 闭式下界核算 `release_lead`）与 `tools/paper_flight_presets.py`；
  - 升级 `preflight_health.py`、`safety_supervisor.py`、`px4_iface.py`、`catch_real_launch.py` 与 `preflight_check.py`/`live_probe.py`/`preflight_params.py`，支持物理 DDS 隔离下 A/B 本机独立监督与 B 机免电池硬件检查（A 机仍严格要求 $\ge 40\%$ 电量），全仓离线自检 **PASS=53, FAIL=0**，已同步编译至 A/B 双机 `~/payload_catch_paper_ws` 且机载测试全绿；
  - 定位并修复 B 机 `/dev/ttyACM0` 串口缓冲残留帧导致的 `11.3 ms` timesync 死循环（清缓冲 + 先 Agent 后 Client 启动后 RTT 降至 **`0.26–0.33 ms`**，53 话题全通、`fmu_a_leaks=0`），`live_probe.py --drone 1 --no-battery --seconds 6` 实测 **32/33 全绿**（EKF2 `xy_valid/z_valid/v_valid/heading_good_for_control` 全 `true`）；A 机 `PX4 pre_flight_checks_pass=true`、电池 `15.21 V / 62%`、56 话题全通、`px4_1_leaks=0`。

## 待办
1. **Stage 5 · S6（当前最高优先级，单机 B 软网接载）**：清空 B 机 PX4 SD 卡历史 crash dump（`hardfault_log reset`）并复位遥控器 Kill Switch 使 `pre_flight_checks_pass=true`，执行 `s6_b_solo_catch` 采集 `97/191/282 g` 软网接载与掉高 rosbag，用 `tools/analyze_solo_flight.py` 验收 $z_{B,\min}\ge 0.80\text{ m}$。
2. **Stage 5 · S7–S9（单机 A 辨识/尾流标定 $\to$ 双机主消融、外部基线与盲测）**：A 机移入动捕可见区恢复 `planeA` 融合后，依次完成单机 A RLS/脱离/下洗流标定（S7）、双机主消融与 3 组外部基线 + `ABORT` 演示（S8）、`97/191/282 g` 盲测与 20% 丢包测试（S9）。
3. **Stage 6（S10–S12 定稿投稿）**：实飞自动出图回填论文剩余占位框、填写作者/单位/基金、剪辑 2 分钟演示视频并投稿。

## 遗留问题
- **B 机临飞 2 项现场动作**：B 机 `pre_flight_checks_pass` 当前仅被 PX4 SD 卡历史崩溃日志（`Crash dumps present on SD`）与遥控器 Kill Switch 处于触发位拦截，S6 起飞前清空 SD 日志并复位 Kill Switch 即可 33/33 全绿。
- **A 机动捕视野**：A 机当前在动捕区外/遮挡（`planeA` 重复帧），S7/S8 实飞前移入动捕可见区即可恢复融合。
- **论文实飞占位**：`manuscript_ieee.tex` 表 V 仅剩 1 处实飞 `[TBD]`（满载实飞最低高度 $z_{B,\min}$），`manuscript_cn.md` 占位框 2–4 待 S6–S9 实飞完成后统一回填。
