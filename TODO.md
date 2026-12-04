# 项目进度速览（TODO.md）

> 详细验收清单见 [`PROGRESS_PLAN.md`](PROGRESS_PLAN.md)，硬件标定真值与模块状态见 [`BOARD.md`](BOARD.md)，唯一理论真值源见 [`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)。

## 当前进展
- **总进度约 70%**（Stage 1–3 完成 100%，Stage 4 完成 ~60%）。
- **S1–S2 仿真与台架工具链已完成**：`MODE=paper` SITL 端到端 `STACK CAPTURED` 通过，中英文论文初稿（11 页 `0 Errors / 0 Warnings / 0 Overfull`）与 S2 标定三件套均已就绪，全仓离线自检 **52/52 PASS**。
- **无人机 B 单机实飞验证通过**：MAVLink 软重启恢复 uXRCE-DDS 后，完成 `0.60 m` 爬升→悬停（高度误差 `1.0 cm`）→`+0.30 m` 平移→返回→自动降落上锁（落点偏差 `7.6 cm`，零 `failsafe`，日志归档于 B 机 `b_hover_test_1796370008.json`）。
- **S4 双机通信隔离、Chrony 对时与 44 B 数传真实标定已完成**：
  - A（`192.168.1.7/101`，`planeA`）与 B（`192.168.1.4/103`，`planeB`）并发动捕转发正常；双机 `payload-catch-dds-isolate.service` 已开机自启持久化屏蔽 `wlP1p1s0`/`enx+` UDP `7400:7600`，实现零跨机 DDS 泄露；
  - B→A 局域网 `chrony` 对时 `System time = 0.018 ms / RMS = 0.059 ms`（`< 1 ms`）；A 机已补齐 `ch341.ko` + 去 `brltty` + `pyserial 3.5`；
  - 新增 `bench_telemetry_radio.py` 跨机 `udp-tx/udp-rx` 模式，经双机 USB Mesh 电台（`192.168.1.101 → 192.168.1.103`）完成 `300 s @ 20 Hz` 真实对测：`6000/6000` 零丢包、零 CRC 错误、`mean = 0.85 ms`、`P99 (d_max) = 3.67 ms`，已产出 `report/calib_radio.json`、`report/calib_radio_raw.csv` 与期刊矢量图 `report/paper_figures/fig_real_radio_latency.{png,pdf}`；
  - B 机锥底软网高处手抛 10/10 验收通过（`net_lever_arm_ned = [0, 0, -0.27] m`，网口直径 `50 cm`）；
  - **S5 真机地面联调打通**：最新论文代码已同步编译至 A/B 机 `~/payload_catch_paper_ws`；双机 `telemetry_bridge` 经 USB Mesh（`192.168.1.101:15002 ↔ 192.168.1.103:15001`）完成全双工实测（A→B `STATE/INTENT/COMMIT/RELEASED/ABORT` `rx=75, bad_crc=0, dup_event=36` 幂等去重；B→A `ready/caught` `rx=21, bad_crc=0, dropped=0`）；双机动捕→PX4 EKF2 视觉融合全 `valid=true`（A 电池 `16.30 V / 88%`）。

## 待办
1. **Stage 4 · S3/S4 收口**：沿用 A 机现有 Pin 33 360° 连续舵机（`1700 us`、`timed` 模式），通过动捕台架采 $\ge 30$ 次脱扣延迟落盘 `report/calib_servo.json`；备齐同外观 `100/200/300 g` 圆柱载荷。
2. **Stage 4 · S5 → Stage 5（S6–S9 实飞）**：将 `calib_radio.json`、`calib_servo.json` 与网口杆臂写入真机配置，依次完成单机 B 软网接载（S6）、单机 A 辨识/脱离/下洗流标定（S7）、双机主消融与外部基线对照（S8）、`100/200/300 g` 盲测与 `ABORT` 演示（S9）。
3. **Stage 6（S10–S12 定稿投稿）**：实飞出图回填全部 `[TBD]` / `[待填]` 占位框、填写作者/单位/基金、剪辑 2 分钟演示视频并投稿。

## 遗留问题
- **实飞数据占位**：`manuscript_ieee.tex`（`Table IV` 6 处 `[TBD]`）与 `manuscript_cn.md`（`表 3` 与 4 个实测占位框）待 S4 舵机标定及 S6–S9 实飞完成后统一回填（同步将硬件章节与实机 360° 舵机标定值对齐）。
- **B 机电池话题核验**：地面联调时 `/px4_1/fmu/out/battery_status` 无输出（疑为当前非动力电池供电），实飞接上动力电池前需确认电量上报 $\ge 40\%$。
