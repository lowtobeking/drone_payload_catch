# 项目进度（TODO.md）

## 当前进展
- **Stage 1–4**：已 100% 完成（理论/仿真/初稿、地面台架标定、双机 DDS 物理隔离与部署体检全绿）。
- **Stage 5 · S6（单机 B 软网接载）**：✅ 已完成收口（`97/191/282 g` 6/6 零弹飞对照实飞、归档与论文回填）。
- **Stage 5 · S7（单机 A 辨识、失重脱离与下洗流标定）**：✅ **全套 13 架次实飞、归档、下洗流拟合、出图与中英文论文回填已全部验收收口**（离线自检 **55/55 PASS**）：
  - 实飞归档：`report/s7_real/s7_{97g,191_282_cruise}_real_archive_20261211.tar.gz`、`s7_full_summary_20261211.json`、`manual_drop_coords.csv`、`aero_drop_samples.csv`；
  - 实测亮点：三档失重上窜由 `noff` `4.85±0.23 / 7.23 / 12.00 cm` 压降至 `proposed` `1.65 / 0.00 / 1.43 cm`（降幅 **`-66.0% / -100% / -88.1%`**）；10 架次悬停 RLS 稳态 RMSE 均值 **`13.11 g`**（`< 20 g`）；`97 g` 前倾脱离 `-6.52° / +0.70 m`（零抬头急刹）；`N=10`（悬停 7 + `vx=0.60 m/s` 平飞 3）正交分解拟合落盘 `config/aero_calib_real.json` & `config/aero_calibration.yaml`（$R^2=0.989/0.981/0.841$）；
  - 出图与论文回填：`fig_real_s7_solo_a_rls_ff.{png,pdf}` 与 `fig_real_aero_calibration.{png,pdf}` 已视觉核验零遮挡并回填至 `manuscript_cn.md`（表 5 / 图 9–10）与 `manuscript_ieee.tex/pdf`（Table VII / Fig. 9–10，16 页 0 Errors / 0 Warnings）。

## 待办
1. **Stage 5 · S8（双机主消融与 3 组外部基线联飞，当前最高优先级）**：
   - 同步最新代码与 `config/aero_calib_real.json` 编译至 A（`192.168.1.7`，上次收尾电量 `64% / 15.26 V`）与 B（`192.168.1.5`）机 `~/payload_catch_paper_ws`；
   - 双机联飞前：B 机在 `1.80 m` 悬停写入实测 `MPC_THR_HOVER` 并单次验证 `a_dive=1.6 m/s²`，地面复检双机 USB Mesh `telemetry_bridge`（44 B 全双工）+ Chrony `< 1 ms` + Wi-Fi 动捕隔离；
   - 跑齐原生延迟 + FIFO `d=0.20 s` 下 `Full_Proposed` vs `Abl_StateOnly / Abl_NoAeroDebias / Ext1 / Ext2 / Ext3` 对照实飞与 1 组断链 `ABORT` 熔断演示。
2. **Stage 5 · S9（同外观 `97/191/282 g` 盲测与丢包/偏心鲁棒性）**：不改参数连续 15–25 次全自主双机空中交接 + 15%–20% 丢包验证。
3. **Stage 6 · S10–S12（出图定稿投稿）**：用 `make_real_paper_figures.py` 生成最终双机实飞矢量图、清零剩余 `[待填]/[TBD]` 占位符、剪辑 2 分钟演示视频并投稿。

## 遗留问题
- 每次飞完换载荷若遮挡 A 机顶部反光球，`payload-catch-mocap-a.service` 易进入 `recovering`，`run_s7_auto_trial.sh` 已内置 `xy_valid` 自动检测重启（双机联飞脚本沿用同等逻辑）。
- 起飞前务必确认遥控器模式开关已拨出 `Offboard` 档（否则 PX4 `pre_flight_checks_pass=false` 拒绝签发授权书）；A 机旧坏电池继续隔离停用。
- 动捕推送给飞控的 VRPN 流（`raw_sample`）为 Z-Up，而动捕软件 GUI 界面默认显示 Y-Up，人工抄 GUI 坐标换算 NED 沿用 `x_ned=-Z_gui/1000, y_ned=+X_gui/1000, z_ned=-Y_gui/1000`。
- B 机 `MPC_THR_HOVER` 仍为默认 `0.50` 且 `a_dive=1.6 m/s²` 待 S8 首架次（`z_B0=1.80 m`）同步实测校准。
