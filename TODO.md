# 项目进度速览（TODO.md）

> 详细验收清单见 [`PROGRESS_PLAN.md`](PROGRESS_PLAN.md)，硬件标定真值与模块状态见 [`BOARD.md`](BOARD.md)，唯一理论真值源见 [`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)。

## 当前进展
- **总进度约 76%**（Stage 1–3 完成 100%，Stage 4 完成 ~85%：地面台架标定 **S4 已全部验收通过**）。
- **S4 舵机 30 次跨质量标定完成并回填论文（2026-12-06）**：
  - 实称 3 档载荷质量 **`97 g / 191 g / 282 g`**；对齐桌面 `jetson_pwm33_console.pyw`（`192.168.1.7`）并恢复 A 机 `pin33-boot-mode.service`（归档旧启动残留 `flight_pwm_state.json`）；
  - 新增零反光点、严格只读 PWM 监听的定高声学采数工具 `tools/bench_servo_acoustic.py`（后台连续收音 + 全窗主峰防误触），并升级 `tools/bench_servo_latency.py` 兼容 `--servo-mode timed_360`；
  - 完成 `H = 85.9 cm`、`97 / 191 / 282 g` 各 10 次共 **`30/30` 有效脱扣标定**：**$\bar{\tau}_{\text{servo}} = 0.811\text{ s}$、$\sigma_{\tau,\text{servo}} = 0.050\text{ s}$、$P_{99} = 0.893\text{ s}$**（分组：`97 g: 0.800±0.056 s`、`191 g: 0.824±0.055 s`、`282 g: 0.808±0.040 s`，跨质量高度不变），闭式提前量核算通过（原生链路 `≥ 1.05 s`，注入 $d=0.20\text{ s}$ 时 `≥ 1.25 s`）；
  - 产出 `report/calib_servo.json` 与论文 Fig. 3 矢量图 `report/paper_figures/fig_real_servo_latency.{png,pdf}`，已同步回填至 `BOARD.md`、`PROGRESS_PLAN.md`、`docs/paper_draft/manuscript_cn.md` 与 `docs/paper_draft/manuscript_ieee.tex`（双遍编译 0 Errors）；全仓离线自检 **53/53 PASS**。
- **既有地面基建保持完好**：A（`192.168.1.7/101`）与 B（`192.168.1.4/103`）双机 Wi-Fi SSH、DDS 物理隔离、Chrony 对时（`< 0.2 ms`）、44 B 数传 `6000/6000` 实测（$d_{\max}=3.67\text{ ms}$）与 B 机锥底软网（$\varnothing 50\text{ cm}, \mathbf{r}_{\text{net}}=[0,0,-0.27]\text{ m}$）均已验收就绪。

## 待办
1. **Stage 4 · S5 收口（预计 10 分钟）**：将实测 `release_delay_s=0.8106 s`、`delay_tolerance_s=0.151 s`、网口杆臂与 12-04 最新算法同步至 A/B 机 `~/payload_catch_paper_ws` 编译，接动力电池完成双机地面起飞前自检。
2. **Stage 5（S6–S9 实飞刷数据）**：依次完成单机 B 软网接载（S6）、单机 A 辨识/脱离/下洗流网格标定（S7）、双机主消融与外部基线对照（S8）、`97/191/282 g` 盲测与 `ABORT` 演示（S9）。
3. **Stage 6（S10–S12 定稿投稿）**：实飞出图回填论文剩余飞行占位框、填写作者/单位/基金、剪辑 2 分钟演示视频并投稿。

## 遗留问题
- **实飞数据占位**：`manuscript_ieee.tex` 表 V 仅剩 1 处实飞 `[TBD]`（满载实飞最低高度 $z_{B,\min}$），`manuscript_cn.md` 占位框 2–4 待 S6–S9 实飞完成后统一回填。
- **B 机电池话题核验**：地面联调时 `/px4_1/fmu/out/battery_status` 曾无输出（疑为非动力电池供电），S5/S6 接动力电池起飞前须先核实电量上报 $\ge 40\%$。
