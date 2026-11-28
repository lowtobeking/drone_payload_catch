# 项目进度速览（TODO.md）

> 详细验收清单见 [`PROGRESS_PLAN.md`](PROGRESS_PLAN.md)，硬件标定真值与模块状态见 [`BOARD.md`](BOARD.md)，唯一理论真值源见 [`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)。

## 当前进展
- **总进度约 66%**（Stage 1–3 完成 100%，Stage 4 完成 25%）。
- **S1 SITL 全特性闭环已通过**：`MODE=paper bash run_m6_sitl.sh 70` 自检 `fail=0`，完整跑通起飞→对正→释放→温和下潜→`STACK CAPTURED`（`horiz=0.036 m`，`min_relA=1.601 m`，零 `failsafe`），`bash tools/run_checks.sh --quick` **52/52 PASS**。
- **核心算法与自检**：C1–C5 纯算法、44 B 全双工数传协议（含 B→A 握手回传与 CRC 滑窗寻帧）、`aero_calib_file` 参数接入及真机 `paper_mode` 双链路隔离启动已全部就位，`bash tools/run_checks.sh --quick` **52/52 PASS**，`check_fleet_launch.py` & `check_servo_launch.py` 全通过。
- **台架自动化标定工具链（S2 完成）**：`tools/bench_servo_latency.py`、`tools/bench_telemetry_radio.py`、`tools/fit_aero_table.py` 及单测 `tools/test_bench_calibration.py` 已通过 `--mock` 与视觉核验（预览产物归档在 `report/bench_mock/`）。
- **中英文论文初稿与排版（S0-4 精修完成）**：`docs/paper_draft/manuscript_cn.md` 与 `docs/paper_draft/manuscript_ieee.tex/pdf`（11 页，**0 Errors / 0 Warnings / 0 Overfull / 0 Undef**）已嵌入 5 组出版级矢量图（含新建 `fig_system_architecture` 系统架构总图 + 4 组独立跨双栏仿真图 `Fig. 2–5`），补强 $100\text{ g}$ 轻载消偏与相对撞击速度/满载净空口径。

## 待办
1. **Stage 4 · S3（实验室硬件改装）**：A 机换装 180° 位置舵机机械爪 + 微动开关；B 机装锥底松弛软网支架（核验满载距桨 $\ge 5\text{ cm}$ 与网口杆臂 $\mathbf{r}_{\text{net}}$）；制作 3 个同外观 $100/200/300\text{ g}$ 短粗圆柱。
2. **Stage 4 · S4（地面台架实测）**：核验 Wi-Fi 单播隔离与 Chrony 对时，运行 S2 三件套采集真实舵机延迟、44 B 数传 $d_{99}$ 与丢包率，落盘 `report/calib_*.json`。
3. **Stage 4 · S5 → Stage 5（S6–S9 实飞）**：对齐真机双机启动配置，依次完成单机 B 接载、单机 A 辨识/尾流标定、双机主消融与外部基线对照、$100/200/300\text{ g}$ 盲测与 `ABORT` 演示。
4. **Stage 6（S10–S12 定稿投稿）**：实飞出图回填全部 `[TBD]` / `[待填]` 占位框、填写作者/单位/基金、补充 2023–2025 年近两年文献、剪辑演示视频并投稿。

## 遗留问题
- **实飞数据占位**：`manuscript_ieee.tex`（`Table IV` 6 处 `[TBD]`）与 `manuscript_cn.md`（`表 3` 与 4 个实测占位框）须待 Phase 1–3 实测后回填，严禁编造。
