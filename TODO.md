# 项目进度速览（TODO.md）

> 详细验收清单见 [`PROGRESS_PLAN.md`](PROGRESS_PLAN.md)，硬件标定真值与模块状态见 [`BOARD.md`](BOARD.md)，唯一理论真值源见 [`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)。

## 当前进展
- **总进度约 80%**（Stage 1–4 全部 100% 完成；**Stage 5 · S6 地面软硬件与起飞前准备已 100% 就绪**，待现场清场直接起飞采集 `97/191/282 g` 数据）。
- **2026-12-07 B 机清障与 S6 单机自主接载工具链就绪**：
  - 远程清除 B 机飞控 SD 卡历史崩溃文件 `fault_2000_01_01_02_28_49.log` 并安全重启飞控、恢复 `microxrce-agent` / `payload-catch-mav-relay` / `payload-catch-mocap-b` 全服务，B 机 `live_probe.py --drone 1 --no-battery` 实测 **33/33 全绿**（QGC 恢复 **Ready to Fly**）；
  - 新增 `payload_catch/s6_solo_b_node.py`、`launch/s6_solo_b_launch.py`、`tools/extract_s6_bag_to_csv.py` 与 `tools/test_s6_solo_b.py`（默认自主原地起飞悬停 **`1.20 m`**，支持 `mode=noff` 基线与 `mode=proposed` IMU 触网检测 + C4 软接导纳/前馈 + `/s6/dive` + `/s6/land`，完整保留 `TakeoffGate` + `safety_supervisor` + 人工接管不抢回）；
  - 修复 `tools/preflight_params.py` 串口波特率解析（`serial:/dev/ttyUSB0:57600`）与 PX4 实机整数参数 `bytewise union` 解码 bug，全仓离线自检 **PASS=54, FAIL=0**；已同步并带 `~/ros2_ws/install/setup.bash`（`px4_msgs`）底包链编译至 B 机，**B 机 21/21 项 PX4 室内安全参数体检全部 PASS**。

## 待办
1. **Stage 5 · S6（当前最高优先级，单机 B 软网接载）**：确认 B 机 `planeB` 反光球无遮挡且场地清场后，在 B 机签发 `/tmp/b_preflight_s6.json`、开启 `ros2 bag record`，拉起 `s6_solo_b_launch.py`（`target_alt_m:=1.20`）依次完成 `mode=noff` 与 `mode=proposed` 下 `97/191/282 g` 侧方高抛接载，并用 `extract_s6_bag_to_csv.py` + `analyze_solo_flight.py` 验收 $z_{B,\min}\ge 0.80\text{ m}$。
2. **Stage 5 · S7–S9（单机 A 辨识/尾流标定 $\to$ 双机主消融、外部基线与盲测）**：A 机移入动捕可见区恢复 `planeA` 融合后，依次完成单机 A RLS/脱离/下洗流标定（S7）、双机主消融与 3 组外部基线 + `ABORT` 演示（S8）、`97/191/282 g` 盲测与 20% 丢包测试（S9）。
3. **Stage 6（S10–S12 定稿投稿）**：实飞自动出图回填论文剩余占位框、填写作者/单位/基金、剪辑 2 分钟演示视频并投稿。

## 遗留问题
- **B 机临飞前唯一现场检查**：上一次自检结束时 `planeB` 动捕反光球曾短暂遮挡（重复帧导致 `xy_valid=False`），下次开机放回动捕开阔视野即可 0-fail 签发起飞授权书（注意 A 机同样需在 S7/S8 前移入动捕可见区，且 `tools/preflight_params.py` 修复待同步至 A 机）。
- **论文实飞占位**：`manuscript_ieee.tex` 表 V 仅剩 1 处实飞 `[TBD]`（满载实飞最低高度 $z_{B,\min}$），`manuscript_cn.md` 占位框 2–4 待 S6–S9 实飞完成后统一回填。
