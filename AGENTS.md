# 开发约定与论文唯一基准（AGENTS.md）

## 0. 核心基准：所有工作必须以论文总纲为唯一真值源

* **唯一权威文档**：[`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md)（《通信受限与未知变质量条件下的双旋翼延迟鲁棒空中载荷交接框架》）。
* **全周期进度与验收清单**：[`PROGRESS_PLAN.md`](PROGRESS_PLAN.md)（定义每一步的 AI 职责、产出文件与硬性验收标准）。
* **实时参数与模块看板**：[`BOARD.md`](BOARD.md)。
* **强制工作流（每次新对话必遵）**：
  1. 接手任何代码修改、参数调整、仿真或实验任务前，**必须先读取 `PROGRESS_PLAN.md` 与 `BOARD.md`**，明确当前所处步骤与验收标准，严格按步骤推进；
  2. 涉及理论公式、协议格式、硬件参数、安全净空或实验基线时，**必须核对 `docs/PAPER_SPEC.md`**，不得按已被取代的历史草稿（如 `report/paper_outline.md`）或旧球形 CBF/旧 360° 舵机假设施工；
  3. **未通过该步骤全部硬性验收标准（DoD）及离线自检前，严禁勾选完成**；每次完成步骤或硬件标定后，**必须同步更新 `PROGRESS_PLAN.md` 与 `BOARD.md`**。

---

## 1. 论文核心架构与硬件铁律（严禁违背）

1. **双链路物理隔离（严禁破坏学术口径）**：
   * **5 GHz Wi-Fi 动捕**：仅作单机私有自定位输入（A 仅订 `planeA`，B 仅订 `planeB`）；**严禁跨机订阅，严禁 B 机在脱扣后在线读取动捕载荷位置**；载荷反光贴片严格仅用于动捕主机离线 Ground Truth 评估与模型标定。
   * **USB-TTL 点对点数传**：机间唯一物理协同通道（44 B 定长二进制协议 + CRC16，`COMMIT`/`RELEASED`/`ABORT` 采用 `K=5` 多帧连发冗余 + `seq_id` 幂等去重）；时钟同步走起飞前 Chrony 对时（$|\Delta t_{\text{clk}}|<1\text{ ms}$）。
2. **现行硬件构型**：
   * **A 机释放机构**：180° 高速金属齿位置舵机（$<0.10\text{ s}/60^\circ$，独立 UBEC 供电）驱动轻扣机械爪 + 爪内微型微动/光电开关硬中断锁定真实离爪时刻 $t_0$（历史 1.5 s 360° 连续舵机方案已归档，不再作为新论文目标架构）。
   * **B 机接收机构**：轻质碳管/3D 打印顶部支架（边框包薄 EVA 海绵）+ **锥底松弛软尼龙网兜**（自然下垂 $10\text{--}18\text{ cm}$，兼顾吸能防弹跳与圆柱重力自定心；满载压底距桨叶 $\ge 5\text{ cm}$ 净空；反光球外置并标定网口杆臂 $\mathbf{r}_{\text{net}}$）。
   * **载荷**：同外观、内部换配重的短粗圆柱体（高径比 $1:1\sim 1.5:1$，$100/200/300\text{ g}$ 为 Phase 3 主力，可选扩展至 $400/500\text{ g}$）。
3. **五大核心理论不可退化**：
   * **C1/T1**：下洗流偏移严格做**均值-方差正交分解**（均值 $\boldsymbol{\mu}_{\text{aero}}$ 进 C3 消偏，零均值方差 $\sigma_{\text{aero}}^2$ 进 C1 两层 $\sigma_m$ 精确 Rice 证书）；
   * **C2**：A 机独占释放权威，显式吸收舵机延迟 $\bar{\tau}_{\text{servo}}$ 与突发冗余窗口 $T_{\text{burst}}$，保留取消窗口与 B 机 `RELEASED` 超时熔断；
   * **C3**：A 机进场 RLS 在线辨识 $\hat{m}_p$，脱扣瞬间注入 $-\hat{m}_p g$ 推力前馈，脱扣后执行**前倾加速拉升脱离**（严禁抬头急刹把尾流吹向载荷与 B 机）；
   * **C4**：质量自适应垂向间距 $\Delta z(\hat{m}_p)\in[1.35, 1.55]\text{ m}$、B 机基准高度 $z_{B0}\in[1.7, 1.9]\text{ m}$、温和下潜 $a_{\text{dive}}\approx 1.6\text{ m/s}^2$、纯弹道+均值消偏拦截、先验质量整定软接导纳与 $+\hat{m}_p g$ 前馈；
   * **C5/T2–T3**：`payload_catch/keepout.py` 采用**单边延迟 + 速度前向预测 + 分轴各向异性椭球 CBF**（$\mathbf{P}=\operatorname{diag}(1/a^2,1/a^2,1/c^2)$、二阶界 $\rho_E$、$\Delta_h=2\rho_E+\rho_E^2$、分轴 $\Delta_{\dot{h}}$），禁止回退为会引发死锁的球形 $(v_A+v_B)d$ 界。
4. **务实发期刊优先级**：
   * 优先打通 **Phase 1–3（$100\text{--}300\text{ g}$ 实飞闭环 + 现有 PX4 内环 + C1–C5 全消融与 3 组外部基线）** 锁定 SCI 主刊投稿；
   * **Phase 4（$400\text{--}500\text{ g}$ 重载 + 双向 DShot 固件级 INDI）** 为选做高阶增配，禁止因追求 Phase 4 阻塞主线进度。

---

## 2. 工作目录、代码架构与实机安全红线（延续原有约束）

* **唯一开发目录**：WSL **Ubuntu-22.04** `/home/caolihao/drone_payload_catch`（Windows 路径 `\\wsl.localhost\Ubuntu-22.04\home\caolihao\drone_payload_catch`）。不要把新改动写入旧 Ubuntu-24.04 副本；所有项目辅助脚本与报告归档在仓库内 `report/`，不在 C 盘用户目录乱建临时文件。
* **纯算法分层守卫**：`payload_catch/` 中的纯算法模块（`coord_cert.py`、`keepout.py`、`stack_drop.py`、`payload_model.py`、`safety_logic.py` 等）必须保持**零 ROS 依赖**，改完后必须通过 `tools/test_purity.py`、`tools/test_compileall.py` 及对应单测。
* **安全门禁严禁弱化**：
  * 硬件释放驱动必须消费 `release_guard` 发布的 `/payload/authorized_release`（核对新鲜度、会话与去重），禁止绕过安全门禁直连 PWM；
  * 保留强制起飞自检（关键遥测完整新鲜、每台电池 $\ge 40\%$、飞控参数体检通过）、独立 `safety_supervisor`、分级安全状态机、遥控器硬件 Kill Switch 及人工接管不抢回策略；
  * 双机部署保持固定角色（A：`SYSID=1, /fmu`；B：`SYSID=2, /px4_1/fmu`），不得两端运行 `both`。
* **实机操作授权红线**：
  * 电脑端代码开发与离线/SITL 测试**不等于实机部署授权**；
  * 未经用户当次明确授权，**严禁擅自 SSH 登录 Jetson、推送部署、修改持久引脚/服务、解锁飞控或输出真实 PWM 驱动舵机**。

---

## 3. 历史记录归档

* 早期 2026-10 期间的旧 360° 连续舵机台架日志、旧纯仿真草稿及历史报告已从工作树清理以防干扰，仍完整保留在 Git 提交历史中，需要回溯时可通过 `git log` 查阅。
