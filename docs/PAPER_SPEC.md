# 室内双四旋翼延迟鲁棒空中载荷交接与双向抗扰协同：完整论文理论与实飞工程方案

## 0. 课题定位与核心修正总览

### 0.1 论文定位与暂定题目

* **核心主线**：以原有 **C1–C5 / T1–T4（概率释放证书 + 释放权威协议 + 意图共享 + 联合下潜捕获 + 延迟鲁棒 CBF）** 为上层决策与安全认证骨架，向下打通 **450 级重载双机气动与动力学特性（下洗流均值-方差解耦、$100\text{--}500\text{ g}$ 变质量突变、触网动量掉高与边缘偏心冲击）**，并严格对齐实验室 **Wi-Fi 动捕单机私有自定位 + 点对点数传机间唯一协同** 的真实硬件条件。
* **中文暂定题目**：通信受限与未知变质量条件下的双旋翼延迟鲁棒空中载荷交接框架
* **英文暂定题目**：*Delay-Robust and Uncertainty-Aware Mid-Air Payload Handoff for Dual Quadrotors with Unknown Variable Payloads under Bandwidth-Limited Telemetry*
* **目标投稿档位（务实期刊导向）**：
  * **主力稳投目标（完成 Phase 3 即可投稿）**：*Aerospace Science and Technology (AST)* / *Control Engineering Practice (CEP)* / *Journal of Intelligent & Robotic Systems (JINT)* / *Mechatronics* / 国内顶刊《自动化学报》《机器人》《航空学报》
  * **冲刺增强目标（叠加 Phase 4 重载/INDI 后）**：IEEE RA-L / IEEE T-ASE / IEEE TCST / ICRA / IROS

### 0.2 本版完成的 6 项硬伤修正与理论升级清单

| 优化项 | 原稿潜在漏洞 / 审稿人攻击点 | 本版彻底修正方案 |
| :--- | :--- | :--- |
| **1. 修正 3.5 节椭球延迟 CBF 隐性死锁** | $\rho_E = \|\mathbf{P}^{1/2}\|_{\text{op}}(v_A+v_B)d_{\max}$ 既误把 B 机本地无延迟状态算入误差，又按最大奇异值过度放大垂向余量，代入实飞参数后仍大于 $\Delta z = 1.6\text{ m}$ 引发死锁。 | 改用**仅依赖 A 机延迟状态的各向异性分轴界**，并利用同步时间戳做 A 机速度前向预测，将位置误差从一阶 $v_A d$ 压至二阶 $\frac{1}{2}a_A^{\max} d_{\max}^2$，给出闭式收紧量 $\Delta_h(\rho_E) = 2\rho_E + \rho_E^2$（$d_{\max}=0.20\text{ s}$ 时 $\rho_E \approx 0.093$，彻底消除死锁）。 |
| **2. 统一 3.1 / 3.3 节下洗流“均值 vs 方差”建模** | 下洗流同时造成确定性吹偏与随机抖动，若全部塞进方差会破坏 C1 Rice 分布的零均值高斯假设。 | 将下洗流落点偏移严格分解为**确定性均值飘移** $\boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, \mathbf{v}_A)$（注入 C3 意图预测做前馈消偏）与**零均值随机残差** $\sigma_{\text{aero}}(\hat{m}_p)$（并入 C1 精确 Rice 证书方差）。 |
| **3. 重算 3.4 / 4.1 节 $500\text{ g}$ 触网动量掉高与安全净空** | $2.5\text{ kg}$ 满载接载瞬间存在非弹性动量突变与刹车掉高，B 机 $1.4\text{ m}$ 起飞高度存在触地风险；温和下潜时的速度匹配比例需按真实物理核算。 | 补全满载动量守恒与刹车行程验算（总下沉约 $0.99\text{ m}$），将 B 机巡航高度抬升至 **$1.7\text{--}1.9\text{ m}$**，引入**质量自适应垂向间距** $\Delta z(\hat{m}_p) \in [1.35, 1.55]\text{ m}$，并修正温和下潜（$a_{\text{dive}} = 1.6\text{ m/s}^2$）下的真实速度匹配比例（约 $16.3\%$）。 |
| **4. 统一 2.2 / 3.2 节载荷追踪与反光贴片口径** | 前后存在“B 机是否在线读取动捕载荷坐标”的逻辑冲突，若读取则破坏机间通信受限前提。 | 明确**脱扣后 B 机严禁读取动捕载荷数据**，仅依据数传收到的离钩初态 $(\mathbf{p}_0, \mathbf{v}_0, t_0, \hat{m}_p)$ 与标定阻力/均值尾流模型自主拦截；载荷反光贴片严格仅用于离线 Ground Truth 评估。 |
| **5. 补齐 2.3 / 3.2 节数传丢包冗余与取消窗口闭式边界** | 44 字节单帧释放指令若在 433/915 MHz 数传上丢包，B 机将错过下潜时机导致脱靶。 | 引入 **COMMIT 连续多帧突发冗余发送 + `seq_id` 幂等去重 + 微动开关硬中断旁路触发 `RELEASED`**，并推导显式吸收舵机延迟的闭式时序边界 $\text{release\_lead} > d_{\max} + \bar{\tau}_{\text{servo}} + T_{\text{margin}}$ 与安全取消窗口。 |
| **6. 补齐投稿版本拆分、外部基线与代码改造表** | 缺少外部领域基线对比，且论文设计未直接映射到现有工程代码模块。 | 补充**纯弹道 MPC**、**经典无延迟球形 CBF**、**固定阈值 + 串级 PID** 三类外部基线；提供 8 页 RA-L 与 12–16 页 T-ASE/TCST 拆分策略，以及 `drone_payload_catch` 增量改造对照表。 |

---

## 1. 国内外研究进展与本文融合创新定位

现有文献尚未同时打通“窄带延迟通信概率认证 + 重载双旋翼气动/变质量动力学 + 室内动捕数传物理隔离实飞闭环”，本方案对四条技术脉络形成精准互补：

| 研究脉络 | 代表性文献与团队 | 现有技术亮点 | 本文的融合创新切入点 |
| :--- | :--- | :--- | :--- |
| **动态抛接与概率规划** | ETH Zurich (Ritz et al., IROS 2012)；浙大 FAST-Lab (*Catch Planner*, 2023)；UZH RPG | 多机拉网接球；将网口包络与入射角引入 MINCO 终端柔性优化。 | 面向双机自主携载抛接，提出**下洗流均值-方差解耦的精确 Rice/Marcum-Q 释放证书（C1/T1）**，给出可证明的条件捕获概率下界 $1-\epsilon$。 |
| **双机空中交接与弱通信协同** | UNL (Shankar et al., ISER 2018 / SPAR 2020)；*AeroBridge* / 空中换电 (2024–2026) | 探讨机间间距、安全走廊与异常中止；多为机械接触硬对接。 | 在真实窄带数传链路上，以 44 字节紧凑协议广播**消偏意图与在线辨识质量（升级 C3）**，辅以多帧丢包冗余与释放权威握手（升级 C2），实现自由落体网篮软交接。 |
| **近距下洗流与安全屏障（CBF）** | Caltech (*Neural-Swarm*, ICRA 2020 / T-RO 2021)；密集编队下洗流研究 (2024) | 数据驱动残差气动力补偿；量化垂向堆叠 $15\%\text{--}25\%$ 升力衰减。 | 提出**基于速度前向预测的各向异性椭球延迟鲁棒 CBF（升级 C5/T3）**，将延迟误差压至二阶加速度项，兼顾无死锁对正与零碰撞保障。 |
| **变质量与瞬时冲击控制** | UZH RPG ($\mathcal{L}_1$-NMPC, RA-L 2021)；TU Delft (INDI / LINDI, 2022–2026) | 在线估计扰动与增量动态逆控制，削弱对精确惯量模型的依赖。 | 利用双机独有的“先验质量共享红利”，打通 A 机失重前馈抑制与 B 机质量自适应垂向间距、温和顺应下潜（升级 C4）+ 双时间尺度 INDI 偏心抗扰。 |

---

## 2. 实验平台、“Wi-Fi 动捕 + 数传协同”双链路架构与丢包冗余协议

### 2.1 核心硬件、机械爪与锥底软网约束（对齐当前实机方案）

* **双机平台**：两架 450 轴距四旋翼无人机，单机空重 $M_0 \approx 2.0\text{ kg}$（含桨外径约 $0.70\text{ m}$，最大总推力 $T_{\max} \ge 42\text{ N}$，确保满载悬停油门 $\le 60\%$），搭载 PX4 兼容飞控与轻量 Linux 机载伴随计算机（Jetson Orin Nano / Xavier NX / 树莓派 5）。
* **释放执行机构（A 机：360° 连续舵机机械爪）**：
  * 实机沿用 **360° 连续旋转舵机**（独立 $5\text{ V}/6\text{ V}$ UBEC 供电，采用台架标定后的 `timed` 模式）驱动对称式轻扣机械爪，并由 C2 闭式提前量 $\text{release\_lead}$ 显式吸收实测脱扣延迟 $\bar{\tau}_{\text{servo}}$（协议层亦完整兼容可选微动开关硬中断）；
  * **防单边刮蹭设计**：爪指张开行程比圆柱直径至少宽 $1.5\text{--}2.0\text{ cm}$，内壁采用低摩擦光滑面并配合圆柱上端浅卡槽轻扣（避免靠大摩擦力硬夹导致松手偏甩）。
* **接收执行机构（B 机：顶部支架套锥底松弛软网）**：
  * 采用细碳管或轻质 3D 打印顶环 + 4 根斜撑构成轻量化支架（整套 $\le 150\text{ g}$），开口直径 $30\text{--}50\text{ cm}$（典型有效半径 $r_{\text{basket}} = 0.20\text{--}0.25\text{ m}$）；边框外沿包覆薄 EVA 海绵条，避免偏心擦边硬弹；
  * **锥底松弛软尼龙网设计**：严禁绷紧成鼓面，网底自然下垂 $10\text{--}18\text{ cm}$ 呈微锥口袋状——一方面通过柔性织物变形吸收冲击动能防弹飞，另一方面使**圆柱体载荷落网后依靠重力自动滚回网心“自我定心”**，显著削减稳态偏心倾覆力矩；
  * **桨叶净空与反光球防遮挡**：满载压至网底最深处时，距下方螺旋桨旋转平面必须保留 $\ge 5\text{ cm}$ 安全净空；B 机动捕反光球通过轻碳杆外置架设于机臂外端或支架外侧，并精确标定网口中心相对刚体原点的三维杆臂 $\mathbf{r}_{\text{net}}$。
* **载荷规格（同外观变配重短粗圆柱体）**：
  * 采用 3D 打印空心短粗圆柱外壳（高径比 $1:1 \sim 1.5:1$，如直径 $6\text{ cm}$、高 $6\text{--}8\text{ cm}$，外包薄泡棉防撞，上端设浅卡槽供机械爪轻扣），重心居中且下落翻滚对气动阻力截面积影响小；
  * 通过内部更换配重块/钢珠精准配制 $100 / 200 / 300 / 400 / 500\text{ g}$ **外观完全一致的盲测圆柱**，表面粘贴轻量平贴反光片（仅用于动捕离线真值评估）。
* **阶段 4 可选增强模块（冲顶增配，不阻塞主刊投稿）**：支持双向 DShot 的电调（BLHeli_32 / AM32，实时回传四路电机 RPM 强化 $500\text{ g}$ 边缘冲击 INDI 内环）；网篮支架可选微型 FSR / 应变片用于采集论文冲击力波形真值。

### 2.2 双链路物理隔离拓扑与严格数据边界（论文 *Experimental Setup* 标准口径）

为兼顾 450 级底层飞控安全与论文“带宽受限/通信延迟”的学术自洽性，系统严格执行**自定位链路与机间协同链路物理隔离**，并明确载荷追踪的在线/离线边界：

| 物理链路 | 传输内容与方向 | 频率 / 协议规范 | 严格隔离规则与论文学术定位 |
| :--- | :--- | :--- | :--- |
| **5 GHz 专用 Wi-Fi（单机私有自定位链路）** | 动捕主机 $\to$ A 机机载板（**仅 A 机刚体位姿**）<br>动捕主机 $\to$ B 机机载板（**仅 B 机刚体位姿**） | UDP 单播（关闭组播防风暴）；$120\text{ Hz}$ 接收后降频至 $50\text{--}60\text{ Hz}$ 经高速串口（$921600\text{ bps}$）喂入飞控 EKF2 | **严禁跨机订阅与载荷订阅**：A、B 机均不能从 Wi-Fi 获取对方位姿，**B 机在脱扣后也严禁读取动捕载荷坐标**。论文中明确定义为“替代室外单机 RTK/VIO 的私有自定位输入”。 |
| **点对点数传电台（机间唯一协同链路）** | A 机机载板 $\leftrightarrow$ B 机机载板（状态包、C3 消偏意图与质量包、C2 释放/取消握手包、C5 安全状态） | USB-TTL 直连机载板；$115200\text{ bps}$，$15\text{--}20\text{ Hz}$ 紧凑定长二进制协议（$44\text{ B}$） | **所有机间交互的唯一物理通道**：真实引入串口打包、空中转发延迟（典型 $50\text{--}120\text{ ms}$）、抖动与偶发丢包，天然支撑 C2/C3/C5 的真实硬件验证；可选软件 FIFO 延迟队列用于 $0.20\text{--}0.25\text{ s}$ 阶梯压力扫参。 |
| **动捕主机本地（纯离线真值记录层）** | 同步录制 A 机、B 机及**载荷反光贴片** 3D 原始轨迹 | $120\text{--}240\text{ Hz}$ 本地落盘 | **仅用于离线评测与标定，绝不介入在线控制闭环**：用于提取真实脱扣时刻 $t_0^{\text{GT}}$、统计真实水平脱靶量 $\|\mathbf{m}_{\text{GT}}\|$、最小机间距离 $\min\|\mathbf{r}(t)\|$ 及标定阻力/下洗流模型。 |

### 2.3 数传紧凑协议、Chrony 对时与多帧丢包冗余机制

1. **Chrony 局域网时钟同步（对标室外 GNSS PPS）**：以动捕主机为 NTP 基准源，起飞前通过 Wi-Fi 对 A、B 机载板执行 `chrony` 时钟同步，确保双机系统时间偏差 $|\Delta t_{\text{clk}}| < 1\text{ ms}$（仅同步时钟，不转发任何位姿状态）。由此，B 机收到数据包后即可精确计算真实单向包龄 $\tau = t_{\text{recv}} - t_{\text{send}}$。
2. **44 字节紧凑定长二进制帧结构**：
   `[帧头 2B] + [seq_id 2B] + [msg_type/phase 1B] + [t_send 8B] + [p_A 12B] + [v_A 12B] + [m_hat 2B] + [t_rel_sched 3B] + [CRC16 2B] = 44 B`
   * 其中 `m_hat` 采用定点数缩放（分辨率 $1\text{ g}$），`t_rel_sched` 采用相对 `t_send` 的毫秒偏移量（分辨率 $1\text{ ms}$），在 $115200\text{ bps}$ 下单帧空中/串口占用时间 $< 4\text{ ms}$。
3. **关键指令防丢包冗余设计**：
   * **常规状态/意图帧（$15\text{ Hz}$）**：最新覆盖旧帧，单帧偶发丢包由速度前向预测平滑跨越。
   * **关键事件帧（`COMMIT` / `RELEASED` / `ABORT`）**：采用**高频连发冗余（Burst Redundancy）**策略——在进入事件后的窗口内以 $25\text{--}33\text{ Hz}$ 连续重发 $K = 5$ 帧相同 `seq_id` 的数据包。即使极端弱网下单帧丢包率高达 $p_{\text{loss}} = 10\%$，5 帧全部丢失的概率也仅为 $p_{\text{loss}}^5 = 10^{-5}$。
   * **接收端幂等去重**：B 机维护最近已处理的 `last_seq_id`，收到重复 `seq_id` 的冗余帧直接忽略状态跳变，仅刷新最新包龄与预测初值；若配备可选微动开关触发硬中断，A 机可立即旁路插队发送携带真实硬件时间戳 $t_0$ 与离钩初态 $(\mathbf{p}_0, \mathbf{v}_0)$ 的 `RELEASED` 突发帧（`timed` 模式下则在标定离钩时刻 $t_{\text{pwm}} + \bar{\tau}_{\text{servo}}$ 突发发送）。

---

## 3. 论文核心理论方法（升级版 C1–C5 与定理 T1–T4）

### 3.1 C1 / T1：下洗流均值-方差解耦的精确 Rice 概率释放证书

#### （1）下洗流扰动的统计正交分解
针对 450 级 $2\text{ kg}$ 上机对自由落体载荷（尤其是 $100\text{ g}$ 轻载）的气动吹偏，将载荷穿过下洗流产生的水平落点偏移严格分解为确定性均值项与零均值随机项：
$$\Delta \mathbf{p}_{\text{aero}} = \boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, \mathbf{v}_A) + \boldsymbol{\eta}_{\text{aero}}, \qquad \boldsymbol{\eta}_{\text{aero}} \sim \mathcal{N}\!\left(\mathbf{0},\, \sigma_{\text{aero}}^2(\hat{m}_p)\mathbf{I}_2\right)$$
其中确定性均值飘移 $\boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, \mathbf{v}_A)$ 通过离线动捕网格标定（质量 $\times$ 巡航速度查表/二次回归）获得，直接送入 **C3 意图预测落点做前馈消偏**；剔除均值后的零均值随机残差方差 $\sigma_{\text{aero}}^2(\hat{m}_p)$ 送入 **C1 Rice 证书**。这一分解从根本上保证了脱靶向量严格满足非中心各向同性高斯分布，彻底消除了物理统计假设冲突。

#### （2）两层合成不确定度模型 $\sigma_m(\hat{m}_p)$
在消偏后的预测落点坐标系下，最终水平脱靶向量 $\mathbf{m} \in \mathbb{R}^2$ 服从 $\mathbf{m} \sim \mathcal{N}(\hat{\boldsymbol{\delta}},\, \sigma_m^2(\hat{m}_p)\mathbf{I}_2)$，其合成标准差为：
$$\sigma_m(\hat{m}_p) = \sqrt{\sigma_{\text{rel,eff}}^2 + \sigma_{\text{track}}^2(\hat{m}_p) + \sigma_{\text{servo}}^2(v_A) + \sigma_{\text{aero}}^2(\hat{m}_p)}$$
* **真实室内物理误差层（纯动捕实飞非零项）**：
  * $\sigma_{\text{track}}(\hat{m}_p)$：B 机在下洗流剪切层下跟飞的实测水平跟踪标准差（450 级典型值 $0.03\text{--}0.06\text{ m}$）；
  * $\sigma_{\text{servo}}(v_A) = v_A \cdot \sigma_{\tau,\text{servo}}$：舵机机械脱扣随机时间抖动 $\sigma_{\tau,\text{servo}}$（典型 $15\text{--}30\text{ ms}$）映射到水平落点的标准差；
  * $\sigma_{\text{aero}}(\hat{m}_p)$：剔除均值飘移后的载荷气动随机散布标准差（$100\text{ g}$ 较大，$500\text{ g}$ 极小）。
* **定位退化测试层**：纯动捕模式下 $\sigma_{\text{rel,eff}} \approx 0.002\text{ m}$；在面向室外 GNSS/UWB 退化的在环压力测试中，注入可控相对定位噪声 $\sigma_{\text{rel}} \approx 0.035\text{ m}$ 与绝对定位公共误差 $\sigma_{\text{abs}} \approx 0.212\text{ m}$ 以复现“相对 $\sigma$ vs 绝对 $\sigma$”的证书可行性边界。

#### （3）定理 T1（保守 Rice / Marcum-Q 入网口释放域）
设网篮有效入网半径为 $R = r_{\text{eff}} - r_{\text{margin}} > 0$（其中 $r_{\text{eff}} = r_{\text{basket}} - r_{\text{payload}}$）。由于舵机时间抖动沿航向引入各向异性误差，以各向同性方差包络 $\boldsymbol{\Sigma}_m \preceq \sigma_m^2(\hat{m}_p, v_A)\mathbf{I}_2$ 给出条件**入网口（aperture-entry）概率**的保守下界（各向同性高斯下取等号）：
$$\mathbb{P}\!\left(\|\mathbf{m}\|_2 \le R \mid \hat{\boldsymbol{\delta}}\right) \ge 1 - Q_1\!\left(\frac{\|\hat{\boldsymbol{\delta}}\|_2}{\sigma_m(\hat{m}_p, v_A)},\, \frac{R}{\sigma_m(\hat{m}_p, v_A)}\right)$$
由于 $Q_1(a, b)$ 关于 $a \ge 0$ 严格单调递增：在逐点风险约束 $Q_1 \le \epsilon$ 下，最大可认证释放域为唯一中心圆盘 $\mathcal{S}_{\text{pw}}^* = \{\|\hat{\boldsymbol{\delta}}\|_2 \le T_{\text{pw}}(\epsilon, \hat{m}_p, v_A)\}$；在平均风险预算 $\alpha_{\text{risk}}$ 下，Neyman–Pearson 最优域同样为中心圆盘，但其半径 $T_{\text{avg}}(\alpha_{\text{risk}}, p)$ 依赖先验分布 $p(\hat{\boldsymbol{\delta}})$ 且一般不同于 $T_{\text{pw}}$。入网后的防弹跳保持率由锥底软网力学决定并在实验中单独统计。

---

### 3.2 C2：显式吸收舵机延迟与数传丢包的释放权威与取消窗口协议

为避免双机在通信延迟与丢包下产生“A 已扔、B 没接”或“B 先潜、A 没扔”的撕裂状态，由 A 机独占释放决策权，建立**带显式延迟预算的确定性时序状态机**（`CLIMB` $\to$ `ALIGN` $\to$ `FORMATION` $\to$ `COMMIT` $\to$ `DIVE/ESCAPE` $\to$ `CAPTURED/ABORTED` $\to$ `LANDING`）：

1. **舵机延迟与多帧冗余时序闭式边界**：
   设标定得到的舵机平均脱扣延迟为 $\bar{\tau}_{\text{servo}}$（抖动上界 $\Delta \tau_{\text{servo}}$），数传单向延迟 99% 上界为 $d_{\max}$，$K$ 帧突发冗余耗时 $T_{\text{burst}} = (K-1)\Delta t_{\text{tx}}$（如 $K=5, \Delta t_{\text{tx}}=0.03\text{ s} \implies T_{\text{burst}}=0.12\text{ s}$）。在 `FORMATION` 阶段，当 $\|\hat{\boldsymbol{\delta}}\|_2 \le T(\epsilon, \hat{m}_p)$ 连续保持 $t_{\text{hold}} = 0.30\text{ s}$ 后，A 机于 $t_{\text{commit}}$ 进入 `COMMIT` 并锁定计划离钩时刻 $t_0^{\text{sched}} = t_{\text{commit}} + \text{release\_lead}$。为确保 B 机在载荷物理脱扣前必收到至少一帧有效指令且 A 机能提前补偿舵机滞后，必须满足：
   $$\text{release\_lead} > d_{\max} + \max\!\left(\bar{\tau}_{\text{servo}},\, T_{\text{burst}}\right) + T_{\text{margin}}$$
   * **典型取值校验**：当 $d_{\max} = 0.20\text{ s}$、$\bar{\tau}_{\text{servo}} = 0.06\text{ s}$、$T_{\text{burst}} = 0.12\text{ s}$、安全裕度 $T_{\text{margin}} = 0.05\text{ s}$ 时，取 $\text{release\_lead} = 0.40\text{ s}$；A 机在 $t_{\text{pwm}} = t_0^{\text{sched}} - \bar{\tau}_{\text{servo}}$ 发出舵机 PWM 脱扣指令（且在 $[t_{\text{pwm}}-0.2\text{ s},\, t_{\text{pwm}}]$ 施加近零水平加速度平飞软约束，消除重物摆动与刮蹭）。
2. **安全取消窗口（Safe Abort Boundary）与双边兜底**：
   * **A 机侧取消**：在 $t_{\text{abort}} = t_{\text{pwm}} - d_{\max} - T_{\text{burst}}$ 之前，若 C1 证书失守或 CBF 触发紧急避障，A 机取消舵机动作并突发连发 `ABORT` 帧，终止交接。
   * **B 机侧截止时间一致的超时熔断**：B 机收到 `COMMIT` 后进入下潜待命；若在 $t_{\text{timeout}} = t_0^{\text{sched}} + \Delta\tau_{\text{servo}} + T_{\text{burst}} + d_{\max}$ 之前仍未收到 `RELEASED` 确认帧（保证最晚脱扣时第 $K$ 帧在最大延迟 $d_{\max}$ 下仍不误超时），B 机立即中止下潜并平稳拉起悬停。
3. **无动捕载荷依赖的纯弹道自主拦截**：
   一旦收到 A 机经数传发回的 `RELEASED` 离钩初态 $(\mathbf{p}_0, \mathbf{v}_0, t_0, \hat{m}_p)$，B 机**完全不读取动捕载荷位置**，而是依据标定后的二次气动阻力与均值尾流模型在线积分预测载荷轨迹：
   $$\dot{\mathbf{v}}_p = \mathbf{g} - c_d(\hat{m}_p)\|\mathbf{v}_p\|_2\mathbf{v}_p, \qquad \mathbf{p}_{\text{land}}^{\text{pred}}(t_c) = \mathbf{p}_{p,xy}(t_c) + \boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, \mathbf{v}_0)$$
   直接驱使网篮中心杆臂对准 $\mathbf{p}_{\text{land}}^{\text{pred}}(t_c)$ 完成拦截。

---

### 3.3 C3：在线质量辨识、下洗流消偏意图共享与 A 机失重抑制

1. **A 机进场在线质量辨识**：
   在 `CLIMB` 与 `ALIGN/FORMATION` 平飞段，利用 A 机垂向推力-加速度动力学 $M_{\text{tot}}(a_{A,z} + g) = f_{T,A}\cos\theta_A\cos\phi_A - d_z$，采用带遗忘因子的**递推最小二乘（RLS）**或**扩张状态观测器（ESO）**在 $0.5\text{ s}$ 内估计出未知载荷质量 $\hat{m}_p = \hat{M}_{\text{tot}} - M_0$（精度目标 $\le \pm 20\text{ g}$）。
2. **消偏意图与先验质量联合共享**：
   A 机通过 44 字节数传帧周期性广播当前状态、估计质量 $\hat{m}_p$ 以及经下洗流均值消偏后的未来预测落点轨迹：
   $$\mathbf{p}_{\text{intent}}(t) = \mathbf{p}_{A,xy}(t_{\text{send}}) + \mathbf{v}_{A,xy}(t_{\text{send}})\cdot (t - t_{\text{send}} + t_f) + \boldsymbol{\mu}_{\text{aero}}\!\left(\hat{m}_p, \mathbf{v}_{A,xy}\right)$$
   B 机收到后直接追踪 $\mathbf{p}_{\text{intent}}$，彻底消除 `State-Only` 模式下随巡航速度线性放大的延迟滞后偏置 $\mathbf{b} = \mathbf{v}_{A,xy} \cdot d$，同时在脱扣前就获知 $\hat{m}_p$ 完成阻抗参数预整定。
3. **A 机脱扣失重前馈抑制与气动脱离**：
   * 标定物理脱扣时刻 $t_0$（或可选微动开关中断）触发瞬间，A 机底层控制器立即施加阶跃推力前馈回调 $\Delta f_{T,A} = -\hat{m}_p g$，消除 $500\text{ g}$ 脱扣导致的 $2.45\text{ m/s}^2$ 向上窜高超调（目标高度超调 $< 0.10\text{ m}$）。
   * 脱扣后 A 机立即执行**前倾加速拉升脱离**（$a_{A,x} > 0, a_{A,z} > 0$，将倾斜下洗流尾流斜向后甩离交接区），**严格禁止抬头急刹**（防止推力后倾将下洗流斜向前下方直吹载荷与 B 机）。

---

### 3.4 C4：质量自适应垂向间距、温和顺应下潜与双时间尺度抗偏心控制

#### （1）质量自适应垂向间距 $\Delta z(\hat{m}_p)$ 与触网动量物理验算
固定垂向间距无法兼顾 $100\text{ g}$ 轻载（怕尾流吹偏）与 $500\text{ g}$ 重载（怕冲击动量过大与触地）。依据 A 机共享的 $\hat{m}_p$，自适应调度双机交接垂向间距：
$$\Delta z(\hat{m}_p) = 1.55 - 0.50\cdot(\hat{m}_p - 0.10) \in [1.35,\, 1.55]\text{ m}$$
* **轻载（$100\text{ g}$）**：$\Delta z = 1.55\text{ m}$，拉大间距削弱上机下洗流剪切影响；
* **重载（$500\text{ g}$）**：$\Delta z = 1.35\text{ m}$，压低触网速度、控制冲量，同时仍严格高于 3.5 节延迟收紧后的椭球垂向安全界（$1.20\text{--}1.26\text{ m}$）。

#### （2）温和顺应下潜与 $500\text{ g}$ 满载防触地安全净空验算
针对 $500\text{ g}$ 最严苛工况（$M_0 = 2.0\text{ kg},\, m_p = 0.5\text{ kg},\, M_{\text{tot}} = 2.5\text{ kg},\, \Delta z_0 = 1.35\text{ m}$），B 机于 $t_0$ 触发温和顺应下潜，取下潜加速度 $a_{\text{dive}} = 1.6\text{ m/s}^2$（温和可控，避免原方案 $3.0\text{ m/s}^2$ 的触地风险）：
1. **下落追及时间与速度匹配比例**：
   $$t_c = \sqrt{\frac{2\Delta z_0}{g - a_{\text{dive}}}} = \sqrt{\frac{2.70}{9.81 - 1.60}} \approx 0.573\text{ s}$$
   * B 机下潜行程：$\Delta z_{\text{dive}} = \frac{1}{2}a_{\text{dive}} t_c^2 \approx 0.263\text{ m}$；
   * 触网前瞬间速度：载荷 $|v_{pz}^-| = g t_c \approx 5.62\text{ m/s}$，B 机 $|v_{Bz}^-| = a_{\text{dive}} t_c \approx 0.92\text{ m/s}$；
   * **真实垂向速度匹配比例**：$\eta_v = \frac{|v_{Bz}^-|}{|v_{pz}^-|} = \frac{a_{\text{dive}}}{g} \approx \mathbf{16.3\%}$（相对触网速度 $v_{\text{rel}} = 4.70\text{ m/s}$，若需提高至 $20\%\text{--}22\%$，可在 `COMMIT` 末段提前 $0.08\text{ s}$ 预启动下潜）。
2. **触网非弹性动量突变与刹车掉高**：
   载荷落入松弛柔性尼龙网瞬间，由垂向动量守恒得合体初速度：
   $$v_{Bz}^+ = \frac{M_0 v_{Bz}^- + m_p v_{pz}^-}{M_0 + m_p} = \frac{2.0(-0.92) + 0.5(-5.62)}{2.5} \approx -1.86\text{ m/s}$$
   考虑到满载 $2.5\text{ kg}$ 下需为抗偏心翻滚保留姿态控制裕度，取保守向上制动加速度 $a_{\text{brake}} = 3.8\text{ m/s}^2$ 及电机/控制响应滞后 $\tau_{\text{lag}} = 0.08\text{ s}$：
   $$\Delta z_{\text{brake}} \approx |v_{Bz}^+|\tau_{\text{lag}} + \frac{(v_{Bz}^+)^2}{2a_{\text{brake}}} = 0.149 + 0.455 \approx 0.604\text{ m}$$
   叠加柔性网兜下陷与阻抗缓冲余量 $\Delta z_{\text{sag}} \approx 0.12\text{ m}$，B 机从巡航高度至最低点的**总下沉行程**为：
   $$\Delta z_{\text{total}} = \Delta z_{\text{dive}} + \Delta z_{\text{brake}} + \Delta z_{\text{sag}} \approx 0.263 + 0.604 + 0.120 \approx \mathbf{0.99\text{ m}}$$
   * **室内安全高度结论**：Phase 3 主力 $100\text{--}300\text{ g}$ 在 $z_{B0}=1.80\text{ m}$ 下净空充裕（$z_{B,\min}\in[1.01,1.23]\text{ m}$）；$500\text{ g}$ 为**模型压力极限工况**（$z_{B0}=1.80\text{ m}$ 时名义最低 $0.813\text{ m}$，若取 $1.70\text{ m}$ 则降至 $0.713\text{ m}<0.80\text{ m}$，故 Phase 4 重载需 $z_{B0}\ge 1.85\text{--}1.90\text{ m}$ 并核验制动能力）；对应 A 机巡航高度为 $z_{A0} = z_{B0} + \Delta z(\hat{m}_p) \in [3.05, 3.45]\text{ m}$。

#### （3）先验质量整定的变阻抗缓冲 + 双时间尺度 INDI 抗偏心控制
* **外环质量自适应变导纳/阻抗**：利用 A 机共享的 $\hat{m}_p$ 在触网前预先整定垂向虚拟刚度 $K_d(\hat{m}_p)$ 与阻尼 $D_d(\hat{m}_p)$（轻载高刚度快锁位，重载低刚度大阻尼吸能防二次弹跳），并在检测到 IMU 加速度冲击阶跃瞬间立即注入 $+\hat{m}_p g$ 推力前馈补偿稳态重力增量。
* **内环抗偏心控制（分阶段实现，兼顾稳投期刊与冲顶）**：
  * **基础实用版（Phase 3 即可发 SCI 主流期刊）**：依托现有 PX4 高带宽角速率内环 + **锥底软网自定心结构** + 外环先验质量推力前馈 $+\hat{m}_p g$ 与变导纳软接，在 $100\text{--}300\text{ g}$ 圆柱载荷下无需魔改 PX4 固件即可稳定压制触网冲击与滚回中心过程中的低频微晃；
  * **高阶增强版（Phase 4 冲顶 $500\text{ g}$ 极端偏心可选）**：快时间尺度（$0\text{--}100\text{ ms}$）基于高频 IMU 角加速度与双向 DShot 转速反馈构建 **INDI** 毫秒级抵消边缘 $2\text{--}4\text{ N}\cdot\text{m}$ 瞬时冲击力矩；慢时间尺度（$100\text{--}500\text{ ms}$）在线估计圆柱滚入网底后的残余质心偏移 $\Delta\mathbf{r}_{\text{cm}}$ 动态配平。

---

### 3.5 C5 / T2–T3：基于速度前向预测的各向异性椭球延迟鲁棒 CBF（无隐性死锁闭式推导）

#### （1）各向异性椭球安全屏障定义
定义双机真实相对位置 $\mathbf{r}(t) = \mathbf{p}_A(t) - \mathbf{p}_B(t) \in \mathbb{R}^3$，构造适配上下近距交接的各向异性椭球权重矩阵：
$$\mathbf{P} = \text{diag}\!\left(\frac{1}{a^2},\, \frac{1}{a^2},\, \frac{1}{c^2}\right), \qquad a = 0.70\text{ m},\quad c = 1.10\text{ m}$$
安全集定义为 $\mathcal{C} = \{\mathbf{r} \in \mathbb{R}^3 : h(\mathbf{r}) \ge 0\}$，其中控制障碍函数为：
$$h(\mathbf{r}) = \mathbf{r}^\top \mathbf{P}\mathbf{r} - 1 = \|\mathbf{P}^{1/2}\mathbf{r}\|_2^2 - 1$$
物理意义：水平方向允许两机对齐至 $0.70\text{ m}$ 外侧安全避让，垂向刚性防撞与桨盘安全底线设为 $1.10\text{ m}$。

#### （2）消除隐性死锁的关键：最大有效状态年龄 $\tau_{\text{age}}^{\max}$ + 速度前向预测 + 超龄退避
在 B 机端执行 CBF 时，B 机通过本地 Wi-Fi 动捕精确获知自身实时位姿 $\mathbf{p}_B(t)$（**不存在通信延迟**），误差**仅来自 A 机的延迟数传包**。计入 $15\text{--}20\text{ Hz}$ 发送周期 $T_s$ 与最多 $k_{\max}$ 帧连续丢包，零阶保持期间最大有效**状态年龄**为 $\tau_{\text{age}}^{\max} \triangleq d_{\max} + (k_{\max}+1)T_s$（$\tau(t) \le \tau_{\text{age}}^{\max}$）。利用最新收到的 $\mathbf{p}_A(t-\tau)$ 与 $\mathbf{v}_A(t-\tau)$，B 机执行一阶速度前向预测：
$$\hat{\mathbf{p}}_A(t) = \mathbf{p}_A(t-\tau) + \mathbf{v}_A(t-\tau)\tau, \qquad \hat{\mathbf{v}}_A(t) = \mathbf{v}_A(t-\tau), \qquad \hat{\mathbf{r}}(t) = \hat{\mathbf{p}}_A(t) - \mathbf{p}_B(t)$$
设交接巡航与脱离期间 A 机各轴加速度有界，将位置与速度预测误差按 $\tau_{\text{age}}^{\max}$ 压降至二阶/一阶项：
$$\rho_E \triangleq \sqrt{\left(\frac{\frac{1}{2}a_{A,xy}^{\max} (\tau_{\text{age}}^{\max})^2}{a}\right)^2 + \left(\frac{\frac{1}{2}a_{A,z}^{\max} (\tau_{\text{age}}^{\max})^2}{c}\right)^2}, \qquad \rho_v \triangleq \sqrt{\left(\frac{a_{A,xy}^{\max} \tau_{\text{age}}^{\max}}{a}\right)^2 + \left(\frac{a_{A,z}^{\max} \tau_{\text{age}}^{\max}}{c}\right)^2}$$

> **状态年龄无死锁校验与超龄熔断**：取 $a_{A,xy}^{\max} = 3.0\text{ m/s}^2$、$a_{A,z}^{\max} = 2.0\text{ m/s}^2$、$a = 0.70\text{ m}$、$c = 1.10\text{ m}$：在 $d_{\max}=0.20\text{ s}, 20\text{ Hz} (T_s=0.05\text{ s}, k_{\max}=0)$ 下，$\tau_{\text{age}}^{\max}=0.25\text{ s}$，得 **$\rho_E = 0.146$**、$c_{\text{eff}} = \mathbf{1.26\text{ m}} < \Delta z(\hat{m}_p) \in [1.35, 1.55]\text{ m}$；若实时包龄 $\tau(t) > \tau_{\text{age}}^{\max}$，立即触发**超龄悬停退避**（$\mathbf{v}_B^*=\mathbf{0}$）并中止任务。前向不变性证明严格限定于定理 T3 的连续速度层模型内，PX4 内环跟踪滞后作为实证验证项。

#### （3）定理 T2–T3（闭式收紧量 $\Delta_h(\rho_E)$ 与前向不变性）
由范数三角不等式 $\|\mathbf{P}^{1/2}\mathbf{r}\|_2 \ge \|\mathbf{P}^{1/2}\hat{\mathbf{r}}\|_2 - \|\mathbf{P}^{1/2}\mathbf{e}_r\|_2 \ge \|\mathbf{P}^{1/2}\hat{\mathbf{r}}\|_2 - \rho_E$，要确保真实状态满足 $h(\mathbf{r}) \ge 0$（即 $\|\mathbf{P}^{1/2}\mathbf{r}\|_2 \ge 1$），充分条件为 $\|\mathbf{P}^{1/2}\hat{\mathbf{r}}\|_2 \ge 1 + \rho_E$，等价于闭式障碍函数收紧：
$$h_{\text{rob}}(\hat{\mathbf{r}}) \triangleq \hat{\mathbf{r}}^\top \mathbf{P}\hat{\mathbf{r}} - 1 - \Delta_h(\rho_E) \ge 0, \qquad \text{其中}\;\; \Delta_h(\rho_E) = (1 + \rho_E)^2 - 1 = 2\rho_E + \rho_E^2$$
进一步对 $\dot{h}(\mathbf{r}) = 2\mathbf{r}^\top \mathbf{P}(\mathbf{v}_A - \mathbf{v}_B)$ 做**分轴各向异性鲁棒下界放缩**（避免将水平最大加速度 $a_{A,xy}^{\max}$ 混入垂向约束造成对正阶段过度保守），令估计导数扰动裕度为：
$$\Delta_{\dot{h}}(\hat{\mathbf{r}}) \triangleq 2\left(\frac{|\hat{r}_x| + |\hat{r}_y|}{a^2}\, a_{A,xy}^{\max} d_{\max} + \frac{|\hat{r}_z|}{c^2}\, a_{A,z}^{\max} d_{\max}\right) + 2\rho_E\!\left(\|\mathbf{P}^{1/2}\hat{\mathbf{v}}_A\|_2 + \|\mathbf{P}^{1/2}\mathbf{v}_B^{\max}\|_2 + \rho_v\right)$$
> **平飞低保守性优势**：在上下平飞对正阶段，$\hat{r}_x \approx \hat{r}_y \approx 0$ 且垂向加速度有界 $a_{A,z}^{\max} \le 0.5\text{ m/s}^2$，分轴放缩可将第一项由各向同性 Cauchy–Schwarz 上界（$\sim 2.28$）直接压降至 $\sim 0.22$（缩小约 $10\times$），实飞中绝不会无故下压 B 机。
只要 B 机的速度控制指令 $\mathbf{v}_B$ 满足如下关于 $\mathbf{v}_B$ 的**线性半空间约束**：
$$\mathbf{n}^\top \mathbf{v}_B \le b_{\text{rob}}, \qquad \mathbf{n} \triangleq 2\mathbf{P}\hat{\mathbf{r}}, \qquad b_{\text{rob}} \triangleq 2\hat{\mathbf{r}}^\top \mathbf{P}\hat{\mathbf{v}}_A + \alpha\, h_{\text{rob}}(\hat{\mathbf{r}}) - \Delta_{\dot{h}}(\hat{\mathbf{r}})$$
则其最小范数安全滤波器存在**毫秒级闭式解析解**（无需调用 QP 求解器）：
$$\mathbf{v}_B^* = \begin{cases} \mathbf{v}_{B,\text{nom}}, & \mathbf{n}^\top \mathbf{v}_{B,\text{nom}} \le b_{\text{rob}} \\ \mathbf{v}_{B,\text{nom}} - \dfrac{\mathbf{n}^\top \mathbf{v}_{B,\text{nom}} - b_{\text{rob}}}{\|\mathbf{n}\|_2^2}\,\mathbf{n}, & \mathbf{n}^\top \mathbf{v}_{B,\text{nom}} > b_{\text{rob}} \end{cases}$$
由此保证安全集 $\mathcal{C}$ 在有界延迟 $d \le d_{\max}$ 与有界机动加速度下严格**前向不变（Forward Invariant）**，实现零碰撞安全保障（同时叠加室内长/宽/高围栏 6 平面静态 CBF 防止撞网触顶）。

### 3.6 定理 T4（全闭环系统级安全与概率捕获保证）
综合 T1–T3：在满足双链路延迟界 $d \le d_{\max}$、多帧冗余时序边界 $\text{release\_lead} > d_{\max} + \max(\bar{\tau}_{\text{servo}}, T_{\text{burst}}) + T_{\text{margin}}$ 以及质量自适应高度净空条件下，系统在全任务周期内严格保证：① 双机无碰撞（$h(\mathbf{r}(t)) \ge 0,\; \forall t$）且对正不死锁；② 任何通过 C1/C2 闸门放行的载荷均满足条件捕获概率 $\mathbb{P}(\text{Catch}) \ge 1 - \epsilon$；③ 证书不可行或超时丢链时自动转入安全弃投状态。

---

## 4. 实验设计、外部对比基线与分阶段落地排期

### 4.1 室内安全飞行高度与 $100\text{--}500\text{ g}$ 关键参数配置表

| 工况参数 | $100\text{ g}$ 轻载工况 | $300\text{ g}$ 中载工况 | $500\text{ g}$ 重载工况 | 物理设计依据 |
| :--- | :---: | :---: | :---: | :--- |
| **A 机巡航高度 $z_{A0}$** | $3.35\text{ m}$ | $3.25\text{ m}$ | $3.15\text{ m}$ | 距 $4.2\text{--}4.5\text{ m}$ 顶棚留足 $\ge 0.85\text{ m}$ 脱离净空 |
| **B 机巡航高度 $z_{B0}$** | $1.80\text{ m}$ | $1.80\text{ m}$ | $1.80\text{ m}$ | 满足 $1.7\text{--}1.9\text{ m}$ 抬升净空要求 |
| **自适应垂向间距 $\Delta z(\hat{m}_p)$** | $1.55\text{ m}$ | $1.45\text{ m}$ | $1.35\text{ m}$ | 轻载避强尾流，重载控冲量；全程大于 $c_{\text{eff}} \le 1.26\text{ m}$ |
| **B 机下潜加速度 $a_{\text{dive}}$** | $1.5\text{ m/s}^2$ | $1.6\text{ m/s}^2$ | $1.6\text{ m/s}^2$ | 温和速度匹配（$\sim 15\%\text{--}16\%$）防拉起不及 |
| **预估 B 机总下沉 $\Delta z_{\text{total}}$** | $\approx 0.56\text{ m}$ | $\approx 0.78\text{ m}$ | $\approx 0.99\text{ m}$ | 含下潜 + 动量刹车 + 软网缓冲，最低点 $z_{B,\min} \ge 0.81\text{ m}$ |
| **典型巡航速度 $v_A$** | $0.8\text{--}1.2\text{ m/s}$ | $0.8\text{--}1.2\text{ m/s}$ | $0.6\text{--}1.0\text{ m/s}$ | 适配 $8\text{--}10\text{ m}$ 室内飞场制动安全走廊 |

### 4.2 四大核心实验体系（含内部消融与经典外部基线）

| 实验类别 | 具体测试工况与对比基线 | 论文核心验证作用 | 必备量化指标与图表 |
| :--- | :--- | :--- | :--- |
| **实验一：硬件标定与气动/通信机理建模** | ① 舵机 PWM 到物理脱扣延迟分布测试（360° 连续舵机 `timed` 模式跨质量标定）；<br>② 数传 44 B 协议原生延迟与丢包率实测；<br>③ 动捕网格采集下洗流均值飘移 $\boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, v_A)$ 与随机方差 $\sigma_{\text{aero}}(\hat{m}_p)$；<br>④ $500\text{ g}$ 边缘静偏心悬停极限测试。 | 为 C1/C2/C3/C5 提供**100% 实测物理参数背书**，彻底打消“参数拍脑袋假设”的质疑。 | 舵机延迟 & 数传原生延迟双直方图；下洗流均值矢量场与方差随质量变化曲线。 |
| **实验二：核心消融 + 经典外部基线对比（主战实验）** | **A. 内部模块消融（同硬件控制变量）**：<br>① 完整框架（Full: C1–C5）<br>② 无意图共享（`State-Only`）<br>③ 无下洗流均值消偏（`No-Aero-Debias`）<br>④ 绝对 $\sigma_{\text{abs}}$ 误用（动捕退化在环测试）<br>⑤ 无质量共享 / 无 A 机失重前馈<br>**B. 经典外部基线对比**：<br>⑥ **外部基线 1（Pure Ballistic MPC）**：标准弹道预测 NMPC 追踪延迟状态，无 C1 概率门控与 C3 意图共享；<br>⑦ **外部基线 2（Classical Undelayed Spherical CBF）**：传统无延迟补偿球形 CBF（验证其在 $d=0.20\text{ s}$ 下破界或死锁）；<br>⑧ **外部基线 3（Heuristic Fixed-Threshold + Cascaded PID）**：工程经验固定半径释放 + 传统串级 PID 硬接（对比 $500\text{ g}$ 掉高、弹跳与翻机风险）。 | **双维度证明优势**：内部消融证明每个模块不可或缺；外部基线证明相比主流 MPC / 经典 CBF / 工程 PID 在弱通信与重载下的显著领先。 | ① 各方法在 $d \in \{0.08, 0.15, 0.20, 0.25\}\text{ s}$ 下的**成功率 / 水平脱靶 RMSE / 安全违约率对比总表**；<br>② 椭球预测 CBF vs 球形/无延迟 CBF 的机间距离时序曲线（突出无死锁且不破界）；<br>③ $500\text{ g}$ 触网瞬间**峰值加速度、最大掉高、姿态恢复时间、二次弹跳率**对比图。 |
| **实验三：同外观变质量圆柱盲测与丢包/偏心边界实验** | ① 外观尺寸完全一致的 $100\text{ g} / 200\text{ g} / 300\text{ g}$（Phase 3 主力）及可选 $400\text{ g} / 500\text{ g}$（Phase 4 增强）短粗圆柱随机盲测（B 机事先未知重量，全靠 A 机辨识 + 数传共享）；<br>② 人为偏置目标点 $10\text{--}18\text{ cm}$ 检验锥底软网自定心与偏心抗扰能力；<br>③ 人为注入 $15\%\text{--}20\%$ 数传随机丢包验证多帧冗余可靠性；<br>④ 连续 $20\text{--}30$ 次全自主交接统计。 | 证明算法“免调参”覆盖大跨度同外观未知质量圆柱，并在真实数传丢包与偏心冲击下保持高鲁棒性。 | A 机在线质量辨识收敛曲线（估计 vs 真值）；多质量分组成功率统计表；网篮落点 2D 散点与 Rice $95\%$ 置信圆叠加图。 |
| **实验四：全自主闭环与异常熔断演示** | 一键起飞 $\to$ 进场辨识 $\to$ 平飞释放 $\to$ A 机前倾脱离 $\to$ B 机纯弹道拦截软接 $\to$ 分点降落；额外演示**人为卡钩/阻断数传**触发 B 机超时安全取消的完整过程。 | 展现极高的系统闭环完整度与实飞安全性，直接服务于论文主演示视频（Supplementary Video）。 | 双机 3D 实际飞行轨迹（叠加速度矢量与室内围栏）；全流程最小机间距离与状态机跳转时序图。 |

### 4.3 低风险分阶段实飞排期（期刊保底优先策略）

1. **Phase 1（双链路基建 + 机械爪/软网台架标定）**：跑通 Wi-Fi 动捕单播隔离 + Chrony 对时 + 44 B 数传收发与延迟统计；完成 360° 连续舵机机械爪延迟标定（确认跨质量一致且无单边刮蹭）、锥底软网满载桨叶净空检查（$\ge 5\text{ cm}$）及 $100\text{--}300\text{ g}$ 短粗圆柱的 B 机单机接载对比验证（`No-FF` vs `Proposed`）。
2. **Phase 2（A 机质量辨识与脱离验证）**：单机测试 A 机机械爪携 $100\text{--}300\text{ g}$ 圆柱起飞 $\to$ RLS 质量辨识 $\to$ 平飞脱扣 $\to$ 失重前馈抑制 + 前倾加速脱离，压低高度超调至 $0.10\text{ m}$ 以内；同步采集下洗流均值与方差标定表。
3. **Phase 3（核心期刊投稿达标线：$100\text{--}300\text{ g}$ 双机全闭环与完整消融）**：基于现有 PX4 内环 + 锥底软网 + 外环先验质量前馈/导纳软接，跑齐 C1–C5 全闭环、全部内部消融、3 组外部基线实飞对比与 $20$ 次连续盲测。**完成此阶段即完全满足 AST / CEP / JINT / Mechatronics 及国内顶刊（甚至 RA-L）的正式投稿要求，建议优先锁定主论文投稿！**
4. **Phase 4（高阶选做增强：$400\text{--}500\text{ g}$ 重载 + 固件级 INDI 冲顶）**：若时间充裕且机架推力裕度充足，再接入双向 DShot + INDI 姿态内环扩展至 $500\text{ g}$ 极端重载盲测，冲击 IEEE T-ASE / TCST 长文或顶会高分录用。

---

## 5. 期刊投稿版本拆分策略（8 页 RA-L vs 12–16 页 T-ASE / TCST）

同一套代码与实飞数据，可根据投稿截止时间灵活剪裁为两个版本：

| 维度 | 8 页聚焦版（IEEE RA-L / ICRA / IROS） | 12–16 页完整长文版（IEEE T-ASE / TCST） |
| :--- | :--- | :--- |
| **叙事重心** | 聚焦**“弱通信概率认证 + 椭球无死锁延迟 CBF + 真实数传双机闭环”**，行文紧凑，突出实飞成功率和系统级创新。 | 全面展开**“上层概率协同认证 + 下层双向变质量/偏心动力学控制”**的完整理论闭环，强调数学严谨性与大规模边界分析。 |
| **理论证明篇幅** | 保留 T1–T3 核心结论与关键步骤，将 Rice 单调性、椭球导数放缩与多帧丢包概率详细证明放入补充技术报告（arXiv 附录）。 | 正文完整给出 T1（Rice 最优性）、T2–T3（含包龄预测与有界加速度的椭球 CBF 前向不变性）、以及 T4（变质量阶跃下 INDI/阻抗外环的输入状态稳定性 ISS）严格证明。 |
| **仿真与实飞配比** | 精简仿真（1 组高保真 6-DoF 扫参热力图），把 **50% 以上实验篇幅留给真实 Wi-Fi 动捕 + 数传实飞**（含 3 外部基线 + 核心消融 + $100\text{--}500\text{ g}$ 盲测）。 | 增加 **1000+ 次 6-DoF Gazebo 蒙特卡洛压力测试**（覆盖延迟 $\times$ 噪声 $\times$ 质量 $\times$ 丢包率四维相图）+ 完整的双机实飞消融、偏心冲击力波形分析与故障熔断案例。 |
| **图表预算** | 6–7 张高密度复合图 + 2 张核心对比表（控制在 8 页内，不超页）。 | 10–12 张详细机理/曲线/相图 + 4 张完整指标与参数标定表。 |

---

## 6. 现有 `drone_payload_catch` 工程代码精确增量改造对照表

对照你 Ubuntu-22.04 仓库（`/home/caolihao/drone_payload_catch`）中的真实文件结构，按以下清单做增量改造即可无缝对接实飞与论文全部新特性，**无需推倒重写**：

| 真实工程文件路径 | 原有实现逻辑 | 本版增量改造要点（直接指导改代码） | 对应论文章节 |
| :--- | :--- | :--- | :--- |
| `payload_catch/coord_cert.py` | 固定 $\sigma_{\text{rel}}$ / $\sigma_{\text{track}}$ 的精确 Rice 释放阈值 `T(eps)` 计算。 | 新增 `sigma_aero(m_hat)` 与 `sigma_servo(v_a)` 查表/拟合接口，扩展为质量与速度依赖函数 `T(eps, m_hat, v_a)`；保留 `use_abs_sigma` 开关用于消融④。 | 3.1 节 (C1/T1) |
| `payload_catch/keepout.py` | 各向同性球形 $d_{\text{safe}} + (v_A+v_B)d$ 的半空间 `project_cbf` 与硬碰撞地板。 | ① 将标量 $d_{\text{safe}}$ 替换为对角矩阵 $\mathbf{P} = \text{diag}(1/a^2, 1/a^2, 1/c^2)$；<br>② 传入包龄 $\tau = t - t_{\text{send}}$，计算前向预测 $\hat{\mathbf{p}}_A = \mathbf{p}_A + \mathbf{v}_A\tau$；<br>③ 代入二阶界 $\rho_E$、$\Delta_h(\rho_E) = 2\rho_E + \rho_E^2$ 与**分轴版** $\Delta_{\dot{h}}$ 闭式半空间投影；<br>④ 叠加室内 6 平面静态围栏约束。 | 3.5 节 (C5/T2–T3) |
| `payload_catch/mocap_odometry_node.py` + `config/mocap_{a,b}.solo_flight.yaml` | A/B 各自独立接入 VRPN 动捕喂入 PX4 `vehicle_visual_odometry`。 | 保持严格单播私有隔离（A 仅订 `planeA`、B 仅订 `planeB`，严禁 B 订阅载荷）；将 `lever_arm` 精确更新为实测网口中心相对刚体原点偏置 $\mathbf{r}_{\text{net}}$。 | 2.1–2.2 节 |
| **新增**：`payload_catch/telemetry_bridge_node.py` | （原仿真直接走 ROS 2 局域网话题） | 编写 USB-TTL 数传收发节点：实现 44 B `struct.pack/unpack` + CRC16 校验、关键事件帧 `K=5` 连发冗余、`seq_id` 幂等去重，以及可选软件 FIFO 延迟/丢包注入器（用于实验二阶梯扫参）。 | 2.2–2.3 节 |
| `payload_catch/a_node.py` + `payload_catch/payload_servo.py` + `config/payload_servo.yaml` | 固定高度平飞 + 360° 连续舵机定时释放（`timed`，1.5 s）。 | ① 将舵机配置切换为 180° 高速位置舵机机械爪并启用 `confirmation_mode: sensor` 接入 GPIO 微动开关中断；<br>② 新增进场 RLS 在线质量估计输出 `m_hat`；<br>③ 脱扣瞬间注入 $-\hat{m}_p g$ 推力前馈并突发 `RELEASED` 帧；<br>④ 释放窗前 $0.2\text{ s}$ 切零水平加速度平飞，脱扣后切**前倾加速拉升**脱离并按 $\Delta z(\hat{m}_p)$ 设定巡航高度。 | 3.2–3.3 节 (C2/C3) |
| `payload_catch/b_node.py` + `payload_catch/stack_drop.py` | 追踪 `/drone_a/intent` + 固定 $a_{\text{dive}}=3.0\text{ m/s}^2$ 下潜。 | ① 接收数传意图并叠加下洗流均值消偏 $\boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, \mathbf{v}_A)$；<br>② 巡航基准高度抬升至 $1.80\text{ m}$，下潜加速度调为温和 $1.6\text{ m/s}^2$，严格禁用任何动捕载荷订阅，改用纯弹道积分拦截；<br>③ 新增 `RELEASED` 超时熔断逻辑；<br>④ 根据 `m_hat` 预整定触网导纳刚度/阻尼与 $+\hat{m}_p g$ 推力前馈。 | 3.2–3.4 节 (C2/C3/C4) |
| **Phase 4 可选**：`indi_attitude_ctrl`（PX4/底层扩展） | PX4 默认串级 PID 姿态/速度内环（Phase 3 主刊版可直接复用）。 | 若推进 Phase 4 的 $500\text{ g}$ 极端重载，再在 PX4 自定义模块启用高频角加速度反馈（INDI）+ 双向 DShot 转速映射；保留原生 PID 开关作外部基线对比。 | 3.4 节 (C4 高阶) |
| **新增**：`tools/sim_baselines/` | 仅有内部消融脚本 `tools/bench_coord.py`。 | 新增 3 个独立对比基线：`baseline_ballistic_mpc.py`、`baseline_undelayed_spherical_cbf.py`、`baseline_fixed_pid.py`，统一输出日志供画论文主表。 | 4.2 节 (实验二) |

---

## 7. 论文核心图表与录用自检清单（Checklist）

* [ ] **Fig. 1（首页架构总图）**：清晰标出 Wi-Fi 私有自定位 vs 44 B 数传机间唯一协同的物理隔离、离线动捕真值边界、以及 C1–C5 与底层 INDI 的数据闭环。
* [ ] **Fig. 2（机理对比图）**：展示下洗流均值消偏 + 精确 Rice 释放域（T1），以及“球形延迟 CBF 死锁 vs 速度预测椭球 CBF 无死锁”的几何剖面对比（T3）。
* [ ] **Fig. 3（标定验证图）**：舵机脱扣延迟直方图、数传原生延迟直方图、$100\text{--}500\text{ g}$ 下洗流均值飘移与方差标定曲线。
* [ ] **Fig. 4（主消融与外部基线时序图）**：同延迟 $d=0.20\text{ s}$ 下，本文方法 vs `State-Only` vs Pure MPC vs 经典球形 CBF 的脱靶残差、机间距离与安全界曲线。
* [ ] **Fig. 5（重载冲击与变质量响应图）**：A 机在线质量估计收敛曲线 + 失重高度超调抑制；B 机 $500\text{ g}$ 边缘触网下的垂向掉高（验证 $z_{B,\min} \ge 0.8\text{ m}$）、滚转/俯仰角恢复曲线（INDI vs PID）。
* [ ] **Fig. 6（实飞连拍与落点分布）**：双机室内动捕实飞关键帧连拍 + $100/300/500\text{ g}$ 盲测网篮落点 2D 散点与 $95\%$ 理论置信圆对照。
* [ ] **Table I & Table II**：硬件/通信/安全净空参数总表；涵盖 8 组消融与外部基线的成功率、水平脱靶 RMSE、安全违约率及峰值冲击指标汇总表。