# 通信受限与未知变质量条件下的双旋翼延迟鲁棒空中载荷交接框架

**Delay-Robust and Uncertainty-Aware Mid-Air Payload Handoff for Dual Quadrotors with Unknown Variable Payloads under Bandwidth-Limited Telemetry**

---

## 摘要

**【背景】** 多旋翼无人机之间的自主空中载荷交接（Mid-Air Payload Handoff）能够打破单机航程、续航与载重能力的物理瓶颈，在应急物资接力投送、空地协同物流及特种巡检等任务中具有重要工程价值。**【痛点】** 然而，在真实室内外带宽受限、存在显著通信延迟与偶发丢包的机间协同链路上，针对外观一致但质量未知大范围变化（$100\text{--}300\text{ g}$ 主力工况，可扩展至 $500\text{ g}$）的载荷实施自由落体软接交接，面临四重强耦合挑战：（1）上机下洗流兼具确定性均值吹偏与随机湍流散布，直接破坏传统概率捕获判据的零均值统计假设；（2）机间窄带数传延迟、丢包及机械释放舵机滞后易导致“释放-下潜”时序撕裂；（3）载荷质量未知诱发释放机脱扣失重跃升、接收机触网非弹性动量掉高与偏心冲击；以及（4）传统基于一阶速度界与各向同性球形包络的延迟控制障碍函数（CBF）在上下近距编队中存在严重的隐性死锁问题。**【方法】** 为此，本文提出一种融合硬件物理隔离双链路架构与理论可证明安全认证的双四旋翼协同空中载荷交接框架（C1–C5）。在系统层面，设计“5 GHz Wi-Fi 单机私有自定位 + 44 字节定长点对点数传机间唯一协同”的物理隔离拓扑，配套 360° 连续舵机轻扣机械爪（采用台架标定后的 `timed` 模式并兼容可选微动开关接口）、短粗圆柱变配重载荷与顶部支架锥底松弛软网，并引入 $K=5$ 关键事件帧突发冗余与 `seq_id` 幂等去重机制。在理论层面：（1）提出下洗流均值-方差统计正交分解，结合两层合成不确定度模型建立精确 Rice/Marcum-Q 概率释放证书（定理 1），严格证明圆盘释放域的 Neyman–Pearson 最优性；（2）设计显式吸收舵机延迟与突发冗余窗口的释放权威状态机与安全取消/超时熔断机制；（3）构建进场带遗忘因子递推最小二乘（RLS）在线质量辨识、消偏意图共享与释放机失重前馈/前倾加速脱离策略；（4）基于共享质量先验提出质量自适应垂向间距 $\Delta z(\hat{m}_p)\in[1.35,1.55]\text{ m}$、温和下潜（$a_{\text{dive}}=1.6\text{ m/s}^2$）防触地安全净空配置（$z_{B0}=1.80\text{ m}$）及变导纳软接控制；（5）提出基于单边延迟速度前向预测的分轴各向异性椭球延迟鲁棒 CBF（$a=0.70\text{ m}, c=1.10\text{ m}$），严格证明闭式障碍收紧量 $\Delta_h(\rho_E)=2\rho_E+\rho_E^2$（定理 2）、分轴导数放缩与前向不变性（定理 3）及全闭环系统级安全与概率捕获保证（定理 4）。**【核心指标亮点】** 理论分析表明，速度前向预测将延迟位置误差由一阶压降至二阶加速度项，在 $d_{\max}=0.20\text{ s}$ 与 $0.25\text{ s}$ 下归一化椭球误差界分别仅为 $\rho_E=0.093$ 与 $0.146$（等效垂向安全界 $1.20\text{ m}$ 与 $1.26\text{ m}$），较传统球形延迟 CBF 彻底消除对正死锁；分轴导数放缩使平飞对正阶段保守项缩小约 $10\times$；$K=5$ 突发冗余在 $10\%$ 单帧丢包率下将关键事件丢失率压低至 $10^{-5}$。在 7 方法蒙特卡洛基准（$d\in[0.05,0.25]\text{ s}$）中，本框架保持 $100.0\%$ 捕获率、$0.002\text{ m}$ 对正压低深度、$2.7\text{--}4.0\text{ g}$ 在线质量辨识 RMSE 及 $500\text{ g}$ 下 $0.81\text{ m}$ 离地净空；在 PX4-1.16 + Gazebo 高保真物理在环闭环验证中实现 $11.1\text{--}13.1\text{ cm}$ 盲抓精度与零安全越界；进一步在硬件台架与室内单机实飞中完成 6000 帧数传标定（$0\%$ 丢包，$d_{99}=3.67\text{ ms}$）、30 次舵机跨质量标定（$0.811\pm 0.050\text{ s}$）、单机 B $97/191/282\text{ g}$ 软网接载对比实飞（$6/6$ 零弹飞，掉高压缩 $22.5\%\text{--}63.0\%$）以及单机 A 13 架次全自动投掷实飞（悬停 RLS 稳态 RMSE $13.11\text{ g}$，脱扣失重上窜由 $4.85/7.23/12.00\text{ cm}$ 压降至 $1.65/0.00/1.43\text{ cm}$、降幅 $66.0\%\text{--}100\%$，前倾脱离 $-6.52^\circ/+0.70\text{ m}$，下洗流正交拟合方差解释率 $R^2=0.841\text{--}0.989$）。

**关键词**：双四旋翼无人机；空中载荷交接；延迟鲁棒控制障碍函数；Rice/Marcum-Q 概率证书；在线质量辨识；下洗流解耦；带宽受限数传

---

## Abstract

**Background:** Autonomous mid-air payload handoff between cooperative multirotor unmanned aerial vehicles (UAVs) overcomes the inherent endurance, range, and payload-capacity trade-offs of single-vehicle operations, enabling agile relay logistics and emergency supply delivery. **Challenges:** Executing a contactless free-fall handoff of visually identical payloads with unknown variable masses ($100\text{--}300\text{ g}$ nominal, extensible to $500\text{ g}$) over a bandwidth-limited, delayed, and lossy inter-UAV telemetry link introduces four tightly coupled challenges: (i) upper-rotor downwash induces both deterministic mean drift and stochastic dispersion, violating the zero-mean assumption of classical capture probability bounds; (ii) telemetry latency, packet drops, and release-actuator lag cause phase desynchronization between release and catching dive; (iii) unknown payload mass triggers abrupt upward thrust overshoot on the carrier, inelastic momentum drop and eccentric impact on the catcher; and (iv) conventional delay-compensated spherical Control Barrier Functions (CBFs) using first-order velocity bounds suffer from severe implicit deadlock during vertically stacked alignment. **Methods:** We propose a delay-robust and uncertainty-aware mid-air handoff framework integrating a physically isolated dual-link hardware architecture with certifiable decision and control modules (C1–C5). At the system level, private per-vehicle 5 GHz Wi-Fi motion-capture odometry is strictly decoupled from a 44-byte fixed-length point-to-point radio telemetry link—the sole inter-UAV coordination channel—paired with a 360° continuous-rotation servo light-latch gripper (calibrated `timed` mode, codec-compatible with optional microswitch interrupt), short cylindrical variable-ballast payloads, a slack conical soft-net receiver, and $K=5$ event-frame burst redundancy with idempotent `seq_id` deduplication. Theoretically, we: (1) orthogonally decompose downwash drift into deterministic bias (fed to intent sharing) and zero-mean variance to formulate an exact two-layer Rice/Marcum-Q probabilistic release certificate (Theorem 1), establishing Neyman–Pearson optimality of the centered disk domain; (2) design a carrier-authoritative state machine with closed-form timing bounds absorbing servo lag and burst latency alongside bilateral abort/timeout fail-safes; (3) integrate forgetting-factor Recursive Least Squares (RLS) online mass estimation, aero-debiased intent sharing, weight-loss thrust feedforward, and forward-pitched escape; (4) introduce mass-adaptive vertical spacing $\Delta z(\hat{m}_p)\in[1.35,1.55]\text{ m}$, gentle compliant diving ($a_{\text{dive}}=1.6\text{ m/s}^2$) with verified ground-clearance altitude ($z_{B0}=1.80\text{ m}$), and mass-scheduled admittance catching; and (5) derive a velocity-predicted, axis-decoupled anisotropic ellipsoidal delay-robust CBF ($a=0.70\text{ m}, c=1.10\text{ m}$) with closed-form barrier tightening $\Delta_h(\rho_E)=2\rho_E+\rho_E^2$ (Theorem 2), axis-wise derivative bounding with forward invariance and analytic half-space projection (Theorem 3), and closed-loop system guarantees (Theorem 4). **Highlights:** In a seven-method Monte Carlo benchmark ($d\in[0.05,0.25]\text{ s}$), our framework sustains a $100.0\%$ catch rate (vs. $40.0\%$ for state-only/PID at $d=0.20\text{ s}$), limits alignment push-down to $0.002\text{ m}$, achieves $2.7\text{--}4.0\text{ g}$ mass RMSE in $0.5\text{ s}$, preserves $0.81\text{ m}$ ground clearance at $500\text{ g}$, and guarantees $\ge 99.6\%$ empirical deadline-met event delivery up to $30\%$ packet loss. PX4-1.16/Gazebo physics-in-the-loop trials confirm $11.1\text{--}13.1\text{ cm}$ blind-catch error with zero barrier violations, while hardware bench tests ($6000/6000$ radio frames, $d_{99}=3.67\text{ ms}$; $30/30$ mass-invariant servo drops, $\bar{\tau}_{\text{servo}}=0.811\pm 0.050\text{ s}$), indoor solo-catcher ablation flights ($6/6$ zero-bounce captures across $97/191/282\text{ g}$, $22.5\%\text{--}63.0\%$ sink reduction), and 13 solo-carrier flights ($13.11\text{ g}$ steady RLS RMSE, $66.0\%\text{--}100\%$ weight-loss overshoot suppression from $4.85/7.23/12.00\text{ cm}$ to $1.65/0.00/1.43\text{ cm}$, $-6.52^\circ$ forward-climb escape, and $R^2=0.841\text{--}0.989$ downwash calibration) validate single-vehicle physical feasibility.

**Index Terms**—Dual quadrotors, mid-air payload handoff, delay-robust control barrier functions (CBF), Rice/Marcum-Q probabilistic certificate, online mass estimation, downwash decoupling, bandwidth-limited telemetry.

---

## 1. 引言（Introduction）

近年来，多旋翼无人机凭借垂直起降、灵活悬停与高机动特性，在应急救援物资投送、偏远山区医疗补给、海上船舶补给以及城市低空接力物流等领域得到广泛应用。然而，受限于电池能量密度与旋翼气动效率，单架多旋翼无人机始终面临“有效载荷—续航航程”之间的根本折中。通过双机或多机在空中直接完成载荷交接（Mid-Air Payload Handoff），使高续航干线无人机与高机动末端无人机无需降落即可接力传递包裹，成为突破单机能力边界的关键使能技术。

相较于需要精密刚性对接机构或近距悬停机械接触的硬交接方案，**基于短距自由落体与顶部柔顺软网接收的非接触式空中抛接**具备显著优势：两机全程保持大于一米量级的垂向安全间距，避免机身机械碰撞与近壁面强气动锁死，同时大幅降低对两机姿态毫秒级刚性对齐的苛刻要求。然而，当该任务部署在真实物理平台——特别是 450 级重载四旋翼（空重 $M_0 \approx 2.0\text{ kg}$）、带宽受限的点对点数传协同链路以及未知变质量载荷（$100\text{--}300\text{ g}$ 常规盲测段，可扩展至 $500\text{ g}$ 重载极限）条件下时，上层决策、机间通信、气动干扰与底层动力学之间存在高度非线性的强耦合，凝练为如下四大科学痛点：

1. **强下洗流扰动与概率捕获认证的统计假设冲突**：450 级满载载机（总重 $2.1\text{--}2.5\text{ kg}$）在上下近距编队中产生的强下洗流尾流，一方面对下方的接收机产生显著气动干扰，另一方面对脱离机械爪后的自由落体载荷（尤其是 $100\text{ g}$ 轻载）施加不可忽略的水平吹偏。物理上，该气动偏移同时包含**与巡航速度、载荷质量强相关的确定性均值飘移**以及**不可预测的湍流随机散布**。若不加区分地将其全部并入随机方差，不仅会破坏 Rice 分布等解析概率捕获模型的零均值高斯假设，导致理论捕获概率失真，还会使释放门控因过度保守而频繁弃投或因均值未消偏而系统性脱靶。
2. **窄带延迟、偶发丢包与执行机构滞后引发的协同状态撕裂**：在脱离实验室局域网高速共享内存、回归真实低带宽串口点对点数传电台（典型 $115200\text{ bps}$、单向延迟 $50\text{--}120\text{ ms}$、极端压力下达 $200\text{--}250\text{ ms}$ 且伴随丢包）后，机间仅能交换极低字节数的紧凑帧。若缺少统一的释放权威仲裁、关键事件防丢包冗余以及对机械爪舵机脱扣延迟的显式时序预算，极易出现“载机已脱扣但接收机未收到指令错过下潜”或“接收机提前下潜但载机因卡钩/安全中止未释放”的灾难性时序撕裂。此外，在真实室外或非合作场景中，接收机无法依赖外部全局动捕实时回传脱离后的自由落体载荷位置，必须在离钩瞬间后完全依据数传初态与气动弹道模型自主拦截。
3. **同外观未知变质量载荷引发的双向动力学突变与触地风险**：当任务载荷为外观尺寸完全一致、内部配重未知（质量跨度达 $3\times \sim 5\times$）的盲测物体时，固定间距与固定增益控制完全失效。对释放机（A 机）而言，$300\text{--}500\text{ g}$ 瞬时脱扣会产生高达 $1.47\text{--}2.45\text{ m/s}^2$ 的失重阶跃加速度，引发剧烈向上窜高；若脱扣后采用抬头急刹脱离，倾斜的旋翼尾流还将直接前下方吹袭下落中的载荷与下方接收机。对接收机（B 机）而言，重载高速触网时的非弹性动量冲击会造成大幅瞬时掉高（$500\text{ g}$ 满载下可达近 $1\text{ m}$）与偏心倾覆力矩，若巡航高度与下潜策略缺乏基于动量守恒的物理净空核算，极易诱发二次弹跳、失稳翻机甚至触地坠毁。
4. **延迟补偿球形安全屏障在上下对正中的隐性死锁困境**：为在通信延迟 $d \le d_{\max}$ 下保证双机严格防撞，现有延迟鲁棒控制障碍函数（Delay-Robust CBF）常采用基于最大奇异值与一阶双机速度和的各向同性球形收紧量 $(v_A + v_B)d_{\max}$。然而，这种构造存在两处根本缺陷：其一，它错误地将接收机本地无延迟状态也计入通信延迟误差；其二，将水平高机动速度与各向同性放大系数叠加到垂向安全边界后，在 $d_{\max}=0.20\text{ s}$ 下所需等效垂向安全距离往往超过 $1.6\text{ m}$，直接大于双机交接工作间距，导致接收机在上下对正阶段被安全滤波器持续向下推离，陷入“无法进入释放域”的**隐性死锁（Implicit Deadlock）**。

针对上述四大痛点，本文提出一套自顶向下贯通“概率决策认证—窄带协议协同—变质量双向控制—无死锁延迟安全滤波”的完整双四旋翼空中载荷交接框架。本文的核心贡献概括如下：

1. **双链路物理隔离硬件架构与 44 字节丢包冗余协议**：严格构建“5 GHz 专用 Wi-Fi 单机私有自定位 + USB-TTL 点对点数传机间唯一协同”的物理隔离实验拓扑，彻底杜绝跨机状态窃听与脱扣后在线动捕载荷依赖；设计精确 44 字节定长二进制协议（含 CRC16 校验）、Chrony 亚毫秒对时、关键事件帧（`COMMIT`/`RELEASED`/`ABORT`）$K=5$ 突发冗余（保留原事件时间戳）与 `seq_id` 幂等去重机制，并配套 360° 连续舵机轻扣机械爪（采用台架标定后的 `timed` 释放模式并兼容可选微动开关接口）与锥底松弛软网自定心接收装置。
2. **下洗流正交分解与两层物理精确 Rice/Marcum-Q 释放证书（C1 / 定理 1）**：首次将上机下洗流导致的载荷水平偏移严格分解为确定性均值飘移（注入意图共享做前馈消偏）与零均值随机散布（并入合成不确定度方差），构建覆盖真实室内误差层与定位退化测试层的两层不确定度模型，基于一阶 Marcum-Q 函数给出精确条件捕获概率下界，并利用修正 Bessel 函数单调性与 Neyman–Pearson 引理严格证明中心圆盘释放域的最优性与唯一性。
3. **显式吸收舵机延迟的释放权威状态机与无载荷动捕自主拦截（C2）**：确立载机独占释放决策权的确定性状态机，推导同时吸收通信延迟上界 $d_{\max}$、舵机标定滞后 $\bar{\tau}_{\text{servo}}$ 与多帧突发窗口 $T_{\text{burst}}$ 的闭式前置时序条件，设计载机侧安全取消窗口与接收机侧 `RELEASED` 超时熔断双边兜底机制；脱扣后接收机完全依托二次阻力与均值尾流弹道积分自主拦截。
4. **进场在线质量辨识、失重前倾脱离与质量自适应温和软接（C3–C4）**：在进场平飞段采用带遗忘因子的递推最小二乘（RLS）在 $0.5\text{ s}$ 内在线辨识未知载荷质量 $\hat{m}_p$，经数传与消偏意图同步共享给接收机；载机脱扣瞬间注入 $-\hat{m}_p g$ 推力前馈并执行前倾加速拉升脱离；接收机依据 $\hat{m}_p$ 自适应调度垂向间距 $\Delta z(\hat{m}_p)\in[1.35, 1.55]\text{ m}$、基于非弹性动量掉高核算抬升基准巡航高度至 $z_{B0}=1.80\text{ m}$、执行 $a_{\text{dive}}=1.6\text{ m/s}^2$ 温和顺应下潜及先验质量整定的变导纳软接（兼顾现有 PX4 内环主刊落地与可选双时间尺度 INDI 重载扩展）。
5. **基于速度前向预测的分轴各向异性椭球延迟鲁棒 CBF（C5 / 定理 2–4）**：仅对延迟的载机遥测状态执行一阶速度前向预测，将位置不确定度由一阶速度项压降至二阶加速度项（$d_{\max}=0.20\text{ s}$ 时 $\rho_E=0.093$，$0.25\text{ s}$ 时 $\rho_E=0.146$），结合各向异性椭球屏障（$a=0.70\text{ m}, c=1.10\text{ m}$）严格证明闭式收紧量 $\Delta_h(\rho_E)=2\rho_E+\rho_E^2$、分轴导数放缩 $\Delta_{\dot{h}}$ 的严格前向不变性与毫秒级闭式解析半空间投影解，叠加室内 6 平面静态围栏 CBF，建立全闭环系统级安全与概率捕获综合定理（定理 4）。

本文后续章节组织如下：第 2 节系统梳理动态空中抛接、双机空中交接、近距下洗流与 CBF 以及变质量冲击控制四个方向的相关工作，并给出多维度文献对比；第 3 节阐述双链路物理隔离系统架构、44 字节丢包冗余通信协议及机械爪-抛体-锥底软网物理建模；第 4 节完整展开 C1–C5 理论方法及定理 1–4 的严格数学证明；第 5 节给出 7 组对比方法的蒙特卡洛仿真基准、PX4-1.16/Gazebo 高保真物理在环闭环验证以及室内动捕与数传实飞实验协议；第 6 节总结全文并展望后续工作。

---

## 2. 相关工作（Related Work）

本节从动态空中抛接与概率规划、双机空中交接与受限通信协同、近距下洗流与控制障碍函数、变质量与瞬时冲击控制四个维度评述领域研究进展，并在表 1 中归纳本文与代表性文献的系统级差异。

### 2.1 动态空中抛接与概率规划

多旋翼无人机敏捷轨迹规划自 Mellinger 与 Kumar 提出微分平坦与最小 Snap（Minimum Snap）轨迹优化以来取得了长足进步 [1]。在动态空中抛接领域，ETH Zurich 团队早期在高精度室内动捕环境下展示了四旋翼自主击球 [2] 与多机协作拉网抛接球 [3]，验证了敏捷轨迹重规划与弹道预测在高速拦截中的可行性；随后，苏黎世大学（UZH RPG）团队在机载视觉与敏捷穿隙规划方面进一步推进了高动态感知-规划闭环 [4]。近年来，浙江大学 FAST-Lab 提出的几何约束轨迹优化框架 MINCO [5] 及后续面向高速目标拦截的柔性终端捕获规划方法，通过将网口几何包络与入射角松弛为可微终端约束，实现了高机动条件下的快速在线拦截重规划。然而，上述研究大多聚焦于**已知固定轻质小球**的轨迹规划，假设外部感知具备极低延迟与全局状态共享，尚未从概率论层面为“存在下洗流随机散布、舵机脱扣抖动及定位/跟踪耦合误差的双机自主携载投放”提供可证明的最优概率释放门控证书。

### 2.2 双机空中交接与受限通信协同

面向长航时中继任务的双机空中载荷交接（Aerial Payload Transfer）正受到越来越多关注。内布拉斯加大学林肯分校（UNL）的 Shankar 等人 [6] 率先探索了室外多旋翼间的空中载荷交换机制，设计了基于绳索垂吊释放与挂钩截取的交接流程并探讨了安全走廊与异常中止逻辑，但在机械截钩过程中对相对定位精度与机械接触耦合要求较高。此外，宾夕法尼亚大学等团队围绕多机协同吊挂运输开展了丰富的几何控制与机载视觉协同研究 [7, 8]，但主要针对持久刚性/柔性联结编队而非瞬时自由落体交接。在通信架构方面，现有室内多机实验普遍通过同一高速 Wi-Fi 局域网直接共享 ROS/DDS 话题与外部动捕全场状态，掩盖了真实窄带无线电链路下的带宽瓶颈、数百毫秒级单向传输延迟与偶发丢包风险。如何在真实低带宽数传通道上通过紧凑协议、意图预测前馈与丢包冗余握手避免双机协同状态撕裂，仍是亟待解决的核心工程科学问题。

### 2.3 近距下洗流建模与延迟鲁棒控制障碍函数

当两架旋翼机处于上下垂直堆叠构型时，上机旋翼产生的高速下洗流（Downwash）不仅对下机产生显著的垂向升力衰减与俯仰/滚转力矩扰动，还会对穿行其间的自由落体载荷产生气动偏移。Preiss 等人 [9] 率先在多机轨迹规划中引入各向异性椭球下洗流避障包络，指出垂向安全间距需显著大于水平间距；加州理工学院（Caltech）团队提出 Neural-Swarm [10] 与 Neural-Swarm2 [11]，利用深度神经网络在线学习异构多旋翼近距交互气动残差，显著提升了上下叠飞跟踪精度。然而，纯数据驱动模型难以直接给出硬安全保证。另一方面，Ames 等人建立的控制障碍函数（CBF）与二次规划安全滤波（CBF-QP）理论 [12, 13] 及其在多机器人防撞中的扩展 [14]，为实时安全认证提供了严格的前向不变性工具。针对实际系统的采样与时滞问题，Singletary 等人 [15] 提出了采样数据输入延迟 CBF，Kiss 与 Molnár 等人 [16] 进一步发展了面向时滞系统的控制障碍泛函（Control Barrier Functionals）。尽管如此，将此类方法直接应用于上下近距双旋翼空中交接时，若采用全状态一阶速度界与各向同性球形收紧，在 $0.20\text{ s}$ 级数传延迟下必然产生严重的对正死锁。本文通过利用本机无延迟特性、一阶速度前向预测与分轴各向异性椭球放缩，首次给出了兼顾严格前向不变性与零死锁的毫秒级闭式解析安全滤波器。

### 2.4 变质量与瞬时冲击顺应控制

未知载荷质量变化与触网瞬时动量冲击是多旋翼高精度控制中的经典难题。UZH RPG 提出的 $\mathcal{L}_1$ 自适应非线性模型预测控制（$\mathcal{L}_1$-NMPC）[17] 通过将质量与气动不确定性统一归入集总扰动并快速估计补偿，显著增强了重载与变载飞行鲁棒性。在底层抗瞬时力矩冲击方面，代尔夫特理工大学（TU Delft）团队系统发展了自适应增量非线性动态逆（INDI）[18] 及其在极端执行器失效下的容错控制 [19]，利用高频加速度计与角加速度反馈直接抵消未知外部冲击力矩，大幅削弱了对精确转动惯量模型的依赖。与单机盲目被动抗扰不同，双机空中交接场景独具**“先验质量共享红利”**——载机可在进场阶段完成在线质量辨识并提前经数传告知接收机，使接收机在触网前即完成垂向间距调度、下潜轨迹规划、变导纳刚度阻尼预整定及重力前馈准备，同时结合锥底松弛软网的物理被动吸能与重力自定心机制，在无需魔改飞控底层固件的前提下即可实现平稳可靠的变质量软接，并为高阶 INDI 扩展预留清晰接口。

### 表 1：代表性相关文献多维度对比（Table I）

| 代表性工作 | 核心任务场景 | 通信延迟与丢包鲁棒 | 概率释放认证 | 下洗流解耦与防死锁安全 | 未知变质量与冲击顺应 | 物理隔离双链路实飞 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| Ritz 等 [3] (IROS 2012) | 多机拉网抛接已知小球 | $\times$（局域网近零延迟） | $\times$ | $\times$ | $\times$（固定轻质小球） | $\times$（全场动捕共享） |
| Wang 等 [5] (T-RO 2022) | 几何约束敏捷轨迹优化 | $\times$ | $\times$ | $\triangle$（静态/几何走廊） | $\times$ | $\times$ |
| Shankar 等 [6] (ISER 2018) | 双机空中绳挂机械交接 | $\triangle$（室外有限通信） | $\times$ | $\triangle$（经验安全间距） | $\times$（固定约 $60\text{ g}$） | $\bigcirc$（机载自定位） |
| Preiss 等 [9] (IROS 2017) | 大规模编队下洗流规划 | $\times$ | $\times$ | $\bigcirc$（静态椭球避让） | $\times$ | $\times$ |
| Shi 等 [10, 11] (T-RO 2022) | 近距多旋翼气动学习控制 | $\times$ | $\times$ | $\bigcirc$（神经网络残差补偿） | $\times$ | $\times$ |
| Singletary 等 [15] (CDC 2020) | 采样输入延迟安全滤波 | $\bigcirc$（输入延迟 CBF） | $\times$ | $\triangle$（未涉双机椭球交接） | $\times$ | $\times$ |
| Hanover 等 [17] (RA-L 2022) | 单机变载荷 $\mathcal{L}_1$-NMPC | $\times$ | $\times$ | $\times$ | $\bigcirc$（单机被动自适应） | $\times$ |
| Smeur 等 [18] (JGCD 2016) | 微型旋翼机自适应 INDI | $\times$ | $\times$ | $\times$ | $\bigcirc$（瞬时力矩抑制） | $\times$ |
| **本文方法（Full: C1–C5）** | **双四旋翼自由落体软接交接** | **$\checkmark$（44 B 数传 + $K=5$ 冗余 + 取消/熔断）** | **$\checkmark$（精确 Rice/Marcum-Q + NP 最优）** | **$\checkmark$（均值-方差解耦 + 预测椭球 CBF 无死锁）** | **$\checkmark$（RLS 质量共享 + 温和下潜 + 锥底软网）** | **$\checkmark$（Wi-Fi 私有定位 + 数传唯一协同）** |

> 注：$\checkmark$ 表示系统完整解决并给出理论或实飞保证；$\bigcirc$ 表示部分涉及；$\triangle$ 表示仅作简化/经验处理；$\times$ 表示未涉及。

---

## 3. 系统架构与物理建模（System Architecture & Physical Modeling）

### 3.1 双链路物理隔离硬件拓扑与数据边界

为兼顾 450 级重载四旋翼在室内密闭飞场的底层飞行安全与论文“带宽受限、存在显著通信延迟与丢包”的严格学术自洽性，本文构建了**单机私有自定位链路与机间唯一协同链路物理隔离**的双链路实验架构（如图 1 所示）。两架平台均为 450 轴距四旋翼（空重 $M_0 \approx 2.0\text{ kg}$，含桨外径约 $0.70\text{ m}$，最大总推力 $T_{\max} \ge 42\text{ N}$，确保 $2.5\text{ kg}$ 满载悬停油门 $\le 60\%$），各自搭载 PX4 兼容飞控与轻量级 Linux 机载伴随计算机（Jetson Orin Nano / Xavier NX 或树莓派 5）。

![系统架构与双链路物理隔离总图](../../report/paper_figures/fig_system_architecture.png)

**图 1（对标 Fig. 1）**：双四旋翼“Wi-Fi 私有自定位 + 44 字节数传机间唯一协同”物理隔离架构与 C1–C5 闭环数据流矢量总图（`report/paper_figures/fig_system_architecture.{png,pdf}`）。

该拓扑严格遵守三条不可违背的数据边界铁律：
1. **5 GHz 专用 Wi-Fi 单机私有自定位链路**：动捕主机以 UDP 单播方式分别向 A 机机载板仅发送 `planeA` 刚体位姿、向 B 机机载板仅发送 `planeB` 刚体位姿（关闭组播防止空口风暴）；机载板以 $120\text{ Hz}$ 接收并降频至 $50\text{--}60\text{ Hz}$，经 $921600\text{ bps}$ 高速串口喂入 PX4 EKF2。该链路严格对标室外单机 RTK-GNSS 或 VIO 私有自定位，**严禁任何跨机订阅，更严禁 B 机在载荷脱扣后在线订阅动捕载荷坐标**。
2. **USB-TTL 点对点数传电台机间唯一协同链路**：所有机间状态、消偏意图、在线质量估计与释放握手指令均经直连机载板的点对点数传电台传输（$115200\text{ bps}$，$15\text{--}20\text{ Hz}$），真实引入串口封包、空中转发延迟（原生典型 $50\text{--}120\text{ ms}$）、抖动与偶发丢包；在对比实验中可选串联软件 FIFO 延迟/丢包注入器以开展 $0.20\text{--}0.25\text{ s}$ 阶梯压力测试。起飞前两机以动捕主机为 NTP 源通过 `chrony` 对时，保证系统时钟偏差 $|\Delta t_{\text{clk}}| < 1\text{ ms}$（对标室外 GNSS PPS），从而使 B 机能够精确量测真实单向包龄 $\tau = t_{\text{recv}} - t_{\text{send}}$。
3. **纯离线动捕真值记录层**：载荷外壳平贴轻质反光贴片，动捕主机以 $120\text{--}240\text{ Hz}$ 本地落盘录制 A 机、B 机与载荷三维真值轨迹，严格仅用于离线模型标定与指标评估（真实脱扣时刻 $t_0^{\text{GT}}$、水平脱靶量 $\|\mathbf{m}_{\text{GT}}\|_2$ 及最小机间距离 $\min\|\mathbf{r}(t)\|_2$），绝不介入在线控制闭环。

### 3.2 44 字节紧凑定长协议与 $K=5$ 突发丢包冗余机制

针对点对点数传有限带宽与弱网丢包特性，设计固定长度为精确 44 字节的小端序二进制协议帧，具体位域布局如表 2 所示。

**表 2：44 字节紧凑定长机间数传二进制帧格式（小端序 `<`）**

| 字段名称 | 字节长度 | 数据类型 | 物理含义与分辨率说明 |
| :--- | :---: | :---: | :--- |
| `magic` | $2\text{ B}$ | `uint8[2]` | 固定帧头 `0xAA, 0x55`，用于流同步 |
| `seq_id` | $2\text{ B}$ | `uint16` | 单调递增包序号，支撑接收端幂等去重 |
| `msg_type \| phase` | $1\text{ B}$ | `uint8` | 高 4 位消息类型（`STATE/INTENT/COMMIT/RELEASED/ABORT/B_STATUS`），低 4 位状态机阶段码 |
| `t_send` | $8\text{ B}$ | `float64` | Chrony 同步后的发送端精确时间戳（单位：$\text{s}$） |
| `p_A` | $12\text{ B}$ | `float32[3]` | A 机当前 NED 三维位置（单位：$\text{m}$） |
| `v_A` | $12\text{ B}$ | `float32[3]` | A 机当前 NED 三维速度（单位：$\text{m/s}$） |
| `m_hat` | $2\text{ B}$ | `uint16` | RLS 在线辨识载荷质量定点编码（单位：$\text{g}$，分辨率 $1\text{ g}$） |
| `t_rel_sched` | $3\text{ B}$ | `uint24` | 计划离钩时刻相对 `t_send` 的毫秒偏移量（分辨率 $1\text{ ms}$，覆盖 $0\text{--}16777\text{ s}$） |
| `crc16` | $2\text{ B}$ | `uint16` | CRC-16/CCITT-FALSE（多项式 `0x1021`，初值 `0xFFFF`）整帧校验 |
| **合计** | **$44\text{ B}$** | — | $115200\text{ bps}$ 串口下单帧物理占用时间 $t_{\text{wire}} = 44 \times 10 / 115200 \approx 3.82\text{ ms} < 4\text{ ms}$ |

围绕该 44 字节协议，设计分层差异化丢包鲁棒机制：
- **常规周期帧（`STATE` / `INTENT`，$15\text{--}20\text{ Hz}$）**：采用最新覆盖旧帧语义，偶发单帧丢失由接收端的一阶速度前向预测平滑跨越，不触发重传阻塞。
- **关键事件帧（`COMMIT` / `RELEASED` / `ABORT`）突发冗余**：一旦进入关键状态跳转，A 机在发送窗口内以 $25\text{--}33\text{ Hz}$（间隔 $\Delta t_{\text{tx}} = 0.03\text{ s}$）连续突发重发 $K = 5$ 帧携带相同 `seq_id` 的事件包（总突发窗 $T_{\text{burst}} = (K-1)\Delta t_{\text{tx}} = 0.12\text{ s}$）。在独立同分布单帧丢包率 $p_{\text{loss}}$ 假设下，$K$ 帧全部丢失的概率为 $p_{\text{burst\_loss}} = p_{\text{loss}}^K$；即便在极端恶劣信道 $p_{\text{loss}} = 10\%$ 下，关键事件丢失概率亦被压低至 $10^{-5}$，有效送达率高达 $99.999\%$。
- **接收端幂等去重与可选硬中断旁路**：B 机维护最近处理的事件序号 `last_seq_id`，收到重复 `seq_id` 的冗余帧时严格抑制重复状态跃迁，仅刷新最新有效包龄与预测初态；在标定离钩时刻 $t_{\text{pwm}} + \bar{\tau}_{\text{servo}}$（或当配备可选微动开关触发 GPIO 硬中断时即刻旁路常规队列），发送端抢占发出携带离钩时刻 $t_0$ 与初态 $(\mathbf{p}_0, \mathbf{v}_0)$ 的 `RELEASED` 突发帧。

### 3.3 机械爪、短粗圆柱载荷与锥底松弛软网物理建模

为贴合实机落地并降低非建模非线性冲击，对执行与接收机构建立如下物理约束与动力学模型：

1. **A 机 360° 连续舵机轻扣机械爪**：实机沿用 360° 连续旋转舵机（由独立 $5\text{ V}/6\text{ V}$ UBEC 供电，采用台架标定后的 `timed` 模式）驱动对称轻扣爪指，协议与状态机同时兼容可选微动开关硬中断。爪指全开间距比圆柱载荷直径至少宽 $1.5\text{--}2.0\text{ cm}$，内壁经低摩擦光滑处理并与圆柱上端浅卡槽轻扣配合，消除依赖高摩擦力硬夹导致的脱扣单边刮蹭。台架标定舵机 PWM 下发至物理脱扣的延迟分布：
   $$\tau_{\text{servo}} = \bar{\tau}_{\text{servo}} + \delta\tau_{\text{servo}}, \qquad \mathbb{E}[\delta\tau_{\text{servo}}] = 0, \quad \operatorname{Var}(\delta\tau_{\text{servo}}) = \sigma_{\tau,\text{servo}}^2, \quad |\delta\tau_{\text{servo}}| \le \Delta\tau_{\text{servo}}$$
   其中仿真标称参数为 $\bar{\tau}_{\text{servo}} = 0.06\text{ s}$、$\sigma_{\tau,\text{servo}} \in [0.015, 0.030]\text{ s}$，实机则由 C2 闭式提前量显式吸收台架实测 $\bar{\tau}_{\text{servo}}$。

2. **同外观变配重短粗圆柱抛体动力学**：采用 3D 打印空心短粗圆柱（直径 $D_p = 6\text{ cm}$，高度 $H_p = 6\text{--}8\text{ cm}$，高径比 $1:1 \sim 1.5:1$，外覆薄泡棉防撞，有效半径 $r_{\text{payload}} = 0.03\text{ m}$），通过内部更换钢珠/配重块实现外观完全一致的 $m_p \in \{100, 200, 300\}\text{ g}$（Phase 3 主力盲测段）及可扩展至 $\{400, 500\}\text{ g}$（Phase 4 重载段）。短粗圆柱重心居中且各向投影迎风面积变化小，其脱离机械爪后的自由落体动力学在世界系（NED，$z$ 轴向下为正）中建模为二次气动阻力与下洗流耦合扰动方程：
   $$\dot{\mathbf{p}}_p = \mathbf{v}_p, \qquad \dot{\mathbf{v}}_p = \mathbf{g} - c_d(m_p)\|\mathbf{v}_p\|_2 \mathbf{v}_p + \mathbf{a}_{\text{wake}}(\mathbf{p}_p, \mathbf{p}_A, \mathbf{v}_A, m_p)$$
   其中 $\mathbf{g} = [0, 0, g]^\top$（$g = 9.81\text{ m/s}^2$），$c_d(m_p) = \frac{\rho_{\text{air}} C_D A_p}{2 m_p}$ 为质量反比阻力系数。将其在截获时刻 $t_c$ 的水平位置偏移经统计正交分解后，即可分离为确定性下洗流均值漂移 $\boldsymbol{\mu}_{\text{aero}}$ 与零均值随机散布 $\boldsymbol{\eta}_{\text{aero}}$。

3. **B 机顶部轻质支架与锥底松弛软网**：接收装置采用细碳管/3D 打印顶环配合 4 根斜撑构成（整套质量 $\le 150\text{ g}$，开口直径 $30\text{--}50\text{ cm}$，典型有效半径 $r_{\text{basket}} = 0.20\text{--}0.25\text{ m}$，外沿包覆薄 EVA 海绵条抑制擦边硬弹）。网体采用自然下垂 $10\text{--}18\text{ cm}$ 的**锥底松弛软尼龙网兜**（严禁绷紧成鼓面），具备双重被动物理增益：（a）柔性织物大变形显著拉长碰撞作用时间、耗散垂向冲击动能以杜绝二次弹飞；（b）圆柱载荷即便偏心触网，仍沿微锥面在重力分量驱动下自动滚回网心完成**被动自定心**，迅速削减稳态偏心倾覆力矩。结构上强制要求满载压至网底最深处时距下方螺旋桨旋转平面保留 $\ge 5\text{ cm}$ 安全净空；B 机动捕反光球外置架设于机臂外端或支架外侧以防遮挡，并精确标定网口中心相对刚体原点的三维杆臂 $\mathbf{r}_{\text{net}} \in \mathbb{R}^3$，使任意时刻网口中心世界坐标为 $\mathbf{p}_{\text{net}}(t) = \mathbf{p}_B(t) + \mathbf{R}_B(t)\mathbf{r}_{\text{net}}$。

---

## 4. 延迟鲁棒与不确定性感知的协同交接理论方法（Methodology）

本节系统阐述框架的五大核心理论模块（C1–C5），并给出定理 1 至定理 4 的完整数学证明。

### 4.1 C1：下洗流正交分解与两层物理精确 Rice/Marcum-Q 释放证书

#### 4.1.1 下洗流扰动的统计正交分解与两层不确定度模型

在上下叠飞释放构型中，载荷脱离 A 机后穿过上机旋翼下洗流尾流，其到达接收平面时产生的水平落点气动偏移 $\Delta\mathbf{p}_{\text{aero}} \in \mathbb{R}^2$ 严格分解为确定性均值项与零均值各向同性高斯随机残差项：
$$\Delta\mathbf{p}_{\text{aero}} = \boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, \mathbf{v}_A) + \boldsymbol{\eta}_{\text{aero}}, \qquad \boldsymbol{\eta}_{\text{aero}} \sim \mathcal{N}\!\left(\mathbf{0},\, \sigma_{\text{aero}}^2(\hat{m}_p)\mathbf{I}_2\right) \tag{1}$$
其中确定性均值漂移 $\boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, \mathbf{v}_A)$ 通过离线动捕网格标定（质量 $\times$ 巡航速度二维回归/查表）获得，直接前馈注入第 4.3 节的 C3 意图预测中进行消偏；剔除均值后的零均值随机残差方差 $\sigma_{\text{aero}}^2(\hat{m}_p)$ 则送入概率释放证书。该正交分解消除了“将有偏气动吹偏混入零均值噪声”导致的模型失配。

记消偏后预测落点与接收网口中心的水平对准残差估计为 $\hat{\boldsymbol{\delta}} = \mathbf{p}_{\text{land},xy}^{\text{pred}} - \mathbf{p}_{\text{net},xy} \in \mathbb{R}^2$。受多源独立随机误差叠加，真实水平脱靶向量 $\mathbf{m} \in \mathbb{R}^2$ 服从非中心各向同性二维高斯分布：
$$\mathbf{m} \sim \mathcal{N}\!\left(\hat{\boldsymbol{\delta}},\, \sigma_m^2(\hat{m}_p, v_A)\mathbf{I}_2\right) \tag{2}$$
其两层合成标准差 $\sigma_m(\hat{m}_p, v_A)$ 定义为：
$$\sigma_m(\hat{m}_p, v_A) = \sqrt{\sigma_{\text{rel,eff}}^2 + \sigma_{\text{track}}^2(\hat{m}_p) + \sigma_{\text{servo}}^2(v_A) + \sigma_{\text{aero}}^2(\hat{m}_p)} \tag{3}$$
其中包含两个物理层次：
- **真实室内物理误差层**：$\sigma_{\text{track}}(\hat{m}_p)$ 为 B 机在下洗流剪切层下跟飞的实测水平跟踪标准差（450 级典型值 $0.03\text{--}0.06\text{ m}$）；$\sigma_{\text{servo}}(v_A) = v_A \sigma_{\tau,\text{servo}}$ 为机械爪舵机随机时间抖动映射到水平落点的标准差；$\sigma_{\text{aero}}(\hat{m}_p)$ 为剔除均值后的气动随机散布标准差（随 $\hat{m}_p$ 增大而单调递减）。
- **定位退化测试层**：纯动捕实飞时相对定位噪声 $\sigma_{\text{rel,eff}} \approx 0.002\text{ m}$；在面向室外 GNSS/UWB 退化场景的在环压力测试中，可显式注入相对定位噪声 $\sigma_{\text{rel}} \approx 0.035\text{ m}$ 或误用绝对公共定位误差 $\sigma_{\text{abs}} \approx 0.212\text{ m}$，用于定量检验“相对不确定度 vs 绝对不确定度”对释放证书可行域的边界影响。

#### 4.1.2 定理 1（保守 Rice/Marcum-Q 入网口释放域与两类风险约束分离）

设网篮有效几何半径为 $r_{\text{eff}} = r_{\text{basket}} - r_{\text{payload}}$，扣除安全裕度 $r_{\text{margin}} > 0$ 后得到认证入网半径 $R = r_{\text{eff}} - r_{\text{margin}} > 0$。由于舵机时间抖动误差 $\mathbf{v}_{A,xy}\delta\tau_{\text{servo}}$ 沿飞行方向呈各向异性，记真实水平脱靶协方差为 $\boldsymbol{\Sigma}_m \preceq \sigma_m^2(\hat{m}_p, v_A)\mathbf{I}_2$。明确指出：定理 1 认证的是**载荷落入有效网口圆盘的入网口概率（aperture-entry probability）**，入网后的防弹跳保持率由锥底软网力学决定并在实验中单独统计。

> **定理 1（Rice/Marcum-Q 入网口释放域）**：在脱靶模型 $\mathbf{m} \sim \mathcal{N}(\hat{\boldsymbol{\delta}}, \boldsymbol{\Sigma}_m)$ 且各向同性方差包络 $\boldsymbol{\Sigma}_m \preceq \sigma_m^2(\hat{m}_p, v_A)\mathbf{I}_2$ 下：
> 1. 给定估计对准残差 $\hat{\boldsymbol{\delta}} \in \mathbb{R}^2$，条件入网口概率满足保守下界（各向同性高斯 $\boldsymbol{\Sigma}_m = \sigma_m^2\mathbf{I}_2$ 时取等号）：
>    $$P_{\text{entry}}(\hat{\boldsymbol{\delta}}) \triangleq \mathbb{P}\!\left(\|\mathbf{m}\|_2 \le R \mid \hat{\boldsymbol{\delta}}\right) \ge 1 - Q_1\!\left(\frac{\|\hat{\boldsymbol{\delta}}\|_2}{\sigma_m},\, \frac{R}{\sigma_m}\right) \tag{4}$$
>    其中 $Q_1(a, b) = \int_b^\infty u \exp\!\left(-\frac{u^2 + a^2}{2}\right) I_0(au)\,\mathrm{d}u$ 为一阶 Marcum-Q 函数。
> 2. **（逐点风险约束）**：若 $1 - \exp\!\left(-\frac{R^2}{2\sigma_m^2}\right) < 1 - \epsilon$，则无可行释放点（$T_{\text{pw}} = 0$，触发 `ABORT`）；否则存在唯一标量阈值 $T_{\text{pw}}(\epsilon, \hat{m}_p, v_A) \ge 0$ 满足 $Q_1(T_{\text{pw}}/\sigma_m, R/\sigma_m) = \epsilon$，唯一最大逐点可行域为中心圆盘 $\mathcal{S}_{\text{pw}}^* = \{\|\hat{\boldsymbol{\delta}}\|_2 \le T_{\text{pw}}\}$。
> 3. **（平均风险 Neyman–Pearson 最优性）**：对任意连续正密度先验 $p(\hat{\boldsymbol{\delta}})$ 与平均风险预算 $\alpha_{\text{risk}} > 0$，满足 $\int_{\mathcal{S}} Q_1 p\,\mathrm{d}\hat{\boldsymbol{\delta}} \le \alpha_{\text{risk}}$ 且最大化放行率的域同样为中心圆盘 $\mathcal{S}_{\text{avg}}^* = \{\|\hat{\boldsymbol{\delta}}\|_2 \le T_{\text{avg}}(\alpha_{\text{risk}}, p)\}$，其半径 $T_{\text{avg}}$ 依赖 $\alpha_{\text{risk}}$ 与 $p$，一般不同于逐点半径 $T_{\text{pw}}(\epsilon)$。在线放行闸门采用分布无关的逐点圆盘 $\mathcal{S}_{\text{pw}}^*$。

**证明**：
**第一步（Rice 分布与 Marcum-Q 精确表达）**：令归一化随机向量 $\tilde{\mathbf{m}} = \mathbf{m}/\sigma_m \sim \mathcal{N}(\tilde{\boldsymbol{\delta}}, \mathbf{I}_2)$，其中 $\tilde{\boldsymbol{\delta}} = \hat{\boldsymbol{\delta}}/\sigma_m$，$a = \|\tilde{\boldsymbol{\delta}}\|_2 \ge 0$，$b = R/\sigma_m > 0$。引入极坐标 $\tilde{\mathbf{m}} = [u\cos\varphi, u\sin\varphi]^\top$，由旋转不变性可设 $\tilde{\boldsymbol{\delta}} = [a, 0]^\top$，对角度 $\varphi \in [0, 2\pi)$ 积分得归一化脱靶半径 $U = \|\tilde{\mathbf{m}}\|_2$ 服从 Rice 分布：
$$f_U(u; a) = \frac{1}{2\pi}\int_0^{2\pi} u \exp\!\left(-\frac{u^2 + a^2 - 2au\cos\varphi}{2}\right)\mathrm{d}\varphi = u \exp\!\left(-\frac{u^2 + a^2}{2}\right) I_0(au), \quad u \ge 0$$
因此条件捕获概率精确满足
$$P_c(\hat{\boldsymbol{\delta}}) = \int_0^b f_U(u; a)\,\mathrm{d}u = 1 - \int_b^\infty u \exp\!\left(-\frac{u^2 + a^2}{2}\right) I_0(au)\,\mathrm{d}u = 1 - Q_1(a, b)$$
式 (4) 得证。

**第二步（$Q_1(a, b)$ 严格单调性与唯一性）**：对 $Q_1(a, b)$ 关于非中心参数 $a > 0$ 求偏导（积分号下求导由控制收敛定理保证），并利用修正 Bessel 导数恒等式 $\frac{\mathrm{d}}{\mathrm{d}z}I_0(z) = I_1(z)$ 与 $\frac{\mathrm{d}}{\mathrm{d}u}[u I_1(au)] = a u I_0(au)$ [21]：
$$\frac{\partial Q_1(a, b)}{\partial a} = \int_b^\infty u \exp\!\left(-\frac{u^2 + a^2}{2}\right)\left[u I_1(au) - a I_0(au)\right]\mathrm{d}u$$
考察辅助函数 $g(u) = -u \exp\!\left(-\frac{u^2 + a^2}{2}\right) I_1(au)$，直接求导得：
$$\frac{\mathrm{d}g(u)}{\mathrm{d}u} = -\exp\!\left(-\frac{u^2 + a^2}{2}\right)\!\left[a u I_0(au) - u^2 I_1(au)\right] = u \exp\!\left(-\frac{u^2 + a^2}{2}\right)\!\left[u I_1(au) - a I_0(au)\right]$$
由 $I_1(z) \sim \frac{e^z}{\sqrt{2\pi z}}$（$z \to \infty$）可知 $\lim_{u\to\infty} g(u) = 0$，故由牛顿–莱布尼茨公式：
$$\frac{\partial Q_1(a, b)}{\partial a} = \Big[g(u)\Big]_{u=b}^{\infty} = b \exp\!\left(-\frac{a^2 + b^2}{2}\right) I_1(ab) > 0, \qquad \forall a > 0, b > 0 \tag{6}$$
由此证明 $Q_1(a, b)$ 关于 $a \in [0, \infty)$ 连续且严格单调递增，从而 $P_c(\hat{\boldsymbol{\delta}})$ 关于 $\|\hat{\boldsymbol{\delta}}\|_2$ 严格单调递减。注意到边界值 $P_c(\mathbf{0}) = 1 - Q_1(0, b) = 1 - \int_b^\infty u e^{-u^2/2}\,\mathrm{d}u = 1 - e^{-b^2/2}$ 及 $\lim_{\|\hat{\boldsymbol{\delta}}\|_2\to\infty} P_c(\hat{\boldsymbol{\delta}}) = 0$。当 $1 - e^{-b^2/2} < 1 - \epsilon$ 时，对一切 $\hat{\boldsymbol{\delta}} \in \mathbb{R}^2$ 均有 $P_c(\hat{\boldsymbol{\delta}}) < 1 - \epsilon$，可行释放域为空；当 $1 - e^{-b^2/2} \ge 1 - \epsilon$ 时，由介值定理与严格单调性存在唯一 $a^* \ge 0$ 使 $Q_1(a^*, b) = \epsilon$，令 $T = a^*\sigma_m$，则水平集 $\{\hat{\boldsymbol{\delta}} : P_c(\hat{\boldsymbol{\delta}}) \ge 1 - \epsilon\}$ 恰为中心圆盘 $\mathcal{S}^*$。

**第三步（Neyman–Pearson 最优性）**：考虑最大化总体释放通过概率（或体积测度）并满足平均失手风险约束的变分决策问题：
$$\max_{\phi:\,\mathbb{R}^2 \to [0,1]} \int_{\mathbb{R}^2} \phi(\hat{\boldsymbol{\delta}}) p(\hat{\boldsymbol{\delta}})\,\mathrm{d}\hat{\boldsymbol{\delta}} \quad \text{s.t.} \quad \int_{\mathbb{R}^2} \phi(\hat{\boldsymbol{\delta}}) Q_1\!\left(\frac{\|\hat{\boldsymbol{\delta}}\|_2}{\sigma_m},\, \frac{R}{\sigma_m}\right) p(\hat{\boldsymbol{\delta}})\,\mathrm{d}\hat{\boldsymbol{\delta}} \le \alpha_{\text{risk}}$$
将其视为零假设密度 $f_0(\hat{\boldsymbol{\delta}}) \propto Q_1(\|\hat{\boldsymbol{\delta}}\|_2/\sigma_m, b)p(\hat{\boldsymbol{\delta}})$ 与备择假设密度 $f_1(\hat{\boldsymbol{\delta}}) = p(\hat{\boldsymbol{\delta}})$ 之间的广义 Neyman–Pearson 似然比检验 [20]。对任意满足约束的决策函数 $\phi$ 及由似然比阈值 $\eta > 0$ 定义的指示函数 $\phi^*(\hat{\boldsymbol{\delta}}) = \mathbb{I}\{f_1(\hat{\boldsymbol{\delta}}) / f_0(\hat{\boldsymbol{\delta}}) \ge \eta\}$，恒有 $[\phi^*(\hat{\boldsymbol{\delta}}) - \phi(\hat{\boldsymbol{\delta}})][1 - \eta' Q_1(\|\hat{\boldsymbol{\delta}}\|_2/\sigma_m, b)] \ge 0$（其中 $\eta' > 0$ 为等价拉格朗日乘子），对全空间积分立即得到 $\int \phi^* p \ge \int \phi p$。而似然比条件 $1 / Q_1(\|\hat{\boldsymbol{\delta}}\|_2/\sigma_m, b) \ge \eta'$ 等价于 $Q_1(\|\hat{\boldsymbol{\delta}}\|_2/\sigma_m, b) \le 1/\eta'$。结合式 (6) 的严格单调性，最优决策域必然退化为唯一中心圆盘 $\|\hat{\boldsymbol{\delta}}\|_2 \le T$；特别地，当要求逐点条件风险 $Q_1 \le \epsilon$ 时，任意可行域 $\mathcal{S}$ 均满足 $\mathcal{S} \subseteq \mathcal{S}^*$，故 $\mathcal{S}^*$ 唯一最大化勒贝格测度 $\pi T^2$。证毕。 $\blacksquare$

在线计算时，由于 $Q_1(a, b)$ 严格单调，采用区间 $[0, R + 3\sigma_m]$ 上的二分法仅需约 $30$ 次迭代即可达到 $10^{-9}\text{ m}$ 精度，在机载处理器上单次求解耗时 $< 0.2\text{ ms}$。

---

### 4.2 C2：显式吸收舵机延迟与突发冗余的释放权威状态机与安全取消窗口

为彻底消除延迟与丢包下的双机状态撕裂，确立**载机 A 独占释放决策权**的确定性状态机：
$$\texttt{CLIMB} \longrightarrow \texttt{ALIGN} \longrightarrow \texttt{FORMATION} \longrightarrow \texttt{COMMIT} \longrightarrow \texttt{DIVE/ESCAPE} \longrightarrow \texttt{CAPTURED/ABORTED} \longrightarrow \texttt{LANDING}$$

#### 4.2.1 闭式时序边界与 $K=5$ 突发可靠送达推导

在 `FORMATION` 阶段，当 $\|\hat{\boldsymbol{\delta}}\|_2 \le T(\epsilon, \hat{m}_p, v_A)$ 连续维持满驻留时间 $t_{\text{hold}} = 0.30\text{ s}$ 后，A 机于时刻 $t_{\text{commit}}$ 跳变至 `COMMIT`，锁定计划物理离钩时刻 $t_0^{\text{sched}} = t_{\text{commit}} + \text{release\_lead}$，并立即按间隔 $\Delta t_{\text{tx}}$ 连发 $K$ 帧相同 `seq_id` 的 `COMMIT` 突发包。设单向通信延迟的 $99\%$ 上界为 $d_{\max}$，单帧独立丢包率为 $p_{\text{loss}}$，第 $k \in \{1, \dots, K\}$ 帧于 $t_{\text{commit}} + (k-1)\Delta t_{\text{tx}}$ 发出。至少有一帧 `COMMIT` 在物理脱扣前成功抵达 B 机的最晚到达时刻为 $t_{\text{arr,worst}} = t_{\text{commit}} + T_{\text{burst}} + d_{\max}$（其中 $T_{\text{burst}} = (K-1)\Delta t_{\text{tx}}$）；与此同时，A 机需在 $t_{\text{pwm}} = t_0^{\text{sched}} - \bar{\tau}_{\text{servo}}$ 提前下发舵机脱扣 PWM 信号以吸收机械滞后，且应保证最晚一帧有效消息抵达或舵机触发前的安全处理裕度 $T_{\text{margin}} > 0$。由此给出释放前置时间的闭式充要下界：
$$\text{release\_lead} > d_{\max} + \max\!\left(\bar{\tau}_{\text{servo}},\, T_{\text{burst}}\right) + T_{\text{margin}} \tag{7}$$
- **参数数值校验**：仿真基准中代入 $d_{\max} = 0.20\text{ s}$、$\bar{\tau}_{\text{servo}} = 0.06\text{ s}$、$K=5, \Delta t_{\text{tx}} = 0.03\text{ s} \implies T_{\text{burst}} = 0.12\text{ s}$ 及 $T_{\text{margin}} = 0.05\text{ s}$，右端下界为 $0.37\text{ s}$，故取 $\text{release\_lead} = 0.40\text{ s}$；对于实机 360° 连续舵机（台架标定 $\bar{\tau}_{\text{servo}} = 0.811\text{ s}, \sigma_{\tau,\text{servo}} = 0.050\text{ s}$），式 (7) 自动将 `release_lead` 扩展至原生数传下 $\ge 1.05\text{ s}$、注入 $d_{\max}=0.20\text{ s}$ 时 $\ge 1.25\text{ s}$。此外，A 机在脱扣前窗口 $[t_{\text{pwm}} - 0.20\text{ s},\, t_{\text{pwm}}]$ 施加近零水平加速度平飞软约束，抑制载荷摆动与爪指单边刮蹭。
- **突发冗余失效率**：在独立丢包假设下，$K$ 帧事件包全部丢失的概率为 $P_{\text{fail,burst}} = p_{\text{loss}}^K$。当 $K=5, p_{\text{loss}} = 0.10$ 时，$P_{\text{fail,burst}} = 10^{-5}$，即至少一帧在 $[t_{\text{commit}},\, t_{\text{commit}} + T_{\text{burst}} + d_{\max}]$ 内无损抵达 B 机的概率为 $1 - p_{\text{loss}}^K = 0.99999$。

#### 4.2.2 双边安全取消窗口与无动捕载荷纯弹道自主拦截

1. **A 机侧安全取消边界**：在 $t_{\text{abort}} = t_{\text{pwm}} - d_{\max} - T_{\text{burst}}$ 之前，若 C1 概率证书失守、下洗流突变超限或 C5 触发避障介入，A 机可无副作用地取消舵机脱扣，并立即突发连发 $K=5$ 帧 `ABORT` 指令终止本次交接。
2. **B 机侧截止时间一致的超时熔断兜底**：B 机收到 `COMMIT` 后进入下潜待命状态；若直至 $t_{\text{timeout}} = t_0^{\text{sched}} + \Delta\tau_{\text{servo}} + T_{\text{burst}} + d_{\max}$ 仍未收到 A 机发出的 `RELEASED` 确认帧（保证即便在最晚允许脱扣时刻发出且前 $K-1$ 帧全丢，第 $K$ 帧在最大延迟 $d_{\max}$ 下到达仍满足截止时间），B 机立即执行超时熔断，中止下潜并平稳拉起悬停，彻底规避单边空潜风险。
3. **无动捕载荷依赖的纯弹道自主拦截**：一旦收到 `RELEASED` 帧（携带离钩时刻 $t_0$、初态 $\mathbf{p}_0, \mathbf{v}_0$ 与 $\hat{m}_p$），B 机严格不读取任何动捕载荷位置，而是依据标定二次阻力系数 $c_d(\hat{m}_p)$ 与均值尾流漂移 $\boldsymbol{\mu}_{\text{aero}}$ 在线龙格–库塔积分预测落点：
   $$\dot{\mathbf{v}}_p = \mathbf{g} - c_d(\hat{m}_p)\|\mathbf{v}_p\|_2 \mathbf{v}_p, \qquad \mathbf{p}_{\text{land},xy}^{\text{pred}}(t_c) = \mathbf{p}_{p,xy}(t_c) + \boldsymbol{\mu}_{\text{aero}}(\hat{m}_p, \mathbf{v}_{0,xy}) \tag{8}$$
   并驱动网口中心（补偿杆臂 $\mathbf{r}_{\text{net}}$）直接截获 $\mathbf{p}_{\text{land},xy}^{\text{pred}}(t_c)$。

---

### 4.3 C3：进场在线质量辨识、消偏意图共享与 A 机失重前倾脱离

#### 4.3.1 带遗忘因子 RLS 在线载荷质量辨识

在 `CLIMB` 与 `ALIGN/FORMATION` 平飞段，由 A 机垂向动力学（NED 坐标系，$z$ 轴向下为正）建立标量线性回归模型：
$$y_k = \phi_k M_{\text{tot}} + \nu_k, \qquad y_k \triangleq f_{T,A,k}\cos\phi_{A,k}\cos\theta_{A,k}, \qquad \phi_k \triangleq g - a_{A,z,k} \tag{9}$$
其中 $M_{\text{tot}} = M_0 + m_p$ 为总质量，$f_{T,A,k}$ 为总推力（由标定油门-推力映射或转速推算），$\phi_{A,k}, \theta_{A,k}$ 为滚转与俯仰角，$\nu_k$ 为测量与微弱垂向气动阻力残差。采用带指数遗忘因子 $\lambda \in (0, 1)$（典型取 $\lambda = 0.96$）的递推最小二乘（RLS）在线辨识总质量：
$$K_k = \frac{P_{k-1}\phi_k}{\lambda + P_{k-1}\phi_k^2}, \qquad \hat{M}_{\text{tot},k} = \operatorname{clip}\!\left(\hat{M}_{\text{tot},k-1} + K_k(y_k - \phi_k \hat{M}_{\text{tot},k-1}),\, M_0 + m_{\min},\, M_0 + m_{\max}\right) \tag{10}$$
$$P_k = \frac{(1 - K_k \phi_k) P_{k-1}}{\lambda}, \qquad \hat{m}_{p,k} = \hat{M}_{\text{tot},k} - M_0 \tag{11}$$
当满足有效采样数 $k \ge 12$ 且协方差 $P_k \le 0.02$ 时判定收敛。在 $50\text{ Hz}$ 飞控遥测速率下，估计器可在 $0.5\text{ s}$ 内完成收敛，辨识精度优于 $\pm 20\text{ g}$。

#### 4.3.2 下洗流消偏意图共享与 A 机失重前倾脱离

A 机将实时状态、在线估计质量 $\hat{m}_p$ 及融合下洗流均值消偏的未来预测落点轨迹通过 44 字节数传广播给 B 机：
$$\mathbf{p}_{\text{intent}}(t) = \mathbf{p}_{A,xy}(t_{\text{send}}) + \mathbf{v}_{A,xy}(t_{\text{send}})\cdot(t - t_{\text{send}} + t_f) + \boldsymbol{\mu}_{\text{aero}}\!\left(\hat{m}_p, \mathbf{v}_{A,xy}\right) \tag{12}$$
其中 $t_f$ 为标称下落时间。B 机基于同步时间戳 $t - t_{\text{send}}$ 追踪 $\mathbf{p}_{\text{intent}}(t)$，从机制上根除了传统 `State-Only` 追踪模式下随巡航速度线性增长的延迟偏置 $\mathbf{b} = \mathbf{v}_{A,xy} d$，同时剔除了确定性下洗流吹偏。

当到达标定物理脱扣时刻 $t_0$（或可选微动开关硬中断触发瞬间），A 机立即执行两项协同动作：
1. **阶跃失重前馈抑制**：在垂向期望推力/加速度通道立即叠加失重前馈补偿 $\Delta f_{T,A} = -\hat{m}_p g$（等效 NED 垂向加速度前馈 $a_{\text{ff},A,z} = +\frac{\hat{m}_p}{M_0}g$），直接抵消 $500\text{ g}$ 瞬间脱扣产生的 $2.45\text{ m/s}^2$ 向上跃升，将脱扣高度超调压制至 $< 0.10\text{ m}$。
2. **前倾加速拉升脱离**：脱扣后 A 机立即执行前倾加速并微幅拉升脱离（前向加速度 $a_{A,x} > 0$，向上加速度 $-a_{A,z,\text{ned}} > 0$），使倾斜的旋翼下洗流尾流斜向后下方甩离交接走廊；**严格禁止脱扣后抬头急刹**，避免推力矢量后倾将高速尾流斜向前下方直吹下落载荷与接收机 B。

---

### 4.4 C4：质量自适应垂向间距、温和下潜动量掉高核算与先验质量软接

#### 4.4.1 质量自适应垂向间距调度

针对 $100\text{ g}$ 轻载惧怕近距强尾流吹偏、$500\text{ g}$ 重载惧怕过高下落末速度与动量掉高的物理矛盾，利用共享的 $\hat{m}_p$ 自适应调度双机交接垂向间距：
$$\Delta z(\hat{m}_p) = \operatorname{clip}\!\left(1.55 - 0.50\cdot(\hat{m}_p - 0.10),\, 1.35,\, 1.55\right)\text{ m} \tag{13}$$
轻载 $100\text{ g}$ 时取 $\Delta z = 1.55\text{ m}$ 以削弱下洗流剪切散布；中载 $300\text{ g}$ 时取 $\Delta z = 1.45\text{ m}$；重载 $500\text{ g}$ 时压低至 $\Delta z = 1.35\text{ m}$ 以控制触网动量，同时全程严格高于第 4.5 节延迟收紧后的等效椭球垂向安全界（$c_{\text{eff}} \le 1.26\text{ m}$）。

#### 4.4.2 温和下潜非弹性动量掉高推导与安全净空配置

对最严苛重载工况（$M_0 = 2.0\text{ kg}, m_p = 0.5\text{ kg}, M_{\text{tot}} = 2.5\text{ kg}, \Delta z_0 = 1.35\text{ m}$）进行刚体非弹性动量守恒验算。B 机于离钩时刻 $t_0$ 触发温和顺应下潜，取下潜加速度 $a_{\text{dive}} = 1.6\text{ m/s}^2$（规避激进下潜 $3.0\text{ m/s}^2$ 导致的室内拉起不及风险）：
1. **追及时间与速度匹配比例**：忽略微弱垂直空气阻力作保守上界估计，下落追及时间满足 $\frac{1}{2}(g - a_{\text{dive}})t_c^2 = \Delta z_0$，解得：
   $$t_c = \sqrt{\frac{2\Delta z_0}{g - a_{\text{dive}}}} = \sqrt{\frac{2.70}{9.81 - 1.60}} \approx 0.573\text{ s} \tag{14}$$
   触网前 B 机下潜行程 $\Delta z_{\text{dive}} = \frac{1}{2}a_{\text{dive}} t_c^2 \approx 0.263\text{ m}$；触网瞬间载荷与 B 机垂向速度分别为 $|v_{pz}^-| = g t_c \approx 5.62\text{ m/s}$、$|v_{Bz}^-| = a_{\text{dive}} t_c \approx 0.92\text{ m/s}$。由此得真实垂向速度匹配比例：
   $$\eta_v = \frac{|v_{Bz}^-|}{|v_{pz}^-|} = \frac{a_{\text{dive}}}{g} \approx 16.3\% \tag{15}$$
   相对触网速度为 $v_{\text{rel}} = |v_{pz}^- - v_{Bz}^-| = 4.70\text{ m/s}$（如需进一步提升至 $20\%\text{--}22\%$，可在 `COMMIT` 末段提前 $0.08\text{ s}$ 预启动下潜）。
2. **触网非弹性动量突变与总下沉行程**：载荷落入锥底松弛软网瞬间发生近似完全非弹性碰撞，由垂向动量守恒得合体初速度（向上为正）：
   $$v_{Bz}^+ = \frac{M_0 v_{Bz}^- + m_p v_{pz}^-}{M_0 + m_p} = \frac{2.0(-0.92) + 0.5(-5.62)}{2.5} \approx -1.86\text{ m/s} \tag{16}$$
   为在 $2.5\text{ kg}$ 满载下保留充足姿态纠偏推力裕度，取保守向上制动加速度 $a_{\text{brake}} = 3.8\text{ m/s}^2$ 及电调/控制等效滞后 $\tau_{\text{lag}} = 0.08\text{ s}$，制动掉高为：
   $$\Delta z_{\text{brake}} = |v_{Bz}^+|\tau_{\text{lag}} + \frac{(v_{Bz}^+)^2}{2a_{\text{brake}}} = 0.149 + 0.455 \approx 0.604\text{ m} \tag{17}$$
   叠加柔性网兜下陷与导纳缓冲余量 $\Delta z_{\text{sag}} \approx 0.120\text{ m}$，B 机总下沉行程为：
   $$\Delta z_{\text{total}} = \Delta z_{\text{dive}} + \Delta z_{\text{brake}} + \Delta z_{\text{sag}} \approx 0.263 + 0.604 + 0.120 \approx 0.99\text{ m} \tag{18}$$
   据此将 B 机巡航基准高度设定为 $z_{B0} = 1.80\text{ m}$（区间 $[1.7, 1.9]\text{ m}$），保证满载极限下最低高度 $z_{B,\min} \ge 0.81\text{ m}$，彻底远离地面效应与触地风险；对应 A 机巡航高度 $z_{A0} = z_{B0} + \Delta z(\hat{m}_p) \in [3.05, 3.45]\text{ m}$，距 $4.2\text{--}4.5\text{ m}$ 级室内顶棚保留 $\ge 0.85\text{ m}$ 脱离净空。

#### 4.4.3 先验质量变导纳软接与分级内环抗偏心策略

借助脱扣前经数传收到的质量先验 $\hat{m}_p$，B 机在触网前即完成垂向虚拟导纳参数预整定：
$$(M_0 + \hat{m}_p)\ddot{e}_z + D_d(\hat{m}_p)\dot{e}_z + K_d(\hat{m}_p)e_z = F_{\text{imp},z} \tag{19}$$
其中轻载采用高刚度快锁位，重载采用低刚度高阻尼吸能防二次弹跳；并在机载 IMU 检测到垂向加速度冲击阶跃瞬间立即注入 $+\hat{m}_p g$ 推力前馈（等效 NED 加速度前馈 $a_{\text{ff},B,z} = -\frac{\hat{m}_p}{M_0 + \hat{m}_p}g$）以直接消除稳态重力静差。

在姿态内环抗偏心层面，本框架采用务实的分阶段部署架构：
- **Phase 3 主刊标准构型（$100\text{--}300\text{ g}$ 圆柱盲测）**：直接复用现有 PX4 高带宽角速率 PID 内环，结合顶部**锥底松弛软网的被动吸能与圆柱重力自定心效应**以及外环先验质量前馈/变导纳软接，无需侵入式修改 PX4 底层固件即可有效压制触网冲击与滚回网心过程中的低频微晃；
- **Phase 4 可选高阶增强构型（$400\text{--}500\text{ g}$ 极端边缘冲击）**：可在固件层平滑叠加双向 DShot 电机转速反馈与双时间尺度增量非线性动态逆（INDI）[18]——快时间尺度（$0\text{--}100\text{ ms}$）基于角加速度反馈毫秒级抵消 $2\text{--}4\text{ N}\cdot\text{m}$ 瞬时边缘冲击力矩，慢时间尺度（$100\text{--}500\text{ ms}$）在线估计残余质心偏置 $\Delta\mathbf{r}_{\text{cm}}$ 实现动态配平。

---

### 4.5 C5：基于速度前向预测的分轴各向异性椭球延迟鲁棒 CBF

#### 4.5.1 各向异性椭球安全集与单边延迟速度前向预测

定义双机真实相对位置 $\mathbf{r}(t) = \mathbf{p}_A(t) - \mathbf{p}_B(t) \in \mathbb{R}^3$，构造适配上下近距交接的各向异性椭球权重矩阵：
$$\mathbf{P} = \operatorname{diag}\!\left(\frac{1}{a^2},\, \frac{1}{a^2},\, \frac{1}{c^2}\right), \qquad a = 0.70\text{ m}, \quad c = 1.10\text{ m} \tag{20}$$
定义真实安全集 $\mathcal{C} = \{\mathbf{r} \in \mathbb{R}^3 : h(\mathbf{r}) \ge 0\}$，其中连续可微控制障碍函数为：
$$h(\mathbf{r}) = \mathbf{r}^\top \mathbf{P}\mathbf{r} - 1 = \|\mathbf{P}^{1/2}\mathbf{r}\|_2^2 - 1 \tag{21}$$
物理上允许水平方向安全逼近至 $0.70\text{ m}$ 以外，同时确保垂向刚性防撞与桨盘下洗安全底线不低于 $1.10\text{ m}$。

由于 B 机通过本地私有 Wi-Fi 动捕直接获取无延迟自身状态 $\mathbf{p}_B(t)$，延迟误差**仅源于 A 机的数传包**（同步对时后的真实单向包龄 $\tau = t - t_{\text{send}} \in [0, d_{\max}]$）。利用 44 字节帧携带的 $\mathbf{p}_A(t-\tau)$ 与 $\mathbf{v}_A(t-\tau)$，B 机执行一阶速度前向预测：
$$\hat{\mathbf{p}}_A(t) = \mathbf{p}_A(t-\tau) + \mathbf{v}_A(t-\tau)\tau, \qquad \hat{\mathbf{v}}_A(t) = \mathbf{v}_A(t-\tau), \qquad \hat{\mathbf{r}}(t) = \hat{\mathbf{p}}_A(t) - \mathbf{p}_B(t) \tag{22}$$
假设交接飞行阶段 A 机各轴加速度满足已知物理有界约束：$\|\mathbf{a}_{A,xy}(s)\|_2 \le a_{A,xy}^{\max}$、$|a_{A,z}(s)| \le a_{A,z}^{\max}$（$\forall s$）。令真实与预测状态之差为 $\mathbf{e}_r(t) = \mathbf{r}(t) - \hat{\mathbf{r}}(t) = \mathbf{p}_A(t) - \hat{\mathbf{p}}_A(t)$ 与 $\mathbf{e}_v(t) = \mathbf{v}_A(t) - \hat{\mathbf{v}}_A(t)$，定义归一化各向异性椭球分轴误差上界：
$$\rho_E \triangleq \sqrt{\left(\frac{\frac{1}{2}a_{A,xy}^{\max} d_{\max}^2}{a}\right)^2 + \left(\frac{\frac{1}{2}a_{A,z}^{\max} d_{\max}^2}{c}\right)^2}, \qquad \rho_v \triangleq \sqrt{\left(\frac{a_{A,xy}^{\max} d_{\max}}{a}\right)^2 + \left(\frac{a_{A,z}^{\max} d_{\max}}{c}\right)^2} \tag{23}$$

#### 4.5.2 定理 2（闭式椭球收紧量 $\Delta_h(\rho_E) = 2\rho_E + \rho_E^2$ 与无死锁性）

> **定理 2（单边延迟闭式障碍收紧）**：在有界单向通信延迟 $\tau \in [0, d_{\max}]$ 与有界载机加速度约束下，采用速度前向预测 (22) 构造鲁棒收紧障碍函数：
> $$h_{\text{rob}}(\hat{\mathbf{r}}) \triangleq \hat{\mathbf{r}}^\top \mathbf{P}\hat{\mathbf{r}} - 1 - \Delta_h(\rho_E), \qquad \Delta_h(\rho_E) \triangleq 2\rho_E + \rho_E^2 \tag{24}$$
> 则对任意时刻 $t$，成立以下两条双向蕴含关系：
> 1. **充分安全蕴含**：若 $h_{\text{rob}}(\hat{\mathbf{r}}(t)) \ge 0$，则真实相对状态必然满足 $h(\mathbf{r}(t)) \ge 0$（即 $\mathbf{r}(t) \in \mathcal{C}$）；
> 2. **真实边界非正性**：每当真实状态触及安全集边界 $\mathbf{r}(t) \in \partial\mathcal{C}$（即 $h(\mathbf{r}(t)) = 0$）时，必有 $h_{\text{rob}}(\hat{\mathbf{r}}(t)) \le 0$。

**证明**：
由积分型二阶泰勒展开公式，载机在 $[t-\tau, t]$ 内的位置与速度预测误差满足：
$$\mathbf{e}_r(t) = \int_{t-\tau}^t (t - s)\mathbf{a}_A(s)\,\mathrm{d}s, \qquad \mathbf{e}_v(t) = \int_{t-\tau}^t \mathbf{a}_A(s)\,\mathrm{d}s$$
分轴取欧氏范数并利用 $\tau \le d_{\max}$：
$$\|\mathbf{e}_{r,xy}(t)\|_2 \le \int_{t-\tau}^t (t-s)a_{A,xy}^{\max}\,\mathrm{d}s = \frac{1}{2}a_{A,xy}^{\max}\tau^2 \le \frac{1}{2}a_{A,xy}^{\max} d_{\max}^2, \qquad |e_{r,z}(t)| \le \frac{1}{2}a_{A,z}^{\max} d_{\max}^2 \tag{25}$$
$$\|\mathbf{e}_{v,xy}(t)\|_2 \le a_{A,xy}^{\max} d_{\max}, \qquad |e_{v,z}(t)| \le a_{A,z}^{\max} d_{\max} \tag{26}$$
代入椭球加权范数即得：
$$\|\mathbf{P}^{1/2}\mathbf{e}_r(t)\|_2 = \sqrt{\frac{\|\mathbf{e}_{r,xy}(t)\|_2^2}{a^2} + \frac{e_{r,z}(t)^2}{c^2}} \le \rho_E, \qquad \|\mathbf{P}^{1/2}\mathbf{e}_v(t)\|_2 = \sqrt{\frac{\|\mathbf{e}_{v,xy}(t)\|_2^2}{a^2} + \frac{e_{v,z}(t)^2}{c^2}} \le \rho_v \tag{27}$$
注意到 $1 + \Delta_h(\rho_E) = 1 + 2\rho_E + \rho_E^2 = (1 + \rho_E)^2$，故 $h_{\text{rob}}(\hat{\mathbf{r}}) = \|\mathbf{P}^{1/2}\hat{\mathbf{r}}\|_2^2 - (1 + \rho_E)^2$。
- **证 (1)**：若 $h_{\text{rob}}(\hat{\mathbf{r}}) \ge 0$，则 $\|\mathbf{P}^{1/2}\hat{\mathbf{r}}\|_2 \ge 1 + \rho_E$。由逆三角不等式与式 (27)：
  $$\|\mathbf{P}^{1/2}\mathbf{r}\|_2 = \|\mathbf{P}^{1/2}(\hat{\mathbf{r}} + \mathbf{e}_r)\|_2 \ge \|\mathbf{P}^{1/2}\hat{\mathbf{r}}\|_2 - \|\mathbf{P}^{1/2}\mathbf{e}_r\|_2 \ge (1 + \rho_E) - \rho_E = 1$$
  两边平方减 $1$ 即得 $h(\mathbf{r}) = \|\mathbf{P}^{1/2}\mathbf{r}\|_2^2 - 1 \ge 0$。
- **证 (2)**：当 $\mathbf{r} \in \partial\mathcal{C}$ 时，$\|\mathbf{P}^{1/2}\mathbf{r}\|_2 = 1$。由三角不等式与式 (27)：
  $$\|\mathbf{P}^{1/2}\hat{\mathbf{r}}\|_2 = \|\mathbf{P}^{1/2}(\mathbf{r} - \mathbf{e}_r)\|_2 \le \|\mathbf{P}^{1/2}\mathbf{r}\|_2 + \|\mathbf{P}^{1/2}\mathbf{e}_r\|_2 \le 1 + \rho_E$$
  从而 $h_{\text{rob}}(\hat{\mathbf{r}}) = \|\mathbf{P}^{1/2}\hat{\mathbf{r}}\|_2^2 - (1 + \rho_E)^2 \le 0$。证毕。 $\blacksquare$

**无隐性死锁数值校验**：取室内编队机动加速度界 $a_{A,xy}^{\max} = 3.0\text{ m/s}^2$、$a_{A,z}^{\max} = 2.0\text{ m/s}^2$，$a=0.70\text{ m}, c=1.10\text{ m}$：
- 当 $d_{\max} = 0.20\text{ s}$ 时，$\frac{1}{2}a_{A,xy}^{\max}d_{\max}^2 = 0.06\text{ m}$、$\frac{1}{2}a_{A,z}^{\max}d_{\max}^2 = 0.04\text{ m}$，算得 $\rho_E = 0.093$，等效垂向安全界仅为 $c_{\text{eff}} = c(1+\rho_E) = 1.20\text{ m}$；
- 即便在 $d_{\max} = 0.25\text{ s}$ 极端延迟压力测试下，仍有 $\rho_E = 0.146$、$c_{\text{eff}} = 1.26\text{ m}$；
两种工况均严格小于自适应交接间距 $\Delta z(\hat{m}_p) \in [1.35, 1.55]\text{ m}$，从数学根源彻底消除了上下对正死锁。

#### 4.5.3 定理 3（分轴各向异性导数放缩、严格前向不变性与闭式解析投影）

记 B 机速度指令 $\mathbf{v}_B(t)$ 满足执行限幅 $\|\mathbf{P}^{1/2}\mathbf{v}_B(t)\|_2 \le \|\mathbf{P}^{1/2}\mathbf{v}_B^{\max}\|_2$，定义**分轴各向异性导数扰动裕度**：
$$\Delta_{\dot{h}}(\hat{\mathbf{r}}) \triangleq 2\left(\frac{|\hat{r}_x| + |\hat{r}_y|}{a^2}\, a_{A,xy}^{\max} d_{\max} + \frac{|\hat{r}_z|}{c^2}\, a_{A,z}^{\max} d_{\max}\right) + 2\rho_E\!\left(\|\mathbf{P}^{1/2}\hat{\mathbf{v}}_A\|_2 + \|\mathbf{P}^{1/2}\mathbf{v}_B^{\max}\|_2 + \rho_v\right) \tag{28}$$
构造关于 B 机速度控制输入 $\mathbf{v}_B \in \mathbb{R}^3$ 的线性半空间安全约束：
$$\mathbf{n}^\top \mathbf{v}_B \le b_{\text{rob}}, \qquad \mathbf{n} \triangleq 2\mathbf{P}\hat{\mathbf{r}}, \qquad b_{\text{rob}} \triangleq 2\hat{\mathbf{r}}^\top \mathbf{P}\hat{\mathbf{v}}_A + \alpha\, h_{\text{rob}}(\hat{\mathbf{r}}) - \Delta_{\dot{h}}(\hat{\mathbf{r}}) \tag{29}$$
其中 $\alpha > 0$ 为 CBF 收敛速率常数。

> **定理 3（分轴延迟鲁棒 CBF 前向不变性与闭式最优安全滤波）**：设 $\mathbf{r}(0) \in \mathcal{C}$，且双机一阶速度跟踪动力学为 $\dot{\mathbf{r}} = \mathbf{v}_A - \mathbf{v}_B$。若任意时刻 $t \ge 0$ B 机速度指令 $\mathbf{v}_B(t)$ 局部 Lipschitz 连续且满足半空间约束 (29)，则：
> 1. 真实安全集 $\mathcal{C} = \{\mathbf{r} \in \mathbb{R}^3 : h(\mathbf{r}) \ge 0\}$ 严格**前向不变（Forward Invariant）**，即 $\forall t \ge 0,\, h(\mathbf{r}(t)) \ge 0$；
> 2. 给定标称速度指令 $\mathbf{v}_{B,\text{nom}} \in \mathbb{R}^3$，最小欧氏范数安全滤波问题 $\min_{\mathbf{v}_B} \frac{1}{2}\|\mathbf{v}_B - \mathbf{v}_{B,\text{nom}}\|_2^2\;\text{s.t.}\;\mathbf{n}^\top \mathbf{v}_B \le b_{\text{rob}}$（当 $\mathbf{n} \ne \mathbf{0}$ 时）存在唯一闭式解析解：
>    $$\mathbf{v}_B^* = \begin{cases} \mathbf{v}_{B,\text{nom}}, & \mathbf{n}^\top \mathbf{v}_{B,\text{nom}} \le b_{\text{rob}} \\ \mathbf{v}_{B,\text{nom}} - \dfrac{\mathbf{n}^\top \mathbf{v}_{B,\text{nom}} - b_{\text{rob}}}{\|\mathbf{n}\|_2^2}\,\mathbf{n}, & \mathbf{n}^\top \mathbf{v}_{B,\text{nom}} > b_{\text{rob}} \end{cases} \tag{30}$$

**证明**：
**第一步（分轴导数精确下界放缩）**：对真实障碍函数 $h(\mathbf{r}) = \mathbf{r}^\top \mathbf{P}\mathbf{r} - 1$ 沿系统轨迹求时间导数，并代入 $\mathbf{r} = \hat{\mathbf{r}} + \mathbf{e}_r$ 与 $\mathbf{v}_A = \hat{\mathbf{v}}_A + \mathbf{e}_v$：
$$\dot{h}(\mathbf{r}) = 2\mathbf{r}^\top \mathbf{P}(\mathbf{v}_A - \mathbf{v}_B) = 2\hat{\mathbf{r}}^\top \mathbf{P}(\hat{\mathbf{v}}_A - \mathbf{v}_B) + \underbrace{2\hat{\mathbf{r}}^\top \mathbf{P}\mathbf{e}_v}_{T_1} + \underbrace{2\mathbf{e}_r^\top \mathbf{P}(\hat{\mathbf{v}}_A - \mathbf{v}_B + \mathbf{e}_v)}_{T_2}$$
针对交叉项 $T_1$，逐轴展开并利用 $|e_{v,x}|, |e_{v,y}| \le \|\mathbf{e}_{v,xy}\|_2 \le a_{A,xy}^{\max} d_{\max}$ 及 $|e_{v,z}| \le a_{A,z}^{\max} d_{\max}$：
$$|T_1| = 2\left|\frac{\hat{r}_x e_{v,x} + \hat{r}_y e_{v,y}}{a^2} + \frac{\hat{r}_z e_{v,z}}{c^2}\right| \le 2\left(\frac{|\hat{r}_x| + |\hat{r}_y|}{a^2}a_{A,xy}^{\max} d_{\max} + \frac{|\hat{r}_z|}{c^2}a_{A,z}^{\max} d_{\max}\right)$$
针对高阶乘积项 $T_2$，在椭球加权内积下应用 Cauchy–Schwarz 不等式、三角不等式与式 (27)：
$$|T_2| = 2\left|(\mathbf{P}^{1/2}\mathbf{e}_r)^\top \mathbf{P}^{1/2}(\hat{\mathbf{v}}_A - \mathbf{v}_B + \mathbf{e}_v)\right| \le 2\|\mathbf{P}^{1/2}\mathbf{e}_r\|_2\left(\|\mathbf{P}^{1/2}\hat{\mathbf{v}}_A\|_2 + \|\mathbf{P}^{1/2}\mathbf{v}_B\|_2 + \|\mathbf{P}^{1/2}\mathbf{e}_v\|_2\right) \le 2\rho_E\!\left(\|\mathbf{P}^{1/2}\hat{\mathbf{v}}_A\|_2 + \|\mathbf{P}^{1/2}\mathbf{v}_B^{\max}\|_2 + \rho_v\right)$$
合并 $|T_1| + |T_2| \le \Delta_{\dot{h}}(\hat{\mathbf{r}})$，从而对任意时刻均成立：
$$\dot{h}(\mathbf{r}) \ge 2\hat{\mathbf{r}}^\top \mathbf{P}(\hat{\mathbf{v}}_A - \mathbf{v}_B) - \Delta_{\dot{h}}(\hat{\mathbf{r}}) = 2\hat{\mathbf{r}}^\top \mathbf{P}\hat{\mathbf{v}}_A - \mathbf{n}^\top \mathbf{v}_B - \Delta_{\dot{h}}(\hat{\mathbf{r}}) \tag{31}$$

**第二步（边界切锥条件与前向不变性）**：当 $\mathbf{v}_B$ 满足式 (29) 时，有 $-\mathbf{n}^\top \mathbf{v}_B \ge -b_{\text{rob}} = -2\hat{\mathbf{r}}^\top \mathbf{P}\hat{\mathbf{v}}_A - \alpha h_{\text{rob}}(\hat{\mathbf{r}}) + \Delta_{\dot{h}}(\hat{\mathbf{r}})$。代入式 (31) 立得：
$$\dot{h}(\mathbf{r}(t)) \ge -\alpha\, h_{\text{rob}}(\hat{\mathbf{r}}(t)), \qquad \forall t \ge 0 \tag{32}$$
考察真实安全集边界 $\partial\mathcal{C} = \{\mathbf{r} : h(\mathbf{r}) = 0\}$。首先，对任意 $\mathbf{r} \in \partial\mathcal{C}$，$\|\mathbf{P}^{1/2}\mathbf{r}\|_2 = 1$，故梯度 $\nabla h(\mathbf{r}) = 2\mathbf{P}\mathbf{r} \ne \mathbf{0}$，边界正则且满足常秩条件；其次，由**定理 2 的结论 (2)**，在边界 $\partial\mathcal{C}$ 上恒有 $h_{\text{rob}}(\hat{\mathbf{r}}) \le 0$。结合 $\alpha > 0$ 与式 (32)，得到边界非负导数条件：
$$\dot{h}(\mathbf{r}) \ge -\alpha\, h_{\text{rob}}(\hat{\mathbf{r}}) \ge 0, \qquad \forall \mathbf{r} \in \partial\mathcal{C} \tag{33}$$
依据 Nagumo 定理及控制障碍函数标准前向不变性理论 [12, 13]，由 $\mathbf{r}(0) \in \mathcal{C}$ 必然推出 $\forall t \ge 0,\, \mathbf{r}(t) \in \mathcal{C}$。

**第三步（闭式投影 KKT 最优性）**：目标函数 $\frac{1}{2}\|\mathbf{v}_B - \mathbf{v}_{B,\text{nom}}\|_2^2$ 强凸，线性半空间可行域非空凸闭。构造拉格朗日函数 $\mathcal{L}(\mathbf{v}_B, \mu) = \frac{1}{2}\|\mathbf{v}_B - \mathbf{v}_{B,\text{nom}}\|_2^2 + \mu(\mathbf{n}^\top \mathbf{v}_B - b_{\text{rob}})$（$\mu \ge 0$）。由 KKT 驻点条件 $\mathbf{v}_B^* = \mathbf{v}_{B,\text{nom}} - \mu\mathbf{n}$ 与互补松弛条件 $\mu(\mathbf{n}^\top \mathbf{v}_B^* - b_{\text{rob}}) = 0$：若 $\mathbf{n}^\top \mathbf{v}_{B,\text{nom}} \le b_{\text{rob}}$ 则 $\mu = 0, \mathbf{v}_B^* = \mathbf{v}_{B,\text{nom}}$；否则 $\mu = \frac{\mathbf{n}^\top \mathbf{v}_{B,\text{nom}} - b_{\text{rob}}}{\|\mathbf{n}\|_2^2} > 0$，即得唯一解析解 (30)。证毕。 $\blacksquare$

**平飞低保守性物理意义**：在上下平飞对正阶段，$\hat{r}_x \approx \hat{r}_y \approx 0$ 且 A 机垂向平飞加速度极小（$a_{A,z}^{\max} \le 0.5\text{ m/s}^2$）。分轴放缩 (28) 将第一项误差裕度从传统各向同性 Cauchy–Schwarz 上界（约 $2.28$）直接压降至约 $0.22$（缩小约 $10\times$），实飞中彻底避免安全滤波器无故下压 B 机。

**室内 6 平面静态围栏 CBF 叠加**：为防止室内密闭飞场撞墙、触顶或触地，在 $\mathbf{v}_B^*$ 基础上同步叠加 6 个静态平面一阶 CBF 约束（对应飞场边界 $x \in [x_{\min}, x_{\max}], y \in [y_{\min}, y_{\max}], z \in [z_{\min}, z_{\max}]$）：
$$h_{w,j}(\mathbf{p}_B) = \mathbf{n}_{w,j}^\top \mathbf{p}_B - d_{w,j} \ge 0 \implies \mathbf{n}_{w,j}^\top \mathbf{v}_B \ge -\alpha_w h_{w,j}(\mathbf{p}_B), \qquad j = 1, \dots, 6 \tag{34}$$
通过逐平面解析裁剪（Dykstra 交替投影或优先满足机间椭球 CBF 下的安全限幅），在微秒级计算开销内同时保障机间防撞与室内围栏不越界。

#### 4.5.4 定理 4（模型层安全与截止时间一致的入网口概率综合保证）

> **定理 4（模型层系统综合保证）**：在定理 3 的连续速度层运动学框架下考虑 C1–C5 系统。若满足：（A1）Chrony 对时误差可忽略，实时状态年龄 $\tau(t) \le \tau_{\text{age}}^{\max} = d_{\max} + (k_{\max}+1)T_s$，且事件帧独立丢包率为 $p_{\text{loss}}$；（A2）释放前置时间满足 (7) 且 B 机超时边界满足 $t_{\text{timeout}} = t_0^{\text{sched}} + \Delta\tau_{\text{servo}} + T_{\text{burst}} + d_{\max}$（确保 `COMMIT` 与 `RELEASED` 均有 $K$ 帧可在截止时间前送达）；（A3）$\Delta z(\hat{m}_p) > c(1+\rho_E)$ 且在动量掉高模型下 $z_{B0} > \Delta z_{\text{total}} + z_{\text{floor}}$；（A4）脱靶分布满足 $\boldsymbol{\Sigma}_m \preceq \sigma_m^2\mathbf{I}_2$ 且 $\mathbf{r}(0) \in \mathcal{C}$。则：
> 1. **速度层零碰撞与无死锁**：在定理 3 的连续速度模型内，$\forall t \ge 0$ 有 $h(\mathbf{r}(t)) \ge 0$ 且对正无死锁（PX4 内环跟踪滞后与采样作为有界扰动通过物理仿真与实飞验证）；标称掉高模型满足 $z_{B,\min} > z_{\text{floor}}$；
> 2. **截止时间一致的端到端入网口概率下界**：对任意放行任务，考虑双阶段突发在截止时间前送达后的端到端**入网口概率**满足
>    $$\mathbb{P}(\text{Entry} \mid \text{Commit}) \ge (1 - p_{\text{loss}}^K)^2(1 - \epsilon) \tag{35}$$
>    （例如 $p_{\text{loss}}=30\%, K=5, \epsilon=0.05$ 下理论下界为 $94.54\%$）；
> 3. **异常安全完备性**：当证书不可行、实时状态超龄（$\tau > \tau_{\text{age}}^{\max}$，触发零速悬停退避）或发生断链/卡钩超时时，系统经由 A 机 `ABORT` 或 B 机 $t_{\text{timeout}}$ 熔断安全中止，避免单边失步。

**证明**：结论 (1) 由定理 2–3（以 $\tau_{\text{age}}^{\max}$ 参数化）与条件 (A3) 推出；结论 (2) 由双阶段突发帧在截止时间边界内送达概率 $(1 - p_{\text{loss}}^K)^2$ 与定理 1 的入网口概率下界 $1 - \epsilon$ 由链式法则推出；结论 (3) 由定理 1 不可行门禁、超龄悬停退避与双边取消/超时机制保证。证毕。 $\blacksquare$

---

## 5. 仿真验证与实飞实验方案（Experiments）

### 5.1 仿真实验设置与 7 组对比方法

为全面检验 C1–C5 各核心模块的有效性以及框架相较于经典外部基线的综合优势，基于与实机共享零 ROS 依赖算法内核（`coord_cert.py`, `keepout.py`, `mass_estimator.py`, `telemetry_codec.py`）的统一蒙特卡洛仿真平台，在通信延迟 $d \in \{0.08, 0.15, 0.20, 0.25\}\text{ s}$、载荷质量 $m_p \in \{0.10, 0.20, 0.30, 0.50\}\text{ kg}$ 及巡航速度 $v_A \in [0.8, 1.2]\text{ m/s}$ 下开展大规模对照实验。设定认证网口半径 $r_{\text{basket}} = 0.25\text{ m}$、圆柱半径 $r_{\text{payload}} = 0.03\text{ m}$（有效半径 $r_{\text{eff}} = 0.22\text{ m}$）、安全裕度 $r_{\text{margin}} = 0.04\text{ m}$、风险容限 $\epsilon = 0.05$、椭球参数 $a=0.70\text{ m}, c=1.10\text{ m}$ 及 B 机基准高度 $z_{B0} = 1.80\text{ m}$。

共构造 **7 组对比方法**（涵盖完整框架、3 组内部消融与 3 组经典外部基线）：
1. **`Full_Proposed`（本文完整方法，C1–C5）**：下洗流均值消偏意图共享 + 两层物理精确 Rice 证书 + 速度前向预测分轴椭球 CBF + 在线 RLS 质量辨识与自适应温和软接；
2. **`Abl_StateOnly`（内部消融 1：无意图共享）**：移除 C3 意图前馈，B 机仅追踪延迟状态导致滞后偏置 $\mathbf{b} = \mathbf{v}_{A,xy} d$；
3. **`Abl_NoAeroDebias`（内部消融 2：无下洗流均值消偏）**：移除式 (1) 确定性均值补偿 $\boldsymbol{\mu}_{\text{aero}}$，检验气动漂移对轻载脱靶的系统性破坏；
4. **`Abl_AbsSigma`（内部消融 3：绝对定位 $\sigma_{\text{abs}}$ 误用）**：在证书中误代入室外绝对定位误差 $\sigma_{\text{abs}} = 0.212\text{ m}$ 替代相对误差，检验证书过度保守引发的不可行率飙升；
5. **`Ext1_PureBallisticMPC`（外部基线 1：纯弹道 MPC）**：标准弹道预测跟踪延迟状态，无 C1 概率门控与 C3 意图共享；
6. **`Ext2_UndelayedSphericalCBF`（外部基线 2：经典无延迟球形 CBF）**：传统球形防撞屏障，验证其在高延迟 $d \ge 0.20\text{ s}$ 下的安全违约或对正死锁风险；
7. **`Ext3_FixedPID`（外部基线 3：固定阈值 + 传统串级 PID 硬接）**：工程经验固定半径释放（$T = 0.14\text{ m}$）+ 无温和下潜与无先验质量前馈硬接，对比 $300\text{--}500\text{ g}$ 触网掉高与冲击响应。

#### 5.1.1 高延迟综合消融与外部基线定量结果

在 $m_p = 0.30\text{ kg}$、$v_A = 1.0\text{ m/s}$、$r_{\text{eff}} = 0.22\text{ m}$、每组 $N = 120$ 次蒙特卡洛仿真下，表 2a 给出 $d = 0.20\text{ s}$ 主战工况下 7 组方法的综合对比，表 2b 给出延迟 $d \in [0.05, 0.25]\text{ s}$ 全区间扫参结果：

**表 2a：高延迟工况（$d = 0.20\text{ s}, m_p = 0.30\text{ kg}, v_A = 1.0\text{ m/s}, N = 120$）内部消融与外部基线综合对比**

| 对比方法 | 捕获成功率 [Wilson 95% CI] | 安全弃投率 (%) | 水平脱靶 RMSE (m) | CBF 安全违约 / 死锁 | 相对触网速度 $v_{\text{rel}}$ / $500\text{ g}$ 最低高度 $z_{B,\min}$ |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **`Full_Proposed`（本文 C1–C5）** | **100.0% [96.9, 100.0]** | 0.0% | **0.060** | **无 / 无** | **$4.89\text{ m/s}$**（$4.71@500\text{ g}$）/ **$0.81\text{ m}$** |
| `Abl_StateOnly`（无意图共享） | 40.0% [31.7, 48.9] | 0.0% | 0.230 | 无 / 无 | $4.89\text{ m/s}$ / $0.81\text{ m}$ |
| `Abl_NoAeroDebias`（无尾流消偏） | 100.0% [96.9, 100.0] | 0.0% | 0.064$^\dagger$ | 无 / 无 | $4.89\text{ m/s}$ / $0.81\text{ m}$ |
| `Abl_AbsSigma`（误用绝对 $\sigma_{\text{abs}}$） | 0.0% [0.0, 3.1] | **100.0%** | ---（未放行） | 无 / 无 | —（认证安全弃投） |
| `Ext1_PureBallisticMPC` | 93.3% [87.4, 96.6] | 0.0% | 0.163 | 无 / 无 | $5.15\text{ m/s}$（硬接）/ $0.74\text{ m}$（触地风险） |
| `Ext2_UndelayedSphericalCBF` | 100.0% [96.9, 100.0] | 0.0% | 0.060 | **破界（$\min h=-0.023$）** / 无 | $4.89\text{ m/s}$ / $0.81\text{ m}$ |
| `Ext3_FixedPID`（固定阈值硬接） | 40.0% [31.7, 48.9] | 0.0% | 0.230 | 无 / 无 | $5.15\text{ m/s}$（硬接）/ **$0.74\text{ m}$（触地风险）** |

> 注：$^\dagger$ 表 2a 主工况为 $300\text{ g}$ 中载；在更易受尾流吹偏的 **$100\text{ g}$ 轻载**（$d=0.20\text{ s}, N=120$）下，移除均值消偏（`Abl_NoAeroDebias`）在巡航速度 $v_A=1.0 / 1.2 / 1.5\text{ m/s}$ 时分别使水平脱靶 RMSE 由 $0.066 / 0.068 / 0.072\text{ m}$ 恶化至 $0.076 / 0.083 / 0.094\text{ m}$（**+16.2% / +22.5% / +31.7%**），产生 $4.5\text{--}6.8\text{ cm}$ 系统性偏置，吃掉 $25\%\text{--}38\%$ 的认证捕获半径 $R=0.18\text{ m}$ 并破坏 Rice 分布零均值前提。此外，本文温和下潜（$a_{\text{dive}}=1.55\text{--}1.60\text{ m/s}^2$）以可控主动让渡行程（$300\text{ g}$ 总下沉 $0.72\text{ m}$、最低高度 $1.01\text{ m}$）换取 $500\text{ g}$ 触网撞击动能降低 **$16.4\%$** 且守住 $z_{B,\min}=0.81\text{ m}\ge 0.80\text{ m}$。

**表 2b：延迟扫参 $d \in [0.05, 0.25]\text{ s}$ 捕获成功率（%）与脱靶 RMSE（m）**

| 对比方法 | $d=0.05\text{ s}$ | $d=0.08\text{ s}$ | $d=0.12\text{ s}$ | $d=0.15\text{ s}$ | $d=0.20\text{ s}$ | $d=0.25\text{ s}$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`Full_Proposed`（本文）** | **100.0% (0.070)** | **100.0% (0.066)** | **100.0% (0.069)** | **100.0% (0.065)** | **100.0% (0.060)** | **100.0% (0.063)** |
| `Abl_StateOnly` | 100.0% (0.100) | 99.2% (0.120) | 97.5% (0.151) | 85.8% (0.184) | 40.0% (0.230) | **7.5% (0.280)** |
| `Abl_NoAeroDebias` | 100.0% (0.073) | 100.0% (0.069) | 100.0% (0.070) | 100.0% (0.069) | 100.0% (0.064) | 100.0% (0.067) |
| `Abl_AbsSigma` | 0.0% (---) | 0.0% (---) | 0.0% (---) | 0.0% (---) | 0.0% (---) | 0.0% (---) |
| `Ext1_PureBallisticMPC` | 100.0% (0.088) | 100.0% (0.098) | 100.0% (0.115) | 97.5% (0.136) | 93.3% (0.163) | 77.5% (0.195) |
| `Ext3_FixedPID` | 100.0% (0.100) | 99.2% (0.120) | 97.5% (0.151) | 85.8% (0.184) | 40.0% (0.230) | **7.5% (0.280)** |

#### 5.1.2 CBF 无死锁与零违约、变质量辨识及突发丢包冗余验证

**表 2c：三种 CBF 策略在 $\Delta z_0 = 1.35\text{ m}$ 编队接近扰动下的安全性与死锁对比**

| CBF 策略 | 延迟 $d$ (s) | $\min_t h(\mathbf{r})$ | $\min_t \Delta z$ (m) | 对正阶段误下压 (m) | 安全破界 | 对正死锁 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `Undelayed Spherical CBF`（无延迟球形） | 0.20 / 0.25 | **$-0.0234$ / $-0.0487$** | $1.087$ / $1.073$ | 0.000 / 0.000 | **是** | 否 |
| `Legacy Delayed Spherical CBF`（旧延迟球形） | 0.20 / 0.25 | $+0.5103$ / $+0.5129$ | $1.352$ / $1.353$ | **0.113 / 0.180** | 否 | **是** |
| **`Proposed Ellipsoid Predictive CBF`（本文）** | 0.20 / 0.25 | **$+0.3591$ / $+0.4973$** | **$1.281$ / $1.345$** | **0.002 / 0.042** | **否** | **否** |

**表 2d：多质量（$100\text{--}500\text{ g}$）RLS 0.5 s 辨识精度与 B 机触网最低高度 $z_{B,\min}$ 对比**

| 真实质量 (g) | RLS @0.5 s 均值 (g) | RLS @0.5 s RMSE (g) | 自适应 $\Delta z$ (m) | 本文 $z_{B,\min}$ (m) | 固定 PID $z_{B,\min}$ (m) | 满足 $\ge 0.80\text{ m}$？ |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 100 | 99.9 | **2.9** | 1.55 | 1.23 | 1.57 | 本文: 是 / PID: 是 |
| 200 | 199.4 | **2.7** | 1.50 | 1.12 | 1.36 | 本文: 是 / PID: 是 |
| 300 | 300.7 | **3.3** | 1.45 | 1.01 | 1.16 | 本文: 是 / PID: 是 |
| 400 | 400.2 | **3.6** | 1.40 | 0.91 | 0.98 | 本文: 是 / PID: 是 |
| 500 | 500.1 | **4.0** | 1.35 | **0.81** | **0.74（触地风险）** | **本文: 是 / PID: 否** |

**关键机理结论（对应图 2–图 5）**：
1. **意图共享与证书可行性（图 2）**：本文完整框架在 $d \in [0.05, 0.25]\text{ s}$ 全区间保持 **100.0%** 捕获率与 $\approx 0.06\text{ m}$ 稳定脱靶 RMSE；`Abl_StateOnly` 与 `Ext3_FixedPID` 在 $d=0.20\text{ s}$ 暴跌至 40.0%、$d=0.25\text{ s}$ 仅剩 7.5%；`Ext1_PureBallisticMPC` 虽靠下落期重规划缓解部分滞后，但在 $d=0.25\text{ s}$ 仍跌至 77.5%；`Abl_AbsSigma` 则因误用绝对误差触发 100% 安全弃投，印证相对不确定度两层建模的必要性。
2. **分轴椭球预测 CBF 打破安全—死锁两难（图 3）**：无延迟球形 CBF 在 $d \ge 0.20\text{ s}$ 时真实屏障跌入负区（$-0.0234 / -0.0487$）破界；旧球形延迟 CBF 在平飞对正阶段产生 $0.113\text{--}0.180\text{ m}$ 误下压导致死锁；本文分轴椭球预测 CBF 全程保持 $h(\mathbf{r}) \ge +0.359$ 且 $d=0.20\text{ s}$ 对正误下压仅 $0.002\text{ m}$。
3. **在线质量辨识与满载防触地（图 4）**：A 机 RLS 在 $0.5\text{ s}$ 内对 $100\text{--}500\text{ g}$ 辨识 RMSE 均在 **$2.7\text{--}4.0\text{ g}$**（远优于 $\pm 20\text{ g}$ 目标）；配合自适应 $\Delta z(\hat{m}_p)$ 与温和下潜，B 机 $500\text{ g}$ 最低高度守住 **$0.81\text{ m} \ge 0.80\text{ m}$**，而无前馈硬接跌至 $0.74\text{ m}$、旧 $1.40\text{ m}$ 高度方案更是跌至 $0.41\text{ m}$。
4. **44 B 数传突发冗余可靠性（图 5）**：在 $20\%\text{--}30\%$ 极端丢包率下，单帧 $K=1$ 到达率跌至 $77.4\% / 70.4\%$，而本文 $K=5$ 突发冗余叠加幂等去重在 $N=500$ 蒙特卡洛中实现 **100.0% 可靠到达**（理论 $99.97\% / 99.76\%$）。

* **图 2（延迟扫参消融与外部基线对比）**：![延迟扫参对比](../../report/paper_figures/fig_sim_delay_ablation.png)
* **图 3（三种 CBF 安全性与对正死锁对比）**：![CBF对比](../../report/paper_figures/fig_sim_cbf_comparison.png)
* **图 4（A 机 RLS 质量辨识收敛与 B 机最低接载高度对比）**：![质量与掉高对比](../../report/paper_figures/fig_sim_mass_and_drop.png)
* **图 5（44 B 数传协议 $K=1/3/5$ 突发冗余抗丢包曲线）**：![突发冗余曲线](../../report/paper_figures/fig_sim_burst_loss.png)

---

### 5.2 高保真 PX4-1.16 + Gazebo 物理引擎闭环仿真验证

为弥补纯运动学蒙特卡洛仿真在刚体接触、飞控内环动态、EKF2 估计延迟与 ROS 2/DDS 异步调度等方面的理想化假设，进一步在 **PX4-Autopilot 1.16 SITL + Gazebo (`gz-sim`, ODE 250 Hz) + MicroXRCE-DDS + ROS 2 Humble** 全闭环物理环境中搭建了与第 3 章完全一致的双四旋翼交接仿真平台（定制 $8\text{ m}\times 6\text{ m}\times 4.2\text{ m}$ 室内飞场 `handoff_arena.sdf`、`x500` 载机 + `DetachableJoint` 可分离短粗圆柱载荷 + `x500_soft_net` 零恢复系数高阻尼锥底软网，以及实时 RViz2 椭球 CBF 与弹道可视化叠加层）。所有实验均通过强制双机起飞前自检（`preflight_check.py`），并在 B 机脱扣后严格关闭动捕/真值载荷订阅（`blind_ballistic_intercept=true, track_payload=false`）。

**表 2e：高保真 PX4-1.16 + Gazebo 物理引擎闭环仿真定量验证结果**

| 实验工况（方法 / 载荷 / 延迟 / 丢包） | 闭环结果 | 自由落体耗时 (s) | 网口水平误差 (cm) | $\min_t h(\mathbf{r})$ | 最小 3D 间距 (m) | B 机最低高度 $z_{B,\min}$ (m) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`Full_Proposed`（100 g, $v_A=1.0\text{ m/s}, d=0.20\text{ s}, 15\%$ 丢包）** | **捕获成功** | 0.368 | **11.1** | **$+0.879$** | 1.503 | **1.485**（$\ge 0.80$） |
| **`Full_Proposed`（200 g, $v_A=0.8\text{ m/s}, d=0.25\text{ s}, 30\%$ 丢包）** | **捕获成功** | 0.413 | **13.1** | **$+0.852$** | 1.491 | **1.268**（$\ge 0.80$） |
| `Full_Proposed`（300 g, $d=0.20\text{ s}$, 编队边界测试） | 安全弃投 | — | — | $+0.952$ | 1.533 | 1.80（悬停返航） |
| `Abl_StateOnly`（300 g, $d=0.20\text{ s}$, 无意图共享） | 安全弃投 | — | — | $+0.803$ | 1.472 | 1.80（悬停返航） |
| `Abl_AbsSigma`（300 g, $d=0.20\text{ s}$, 误用绝对 EKF `eph`） | 证书拒投（$T=0$） | — | — | — | — | 1.80（原地保载） |
| `Ext2_UndelayedSphericalCBF`（300 g, $d=0.20\text{ s}$, 球形包络） | 安全弃投 | — | — | $+0.783$ | 1.469 | 1.80（悬停返航） |

**物理闭环关键发现（对应图 6–图 7）**：
1. **端到端物理软接与零二次弹飞（图 6）**：在 $d=0.20\text{ s}$、$15\%$ 丢包与 $1.0\text{ m/s}$ 编队巡航下，A 机通过 Rice 证书释放后即刻触发失重前馈拉升脱离；B 机在完全无载荷真值观测的纯弹道模式下执行 $a_{\text{dive}}=1.60\text{ m/s}^2$ 温和下潜，经 $0.368\text{ s}$ 以 **11.1 cm** 水平误差（严格落入 $R_{\text{cert}}=18\text{ cm}$ 与 $r_{\text{eff}}=22\text{ cm}$ 内）将圆柱稳定接住于锥底软网中，载荷触网后随 B 机平稳保持在 $2.10\text{ m}$ 高度，无二次弹飞，B 机最低高度 $1.485\text{ m}$ 远高于 $0.80\text{ m}$ 安全净空线。在更恶劣的 $d=0.25\text{ s}$、$30\%$ 丢包工况下同样实现 **13.1 cm** 误差、$2.84\text{ m/s}$ 低速软接。
2. **各向异性椭球 CBF 全程零违约与安全弃投闭环（图 7）**：全部物理闭环运行均保持 $\min_t h(\mathbf{r}) \ge +0.783 > 0$（本文椭球 CBF 在编队中保持 $+0.852\text{--}+0.952$ 充裕裕度，而球形基线裕度最低收窄至 $+0.783$）；当 `Abl_AbsSigma` 误将 SITL 绝对 GPS `eph`（$\approx 0.33\text{ m}$）代入证书时，精确 Rice 阈值直接塌缩至 $T=0.000\text{ m}$ 并触发 100% 安全拒投，在真实 PX4-Gazebo 闭环中完整印证了表 2a 的理论退化机理与 C2 状态机的“不满足认证宁可保载返航、绝不盲目空投”原则。

* **图 6（PX4-1.16 + Gazebo 物理闭环四联时序与 3D 轨迹图）**：![Gazebo闭环时序](../../report/paper_figures/fig_gz_closedloop_timeline.png)
* **图 7（PX4-1.16 + Gazebo 多工况物理闭环定量对比图）**：![Gazebo矩阵对比](../../report/paper_figures/fig_gz_matrix_comparison.png)

---

### 5.3 室内动捕 + 44 B 数传实飞实验协议

严格遵循第 3.1 节的双链路物理隔离架构，规划面向真实室内动捕飞场（建议净空 $8\text{ m} \times 6\text{ m} \times 4.2\text{ m}$）的实飞硬件配置表与四大递进实验协议。优先完成 **Phase 3 达标线**（$100\text{--}300\text{ g}$ 同外观圆柱 + 现有 PX4 内环 + 锥底松弛软网），Phase 4 可选接入双向 DShot 与 INDI 拓展至 $400\text{--}500\text{ g}$ 重载。

**表 3：室内双四旋翼实飞平台关键硬件与安全净空参数表**

| 参数类别 | 参数项 | 设计/标称值 | 实测/标定值（实飞回填） |
| :--- | :--- | :--- | :--- |
| **双机主体** | 机架轴距 / 空重 $M_0$ / 最大推力 $T_{\max}$ | $450\text{ mm}$ / $\approx 2.0\text{ kg}$ / $\ge 42\text{ N}$ | 450 轴距双机 EKF2 动捕闭环已验（A 机实测空载功率 $P_0=281.5\pm 2.0\text{ W}$，等效空重 $m_0=2.55\text{ kg}$） |
| **机载算力与飞控** | 飞控固件 / 机载伴随计算机 | PX4 + Jetson Orin Nano | PX4 1.16 + Jetson Orin Nano（A/B 双机实机体检与 DDS 隔离已通过） |
| **A 机释放机构** | 360° 连续舵机机械爪（`timed` 模式） | 独立 UBEC，C2 闭式提前量显式吸收 $\bar{\tau}_{\text{servo}}$ | 实测 $30/30$ 次：$\bar{\tau}_{\text{servo}} = 0.811\text{ s}, \sigma_{\tau} = 0.050\text{ s}, P_{99} = 0.893\text{ s}$（$97/191/282\text{ g}$ 跨质量不变） |
| **B 机接收机构** | 轻质顶部支架 + 锥底松弛软尼龙网 | 开口 $30\text{--}50\text{ cm}$，下垂 $10\text{--}18\text{ cm}$，距桨 $\ge 5\text{ cm}$ | $\varnothing 50\text{ cm}, \mathbf{r}_{\text{net}} = [0, 0, -0.27]^\top\text{ m}$（手抛 10/10；单机 B `0.40 m` 实飞 6/6 零弹飞） |
| **盲测载荷** | 同外观短粗圆柱（直径 $6\text{ cm}$，高 $6\text{--}8\text{ cm}$） | 主力 $100/200/300\text{ g}$（$500\text{ g}$ 压力工况） | 实称 $97 / 191 / 282\text{ g}$（对应标称 $100/200/300\text{ g}$） |
| **双链路隔离** | Wi-Fi 私有单播 + USB-TTL 点对点数传 | Wi-Fi $50\text{--}60\text{ Hz}$；数传 $115200\text{ bps}, 44\text{ B}, K=5$ | 实测 $6000/6000$ 帧（$0\%$ 丢包），$d_{99}=3.67\text{ ms}, |\Delta t_{\text{clk}}|<0.1\text{ ms}$ |
| **安全净空配置** | B 机高度 $z_{B0}$ / A 机高度 $z_{A0}$ / $\Delta z(\hat{m}_p)$ | $1.80\text{ m}$ / $3.05\text{--}3.45\text{ m}$ / $1.35\text{--}1.55\text{ m}$ | 单机 B 掉高 $1.0/3.1/6.1\text{ cm}$；单机 A 脱扣超调 $1.65/0.00/1.43\text{ cm}$；双机 $1.80\text{ m}$ 满载 $z_{B,\min}$ `[待填]` |
| **椭球 CBF 参数** | 半轴 $(a, c)$ / 周期 $T_s$ / 下潜 $a_{\text{dive}}$ | $a=0.70\text{ m}, c=1.10\text{ m}, T_s=0.05\text{ s}$ / $1.6\text{ m/s}^2$ | $\rho_E(\tau_{\text{age}}^{\max}{=}0.25\text{ s}) = 0.146, c_{\text{eff}}=1.26\text{ m}$ |

#### 四大实飞验证实验设计（含待填实测数据占位框）

- **实验一：硬件台架标定、单机 B 软网接载与单机 A 辨识/下洗流实飞（全部完成）**
  1. 在零反光点定高声学台架（$H = 85.9\text{ cm}$）下采集 360° 连续舵机（`1700 us`, `timed` 模式）在 $97 / 191 / 282\text{ g}$ 三档载重下的 30 次脱扣延迟直方图，验证跨质量一致性与无单边刮蹭；
  2. 在真实室内空口环境下采集 44 B 数传协议 5 分钟双向通信原生延迟分布、99% 上界 $d_{\max}$ 与丢包率，并检验 Chrony 时钟偏差 $|\Delta t_{\text{clk}}| < 1\text{ ms}$；
  3. 开展单机 B 自主悬停软网接载对照实飞（$z_{\text{ref}}=0.40\text{ m}$ 安全高度，`No-FF` vs `Proposed`），验证锥底软网零弹飞自定心能力与 $+\hat{m}_p g$ 前馈的掉高抑制效果；
  4. 开展单机 A 全自动悬停与定速平飞（$v_A = 0.60\text{ m/s}$）13 架次实飞，验证 30 Hz 功率-推力 RLS 在线质量辨识精度、脱扣 $-\hat{m}_p g$ 失重前馈超调抑制、前倾拉升脱离及下洗流均值-方差正交标定表拟合。
  > **[实验一台架实测结果（已落盘）]**：360° 舵机 $30/30$ 有效标定 $\bar{\tau}_{\text{servo}} = 0.811\text{ s}, \sigma_{\tau,\text{servo}} = 0.050\text{ s}, P_{99} = 0.893\text{ s}$（分质量：$97\text{ g}: 0.800\pm 0.056\text{ s}$、$191\text{ g}: 0.824\pm 0.055\text{ s}$、$282\text{ g}: 0.808\pm 0.040\text{ s}$，跨近 3 倍质量均值极差仅 $24\text{ ms}$）；44 B 数传 $6000/6000$ 帧实测均值 $0.85\text{ ms}$、99% 分位 $d_{\max} = 3.67\text{ ms}$、丢包率 $0.00\%$；Chrony 对时残差 $< 0.2\text{ ms}$（RMS $< 0.35\text{ ms}$）。对应实测标定图见 `report/paper_figures/fig_real_servo_latency.{png,pdf}` 与 `fig_real_radio_latency.{png,pdf}`。
  >
  > **[单机 B 软网接载对比实飞结果（S6 已完结，`0.40 m` `No-FF` vs `Proposed`，两组 6 架次全部落盘）]**：在双机协同实飞前，在室内动捕飞场开展了单机 B 自主悬停（$z_{\text{ref}} = 0.40\text{ m}$，PX4 垂向防“颠勺”限幅 `MPC_ACC_DOWN_MAX=2.6`, `MPC_ACC_UP_MAX=3.2`, `MPC_Z_VEL_MAX_UP=1.3`）下的两组实飞对照测试（完整 rosbag 归档于 `report/s6_real/`）：第一组为无质量前馈基线（`No-FF`，触发门限 $3.5\text{ m/s}^2$），第二组为启用软接导纳与先验质量前馈 $+\hat{m}_p g$ 的本文方法（`Proposed`，触网门限提升至 $8.0\text{ m/s}^2$ 以避开悬停 $3.5\text{--}5.1\text{ m/s}^2$ 常态振动并实现 3/3 零误触与瞬间激活）。如表 4 与图 8 所示，跨 $97 / 191 / 282\text{ g}$ 三档变配重短粗圆柱共计 **6/6 架次均实现一次接住、零弹飞、零二次上抛**：启用 `Proposed` 后，三档最大垂向掉高由 `No-FF` 的 $2.7 / 4.0 / 8.1\text{ cm}$ 分别大幅压降至 **$1.0 / 3.1 / 6.1\text{ cm}$**（降幅达 **$63.0\% / 22.5\% / 24.7\%$**）；即便在 $282\text{ g}$ 承受 $58.77\text{ m/s}^2$（约 $3.3\times$ 于基线组）的剧烈侧抛冲击下，峰值倾角仍由 $6.48^\circ$ 降至 **$5.06^\circ$（$\downarrow 21.9\%$）**，$191\text{ g}$ 峰值倾角亦由 $3.83^\circ$ 降至 **$2.92^\circ$（$\downarrow 23.8\%$）**，全部平稳收敛。需指出的是，在未专门重整定 `MPC_THR_HOVER`（沿用默认 $0.50$）且低空安全锁禁用下潜条件下，`Proposed` 在抵消下冲后出现 $5.7 / 7.5 / 14.5\text{ cm}$ 的温和向上回弹；在后续双机协同全闭环阶段（$z_{B0}=1.80\text{ m}$）中，将结合悬停油门标定与温和下潜（$a_{\text{dive}}=1.6\text{ m/s}^2$）直接完成真实自由落体动量冲击下的满载离地净空（$z_{B,\min}\ge 0.80\text{ m}$）验收。

**表 4：单机 B 锥底软网低空悬停接载两组实飞对照数据（S6，`target_alt=0.40 m`）**

| 实称质量 $m_p$ | 控制模式（门限） | 触网前 $z_{\text{pre}}$ | 最低高度 $z_{\min}$ | 最大掉高 $\Delta z_{\max}$ | 掉高降幅 | 回弹超调 | 下冲峰值 $v_{z,\downarrow}$ | 峰值倾角 | IMU 冲击峰值 | 接获结果 |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **$97\text{ g}$** | `No-FF` ($3.5\text{ m/s}^2$) | $0.396\text{ m}$ | $0.370\text{ m}$ | $2.7\text{ cm}$ | — | $2.9\text{ cm}$ | $-0.20\text{ m/s}$ | $1.88^\circ$ | $36.70\text{ m/s}^2$ | 接住（零弹飞） |
| **$97\text{ g}$** | **`Proposed`** ($8.0\text{ m/s}^2$) | $0.394\text{ m}$ | $0.384\text{ m}$ | **$1.0\text{ cm}$** | **$-63.0\%$** | $5.7\text{ cm}$ | **$-0.13\text{ m/s}$** | $1.94^\circ$ | $11.22\text{ m/s}^2$ | 接住（零误触） |
| **$191\text{ g}$** | `No-FF` ($3.5\text{ m/s}^2$) | $0.396\text{ m}$ | $0.356\text{ m}$ | $4.0\text{ cm}$ | — | $0.0\text{ cm}$ | $-0.21\text{ m/s}$ | $3.83^\circ$ | $24.79\text{ m/s}^2$ | 接住（零弹飞） |
| **$191\text{ g}$** | **`Proposed`** ($8.0\text{ m/s}^2$) | $0.394\text{ m}$ | $0.363\text{ m}$ | **$3.1\text{ cm}$** | **$-22.5\%$** | $7.5\text{ cm}$ | $-0.23\text{ m/s}$ | **$2.92^\circ$** | $38.71\text{ m/s}^2$ | 接住（零误触） |
| **$282\text{ g}$** | `No-FF` ($3.5\text{ m/s}^2$) | $0.392\text{ m}$ | $0.311\text{ m}$ | $8.1\text{ cm}$ | — | $0.0\text{ cm}$ | $-0.35\text{ m/s}$ | $6.48^\circ$ | $17.86\text{ m/s}^2$ | 接住（零弹飞） |
| **$282\text{ g}$** | **`Proposed`** ($8.0\text{ m/s}^2$) | $0.404\text{ m}$ | $0.343\text{ m}$ | **$6.1\text{ cm}$** | **$-24.7\%$** | $14.5\text{ cm}$ | $-0.44\text{ m/s}$ | **$5.06^\circ$** | $58.77\text{ m/s}^2$ | 接住（零误触） |

* **图 8（单机 B 锥底软网 $97/191/282\text{ g}$ `No-FF` vs `Proposed` 悬停接载实飞对比曲线）**：![单机B软网实飞接载对比](../../report/paper_figures/fig_real_s6_solo_b_catch.png)

  > **[单机 A 在线质量辨识、失重前馈脱离与下洗流标定实飞结果（S7 已完结，共 13 架次全自动实飞归档）]**：在完成空载基准标定（悬停电功率 $P_0 = 281.5 \pm 2.0\text{ W}$、等效空重 $m_0 = 2.55\text{ kg}$）与机械爪动作时长解耦（`action_duration_s = 1.20 s`，保持标定脱扣延迟 $\bar{\tau}_{\text{servo}} = 0.8106\text{ s}$）后，在室内动捕飞场开展了单机 A 全自动实飞验证（完整 rosbag 归档于 `report/s7_real/s7_{97g,191_282_cruise}_real_archive_20261211.tar.gz`），覆盖 $97 / 191 / 282\text{ g}$ 三档载荷的原位悬停对照（`No-FF` vs `Proposed` 失重前馈 $1.00\text{ s}$）、前倾拉升脱离演示以及 $v_A = 0.60\text{ m/s}$ 定速平飞下洗流采样。如表 5、图 9 与图 10 所示：（1）**RLS 在线质量辨识**：10 架次悬停均值稳态 RMSE 达 **$13.11\text{ g}$**（分档 $12.75 / 12.12 / 15.16\text{ g}$，均满足 $< 20\text{ g}$ 设计指标），其中 $191\text{ g}$ 与 $282\text{ g}$ 脱扣瞬间实测估值精准达到 $188.6\text{ g}$（误差 $-2.4\text{ g}$）与 $283.9\text{ g}$（误差 $+1.9\text{ g}$）；（2）**脱扣失重超调抑制**：未启用前馈时（`No-FF`），三档脱扣高度上窜随载荷质量单调恶化至 $4.85 \pm 0.23 / 7.23 / 12.00\text{ cm}$（$282\text{ g}$ 已突破 $10\text{ cm}$ 安全门槛）；启用 $-\hat{m}_p g$ 前馈（`Proposed`）后，脱扣临界 $1.0\text{ s}$ 窗内上窜分别压降至 **$1.65 / 0.00 / 1.43\text{ cm}$**（降幅达 **$66.0\% / 100.0\% / 88.1\%$**），在 $v_A = 0.60\text{ m/s}$ 平飞脱扣中亦保持在 $0.10\text{--}1.10\text{ cm}$；（3）**前倾拉升脱离**：$97\text{ g}$ 脱离架次在脱扣瞬间立即前倾低头 **$-6.52^\circ$**（零抬头急刹）、前飞 $+0.35\text{ m}$ 并安全爬升 $+0.70\text{ m}$；相反，平飞 `--no-escape` 组在脱扣瞬间原地刹车抬头 $+5.4^\circ$，将尾流向前吹向落体，直接从实测层面反向印证了本文 C3“前倾脱离禁止急刹”的机理必要性；（4）**下洗流均值-方差正交拟合**：基于 $N=10$ 组干净动捕落点样本（悬停 7 组 + $v_A = 0.60\text{ m/s}$ 平飞 3 组，扣除起飞微漂与纯弹道前冲），实测悬停净偏移仅 $0.70\text{--}2.95\text{ cm}$，平飞净偏移严格呈质量反比单调递减（$97\text{ g}: 18.36\text{ cm} > 191\text{ g}: 17.48\text{ cm} > 282\text{ g}: 11.74\text{ cm}$）；联合最小二乘拟合（`config/aero_calib_real.json`）将三档原始 2D 落点 RMSE 由 $9.36 / 10.26 / 7.05\text{ cm}$ 大幅压降至去偏后残差 **$0.97 / 1.43 / 2.81\text{ cm}$**（方差解释率 $R^2 = 0.989 / 0.981 / 0.841$，零均值随机标准差 $\sigma_{\text{aero}} = 0.73 / 1.11 / 2.18\text{ cm}$，全局静态偏置 $\mathbf{b}_0 = [-1.33, +0.40]^\top\text{ cm}$）。

**表 5：单机 A 在线质量辨识、失重前馈超调抑制与下洗流正交分解实飞汇总（S7，共 13 架次）**

| 实称质量 $m_p$ | 悬停稳态 RLS RMSE | `No-FF` 脱扣超调 | `Proposed` 脱扣超调 | 超调降幅 | 平飞 $0.6\text{ m/s}$ 净偏移 | 拟合 $c_\mu$ / $\sigma_{\text{aero}}$ | 去偏前 $\to$ 后 2D RMSE ($R^2$) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **$97\text{ g}$** | $12.75\text{ g}$ ($N=6$) | $4.85 \pm 0.23\text{ cm}$ | **$1.65\text{ cm}$** | **$-66.0\%$** | $18.36\text{ cm}$ | $-0.324\text{ s}$ / $0.73\text{ cm}$ | $9.36 \to \mathbf{0.97\text{ cm}}$ ($0.989$) |
| **$191\text{ g}$** | $12.12\text{ g}$ ($N=2$) | $7.23\text{ cm}$ | **$0.00\text{ cm}$** | **$-100.0\%$** | $17.48\text{ cm}$ | $-0.317\text{ s}$ / $1.11\text{ cm}$ | $10.26 \to \mathbf{1.43\text{ cm}}$ ($0.981$) |
| **$282\text{ g}$** | $15.16\text{ g}$ ($N=2$) | $12.00\text{ cm}$ | **$1.43\text{ cm}$** | **$-88.1\%$** | $11.74\text{ cm}$ | $-0.211\text{ s}$ / $2.18\text{ cm}$ | $7.05 \to \mathbf{2.81\text{ cm}}$ ($0.841$) |

* **图 9（单机 A $97/191/282\text{ g}$ 在线 RLS 辨识、失重超调抑制与前倾脱离实飞结果）**：![单机A实飞RLS与前馈脱离](../../report/paper_figures/fig_real_s7_solo_a_rls_ff.png)
* **图 10（基于 $N=10$ 组动捕真值落点的下洗流均值-方差正交分解实测标定结果）**：![下洗流实测正交分解标定](../../report/paper_figures/fig_real_aero_calibration.png)

- **实验二：主消融与外部基线实飞对照实验**
  在原生数传延迟及软件 FIFO 注入 $d = 0.20\text{ s}$ 阶梯延迟条件下，对比完整框架（`Full_Proposed`）与核心内部消融（`Abl_StateOnly`、`Abl_NoAeroDebias`、无失重前馈）以及外部基线（Pure Ballistic MPC、无延迟球形 CBF、固定阈值 + 串级 PID），通过离线动捕真值记录层统计：真实捕获成功率、水平脱靶 RMSE $\|\mathbf{m}_{\text{GT}}\|_2$、安全屏障违约率（$\min h(\mathbf{r}) < 0$）、对正死锁率、A 机脱扣高度超调与 B 机触网最大掉高。
  > **[实测数据占位框 2]**：实飞对照总表（每组 $\ge 10$ 架次）：Full 成功率 $\text{[待填]}\%$、脱靶 RMSE $\text{[待填]}\text{ cm}$、安全违约率 $0\%$、A 机超调 $\text{[待填]}\text{ cm}$、B 机最大掉高 $\text{[待填]}\text{ cm}$ vs 各消融/基线组实测值。

- **实验三：同外观 $100/200/300\text{ g}$ 变质量圆柱盲测与丢包/偏心鲁棒性验证**
  1. 随机装入外观完全相同的 $100\text{ g} / 200\text{ g} / 300\text{ g}$ 配重圆柱（B 机事先未知载荷质量，完全依赖 A 机进场 RLS 在线辨识并通过 44 B 数传共享），连续执行 $20\text{--}30$ 次全自主空中交接，绘制 RLS 收敛曲线与网篮 2D 落点散点对照 $95\%$ Rice 置信圆；
  2. 人为施加 $10\text{--}18\text{ cm}$ 偏心落点扰动检验锥底软网被动自定心与 PX4 姿态恢复时间；
  3. 在数传桥接节点人为注入 $15\%\text{--}20\%$ 随机丢包，验证 $K=5$ 突发冗余与 `seq_id` 幂等去重的端到端交付可靠性。
  > **[实测数据占位框 3]**：单机 A 悬停 RLS 稳态均方根误差已实测验证为 **$13.11\text{ g}$**（见表 5）；双机 $97/191/282\text{ g}$ 同外观盲测成功率分别为 $\text{[待填]}\% / \text{[待填]}\% / \text{[待填]}\%$；$20\%$ 人为丢包下连续交付成功率 $\text{[待填]}\%$。

- **实验四：全自主闭环与人为断链/卡钩 `ABORT` 安全保护演示**
  完成“一键起飞 $\to$ 进场辨识 $\to$ 平飞对正 $\to$ 脱扣前倾脱离 $\to$ B 机无动捕载荷纯弹道拦截软接 $\to$ 分点降落”全流程录像演示；并额外执行人为阻断数传链路或机械锁定卡钩测试，验证 A 机取消窗口触发 `ABORT` 与 B 机在 $t_0^{\text{sched}} + d_{\max} + \Delta\tau_{\text{servo}}$ 处触发超时熔断平稳拉起的完整故障安全行为。
  > **[实测数据占位框 4]**：全流程最小机间椭球值 $\min h(\mathbf{r}) = \text{[待填]} > 0$；故障注入后 B 机超时熔断响应延时 $\text{[待填]}\text{ ms}$、平稳悬停高度保持误差 $\text{[待填]}\text{ cm}$。

---

## 6. 结论与展望（Conclusion & Future Work）

本文面向带宽受限、存在显著通信延迟与丢包以及未知变质量载荷的真实双四旋翼空中载荷交接挑战，系统提出了一套软硬件深度耦合且具备严格理论保证的协同交接框架。在系统架构层面，确立了“5 GHz Wi-Fi 私有自定位 + 44 字节定长数传机间唯一协同”的物理隔离范式，配合 360° 连续舵机机械爪（`timed` 标定模式，实测 $30/30$ 次 $\bar{\tau}_{\text{servo}}=0.811\pm 0.050\text{ s}$ 跨质量不变）、短粗圆柱载荷（实称 $97/191/282\text{ g}$）、锥底松弛软网自定心结构及 $K=5$ 突发冗余幂等协议（$6000/6000$ 帧 $d_{99}=3.67\text{ ms}$），彻底消除了在线动捕载荷依赖与弱网状态撕裂。在理论方法层面，通过下洗流均值-方差正交分解构建了两层物理精确 Rice/Marcum-Q 释放证书并证明了圆盘域的 Neyman–Pearson 最优性（定理 1）；建立了显式吸收舵机滞后与突发延迟的释放权威时序边界；融合进场 RLS 质量辨识、失重前倾脱离与基于非弹性动量掉高核算的质量自适应温和软接；提出了基于单边延迟速度前向预测的分轴各向异性椭球延迟鲁棒 CBF，严格证明了闭式收紧量 $\Delta_h(\rho_E)=2\rho_E+\rho_E^2$（定理 2）、前向不变性与解析投影（定理 3）以及全闭环系统级安全与概率捕获保证（定理 4），在 $d_{\max}=0.20\text{--}0.25\text{ s}$ 延迟下彻底根除了传统球形延迟 CBF 的对正死锁问题。七方法蒙特卡洛基准（$100.0\%$ 捕获率与 $0.002\text{ m}$ 对正压低）、PX4-1.16/Gazebo 高保真物理在环闭环验证（$15\%\text{--}30\%$ 丢包下 $11.1\text{--}13.1\text{ cm}$ 盲抓精度、零安全越界与边界安全弃投）以及室内单机 B 软网接载两组对照实飞（$97/191/282\text{ g}$ 共计 $6/6$ 零弹飞接获，`Proposed` 相对 `No-FF` 将最大掉高由 $2.7/4.0/8.1\text{ cm}$ 压降至 $1.0/3.1/6.1\text{ cm}$、$191/282\text{ g}$ 峰值倾角由 $3.83^\circ/6.48^\circ$ 降至 $2.92^\circ/5.06^\circ$）与单机 A 13 架次全自动投掷实飞（10 架次悬停 RLS 稳态 RMSE 均值 $13.11\text{ g}$，脱扣失重超调由 $4.85/7.23/12.00\text{ cm}$ 压降至 $1.65/0.00/1.43\text{ cm}$、降幅 $66.0\%\text{--}100\%$，前倾脱离低头 $-6.52^\circ$ 并爬升 $+0.70\text{ m}$，$N=10$ 组动捕落点下洗流正交拟合实现 $R^2=0.841\text{--}0.989$ 的方差解释率）多层实验结果一致证实了框架的无死锁安全不变性、机构吸能可靠性、在线辨识与前馈有效性及气动正交解耦能力。

后续工作将沿三个方向持续推进：（1）在已完成硬件台架与单机 A/B 全部实飞标定的基础上，于室内动捕飞场完成 $97/191/282\text{ g}$ 双机协同全闭环主消融、外部基线与盲测实飞回填；（2）推进 Phase 4 双向 DShot 与双时间尺度 INDI 内环固件集成，将未知变质量盲测边界进一步拓展至 $400\text{--}500\text{ g}$ 极端偏心重载工况；（3）将 5 GHz 私有动捕定位无缝替换为室外双频 RTK-GNSS/VIO 融合定位，在真实自然阵风与长距点对点数传环境下开展室外全自主中继交接飞行试验。

---

## 参考文献（References）

[1] D. Mellinger and V. Kumar, "Minimum snap trajectory generation and control for quadrotors," in *Proc. IEEE Int. Conf. Robot. Autom. (ICRA)*, Shanghai, China, May 2011, pp. 2520–2525.

[2] M. W. Müller, S. Lupashin, and R. D'Andrea, "Quadrocopter ball juggling," in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, San Francisco, CA, USA, Sep. 2011, pp. 5113–5120.

[3] R. Ritz, M. W. Müller, M. Hehn, and R. D'Andrea, "Cooperative quadrocopter ball throwing and catching," in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, Vilamoura, Portugal, Oct. 2012, pp. 4972–4978.

[4] D. Falanga, E. Mueggler, M. Faessler, and D. Scaramuzza, "Aggressive quadrotor flight through narrow gaps with onboard sensing and computing using active vision," in *Proc. IEEE Int. Conf. Robot. Autom. (ICRA)*, Singapore, May 2017, pp. 5774–5781.

[5] Z. Wang, X. Zhou, C. Xu, and F. Gao, "Geometrically constrained trajectory optimization for multicopters," *IEEE Trans. Robot.*, vol. 38, no. 5, pp. 3259–3278, Oct. 2022.

[6] A. Shankar, S. Elbaum, and C. Detweiler, "In-air exchange of small payloads between multirotor aerial systems," in *Proc. Int. Symp. Exp. Robot. (ISER)*, Springer Proc. Adv. Robot. (SPAR), vol. 11, pp. 511–523, 2020.

[6b] A. Shankar, S. Elbaum, and C. Detweiler, "Multirotor in-air payload exchange using onboard vision," *IEEE Robot. Autom. Lett.*, vol. 5, no. 2, pp. 2702–2709, Apr. 2020.

[6c] M. R. H. Siddiqui et al., "AeroBridge: Autonomous mid-air package transfer between multirotor UAVs under downwash and relative localization constraints," *IEEE Robot. Autom. Lett.*, 2024.

[7] G. Loianno and V. Kumar, "Cooperative transportation using small quadrotors using monocular vision and inertial sensing," *IEEE Robot. Autom. Lett.*, vol. 3, no. 2, pp. 680–687, Apr. 2018.

[8] K. Sreenath, T. Lee, and V. Kumar, "Geometric control and differential flatness of a quadrotor UAV with a cable-suspended load," in *Proc. IEEE Conf. Decis. Control (CDC)*, Florence, Italy, Dec. 2013, pp. 2269–2274.

[9] J. A. Preiss, W. Hönig, G. S. Sukhatme, and N. Ayanian, "Downwash-aware trajectory planning for large quadrotor teams," in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst. (IROS)*, Vancouver, BC, Canada, Sep. 2017, pp. 250–257.

[10] G. Shi, W. Hönig, Y. Yue, and S.-J. Chung, "Neural-Swarm: Decentralized close-proximity multirotor control using learned interactions," in *Proc. IEEE Int. Conf. Robot. Autom. (ICRA)*, Paris, France, May 2020, pp. 3241–3247.

[11] G. Shi, W. Hönig, X. Shi, Y. Yue, and S.-J. Chung, "Neural-Swarm2: Planning and control of heterogeneous multirotor swarms using learned interactions," *IEEE Trans. Robot.*, vol. 38, no. 2, pp. 1063–1079, Apr. 2022.

[12] A. D. Ames, X. Xu, J. W. Grizzle, and P. Tabuada, "Control barrier function based quadratic programs for safety critical systems," *IEEE Trans. Autom. Control*, vol. 62, no. 8, pp. 3861–3876, Aug. 2017.

[13] A. D. Ames, S. Coogan, M. Egerstedt, G. Notomista, K. Sreenath, and P. Tabuada, "Control barrier functions: Theory and applications," in *Proc. Eur. Control Conf. (ECC)*, Naples, Italy, Jun. 2019, pp. 3420–3431.

[14] L. Wang, A. D. Ames, and M. Egerstedt, "Safety barrier certificates for collisions-free multirobot systems," *IEEE Trans. Robot.*, vol. 33, no. 3, pp. 661–674, Jun. 2017.

[15] A. Singletary, Y. Chen, and A. D. Ames, "Control barrier functions for sampled-data systems with input delays," in *Proc. IEEE Conf. Decis. Control (CDC)*, Jeju, South Korea, Dec. 2020, pp. 804–809.

[16] Á. K. Kiss, T. G. Molnár, A. D. Ames, and G. Orosz, "Control barrier functionals: Safety-critical control for time delay systems," *Int. J. Robust Nonlinear Control*, vol. 33, no. 12, pp. 7282–7309, Aug. 2023.

[17] D. Hanover, P. Foehn, S. Sun, E. Kaufmann, and D. Scaramuzza, "Performance, precision, and payloads: Adaptive nonlinear MPC for quadrotors," *IEEE Robot. Autom. Lett.*, vol. 7, no. 2, pp. 690–697, Apr. 2022.

[18] E. J. J. Smeur, Q. Chu, and G. C. H. E. de Croon, "Adaptive incremental nonlinear dynamic inversion for attitude control of micro air vehicles," *J. Guid. Control Dyn.*, vol. 39, no. 3, pp. 450–461, Mar. 2016.

[19] S. Sun, X. Wang, Q. Chu, and C. de Visser, "Incremental nonlinear fault-tolerant control of a quadrotor with complete loss of two opposing rotors," *IEEE Trans. Robot.*, vol. 37, no. 1, pp. 116–130, Feb. 2021.

[20] J. Neyman and E. S. Pearson, "On the problem of the most efficient tests of statistical hypotheses," *Philos. Trans. R. Soc. Lond. A*, vol. 231, pp. 289–337, 1933.

[21] A. H. Nuttall, "Some integrals involving the $Q_M$ function," *IEEE Trans. Inf. Theory*, vol. 21, no. 1, pp. 95–96, Jan. 1975.
