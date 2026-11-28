# drone_payload_catch · 双旋翼延迟鲁棒空中载荷交接系统

面向**通信受限与未知变质量条件**的室内双四旋翼空中载荷抛接工程（ROS 2 Humble + PX4 1.16 + Gazebo SITL + Jetson 实机）。

> 世界坐标系统一采用 **NED**（x=北/前，y=东/右，z=下，离地高度 = `-z`）。

## 核心文档入口（唯一真值源）

| 文件 | 用途 |
| :--- | :--- |
| [`docs/PAPER_SPEC.md`](docs/PAPER_SPEC.md) | 论文完整理论方法（C1–C5 / T1–T4）、双链路架构、硬件约束与实验方案 |
| [`PROGRESS_PLAN.md`](PROGRESS_PLAN.md) | 论文全周期进度、分步行动清单与 AI 推进硬性验收标准（DoD） |
| [`AGENTS.md`](AGENTS.md) | 项目架构铁律、硬件构型与安全红线（新对话自动生效） |
| [`BOARD.md`](BOARD.md) | 当前开发阶段、硬件标定真值表与代码增量改造进度看板 |
| [`A机网络分配与SSH连接指南.md`](A机网络分配与SSH连接指南.md) / [`B机网络分配与SSH连接指南.md`](B机网络分配与SSH连接指南.md) | A/B 机载 Jetson 网络与 SSH 连接参考 |

## 目录结构

* `payload_catch/`：核心纯算法层（零 ROS 依赖：`coord_cert.py`、`keepout.py`、`stack_drop.py`、`rendezvous.py`、`payload_filter.py`、`safety_logic.py` 等）及 ROS 2 飞行/动捕/安全节点（`a_node.py`、`b_node.py`、`px4_iface.py`、`mocap_odometry_node.py`、`safety_supervisor.py` 等）
* `config/`：场景参数（`catch_scenarios.yaml`）、A/B 动捕配置、舵机与机队配置
* `launch/`：仿真与实机 ROS 2 启动文件
* `deploy/`：Jetson 机载端运行与服务脚本
* `models/`：Gazebo 无人机与载荷 SDF 模型
* `tools/`：离线单元测试（`test_*.py`）、理论验证与消融基准（`coord_*.py`、`bench_coord.py`）、起飞自检与实机控制工具
* `tests/`：`pytest` 测试套件入口

## 常用命令

```bash
cd ~/drone_payload_catch

# 1. 一键离线快速自检（改代码后必跑）
make check-quick          # 等价 bash tools/run_checks.sh --quick

# 2. 完整离线自检（含 acados MPC 冒烟 + offline --all + pytest）
make check                # 等价 bash tools/run_checks.sh

# 3. 单独运行 pytest
python3 -m pytest -q

# 4. PX4 + Gazebo SITL 仿真验收
source env.sh
bash tools/sitl_check.sh 70
```
