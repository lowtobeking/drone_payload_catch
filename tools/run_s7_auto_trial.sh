#!/usr/bin/env bash
# run_s7_auto_trial.sh —— Stage 5 · S7 单机 A 全自动悬停/平飞投掷一键包装脚本（在 A 机 Jetson 运行）
#
# 功能：
#   1. 清理残留 S7 节点；检测 EKF2 xy_valid，如因换载荷遮挡卡在 stale 自动重启 payload-catch-mocap-a.service；
#   2. 打印起飞前地面 NED 位姿 GROUND POSE（用于与动捕软件 Y-Up X-Z 地面坐标配对校验）；
#   3. 调用 tools/run_s7_trial.sh（严格走 preflight_check + safety_supervisor + release_guard + payload_servo）；
#   4. 并行启动 tools/s7_auto_seq.py：遥控器解锁切 Offboard 后自动 稳悬 3s -> 开爪 1.20s -> 观察 3s -> 自动降落；
#   5. 落地自动上锁后干净终止 ros2 launch 与 ros2 bag record，自动完成解包（CSV/JSON/Snapshot）。
#
# 用法示例（在 A 机运行，经现场人工确认并准备遥控器后执行）：
#   # 191 g noff 原位悬停
#   bash tools/run_s7_auto_trial.sh --mode noff --mass 191 --no-escape --tag auto_191g_noff
#   # 191 g proposed 原位悬停（ff=1.00 s 对比失重超调）
#   bash tools/run_s7_auto_trial.sh --mode proposed --mass 191 --no-escape --tag auto_191g_prop
#   # 282 g noff / proposed
#   bash tools/run_s7_auto_trial.sh --mode noff --mass 282 --no-escape --tag auto_282g_noff
#   bash tools/run_s7_auto_trial.sh --mode proposed --mass 282 --no-escape --tag auto_282g_prop
#   # 平飞下洗流标定（vx = 0.60 m/s）
#   bash tools/run_s7_auto_trial.sh --mode proposed --pattern cruise --vx 0.60 --mass 97 --no-escape --tag auto_97g_cruise06

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

MODE="proposed"
PATTERN="hover"
MASS_G="191"
ALT_M="0.60"
M0_KG="2.55"
P_HOVER="281.5"
VX_MPS="0.60"
NO_ESCAPE=0
HOVER_WAIT_S="3.0"
CRUISE_REL_DELAY_S="1.0"
POST_REL_WAIT_S="3.0"
TAG=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode) MODE="$2"; shift 2 ;;
    --pattern) PATTERN="$2"; shift 2 ;;
    --mass) MASS_G="$2"; shift 2 ;;
    --alt) ALT_M="$2"; shift 2 ;;
    --m0-kg) M0_KG="$2"; shift 2 ;;
    --p-hover) P_HOVER="$2"; shift 2 ;;
    --vx) VX_MPS="$2"; shift 2 ;;
    --no-escape) NO_ESCAPE=1; shift ;;
    --hover-wait-s) HOVER_WAIT_S="$2"; shift 2 ;;
    --cruise-rel-delay-s) CRUISE_REL_DELAY_S="$2"; shift 2 ;;
    --post-rel-wait-s) POST_REL_WAIT_S="$2"; shift 2 ;;
    --tag) TAG="$2"; shift 2 ;;
    -h|--help)
      sed -n '1,24p' "$0"
      exit 0
      ;;
    *) echo "ERROR: 未知参数: $1" >&2; exit 2 ;;
  esac
done

[[ -z "$TAG" ]] && TAG="auto_${MASS_G}g_${MODE}_${PATTERN}"

# 注意：不能开 set -u，ROS2 setup.bash 存在未绑定变量
source /opt/ros/humble/setup.bash
[[ -f "${HOME}/ros2_ws/install/setup.bash" ]] && source "${HOME}/ros2_ws/install/setup.bash"
[[ -f "${HOME}/payload_catch_paper_ws/install/setup.bash" ]] && source "${HOME}/payload_catch_paper_ws/install/setup.bash"

cd "${REPO_ROOT}"

# 1) 清理残留进程
pkill -f '[s]7_auto_seq.py' 2>/dev/null || true
sudo -n pkill -TERM -f '[p]ayload_servo' 2>/dev/null || true
pkill -TERM -f '[s]7_solo_a' 2>/dev/null || true
pkill -TERM -f '[s]afety_supervisor' 2>/dev/null || true
pkill -TERM -f '[r]elease_guard' 2>/dev/null || true
pkill -INT -f 'ros2 bag record' 2>/dev/null || true
sleep 0.5

# 2) 检查动捕 EKF2 融合，若因装爪遮挡卡死在 recovering 则自动重启 mocap-a
XY_OK="$(ros2 topic echo --once /fmu/out/vehicle_local_position 2>/dev/null | grep -c 'xy_valid: true' || true)"
if [[ "${XY_OK}" -lt 1 ]]; then
  echo "[AUTO_TRIAL] EKF2 xy_valid=false -> 自动重启 payload-catch-mocap-a.service..."
  sudo -n systemctl restart payload-catch-mocap-a.service
  sleep 4
fi

echo "=== GROUND POSE ==="
ros2 topic echo --once /fmu/out/vehicle_local_position 2>/dev/null | grep -E '^(xy_valid|x|y|z|heading):' || true

# 3) 拉起 S7 试验脚本与自动状态机监视器
EXTRA_ARGS=()
[[ "${NO_ESCAPE}" -eq 1 ]] && EXTRA_ARGS+=(--no-escape)

bash tools/run_s7_trial.sh \
  --mode "${MODE}" \
  --pattern "${PATTERN}" \
  --mass "${MASS_G}" \
  --alt "${ALT_M}" \
  --m0-kg "${M0_KG}" \
  --p-hover "${P_HOVER}" \
  --vx "${VX_MPS}" \
  --enable-servo \
  --refresh-approval \
  --tag "${TAG}" \
  "${EXTRA_ARGS[@]}" &
TRIAL_PID=$!

set +e
python3 tools/s7_auto_seq.py \
  --pattern "${PATTERN}" \
  --hover-wait-s "${HOVER_WAIT_S}" \
  --cruise-rel-delay-s "${CRUISE_REL_DELAY_S}" \
  --post-rel-wait-s "${POST_REL_WAIT_S}"

# 4) 落地后干净终止 ros2 launch（保留 run_s7_trial.sh 的收包与自动解包阶段）
sudo -n pkill -INT -f '[p]ayload_servo' 2>/dev/null || true
pkill -INT -f 's7_solo_a_launch' 2>/dev/null || true
sleep 1.5
sudo -n pkill -TERM -f '[p]ayload_servo' 2>/dev/null || true
pkill -TERM -f '[s]7_solo_a' 2>/dev/null || true
pkill -TERM -f '[s]afety_supervisor' 2>/dev/null || true
pkill -TERM -f '[r]elease_guard' 2>/dev/null || true
wait "${TRIAL_PID}"
RC=$?
set -e
echo "[AUTO_TRIAL] 全部流程完成 (rc=${RC})"
exit "${RC}"
