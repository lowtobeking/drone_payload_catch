#!/usr/bin/env bash
# run_s6_trial.sh —— Stage 5 · S6 单机 B 软网接载一键执行与自动测量脚本
#
# 安全设计（不弱化任何门禁）：
#   1. 严格通过 preflight_check.py 签发起飞授权书 + s6_solo_b_launch.py（含独立 safety_supervisor）；
#   2. 遥控器切出 Offboard 立即交回人工控制权，绝不抢回；
#   3. 一架次一抛：起飞稳悬 → 终端提示 HOVER_READY → 抛入物块 → 接稳后降落取下 → 自动解析出掉高/最低高度/倾角。
#
# 用法示例：
#   bash tools/run_s6_trial.sh --mode noff --mass 97 --alt 1.20 --dry-run
#   bash tools/run_s6_trial.sh --mode noff --mass 97 --alt 1.20
#   bash tools/run_s6_trial.sh --mode proposed --mass 191 --alt 1.20
#   bash tools/run_s6_trial.sh --mode noff --mass 0 --alt 1.20   # 空载悬停首测（仅录包，不做触网切片）

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

MODE="noff"
MASS_G="97"
ALT_M="0.40"
IMU_THRESH="8.0"
AUTO_ARM="false"
TAG=""
APPROVAL="/tmp/b_preflight_s6.json"
MAX_APPROVAL_AGE="35"
REFRESH_APPROVAL=0
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: bash tools/run_s6_trial.sh [options]
  --mode noff|proposed       控制模式（默认 noff）
  --mass <grams>             本次载荷质量（g，常用 97/191/282；0 表示空载悬停试飞）
  --alt <meters>             悬停目标高度（m，默认 0.40）
  --imu-thresh <m/s2>        触网 IMU |az+g| 阈值（默认 8.0，避开悬停 3.5-5.1 常态振动）
  --auto-arm                 允许机载自动解锁并切 Offboard（默认关闭：等待遥控器解锁并拨入 Offboard 后起飞）
  --tag <label>              可选试验标签（写入 bag/CSV 文件名）
  --approval <path>          起飞授权书路径（默认 /tmp/b_preflight_s6.json）
  --max-approval-age <sec>   授权书最大复用年龄（默认 35 s；TakeoffGate 有效期 60 s，超期自动重签）
  --refresh-approval         强制重跑 preflight_check.py 重签授权书
  --dry-run                  仅打印即将执行的命令，不解锁、不启动硬件
  -h, --help                 显示帮助
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode) MODE="$2"; shift 2 ;;
    --mass) MASS_G="$2"; shift 2 ;;
    --alt) ALT_M="$2"; shift 2 ;;
    --imu-thresh) IMU_THRESH="$2"; shift 2 ;;
    --auto-arm) AUTO_ARM="true"; shift ;;
    --tag) TAG="$2"; shift 2 ;;
    --approval) APPROVAL="$2"; shift 2 ;;
    --max-approval-age) MAX_APPROVAL_AGE="$2"; shift 2 ;;
    --refresh-approval) REFRESH_APPROVAL=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "ERROR: 未知参数: $1" >&2; usage; exit 2 ;;
  esac
done

if [[ "$MODE" != "noff" && "$MODE" != "proposed" ]]; then
  echo "ERROR: --mode 必须为 noff 或 proposed（当前: $MODE）" >&2
  exit 2
fi

FF_FLAG=0
[[ "$MODE" == "proposed" ]] && FF_FLAG=1

MASS_KG="$(python3 -c "m=float('${MASS_G}'); print(f'{max(0.05, m/1000.0):.3f}')")"
IS_EMPTY="$(python3 -c "print(1 if float('${MASS_G}') <= 0 else 0)")"

STAMP="$(date +%Y%m%d_%H%M%S)"
SUFFIX="s6_${MODE}_${MASS_G}g"
[[ -n "$TAG" ]] && SUFFIX="${SUFFIX}_${TAG}"

BAG_ROOT="${REPO_ROOT}/logs/bags"
BAG_DIR="${BAG_ROOT}/${STAMP}_${SUFFIX}"
REPORT_DIR="${REPO_ROOT}/report/s6_real"
TRIAL_CSV="${REPORT_DIR}/${STAMP}_${SUFFIX}.csv"
TRIAL_JSON="${REPORT_DIR}/${STAMP}_${SUFFIX}.json"
ALL_CSV="${REPORT_DIR}/s6_all_trials.csv"
RUN_LOG="${REPO_ROOT}/logs/${STAMP}_${SUFFIX}.log"

BAG_TOPICS=(
  /px4_1/fmu/out/vehicle_local_position
  /px4_1/fmu/out/vehicle_attitude
  /px4_1/fmu/out/sensor_combined
  /px4_1/fmu/out/hover_thrust_estimate
  /px4_1/fmu/out/vehicle_status_v1
  /px4_1/fmu/out/failsafe_flags
  /payload/mocap/b/raw_sample
  /payload/contact
  /drone_b/catch_state
)

echo "============================================================"
echo " Stage 5 · S6 单机 B 软网接载试验"
echo "   mode         : ${MODE} (ff=${FF_FLAG})"
echo "   mass         : ${MASS_G} g (m_hat_prior=${MASS_KG} kg)"
echo "   target_alt_m : ${ALT_M} m"
echo "   imu_thresh   : ${IMU_THRESH} m/s²"
echo "   bag_dir      : ${BAG_DIR}"
echo "   report_csv   : ${TRIAL_CSV}"
echo "   approval     : ${APPROVAL}"
echo "============================================================"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[DRY-RUN] 1) 检查/重签授权书:"
  echo "  python3 tools/preflight_check.py --role b --live --no-battery --rc --param-profile indoor --param-mavlink-b udpout:127.0.0.1:14550 --write-approval ${APPROVAL}"
  echo "[DRY-RUN] 2) 启动 ros2 bag record:"
  echo "  ros2 bag record -o ${BAG_DIR} ${BAG_TOPICS[*]}"
  echo "[DRY-RUN] 3) 启动 s6_solo_b_launch.py:"
  echo "  ros2 launch payload_catch s6_solo_b_launch.py preflight_report:=${APPROVAL} mode:=${MODE} target_alt_m:=${ALT_M} m_hat_prior:=${MASS_KG} contact_imu_thresh:=${IMU_THRESH} auto_arm:=${AUTO_ARM}"
  echo "[DRY-RUN] 4) 降落后自动测量解析:"
  echo "  python3 tools/extract_s6_bag_to_csv.py --bag ${BAG_DIR} --masses ${MASS_G} --ff ${FF_FLAG} --imu-thresh ${IMU_THRESH} --prefix s6_${MODE}_${STAMP} --out-csv ${TRIAL_CSV}"
  echo "  python3 tools/analyze_solo_flight.py --mode b_catch --input-csv ${TRIAL_CSV} --out-json ${TRIAL_JSON}"
  exit 0
fi

# 强制对齐微代理与动捕服务所在的 ROS_DOMAIN_ID=0（避免交互式 shell ~/.bashrc 中的旧 DOMAIN_ID=42 导致收不到任何 PX4 话题）
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
set +u
source /opt/ros/humble/setup.bash
if [[ -f "${HOME}/ros2_ws/install/setup.bash" ]]; then
  source "${HOME}/ros2_ws/install/setup.bash"
fi
if [[ -f "${HOME}/payload_catch_paper_ws/install/setup.bash" ]]; then
  source "${HOME}/payload_catch_paper_ws/install/setup.bash"
fi
set -u

mkdir -p "${BAG_ROOT}" "${REPORT_DIR}" "${REPO_ROOT}/logs"

# 1) 检查起飞授权书新鲜度，必要时自动重签（并保证恢复 mav-relay）
NEED_SIGN="$REFRESH_APPROVAL"
if [[ ! -f "$APPROVAL" ]]; then
  NEED_SIGN=1
else
  AGE_S="$(python3 -c "import os,time; print(int(time.time() - os.path.getmtime('${APPROVAL}')))")"
  if [[ "$AGE_S" -gt "$MAX_APPROVAL_AGE" ]]; then
    echo "[S6] 授权书已过去 ${AGE_S}s (> ${MAX_APPROVAL_AGE}s)，自动重签..."
    NEED_SIGN=1
  else
    echo "[S6] 复用新鲜授权书 ${APPROVAL} (age=${AGE_S}s)"
  fi
fi

if [[ "$NEED_SIGN" -eq 1 ]]; then
  echo "[S6] 通过本机 MAVLink 中继 (udpout:127.0.0.1:14550) 执行 21 项室内参数在线体检并签发授权书（QGC 不断线）..."
  SIGN_RC=0
  (
    cd "${REPO_ROOT}"
    python3 tools/preflight_check.py --role b --live --no-battery --rc \
      --param-profile indoor --param-mavlink-b udpout:127.0.0.1:14550 \
      --write-approval "${APPROVAL}"
  ) || SIGN_RC=$?
  if [[ "$SIGN_RC" -ne 0 ]]; then
    echo "ERROR: 起飞前体检未通过（rc=${SIGN_RC}），已中止起飞！" >&2
    exit "$SIGN_RC"
  fi
fi

BAG_PID=""
LAUNCH_PID=""
CLEANED=0

cleanup_and_measure() {
  [[ "$CLEANED" -eq 1 ]] && return
  CLEANED=1
  echo ""
  echo "[S6] 正在停止飞控任务与 rosbag 录制..."
  if [[ -n "${LAUNCH_PID}" ]] && kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    kill -INT "${LAUNCH_PID}" 2>/dev/null || true
    wait "${LAUNCH_PID}" 2>/dev/null || true
  fi
  if [[ -n "${BAG_PID}" ]] && kill -0 "${BAG_PID}" 2>/dev/null; then
    kill -INT "${BAG_PID}" 2>/dev/null || true
    wait "${BAG_PID}" 2>/dev/null || true
  fi
  sleep 1

  if [[ ! -d "${BAG_DIR}" ]]; then
    echo "[S6] 未生成 rosbag 目录（${BAG_DIR}），跳过自动解析。"
    return
  fi

  echo "[S6] rosbag 已落盘：${BAG_DIR}"
  if [[ -f "${REPO_ROOT}/tools/calibrate_b_hover_thrust.py" ]]; then
    python3 "${REPO_ROOT}/tools/calibrate_b_hover_thrust.py" --from-bag "${BAG_DIR}" --min-alt "$(python3 -c "print(f'{max(0.18, float(${ALT_M}) - 0.15):.2f}')")" || true
  fi
  if [[ "${IS_EMPTY}" -eq 1 ]]; then
    echo "[S6] 本架次为空载试飞（mass=0），跳过触网切片分析（可按上方建议值写入 MPC_THR_HOVER）。"
    return
  fi

  echo "[S6] 正在自动切片并计算本次 S6 接载指标..."
  cd "${REPO_ROOT}"
  MIN_ALT_EXTRACT="$(python3 -c "print(f'{max(0.18, float(${ALT_M}) - 0.22):.2f}')")"
  if python3 tools/extract_s6_bag_to_csv.py \
      --bag "${BAG_DIR}" \
      --masses "${MASS_G}" \
      --ff "${FF_FLAG}" \
      --imu-thresh "${IMU_THRESH}" \
      --min-alt "${MIN_ALT_EXTRACT}" \
      --prefix "s6_${MODE}_${STAMP}" \
      --out-csv "${TRIAL_CSV}"; then
    # 追加至总表 s6_all_trials.csv
    if [[ ! -f "${ALL_CSV}" ]]; then
      cp "${TRIAL_CSV}" "${ALL_CSV}"
    else
      tail -n +2 "${TRIAL_CSV}" >> "${ALL_CSV}"
    fi
    python3 tools/analyze_solo_flight.py \
      --mode b_catch \
      --input-csv "${TRIAL_CSV}" \
      --out-json "${TRIAL_JSON}" || true
    echo "[S6] 汇总表已更新：${ALL_CSV}"
  else
    echo "[S6] 自动解析未检测到有效触网事件（可事后用 --impact-times 手动指定时刻重跑 extract_s6_bag_to_csv.py）。"
  fi
}

trap cleanup_and_measure EXIT INT TERM

# 2) 启动 ros2 bag record
echo "[S6] 启动 ros2 bag record → ${BAG_DIR}"
ros2 bag record -o "${BAG_DIR}" "${BAG_TOPICS[@]}" >/dev/null 2>&1 &
BAG_PID=$!
sleep 2

# 3) 启动 s6_solo_b_launch.py
echo "[S6] 启动 s6_solo_b_launch.py（起飞稳悬至 ${ALT_M} m；随时可用遥控器接管或 Kill）..."
echo "------------------------------------------------------------"
echo "  操作提示："
echo "    1) 等待终端出现 [HOVER_READY] 后直接抛入 ${MASS_G}g 物块；"
echo "    2) 接稳约 3~5 秒后，按 [回车] 发送 /s6/land 平稳降落；"
echo "    3) 落地停桨后再按一次 [回车]（或 Ctrl-C）立即停录并自动输出测量结果。"
echo "------------------------------------------------------------"

ros2 launch payload_catch s6_solo_b_launch.py \
  "preflight_report:=${APPROVAL}" \
  "mode:=${MODE}" \
  "target_alt_m:=${ALT_M}" \
  "m_hat_prior:=${MASS_KG}" \
  "contact_imu_thresh:=${IMU_THRESH}" \
  "auto_arm:=${AUTO_ARM}" 2>&1 | tee "${RUN_LOG}" &
LAUNCH_PID=$!

if [[ -t 0 ]]; then
  read -r _ || true
  echo "[S6] 发送 /s6/land 平稳降落..."
  ros2 topic pub -1 /s6/land std_msgs/msg/Bool '{data: true}' >/dev/null 2>&1 || true
  echo "[S6] 等待落地停桨后，按 [回车] 结束录制并自动解析数据..."
  read -r _ || true
else
  wait "${LAUNCH_PID}" || true
fi
