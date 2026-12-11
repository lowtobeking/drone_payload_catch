#!/usr/bin/env bash
# run_s7_trial.sh —— Stage 5 · S7 单机 A 质量辨识、失重脱离与下洗流标定一键试验脚本
#
# 安全设计（不弱化任何门禁）：
#   1. 严格通过 preflight_check.py --role a 签发起飞授权书 + s7_solo_a_launch.py（独立 safety_supervisor + release_guard）；
#   2. 默认禁止真机舵机 PWM（enable_servo_hw:=false），必须显式传 --enable-servo 才允许实飞开爪；
#   3. 遥控器切出 Offboard 立即交回人工控制权，绝不抢回；
#   4. 降落后自动解包 rosbag 输出 RLS 辨识误差、脱扣高度超调、前倾俯仰角与空载油门标定值。
#
# 用法示例：
#   # 1) 空载悬停标定 A 机 hover_throttle_empty（不开启舵机）：
#   bash tools/run_s7_trial.sh --mode proposed --mass 0 --alt 1.00 --dry-run
#   # 2) 挂 97g/191g/282g 悬停 RLS + 开爪失重前馈脱离：
#   bash tools/run_s7_trial.sh --mode proposed --mass 191 --alt 1.20 --u-hover 0.45 --enable-servo
#   # 3) 定速平飞下洗流标定（v_A = 0.6 m/s）：
#   bash tools/run_s7_trial.sh --mode proposed --pattern cruise --vx 0.60 --mass 97 --alt 1.40 --u-hover 0.45 --enable-servo

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

MODE="proposed"
PATTERN="hover"
MASS_G="191"
ALT_M="0.60"
U_HOVER="0.45"
P_HOVER="281.5"
M0_KG="2.55"
VX_MPS="0.60"
ESCAPE_ENABLE="true"
ENABLE_SERVO="false"
AUTO_ARM="false"
TAG=""
APPROVAL="/tmp/a_preflight_s7.json"
MAX_APPROVAL_AGE="35"
REFRESH_APPROVAL=0
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: bash tools/run_s7_trial.sh [options]
  --mode noff|proposed       控制模式（默认 proposed）
  --pattern hover|cruise     飞行轨迹（hover 原地悬停 | cruise 定速平飞采下洗流）
  --mass <grams>             真实挂重（g，常用 0/97/191/282；0 用于空载标定 hover_throttle_empty）
  --alt <meters>             目标飞行高度（m，默认 1.20）
  --u-hover <0..1>           空载悬停归一化油门（默认 0.45，空载首飞标定后填入实测值）
  --p-hover <watts>          实测空载悬停电功率 P_0（默认 281.5 W）
  --m0-kg <kg>               A 机空载等效起飞质量 m_0（默认 2.55 kg）
  --vx <m/s>                 cruise 模式前飞速度（默认 0.60）
  --no-escape                关闭脱扣前倾脱离（仅测原位悬停失重超调对比）
  --enable-servo             显式启用真机 Pin33 舵机（仍经 release_guard 门禁；默认关闭）
  --auto-arm                 允许机载自动解锁切 Offboard（默认关闭：等遥控器解锁切 Offboard）
  --tag <label>              可选试验标签
  --approval <path>          起飞授权书路径（默认 /tmp/a_preflight_s7.json）
  --max-approval-age <sec>   授权书最大复用年龄（默认 35 s）
  --refresh-approval         强制重跑 preflight_check.py 重签授权书
  --dry-run                  仅打印即将执行的命令，不解锁、不启动硬件
  -h, --help                 显示帮助
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode) MODE="$2"; shift 2 ;;
    --pattern) PATTERN="$2"; shift 2 ;;
    --mass) MASS_G="$2"; shift 2 ;;
    --alt) ALT_M="$2"; shift 2 ;;
    --u-hover) U_HOVER="$2"; shift 2 ;;
    --p-hover) P_HOVER="$2"; shift 2 ;;
    --m0-kg) M0_KG="$2"; shift 2 ;;
    --vx) VX_MPS="$2"; shift 2 ;;
    --no-escape) ESCAPE_ENABLE="false"; shift ;;
    --enable-servo) ENABLE_SERVO="true"; shift ;;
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
if [[ "$PATTERN" != "hover" && "$PATTERN" != "cruise" ]]; then
  echo "ERROR: --pattern 必须为 hover 或 cruise（当前: $PATTERN）" >&2
  exit 2
fi

FF_FLAG=0
[[ "$MODE" == "proposed" ]] && FF_FLAG=1

STAMP="$(date +%Y%m%d_%H%M%S)"
RELEASE_ID="s7_${STAMP}"
SUFFIX="s7_${MODE}_${PATTERN}_${MASS_G}g"
[[ -n "$TAG" ]] && SUFFIX="${SUFFIX}_${TAG}"

BAG_ROOT="${REPO_ROOT}/logs/bags"
BAG_DIR="${BAG_ROOT}/${STAMP}_${SUFFIX}"
REPORT_DIR="${REPO_ROOT}/report/s7_real"
TRIAL_CSV="${REPORT_DIR}/${STAMP}_${SUFFIX}.csv"
TRIAL_JSON="${REPORT_DIR}/${STAMP}_${SUFFIX}.json"
SNAP_JSON="${REPORT_DIR}/${STAMP}_${SUFFIX}_snapshot.json"
RUN_LOG="${REPO_ROOT}/logs/${STAMP}_${SUFFIX}.log"

BAG_TOPICS=(
  /fmu/out/vehicle_local_position
  /fmu/out/vehicle_attitude
  /fmu/out/sensor_combined
  /fmu/out/vehicle_thrust_setpoint
  /fmu/out/hover_thrust_estimate
  /fmu/out/vehicle_status_v1
  /fmu/out/failsafe_flags
  /fmu/out/battery_status
  /payload/mocap/a/raw_sample
  /payload/release_at
  /payload/authorized_release
  /payload/release_action_complete
  /payload/released
  /drone_a/s7_state
)

echo "============================================================"
echo " Stage 5 · S7 单机 A 质量辨识与脱离试验"
echo "   mode            : ${MODE} (ff=${FF_FLAG}, escape=${ESCAPE_ENABLE})"
echo "   pattern         : ${PATTERN} (vx=${VX_MPS} m/s)"
echo "   mass            : ${MASS_G} g"
echo "   target_alt_m    : ${ALT_M} m"
echo "   u_hover_empty   : ${U_HOVER}"
echo "   enable_servo_hw : ${ENABLE_SERVO} (release_id=${RELEASE_ID})"
echo "   bag_dir         : ${BAG_DIR}"
echo "   report_csv      : ${TRIAL_CSV}"
echo "   approval        : ${APPROVAL}"
echo "============================================================"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[DRY-RUN] 1) 检查/重签 A 机起飞授权书（含 40% 电池硬门禁）:"
  echo "  python3 tools/preflight_check.py --role a --live --rc --param-profile indoor --param-mavlink-a passive:eno1 --write-approval ${APPROVAL}"
  echo "[DRY-RUN] 2) 启动 ros2 bag record:"
  echo "  ros2 bag record -o ${BAG_DIR} ${BAG_TOPICS[*]}"
  echo "[DRY-RUN] 3) 启动 s7_solo_a_launch.py:"
  echo "  ros2 launch payload_catch s7_solo_a_launch.py preflight_report:=${APPROVAL} mode:=${MODE} flight_pattern:=${PATTERN} target_alt_m:=${ALT_M} m0_kg:=${M0_KG} hover_throttle_empty:=${U_HOVER} hover_power_empty_w:=${P_HOVER} cruise_vx_mps:=${VX_MPS} escape_enable:=${ESCAPE_ENABLE} enable_servo_hw:=${ENABLE_SERVO} release_id:=${RELEASE_ID} auto_arm:=${AUTO_ARM}"
  echo "[DRY-RUN] 4) 空中地面指令示例:"
  echo "  ros2 topic pub --once /s7/release std_msgs/msg/Bool '{data: true}'"
  echo "  ros2 topic pub --once /s7/cruise_start std_msgs/msg/Bool '{data: true}'"
  echo "  ros2 topic pub --once /s7/land std_msgs/msg/Bool '{data: true}'"
  echo "[DRY-RUN] 5) 降落后自动解包与 RLS/超调分析:"
  echo "  python3 tools/extract_s7_bag_to_csv.py --bag ${BAG_DIR} --mass-g ${MASS_G} --ff ${FF_FLAG} --trial-id ${SUFFIX} --out-csv ${TRIAL_CSV} --out-snapshot ${SNAP_JSON}"
  echo "  python3 tools/analyze_solo_flight.py --mode a_rls --input-csv ${TRIAL_CSV} --out-json ${TRIAL_JSON}"
  exit 0
fi

mkdir -p "${BAG_ROOT}" "${REPORT_DIR}" "${REPO_ROOT}/logs"

# 0) 清理可能残留的旧单机 S7 节点，避免双 safety_supervisor 冲突触发 supervisor restarted
sudo -n pkill -f '[p]ayload_servo' 2>/dev/null || true
pkill -f '[s]afety_supervisor' 2>/dev/null || true
pkill -f '[r]elease_guard' 2>/dev/null || true
pkill -f '[s]7_solo_a' 2>/dev/null || true
sleep 0.5

# 1) 核验/重签起飞授权书
NEED_SIGN=1
if [[ "$REFRESH_APPROVAL" -eq 0 && -f "$APPROVAL" ]]; then
  AGE="$(python3 -c "import os,time; print(int(time.time()-os.path.getmtime('${APPROVAL}')))")"
  if [[ "$AGE" -le "$MAX_APPROVAL_AGE" ]]; then
    echo "[S7] 复用有效授权书 (${APPROVAL}, age=${AGE}s <= ${MAX_APPROVAL_AGE}s)"
    NEED_SIGN=0
  fi
fi
if [[ "$NEED_SIGN" -eq 1 ]]; then
  echo "[S7] 正在运行 preflight_check.py --role a 签发起飞授权书..."
  python3 "${REPO_ROOT}/tools/preflight_check.py" \
    --role a --live --rc --param-profile indoor \
    --param-mavlink-a passive:eno1 \
    --write-approval "${APPROVAL}"
fi

# 2) 启动 ros2 bag 录制
ros2 bag record -o "${BAG_DIR}" "${BAG_TOPICS[@]}" > "${RUN_LOG}.bag" 2>&1 &
BAG_PID=$!
cleanup() {
  sudo -n pkill -INT -f '[p]ayload_servo' 2>/dev/null || true
  if kill -0 "$BAG_PID" 2>/dev/null; then
    kill -INT "$BAG_PID" 2>/dev/null || true
    wait "$BAG_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT
sleep 1

# 3) 启动 S7 单机 A 任务节点
set +e
ros2 launch payload_catch s7_solo_a_launch.py \
  "preflight_report:=${APPROVAL}" \
  "mode:=${MODE}" \
  "flight_pattern:=${PATTERN}" \
  "target_alt_m:=${ALT_M}" \
  "m0_kg:=${M0_KG}" \
  "hover_throttle_empty:=${U_HOVER}" \
  "hover_power_empty_w:=${P_HOVER}" \
  "cruise_vx_mps:=${VX_MPS}" \
  "escape_enable:=${ESCAPE_ENABLE}" \
  "enable_servo_hw:=${ENABLE_SERVO}" \
  "release_id:=${RELEASE_ID}" \
  "auto_arm:=${AUTO_ARM}" \
  2>&1 | tee "${RUN_LOG}"
LAUNCH_RC=$?
set -e

cleanup
trap - EXIT

echo "[S7] 试验结束 (rc=${LAUNCH_RC})，正在自动解包与分析..."
python3 "${REPO_ROOT}/tools/extract_s7_bag_to_csv.py" \
  --bag "${BAG_DIR}" \
  --mass-g "${MASS_G}" \
  --ff "${FF_FLAG}" \
  --trial-id "${SUFFIX}" \
  --out-csv "${TRIAL_CSV}" \
  --out-snapshot "${SNAP_JSON}"

if [[ "${MASS_G}" != "0" && "${MASS_G}" != "0.0" ]]; then
  python3 "${REPO_ROOT}/tools/analyze_solo_flight.py" \
    --mode a_rls \
    --input-csv "${TRIAL_CSV}" \
    --out-json "${TRIAL_JSON}"
fi
