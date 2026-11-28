#!/usr/bin/env bash
# run_ab_action_gz.sh — A/B 动作链双机 ROS 2 + PX4 1.16 SITL + Gazebo 协同仿真
#
# 架构：
#   1. 在无特权、独立回环网络命名空间 (unshare --user --net) 中运行，严格满足
#      test_isolation()，完全不削弱真机安全门禁，且无需 sudo 密码。
#   2. 拉起 Gazebo 8.15 (GUI 或 headless) + MicroXRCEAgent + 双机 PX4-1.16 SITL：
#      - A 机 (px4 -i 0, SYSID=1, /fmu/...): x500 @ ENU (0, 0, 0)
#      - B 机 (px4 -i 1, SYSID=2, /px4_1/fmu/...): x500_tray (默认) @ ENU (-0.5, -1.2, 0)
#   3. 启动 Gazebo<->动捕桥接 + 虚拟中立 RC 注入 + 真实 ActionNode/BActionNode（MockPWM）。
#   4. 自动通过 tools/ab_action_control.py 错峰联动起飞（A 爬升 >=0.40m 后触发 B 起飞），
#      完整演练 A 等 B 对正 -> 1.5s MockPWM 开爪 -> A 等 B 沿 -Y 撤离 -> A 沿 +Y 撤离 -> 双机落地。
#
# 用法：
#   bash run_ab_action_gz.sh headless          # 无头端到端自动验收（默认）
#   bash run_ab_action_gz.sh gui               # WSLg Gazebo GUI 可视化 + 自动联动飞行
#   AUTO_START=0 bash run_ab_action_gz.sh gui  # GUI 启动至双机 READY，等待人工手动控制
#
# 可选环境变量：
#   B_MODEL_TYPE=tray|x500          # B 机外观模型，默认 tray（带接取托盘便于区分）
#   B_POSE_ENU="-0.5,-1.2,0,0,0,0"  # B 机 Gazebo 初始 ENU 位姿（距 A 1.30m >= 0.80m）
#   A_ACTION_CONFIG=...             # 默认 config/a_action_wait_b.yaml
#   B_ACTION_CONFIG=...             # 默认 config/b_action_solo.yaml
#   TRIGGER_HEIGHT=0.40             # A 爬升触发 B 起飞的高度阈值 (m)
#   RUN_S=120                       # 启动后最大观察/等待秒数
#   OUT_DIR=...                     # 日志输出目录（默认 report/ab_action_gz）
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-headless}"
if [[ "$MODE" != "headless" && "$MODE" != "gui" ]]; then
  echo "用法: bash $0 [headless|gui]" >&2
  exit 2
fi

# 若尚未进入隔离回环 netns，则自动通过嵌套 unshare（无需 sudo）重新进入自身
if [[ "${_AB_GZ_IN_NETNS:-0}" != "1" ]]; then
  HOST_NS="$(readlink /proc/self/ns/net)"
  UID_NUM="$(id -u)"
  GID_NUM="$(id -g)"
  export PAYLOAD_CATCH_HOST_NETNS="$HOST_NS"
  export ROS_LOCALHOST_ONLY=1
  export _AB_GZ_IN_NETNS=1
  exec unshare --user --map-root-user --net -- bash -c "
    ip link set lo up
    exec unshare --user --map-user=${UID_NUM} --map-group=${GID_NUM} -- bash \"${ROOT}/run_ab_action_gz.sh\" \"${MODE}\"
  "
fi

# ── 进入隔离 netns 后的正式仿真流程 ──────────────────────────────────────────
set +u
source "$ROOT/env.sh"
set -u

export ROS_LOCALHOST_ONLY=1
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export GZ_IP=127.0.0.1
export DISPLAY="${DISPLAY:-:0}"
# 若宿主机 WSLg 提供 /dev/dxg GPU 硬件加速，则默认不强制软件渲染，避免 4 核 CPU 被 llvmpipe 抢满导致控制掉帧
if [[ -z "${LIBGL_ALWAYS_SOFTWARE:-}" && ! -e /dev/dxg ]]; then
  export LIBGL_ALWAYS_SOFTWARE=1
fi

OUT_DIR="${OUT_DIR:-$ROOT/report/ab_action_gz}"
B_MODEL_TYPE="${B_MODEL_TYPE:-tray}"
B_POSE_ENU="${B_POSE_ENU:--0.5,-1.2,0,0,0,0}"
A_ACTION_CONFIG="${A_ACTION_CONFIG:-$ROOT/config/a_action_wait_b.yaml}"
B_ACTION_CONFIG="${B_ACTION_CONFIG:-$ROOT/config/b_action_solo.yaml}"
TRIGGER_HEIGHT="${TRIGGER_HEIGHT:-0.40}"
AUTO_START="${AUTO_START:-1}"
if [[ "$MODE" == "gui" ]]; then
  RUN_S="${RUN_S:-180}"
else
  RUN_S="${RUN_S:-120}"
fi

mkdir -p "$OUT_DIR" "$OUT_DIR/a_traces" "$OUT_DIR/px4_logs"
rm -rf "$OUT_DIR/px4_rootfs/0" "$OUT_DIR/px4_rootfs/1"
mkdir -p "$OUT_DIR/px4_rootfs/0" "$OUT_DIR/px4_rootfs/1"
cp -a "$PX4_DIR/build/px4_sitl_default/etc" "$OUT_DIR/px4_rootfs/0/etc"
cp -a "$PX4_DIR/build/px4_sitl_default/etc" "$OUT_DIR/px4_rootfs/1/etc"
rm -f "$OUT_DIR"/*.log "$OUT_DIR"/a_traces/*.jsonl "$OUT_DIR"/px4_logs/*.log \
      "$OUT_DIR"/a_receipt.json "$OUT_DIR"/b_receipt.json "$OUT_DIR"/summary.json "$OUT_DIR"/rcS_ab_action

# 生成隔离的 PX4 SITL 启动脚本（不修改原版 PX4 仓库文件）：
# 1. UXRCE_DDS_SYNCT=0：直接输出纯 Gazebo 仿真时间戳，彻底杜绝 RTF 漂移与 timesync 跳变；
# 2. 室内动捕 EKF2 融合（外部视觉位姿+航向，禁用 GPS/磁力计）+ RC_CHANNELS_OVERRIDE 校准。
python3 - "$PX4_DIR/build/px4_sitl_default/etc/init.d-posix/rcS" \
  "$OUT_DIR/px4_rootfs/0/etc/init.d-posix/rcS_ab_action" \
  "$OUT_DIR/px4_rootfs/1/etc/init.d-posix/rcS_ab_action" <<'PY'
import sys
from pathlib import Path

src = Path(sys.argv[1]).read_text(encoding="utf-8")
marker = "uxrce_dds_client start"
assert marker in src, "rcS missing uxrce_dds_client start"
inject = """# --- Isolated A/B action indoor mocap + pure sim-time SITL parameters ---
param set UXRCE_DDS_SYNCT 0
param set COM_RC_IN_MODE 0
param set COM_ARM_WO_GPS 1
param set RC_CHAN_CNT 8
param set RC_MAP_ROLL 1
param set RC_MAP_PITCH 2
param set RC_MAP_THROTTLE 3
param set RC_MAP_YAW 4
param set EKF2_GPS_CTRL 0
param set EKF2_MAG_TYPE 5
param set EKF2_HGT_REF 3
param set EKF2_EV_CTRL 11
"""
out = src.replace(marker, inject + marker, 1)
# Gazebo Harmonic 使用 gz_bridge (GZMixingInterfaceESC @ wq:rate_ctrl) 驱动电机，无需旧仿真器用的 pwm_out_sim。
# 实测 PX4-1.16 解锁后 pwm_out_sim 会高频抢占 wq:hp_default，饿死同队列的 battery_simulator/sensor_mag_sim/system_power。
out = out.replace("if ! pwm_out_sim start -m sim", "if false # pwm_out_sim skipped for Gazebo gz_bridge")
out = out.replace("tone_alarm start", "# tone_alarm start (disabled in SITL)")
for dst in sys.argv[2:]:
    Path(dst).write_text(out, encoding="utf-8")
PY

PIDS=()
cleanup() {
  set +e
  echo "### [cleanup] 正在停止仿真进程..."
  for pid in "${PIDS[@]}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  sleep 2
  for pid in "${PIDS[@]}"; do
    kill -KILL "$pid" 2>/dev/null || true
  done
  # 清理可能残留的子进程（在隔离 netns 内安全清理）
  pkill -9 -f "$OUT_DIR" 2>/dev/null || true
}
trap cleanup EXIT

echo "================================================================"
echo " A/B 动作链双机 ROS 2 + PX4 SITL + Gazebo 协同仿真"
echo " 模式: $MODE | B模型: $B_MODEL_TYPE | B出生(ENU): $B_POSE_ENU"
echo " A配置: $A_ACTION_CONFIG"
echo " B配置: $B_ACTION_CONFIG"
echo " 日志目录: $OUT_DIR"
echo "================================================================"

echo "### [1/6] 启动 Gazebo ($MODE: $SITL_WORLD)"
# 物理仿真服务端始终独立运行，GUI 模式单独以低优先级(nice -n 10)附着，避免渲染抢占实时控制 CPU
gz sim -s -r "$SITL_WORLD" > "$OUT_DIR/gz.log" 2>&1 &
PIDS+=($!)
sleep 10
if [[ "$MODE" == "gui" ]]; then
  echo "  提示：Gazebo GUI 窗口将通过 WSLg 显示在 Windows 桌面"
  nice -n 15 gz sim -g > "$OUT_DIR/gz_gui.log" 2>&1 &
  PIDS+=($!)
  sleep 6
  # 将 GUI 相机移动到可同时清晰俯瞰 A/B 起飞点、会合点(-2,0)与双向撤离区的视角
  gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
    --req 'pose: { position: { x: 2.0, y: -3.2, z: 2.6 }, orientation: { x: -0.14, y: 0.24, z: 0.86, w: 0.43 } }' \
    >/dev/null 2>&1 || true
fi

echo "### [2/6] 启动双独立 MicroXRCEAgent (8888/8889) + 双机 PX4-1.16 SITL"
MicroXRCEAgent udp4 -p 8888 > "$OUT_DIR/agent_a.log" 2>&1 &
PIDS+=($!)
MicroXRCEAgent udp4 -p 8889 > "$OUT_DIR/agent_b.log" 2>&1 &
PIDS+=($!)
sleep 2

export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds:$ROOT/models"
IFS=',' read -r BPX BPY BPZ _ <<< "$B_POSE_ENU"

(
  cd "$OUT_DIR/px4_rootfs/0"
  PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500 \
    PX4_UXRCE_DDS_PORT=8888 PX4_GZ_MODEL_POSE="0,0,0,0,0,0" \
    "$PX4_DIR/build/px4_sitl_default/bin/px4" -d -i 0 \
    -w "$OUT_DIR/px4_rootfs/0" -s "etc/init.d-posix/rcS_ab_action" \
    "$OUT_DIR/px4_rootfs/0" \
    < /dev/null > "$OUT_DIR/px4_logs/px4_0.log" 2>&1
) &
PIDS+=($!)
sleep 8

if [[ "$B_MODEL_TYPE" == "tray" ]]; then
  B_MODEL_NAME="x500_tray_1"
  B_SDF="$ROOT/models/x500_tray/model.sdf"
  echo "  创建 B 机托盘模型 $B_MODEL_NAME @ ENU ($BPX, $BPY, $BPZ)"
  gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 \
    --req "sdf_filename: \"$B_SDF\", name: \"$B_MODEL_NAME\", allow_renaming: false, pose: { position: { x: ${BPX:-0}, y: ${BPY:-0}, z: ${BPZ:-0} } }" \
    > "$OUT_DIR/gz_spawn_b.log" 2>&1
  sleep 2
  (
    cd "$OUT_DIR/px4_rootfs/1"
    PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500 PX4_GZ_MODEL_NAME="$B_MODEL_NAME" \
      PX4_UXRCE_DDS_PORT=8889 \
      "$PX4_DIR/build/px4_sitl_default/bin/px4" -d -i 1 \
      -w "$OUT_DIR/px4_rootfs/1" -s "etc/init.d-posix/rcS_ab_action" \
      "$OUT_DIR/px4_rootfs/1" \
      < /dev/null > "$OUT_DIR/px4_logs/px4_1.log" 2>&1
  ) &
  PIDS+=($!)
else
  B_MODEL_NAME="x500_1"
  (
    cd "$OUT_DIR/px4_rootfs/1"
    PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL=x500 \
      PX4_UXRCE_DDS_PORT=8889 PX4_GZ_MODEL_POSE="$B_POSE_ENU" \
      "$PX4_DIR/build/px4_sitl_default/bin/px4" -d -i 1 \
      -w "$OUT_DIR/px4_rootfs/1" -s "etc/init.d-posix/rcS_ab_action" \
      "$OUT_DIR/px4_rootfs/1" \
      < /dev/null > "$OUT_DIR/px4_logs/px4_1.log" 2>&1
  ) &
  PIDS+=($!)
fi

echo "### [3/6] 启动动捕/视觉里程计/RC 桥接并等待双机 PX4 Ready"
python3 "$ROOT/tools/ab_action_gz_bridge.py" run \
  --world default --a-model x500_0 --b-model "${B_MODEL_NAME},x500_1" \
  > "$OUT_DIR/gz_bridge.log" 2>&1 &
PIDS+=($!)

PX4_READY=0
for k in $(seq 1 45); do
  sleep 2
  r0="$(grep -ac "Ready for takeoff" "$OUT_DIR/px4_logs/px4_0.log" 2>/dev/null || true)"
  r1="$(grep -ac "Ready for takeoff" "$OUT_DIR/px4_logs/px4_1.log" 2>/dev/null || true)"
  if [[ "${r0:-0}" -ge 1 && "${r1:-0}" -ge 1 ]]; then
    echo "  双机 PX4 Ready (~$((k*2))s)"
    PX4_READY=1
    break
  fi
done
if [[ "$PX4_READY" != "1" ]]; then
  echo "❌ 等待双机 PX4 Ready 超时，请检查 $OUT_DIR/px4_logs/" >&2
  exit 1
fi
sleep 2

echo "### [4/6] 读取隔离 SITL 实时参数并生成仿真自检凭据"
python3 "$ROOT/tools/ab_action_gz_bridge.py" prepare-receipts \
  --out-dir "$OUT_DIR" \
  --a-action-config "$A_ACTION_CONFIG" \
  --b-action-config "$B_ACTION_CONFIG" \
  2>&1 | tee "$OUT_DIR/prepare.log"
sleep 1

echo "### [5/6] 启动 A/B 动作链真实节点 (supervisor + mission)"
for spec in "a supervisor" "a mission" "b supervisor" "b mission"; do
  read -r ac role <<< "$spec"
  if [[ "$ac" == "a" ]]; then
    cfg="$OUT_DIR/a_flight.yaml"
    acfg="$A_ACTION_CONFIG"
    rcpt="$OUT_DIR/a_receipt.json"
    ident="$OUT_DIR/a_identity.json"
    extra=(--log-dir "$OUT_DIR/a_traces")
  else
    cfg="$OUT_DIR/b_flight.yaml"
    acfg="$B_ACTION_CONFIG"
    rcpt="$OUT_DIR/b_receipt.json"
    ident="$OUT_DIR/b_identity.json"
    extra=()
  fi
  python3 "$ROOT/tools/ab_action_sitl_node.py" "$ac" "$role" \
    --config "$cfg" --action-config "$acfg" --receipt "$rcpt" \
    --identity "$ident" --execute true "${extra[@]}" \
    > "$OUT_DIR/${ac}_${role}.log" 2>&1 &
  PIDS+=($!)
done

wait_both_ready() {
  local timeout_s="${1:-30}"
  python3 - "$ROOT" "$timeout_s" <<'PY'
import json
import sys
import time
from pathlib import Path

root = Path(sys.argv[1])
timeout_s = float(sys.argv[2])
sys.path.insert(0, str(root))

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from payload_catch.b_action_runtime import B_ACTION_SCOPE
from payload_catch.solo_validation import ACTION_SCOPE as A_ACTION_SCOPE
from payload_catch.solo_validation_node import bus_qos

rclpy.init(args=[])
node = Node("ab_gz_ready_waiter")
st = {"a": {}, "b": {}}

def _cb(key, scope):
    def _inner(msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if d.get("scope") == scope and 0 <= time.time() - d.get("stamp", 0) <= 0.5:
            st[key] = d
    return _inner

node.create_subscription(String, "/a_action/state", _cb("a", A_ACTION_SCOPE), bus_qos())
node.create_subscription(String, "/b_action/state", _cb("b", B_ACTION_SCOPE), bus_qos())

t0 = time.monotonic()
stable_since = None
ok = False
try:
    while time.monotonic() - t0 < timeout_s:
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        a_ok = st["a"].get("phase") == "READY" and st["a"].get("execute") is True and (time.time() - st["a"].get("stamp", 0) <= 0.5)
        b_ok = st["b"].get("phase") == "READY" and st["b"].get("execute") is True and (time.time() - st["b"].get("stamp", 0) <= 0.5)
        if a_ok and b_ok:
            if stable_since is None:
                stable_since = now
            elif now - stable_since >= 0.4:
                print(f"  ✅ 双机 READY (~{now - t0:.1f}s)", flush=True)
                ok = True
                break
        else:
            stable_since = None
finally:
    node.destroy_node()
    rclpy.shutdown()
sys.exit(0 if ok else 1)
PY
}

echo "  等待 A/B supervisor 进入 READY（含 3 秒连续健康窗）..."
if ! wait_both_ready 30; then
  echo "❌ 双机未能进入 READY，当前状态：" >&2
  python3 "$ROOT/tools/ab_action_control.py" status 2>&1 || true
  exit 1
fi

if [[ "$AUTO_START" == "0" ]]; then
  echo "### [6/6] AUTO_START=0：双机已 READY，等待观察 ${RUN_S}s（按 Ctrl+C 结束）"
  sleep "$RUN_S"
  exit 0
fi

echo "### [6/6] 执行错峰联动启动 (ab_action_control.py start --trigger-height $TRIGGER_HEIGHT)"
START_OK=0
for attempt in 1 2 3 4; do
  set +e
  python3 "$ROOT/tools/ab_action_control.py" start \
    --confirm AB_ACTION_FOLLOW \
    --trigger-height "$TRIGGER_HEIGHT" \
    --wait-a-timeout 25 \
    2>&1 | tee "$OUT_DIR/control_start.log"
  rc="${PIPESTATUS[0]}"
  set -e
  if [[ "$rc" -eq 0 ]]; then
    START_OK=1
    break
  fi
  if grep -qE "not READY: (healthy window|.*mocap missing/stale)" "$OUT_DIR/control_start.log" && [[ "$attempt" -lt 4 ]]; then
    echo "  ⚠️ 第 ${attempt} 次触发遇到瞬时健康窗重算，等待双机重新 READY 后自动重试..."
    wait_both_ready 12 || true
  else
    break
  fi
done
if [[ "$START_OK" != "1" ]]; then
  echo "❌ 错峰联动启动失败，详见 $OUT_DIR/control_start.log" >&2
  exit 1
fi

echo "  开始监控双机状态机直至双机降落完成（最长 ${RUN_S}s）..."
python3 - "$ROOT" "$OUT_DIR" "$RUN_S" <<'PY'
import json
import sys
import time
from pathlib import Path

root = Path(sys.argv[1])
out_dir = Path(sys.argv[2])
run_s = float(sys.argv[3])
sys.path.insert(0, str(root))

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from payload_catch.solo_validation_node import bus_qos

rclpy.init(args=[])
node = Node("ab_gz_monitor")

latest = {"a_state": {}, "a_task": {}, "b_state": {}, "b_task": {}}
history = {"a_state": [], "a_task": [], "b_state": [], "b_task": []}
t0 = time.monotonic()

def _cb(key):
    def _inner(msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        latest[key] = d
        ph = d.get("phase")
        if ph and (not history[key] or history[key][-1] != ph):
            history[key].append(ph)
            dt = time.monotonic() - t0
            extra = ""
            if key == "a_state" and d.get("pwm_result"):
                extra = f" pwm={d.get('pwm_result')} count={d.get('pwm_open_count')}"
            if d.get("reason") and ph in ("LAND", "FAILED", "CANCELLED", "ABORT"):
                extra += f" reason={d.get('reason')}"
            print(f"  [t+{dt:5.1f}s] {key:<8} -> {ph}{extra}", flush=True)
    return _inner

node.create_subscription(String, "/a_action/state", _cb("a_state"), bus_qos())
node.create_subscription(String, "/a_action/task", _cb("a_task"), bus_qos())
node.create_subscription(String, "/b_action/state", _cb("b_state"), bus_qos())
node.create_subscription(String, "/b_action/task", _cb("b_task"), bus_qos())

terminal = {"DONE", "FAILED", "CANCELLED", "MANUAL", "KILL"}
deadline = t0 + run_s
try:
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        ap = latest["a_state"].get("phase")
        bp = latest["b_state"].get("phase")
        if ap in terminal and bp in terminal:
            break
finally:
    node.destroy_node()
    rclpy.shutdown()

summary = {
    "elapsed_s": round(time.monotonic() - t0, 2),
    "a_state_phases": history["a_state"],
    "a_task_phases": history["a_task"],
    "b_state_phases": history["b_state"],
    "b_task_phases": history["b_task"],
    "a_final": latest["a_state"],
    "b_final": latest["b_state"],
}
(out_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

a_ok = (
    latest["a_state"].get("phase") == "DONE"
    and latest["a_state"].get("pwm_open_count") == 1
    and latest["a_state"].get("pwm_result") == "EMPTY_PWM_COMPLETED"
    and "ABORT" not in history["a_task"]
    and "RETURN_SETTLE" in history["a_task"]
)
b_ok = (
    latest["b_state"].get("phase") == "DONE"
    and "ABORT" not in history["b_task"]
    and "ALIGN_SETTLE" in history["b_task"]
    and "DEPART_SETTLE" in history["b_task"]
)

print("---------------- 仿真验收汇总 ----------------", flush=True)
print(f"  耗时         : {summary['elapsed_s']} s", flush=True)
print(f"  A 任务阶段链 : {' -> '.join(history['a_task'])}", flush=True)
print(f"  A 最终状态   : {latest['a_state'].get('phase')} | PWM={latest['a_state'].get('pwm_result')} (count={latest['a_state'].get('pwm_open_count')})", flush=True)
print(f"  B 任务阶段链 : {' -> '.join(history['b_task'])}", flush=True)
print(f"  B 最终状态   : {latest['b_state'].get('phase')}", flush=True)
print(f"  汇总文件     : {out_dir / 'summary.json'}", flush=True)
if a_ok and b_ok:
    print("✅ 双机 A/B 动作链 Gazebo SITL 端到端验收通过！", flush=True)
    sys.exit(0)
print("❌ 双机 A/B 动作链仿真未完全通过，请查看日志。", flush=True)
sys.exit(1)
PY
