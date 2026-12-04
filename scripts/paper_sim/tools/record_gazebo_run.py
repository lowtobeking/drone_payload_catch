#!/usr/bin/env python3
"""Read-only ROS 2 trajectory & metrics recorder for PX4-Gazebo journal campaigns.

Records 20 Hz time-series CSV + summary JSON for each Gazebo SITL run without
interfering with control loops.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from px4_msgs.msg import VehicleLocalPosition
from std_msgs.msg import Bool, Float64MultiArray


class GazeboRunRecorder(Node):
    def __init__(self, out_csv: Path, out_json: Path, b_offset: Tuple[float, float, float],
                 meta: dict) -> None:
        super().__init__("gazebo_run_recorder")
        self.out_csv = out_csv
        self.out_json = out_json
        self.b_offset = b_offset
        self.meta = meta
        self.ell_a = float(meta.get("ellipsoid_a", 0.70))
        self.ell_c = float(meta.get("ellipsoid_c", 1.10))
        self.cbf_shape = str(meta.get("cbf_shape", "ellipsoid"))

        self.t0: Optional[float] = None
        self.a_pos: Optional[Tuple[float, float, float]] = None
        self.a_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.m_hat_g: float = 200.0
        self.b_pos: Optional[Tuple[float, float, float]] = None
        self.b_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.p_pos: Optional[Tuple[float, float, float]] = None
        self.p_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.drop_intent: Optional[Tuple[float, float]] = None

        self.t_commit: Optional[float] = None
        self.t_released: Optional[float] = None
        self.t_caught: Optional[float] = None
        self.t_abort: Optional[float] = None
        self.caught = False
        self.aborted = False
        self.released = False

        self.h_cbf_min = 99.0
        self.z_b_min_post_release = 99.0
        self.z_b_min_flight = 99.0
        self.min_3d_dist = 99.0
        self.catch_xy_err: Optional[float] = None
        self.min_payload_net_xy = 99.0
        self.m_hat_at_release: Optional[float] = None
        self.samples = 0

        self.out_csv.parent.mkdir(parents=True, exist_ok=True)
        self._fp = self.out_csv.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._fp)
        self._writer.writerow([
            "t_s",
            "ax_n", "ay_e", "az_d", "avx", "avy", "avz",
            "bx_n", "by_e", "bz_d", "bvx", "bvy", "bvz",
            "px_n", "py_e", "pz_d", "pvx", "pvy", "pvz",
            "m_hat_g", "h_cbf", "dist_3d", "z_a_alt", "z_b_alt", "z_p_alt",
            "released", "caught", "aborted",
        ])

        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(Float64MultiArray, "/drone_a/state", self._on_a, 10)
        self.create_subscription(Float64MultiArray, "/drone_a/intent", self._on_intent, 10)
        self.create_subscription(Float64MultiArray, "/drone_a/release_cmd", self._on_cmd, 10)
        self.create_subscription(VehicleLocalPosition, "/px4_1/fmu/out/vehicle_local_position", self._on_b, qos_px4)
        self.create_subscription(Float64MultiArray, "/payload/state", self._on_p, 10)
        self.create_subscription(Bool, "/payload/released", self._on_rel, 10)
        self.create_subscription(Bool, "/payload/caught", self._on_caught, 10)
        self.create_subscription(Bool, "/payload/release_abort", self._on_abort, 10)
        self.create_timer(0.05, self._sample)

    def _now(self) -> float:
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def _on_a(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 7:
            self.a_pos = (float(msg.data[1]), float(msg.data[2]), float(msg.data[3]))
            self.a_vel = (float(msg.data[4]), float(msg.data[5]), float(msg.data[6]))
        if len(msg.data) >= 8:
            self.m_hat_g = float(msg.data[7]) * 1000.0

    def _on_intent(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 8:
            self.drop_intent = (float(msg.data[6]), float(msg.data[7]))
        if len(msg.data) >= 9:
            self.m_hat_g = float(msg.data[8]) * 1000.0

    def _on_cmd(self, msg: Float64MultiArray) -> None:
        if not msg.data:
            return
        if msg.data[0] > 0.5 and self.t_commit is None:
            self.t_commit = self._now()
        elif msg.data[0] < -0.5:
            self.aborted = True
            if self.t_abort is None:
                self.t_abort = self._now()

    def _on_b(self, msg: VehicleLocalPosition) -> None:
        self.b_pos = (
            float(msg.x) + self.b_offset[0],
            float(msg.y) + self.b_offset[1],
            float(msg.z) + self.b_offset[2],
        )
        self.b_vel = (float(msg.vx), float(msg.vy), float(msg.vz))

    def _on_p(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 7:
            self.p_pos = (float(msg.data[1]), float(msg.data[2]), float(msg.data[3]))
            self.p_vel = (float(msg.data[4]), float(msg.data[5]), float(msg.data[6]))

    def _on_rel(self, msg: Bool) -> None:
        if msg.data and not self.released:
            self.released = True
            self.t_released = self._now()
            self.m_hat_at_release = self.m_hat_g

    def _on_caught(self, msg: Bool) -> None:
        if msg.data and not self.caught:
            self.caught = True
            self.t_caught = self._now()
            if self.p_pos is not None and self.b_pos is not None:
                self.catch_xy_err = math.hypot(
                    self.p_pos[0] - self.b_pos[0],
                    self.p_pos[1] - self.b_pos[1],
                )

    def _on_abort(self, msg: Bool) -> None:
        if msg.data:
            self.aborted = True
            if self.t_abort is None:
                self.t_abort = self._now()

    def _sample(self) -> None:
        t = self._now()
        ax, ay, az = self.a_pos if self.a_pos is not None else (math.nan, math.nan, math.nan)
        bx, by, bz = self.b_pos if self.b_pos is not None else (math.nan, math.nan, math.nan)
        px, py, pz = self.p_pos if self.p_pos is not None else (math.nan, math.nan, math.nan)

        z_a_alt = -az if not math.isnan(az) else math.nan
        z_b_alt = -bz if not math.isnan(bz) else math.nan
        z_p_alt = -pz if not math.isnan(pz) else math.nan

        h_cbf = math.nan
        dist_3d = math.nan
        if self.a_pos is not None and self.b_pos is not None:
            dx = bx - ax
            dy = by - ay
            dz = bz - az
            dist_3d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if self.cbf_shape == "sphere":
                h_cbf = (dx * dx + dy * dy + dz * dz) / (self.ell_c ** 2) - 1.0
            else:
                h_cbf = (dx * dx + dy * dy) / (self.ell_a ** 2) + (dz * dz) / (self.ell_c ** 2) - 1.0
            if z_a_alt > 0.6 and z_b_alt > 0.6:
                self.h_cbf_min = min(self.h_cbf_min, h_cbf)
                self.min_3d_dist = min(self.min_3d_dist, dist_3d)

        if not math.isnan(z_b_alt) and z_b_alt > 0.45:
            self.z_b_min_flight = min(self.z_b_min_flight, z_b_alt)
            if self.released and (self.t_caught is None or t <= self.t_caught + 2.0):
                self.z_b_min_post_release = min(self.z_b_min_post_release, z_b_alt)

        if self.released and self.p_pos is not None and self.b_pos is not None:
            net_z = z_b_alt + 0.34
            if abs(z_p_alt - net_z) < 0.25:
                xy = math.hypot(px - bx, py - by)
                self.min_payload_net_xy = min(self.min_payload_net_xy, xy)

        self._writer.writerow([
            f"{t:.3f}",
            f"{ax:.4f}", f"{ay:.4f}", f"{az:.4f}",
            f"{self.a_vel[0]:.4f}", f"{self.a_vel[1]:.4f}", f"{self.a_vel[2]:.4f}",
            f"{bx:.4f}", f"{by:.4f}", f"{bz:.4f}",
            f"{self.b_vel[0]:.4f}", f"{self.b_vel[1]:.4f}", f"{self.b_vel[2]:.4f}",
            f"{px:.4f}", f"{py:.4f}", f"{pz:.4f}",
            f"{self.p_vel[0]:.4f}", f"{self.p_vel[1]:.4f}", f"{self.p_vel[2]:.4f}",
            f"{self.m_hat_g:.2f}", f"{h_cbf:.4f}", f"{dist_3d:.4f}",
            f"{z_a_alt:.4f}", f"{z_b_alt:.4f}", f"{z_p_alt:.4f}",
            int(self.released), int(self.caught), int(self.aborted),
        ])
        self.samples += 1
        if self.samples % 20 == 0:
            self._fp.flush()

    def finish(self) -> None:
        self._fp.flush()
        self._fp.close()
        summary = {
            **self.meta,
            "samples": self.samples,
            "released": self.released,
            "caught": self.caught,
            "aborted": self.aborted,
            "t_commit_s": self.t_commit,
            "t_released_s": self.t_released,
            "t_caught_s": self.t_caught,
            "t_abort_s": self.t_abort,
            "fall_duration_s": (self.t_caught - self.t_released) if (self.t_caught and self.t_released) else None,
            "m_hat_at_release_g": self.m_hat_at_release if self.m_hat_at_release is not None else self.m_hat_g,
            "h_cbf_min": self.h_cbf_min if self.h_cbf_min < 50.0 else None,
            "min_3d_dist_m": self.min_3d_dist if self.min_3d_dist < 50.0 else None,
            "z_b_min_post_release_m": self.z_b_min_post_release if self.z_b_min_post_release < 50.0 else None,
            "catch_xy_err_m": self.catch_xy_err if self.catch_xy_err is not None else (
                self.min_payload_net_xy if self.min_payload_net_xy < 50.0 else None
            ),
        }
        self.out_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-csv", required=True)
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--b-offset", default="5.0,0.0,0.0")
    ap.add_argument("--scene", default="Scene1_Nominal")
    ap.add_argument("--method", default="Full_Proposed")
    ap.add_argument("--mass-g", type=float, default=300.0)
    ap.add_argument("--delay-s", type=float, default=0.20)
    ap.add_argument("--loss", type=float, default=0.0)
    ap.add_argument("--cbf-shape", default="ellipsoid")
    args = ap.parse_args()

    bo = tuple(float(x) for x in args.b_offset.split(","))
    meta = {
        "scene": args.scene,
        "method": args.method,
        "true_mass_g": args.mass_g,
        "delay_s": args.delay_s,
        "loss": args.loss,
        "cbf_shape": args.cbf_shape,
        "ellipsoid_a": 0.70,
        "ellipsoid_c": 1.10,
    }
    rclpy.init()
    node = GazeboRunRecorder(Path(args.out_csv), Path(args.out_json), bo, meta)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
