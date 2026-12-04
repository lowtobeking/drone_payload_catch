#!/usr/bin/env python3
"""Read-only RViz2 & PlotJuggler visualization observer for paper experiments.

Strictly adheres to paper §3.1 data boundaries: never publishes control commands.
Visualizes in ENU `map` frame:
  1. Anisotropic ellipsoidal CBF safety envelope around A (a=0.70m, c=1.10m)
     or spherical baseline envelope, color-coded by live barrier value h(r).
  2. Delayed A ghost position vs. velocity-forward-predicted A position.
  3. Pure ballistic trajectory prediction & Rice 95% certified release disk on B net plane.
  4. A / B / Payload 3D trails + 8m x 6m x 4.2m arena & z=0.80m safety clearance floor.
  5. Live 3D HUD text & /paper_viz/metrics (for PlotJuggler curves).
"""
from __future__ import annotations

from collections import deque
import math
from typing import Deque, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from px4_msgs.msg import VehicleLocalPosition
from std_msgs.msg import Bool, ColorRGBA, Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray


def ned_to_enu(p_ned: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (float(p_ned[1]), float(p_ned[0]), float(-p_ned[2]))


def _rgba(r: float, g: float, b: float, a: float) -> ColorRGBA:
    c = ColorRGBA()
    c.r, c.g, c.b, c.a = float(r), float(g), float(b), float(a)
    return c


def _pt(x: float, y: float, z: float) -> Point:
    p = Point()
    p.x, p.y, p.z = float(x), float(y), float(z)
    return p


class HandoffVizNode(Node):
    def __init__(self) -> None:
        super().__init__("handoff_viz_node")
        self.declare_parameter("b_offset", [5.0, 0.0, 0.0])
        self.declare_parameter("ellipsoid_a", 0.70)
        self.declare_parameter("ellipsoid_c", 1.10)
        self.declare_parameter("cbf_shape", "ellipsoid")  # ellipsoid | sphere
        self.declare_parameter("delay_s", 0.20)
        self.declare_parameter("rice_radius", 0.18)
        self.declare_parameter("basket_radius", 0.25)
        self.declare_parameter("true_mass_g", 300.0)
        self.declare_parameter("method_label", "Full_Proposed")
        self.declare_parameter("scene_label", "Scene1_Nominal")

        self.b_offset = list(self.get_parameter("b_offset").value)
        self.ell_a = float(self.get_parameter("ellipsoid_a").value)
        self.ell_c = float(self.get_parameter("ellipsoid_c").value)
        self.cbf_shape = str(self.get_parameter("cbf_shape").value)
        self.delay_s = float(self.get_parameter("delay_s").value)
        self.rice_r = float(self.get_parameter("rice_radius").value)
        self.basket_r = float(self.get_parameter("basket_radius").value)
        self.true_mass_g = float(self.get_parameter("true_mass_g").value)
        self.method_label = str(self.get_parameter("method_label").value)
        self.scene_label = str(self.get_parameter("scene_label").value)

        self.a_pos: Optional[Tuple[float, float, float]] = None
        self.a_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.m_hat_kg: float = 0.20
        self.a_hist: Deque[Tuple[float, Tuple[float, float, float], Tuple[float, float, float]]] = deque(maxlen=400)

        self.b_pos: Optional[Tuple[float, float, float]] = None
        self.z_b_min: float = 99.0
        self.h_cbf_min: float = 99.0

        self.drop_intent_ned: Optional[Tuple[float, float]] = None
        self.p_pos: Optional[Tuple[float, float, float]] = None
        self.p_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)

        self.phase: str = "APPROACH"
        self.phase_code: float = 0.0
        self.trail_a: Deque[Point] = deque(maxlen=350)
        self.trail_b: Deque[Point] = deque(maxlen=350)
        self.trail_p: Deque[Point] = deque(maxlen=250)

        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(Float64MultiArray, "/drone_a/state", self._on_a_state, 10)
        self.create_subscription(Float64MultiArray, "/drone_a/intent", self._on_a_intent, 10)
        self.create_subscription(Float64MultiArray, "/drone_a/release_cmd", self._on_release_cmd, 10)
        self.create_subscription(VehicleLocalPosition, "/px4_1/fmu/out/vehicle_local_position", self._on_b_pos, qos_px4)
        self.create_subscription(Float64MultiArray, "/payload/state", self._on_payload, 10)
        self.create_subscription(Bool, "/payload/released", self._on_released, 10)
        self.create_subscription(Bool, "/payload/caught", self._on_caught, 10)
        self.create_subscription(Bool, "/payload/release_abort", self._on_abort, 10)

        self.pub_markers = self.create_publisher(MarkerArray, "/paper_viz/markers", 10)
        self.pub_metrics = self.create_publisher(Float64MultiArray, "/paper_viz/metrics", 10)
        self.create_timer(0.05, self._on_timer)  # 20 Hz
        self.get_logger().info(
            f"[handoff_viz] Ready ({self.scene_label} | {self.method_label} | "
            f"CBF={self.cbf_shape} a={self.ell_a} c={self.ell_c} d={self.delay_s}s)"
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_a_state(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 7:
            return
        t = float(msg.data[0])
        p = (float(msg.data[1]), float(msg.data[2]), float(msg.data[3]))
        v = (float(msg.data[4]), float(msg.data[5]), float(msg.data[6]))
        self.a_pos = p
        self.a_vel = v
        if len(msg.data) >= 8:
            self.m_hat_kg = float(msg.data[7])
        self.a_hist.append((t, p, v))
        self.trail_a.append(_pt(*ned_to_enu(p)))

    def _on_a_intent(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 8:
            self.drop_intent_ned = (float(msg.data[6]), float(msg.data[7]))
        if len(msg.data) >= 9:
            self.m_hat_kg = float(msg.data[8])

    def _on_release_cmd(self, msg: Float64MultiArray) -> None:
        if not msg.data:
            return
        if msg.data[0] > 0.5:
            self.phase = "COMMIT"
            self.phase_code = 2.0
        elif msg.data[0] < -0.5:
            self.phase = "ABORT"
            self.phase_code = -1.0

    def _on_b_pos(self, msg: VehicleLocalPosition) -> None:
        p = (
            float(msg.x) + float(self.b_offset[0]),
            float(msg.y) + float(self.b_offset[1]),
            float(msg.z) + float(self.b_offset[2]),
        )
        self.b_pos = p
        alt = -p[2]
        if alt > 0.35 and self.phase in ("COMMIT", "RELEASED", "CATCH"):
            self.z_b_min = min(self.z_b_min, alt)
        self.trail_b.append(_pt(*ned_to_enu(p)))

    def _on_payload(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 7:
            return
        self.p_pos = (float(msg.data[1]), float(msg.data[2]), float(msg.data[3]))
        self.p_vel = (float(msg.data[4]), float(msg.data[5]), float(msg.data[6]))
        self.trail_p.append(_pt(*ned_to_enu(self.p_pos)))

    def _on_released(self, msg: Bool) -> None:
        if msg.data:
            self.phase = "RELEASED"
            self.phase_code = 3.0

    def _on_caught(self, msg: Bool) -> None:
        if msg.data:
            self.phase = "CATCH"
            self.phase_code = 4.0

    def _on_abort(self, msg: Bool) -> None:
        if msg.data:
            self.phase = "ABORT"
            self.phase_code = -1.0

    def _delayed_a(self) -> Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float], float]]:
        if not self.a_hist:
            return None
        t_latest = self.a_hist[-1][0]
        t_target = t_latest - self.delay_s
        chosen = self.a_hist[0]
        for entry in reversed(self.a_hist):
            chosen = entry
            if entry[0] <= t_target:
                break
        tau = max(0.0, t_latest - chosen[0])
        return chosen[1], chosen[2], tau

    def _compute_h_cbf(self) -> Optional[float]:
        if self.a_pos is None or self.b_pos is None:
            return None
        dx = self.b_pos[0] - self.a_pos[0]
        dy = self.b_pos[1] - self.a_pos[1]
        dz = self.b_pos[2] - self.a_pos[2]
        if self.cbf_shape == "sphere":
            r = self.ell_c
            return (dx * dx + dy * dy + dz * dz) / (r * r) - 1.0
        return (dx * dx + dy * dy) / (self.ell_a * self.ell_a) + (dz * dz) / (self.ell_c * self.ell_c) - 1.0

    def _base_marker(self, ns: str, mid: int, mtype: int) -> Marker:
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def _on_timer(self) -> None:
        ma = MarkerArray()
        h_val = self._compute_h_cbf()
        if h_val is not None and self.a_pos is not None and (-self.a_pos[2]) > 0.5:
            self.h_cbf_min = min(self.h_cbf_min, h_val)

        # 1. Arena bounds (8m x 6m x 4.2m) & z=0.80m safety plane frame
        arena = self._base_marker("arena", 1, Marker.LINE_LIST)
        arena.scale.x = 0.025
        arena.color = _rgba(0.25, 0.45, 0.70, 0.55)
        corners = [(-4.0, -3.0), (4.0, -3.0), (4.0, 3.0), (-4.0, 3.0)]
        for i in range(4):
            x0, y0 = corners[i]
            x1, y1 = corners[(i + 1) % 4]
            arena.points.extend([_pt(x0, y0, 0.0), _pt(x0, y0, 4.2)])
            arena.points.extend([_pt(x0, y0, 4.2), _pt(x1, y1, 4.2)])
        ma.markers.append(arena)

        safe_z = self._base_marker("arena_safe_z", 2, Marker.LINE_LIST)
        safe_z.scale.x = 0.03
        safe_z.color = _rgba(0.95, 0.20, 0.15, 0.85)
        for i in range(4):
            x0, y0 = corners[i]
            x1, y1 = corners[(i + 1) % 4]
            safe_z.points.extend([_pt(x0, y0, 0.80), _pt(x1, y1, 0.80)])
        ma.markers.append(safe_z)

        # 2. Anisotropic Ellipsoid (or Spherical) CBF envelope around A
        if self.a_pos is not None:
            ax, ay, az = ned_to_enu(self.a_pos)
            cbf = self._base_marker("cbf_envelope", 10, Marker.SPHERE)
            cbf.pose.position = _pt(ax, ay, az)
            if self.cbf_shape == "sphere":
                cbf.scale.x = cbf.scale.y = cbf.scale.z = 2.0 * self.ell_c
            else:
                cbf.scale.x = 2.0 * self.ell_a
                cbf.scale.y = 2.0 * self.ell_a
                cbf.scale.z = 2.0 * self.ell_c
            if h_val is None or h_val > 0.30:
                cbf.color = _rgba(0.15, 0.82, 0.38, 0.22)
            elif h_val > 0.0:
                cbf.color = _rgba(0.95, 0.78, 0.12, 0.30)
            else:
                cbf.color = _rgba(0.95, 0.15, 0.15, 0.45)
            ma.markers.append(cbf)

            # Delayed ghost A & velocity-forward-predicted A
            delayed = self._delayed_a()
            if delayed is not None:
                p_del, v_del, tau = delayed
                gx, gy, gz = ned_to_enu(p_del)
                ghost = self._base_marker("a_delayed_ghost", 11, Marker.SPHERE)
                ghost.pose.position = _pt(gx, gy, gz)
                ghost.scale.x = ghost.scale.y = ghost.scale.z = 0.22
                ghost.color = _rgba(0.55, 0.55, 0.60, 0.55)
                ma.markers.append(ghost)

                p_pred = (
                    p_del[0] + v_del[0] * tau,
                    p_del[1] + v_del[1] * tau,
                    p_del[2] + v_del[2] * tau,
                )
                px, py, pz = ned_to_enu(p_pred)
                pred = self._base_marker("a_vel_predicted", 12, Marker.SPHERE)
                pred.pose.position = _pt(px, py, pz)
                pred.scale.x = pred.scale.y = pred.scale.z = 0.18
                pred.color = _rgba(0.05, 0.88, 0.95, 0.85)
                ma.markers.append(pred)

        # 3. B Soft-Net mouth ring + Rice 95% certified capture disk + Ballistic arc
        horiz_err = -1.0
        z_b_alt = 0.0
        if self.b_pos is not None:
            bx, by, bz = ned_to_enu(self.b_pos)
            z_b_alt = bz
            net_z = bz + 0.34
            net_ring = self._base_marker("b_soft_net", 20, Marker.CYLINDER)
            net_ring.pose.position = _pt(bx, by, net_z)
            net_ring.scale.x = 2.0 * self.basket_r
            net_ring.scale.y = 2.0 * self.basket_r
            net_ring.scale.z = 0.02
            net_ring.color = _rgba(0.10, 0.85, 0.45, 0.45)
            ma.markers.append(net_ring)

            if self.drop_intent_ned is not None:
                dx_enu, dy_enu, _ = ned_to_enu((self.drop_intent_ned[0], self.drop_intent_ned[1], 0.0))
                rice = self._base_marker("rice_cert_disk", 21, Marker.CYLINDER)
                rice.pose.position = _pt(dx_enu, dy_enu, net_z + 0.01)
                rice.scale.x = 2.0 * self.rice_r
                rice.scale.y = 2.0 * self.rice_r
                rice.scale.z = 0.012
                rice.color = _rgba(0.98, 0.80, 0.10, 0.55)
                ma.markers.append(rice)
                horiz_err = math.hypot(dx_enu - bx, dy_enu - by)

            # Pure ballistic parabola from payload (or A) down to B net plane
            src_p = self.p_pos if self.p_pos is not None else self.a_pos
            src_v = self.p_vel if self.p_pos is not None else self.a_vel
            if src_p is not None:
                sx, sy, sz = ned_to_enu(src_p)
                svx, svy, svz = ned_to_enu(src_v)
                dz_drop = max(0.05, sz - net_z)
                disc = svz * svz + 2.0 * 9.81 * dz_drop
                t_fall = max(0.05, (svz + math.sqrt(max(0.0, disc))) / 9.81)
                arc = self._base_marker("ballistic_arc", 22, Marker.LINE_STRIP)
                arc.scale.x = 0.025
                arc.color = _rgba(1.0, 0.45, 0.05, 0.90)
                for k in range(21):
                    tk = t_fall * k / 20.0
                    arc.points.append(_pt(sx + svx * tk, sy + svy * tk, sz + svz * tk - 0.5 * 9.81 * tk * tk))
                ma.markers.append(arc)

        # 4. 3D Trails for A, B, Payload
        for mid, ns, trail, col in (
            (30, "trail_a", self.trail_a, _rgba(0.15, 0.45, 0.95, 0.85)),
            (31, "trail_b", self.trail_b, _rgba(0.10, 0.82, 0.40, 0.85)),
            (32, "trail_p", self.trail_p, _rgba(0.98, 0.42, 0.08, 0.95)),
        ):
            if len(trail) >= 2:
                tm = self._base_marker(ns, mid, Marker.LINE_STRIP)
                tm.scale.x = 0.02
                tm.color = col
                tm.points = list(trail)
                ma.markers.append(tm)

        # 5. Floating 3D Text HUD
        hud = self._base_marker("paper_hud", 40, Marker.TEXT_VIEW_FACING)
        hud.pose.position = _pt(0.0, 0.0, 4.55)
        hud.scale.z = 0.24
        hud.color = _rgba(0.10, 0.12, 0.16, 1.0)
        h_str = f"{h_val:+.3f}" if h_val is not None else "N/A"
        hmin_str = f"{self.h_cbf_min:+.3f}" if self.h_cbf_min < 50.0 else "N/A"
        zmin_str = f"{self.z_b_min:.2f}m" if self.z_b_min < 50.0 else "N/A"
        hud.text = (
            f"{self.scene_label} | {self.method_label}\n"
            f"Phase: {self.phase} | d={self.delay_s:.2f}s | "
            f"m_hat={self.m_hat_kg*1000.0:.0f}g (true {self.true_mass_g:.0f}g)\n"
            f"h_CBF={h_str} (min {hmin_str}) | z_B={z_b_alt:.2f}m (min {zmin_str})"
        )
        ma.markers.append(hud)
        self.pub_markers.publish(ma)

        # 6. Metrics topic for PlotJuggler
        met = Float64MultiArray()
        met.data = [
            float(h_val if h_val is not None else 0.0),
            float(self.m_hat_kg * 1000.0),
            float(z_b_alt),
            float(horiz_err),
            float(self.phase_code),
        ]
        self.pub_metrics.publish(met)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HandoffVizNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
