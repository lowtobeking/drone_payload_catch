#!/usr/bin/env python3
"""Generate paper-aligned Gazebo SDF models under models/paper_models/.

Models generated (matching manuscript_cn.md §3.3):
  1. x500_soft_net:
     - Standard x500 + lightweight top conical slack soft-net receiver
     - Mouth radius r_basket = 0.25 m, conical drop = 0.14 m, prop clearance >= 0.05 m
     - Zero restitution + high friction + soft ODE contact damping (kp/kd) for energy
       dissipation and passive self-centering of eccentric impacts.
  2. payload_cyl_{100,200,300,500}g (attached & free variants):
     - Visually identical short thick cylinder: diameter 0.06 m (r=0.03 m), height 0.07 m
     - Distinct mass/inertia only (100/200/300/500 g) for blind variable-mass handoff.
"""
from __future__ import annotations

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
OUT_DIR = ROOT / "models" / "paper_models"


def _write_model_config(model_dir: Path, name: str, description: str) -> None:
    cfg = f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>paper_sim</name></author>
  <description>{description}</description>
</model>
"""
    (model_dir / "model.config").write_text(cfg, encoding="utf-8")


def gen_x500_soft_net() -> Path:
    model_dir = OUT_DIR / "x500_soft_net"
    model_dir.mkdir(parents=True, exist_ok=True)

    # Paper §3.3 geometry: r_basket=0.25m, apex radius=0.06m, drop=0.14m, mount z=0.34m
    # 8-segment conical collision keeps ODE solver fast while preserving 0.25m soft-net funnel
    n_seg = 8
    r_top = 0.25
    r_bot = 0.06
    depth = 0.14
    r_mid = 0.5 * (r_top + r_bot)
    slant = math.hypot(r_top - r_bot, depth)
    tilt = math.atan2(depth, r_top - r_bot)  # ~0.635 rad
    seg_w = 2.0 * r_top * math.sin(math.pi / n_seg) * 1.08

    col_lines = [
        '      <collision name="net_bottom">'
        '<pose>0 0 -0.072 0 0 0</pose>'
        '<geometry><cylinder><radius>0.068</radius><length>0.016</length></cylinder></geometry>'
        '<surface>'
        '<friction><ode><mu>1.4</mu><mu2>1.4</mu2></ode></friction>'
        '<bounce><restitution_coefficient>0.0</restitution_coefficient><threshold>100.0</threshold></bounce>'
        '<contact><ode><kp>900.0</kp><kd>75.0</kd><max_vel>0.05</max_vel></ode></contact>'
        '</surface></collision>'
    ]
    vis_lines = [
        '      <visual name="net_bottom_vis">'
        '<pose>0 0 -0.072 0 0 0</pose>'
        '<geometry><cylinder><radius>0.068</radius><length>0.012</length></cylinder></geometry>'
        '<material><ambient>0.12 0.52 0.78 0.72</ambient><diffuse>0.12 0.52 0.78 0.72</diffuse></material>'
        '</visual>'
    ]

    for i in range(n_seg):
        yaw = 2.0 * math.pi * i / n_seg
        cx = r_mid * math.cos(yaw)
        cy = r_mid * math.sin(yaw)
        # Rim segment + conical net wall
        col_lines.append(
            f'      <collision name="net_wall_{i}">'
            f'<pose>{cx:.4f} {cy:.4f} 0.0000 0.0000 {-tilt:.4f} {yaw:.4f}</pose>'
            f'<geometry><box><size>{slant:.4f} {seg_w:.4f} 0.008</size></box></geometry>'
            '<surface>'
            '<friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction>'
            '<bounce><restitution_coefficient>0.0</restitution_coefficient><threshold>100.0</threshold></bounce>'
            '<contact><ode><kp>800.0</kp><kd>65.0</kd><max_vel>0.05</max_vel></ode></contact>'
            '</surface></collision>'
        )
        vis_lines.append(
            f'      <visual name="net_wall_vis_{i}">'
            f'<pose>{cx:.4f} {cy:.4f} 0.0000 0.0000 {-tilt:.4f} {yaw:.4f}</pose>'
            f'<geometry><box><size>{slant:.4f} {seg_w * 0.92:.4f} 0.005</size></box></geometry>'
            '<material><ambient>0.18 0.70 0.85 0.45</ambient><diffuse>0.18 0.70 0.85 0.45</diffuse></material>'
            '</visual>'
        )
        # Top EVA-padded rim ring segment for crisp visual contrast
        rx = r_top * math.cos(yaw)
        ry = r_top * math.sin(yaw)
        vis_lines.append(
            f'      <visual name="net_rim_{i}">'
            f'<pose>{rx:.4f} {ry:.4f} {depth * 0.5:.4f} 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>0.016 {seg_w:.4f} 0.016</size></box></geometry>'
            '<material><ambient>0.10 0.85 0.45 0.95</ambient><diffuse>0.10 0.85 0.45 0.95</diffuse></material>'
            '</visual>'
        )

    # 4 lightweight carbon-tube struts connecting top ring to base_link
    for i in range(4):
        yaw = math.pi / 4.0 + i * (math.pi / 2.0)
        sx = 0.14 * math.cos(yaw)
        sy = 0.14 * math.sin(yaw)
        vis_lines.append(
            f'      <visual name="strut_{i}">'
            f'<pose>{sx:.4f} {sy:.4f} -0.15 0.0 0.35 {yaw:.4f}</pose>'
            '<geometry><cylinder><radius>0.005</radius><length>0.32</length></cylinder></geometry>'
            '<material><ambient>0.18 0.18 0.20 1</ambient><diffuse>0.18 0.18 0.20 1</diffuse></material>'
            '</visual>'
        )

    sdf = f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- Auto-generated by scripts/paper_sim/tools/gen_paper_models.py -->
<!-- Paper §3.3: x500 + top conical slack soft-net (r_basket=0.25m, drop=0.14m, zero-bounce damping) -->
<sdf version="1.9">
  <model name="x500_soft_net">
    <include merge="true"><uri>model://x500</uri></include>
    <link name="funnel_link">
      <pose>0 0 0.34 0 0 0</pose>
      <inertial>
        <mass>0.12</mass>
        <inertia>
          <ixx>1.8e-3</ixx><iyy>1.8e-3</iyy><izz>3.0e-3</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
{chr(10).join(col_lines)}
{chr(10).join(vis_lines)}
    </link>
    <joint name="funnel_joint" type="fixed">
      <parent>base_link</parent>
      <child>funnel_link</child>
    </joint>
  </model>
</sdf>
"""
    (model_dir / "model.sdf").write_text(sdf, encoding="utf-8")
    _write_model_config(
        model_dir,
        "x500_soft_net",
        "Paper §3.3 x500 catcher with r=0.25m conical slack soft net",
    )
    return model_dir / "model.sdf"


def gen_payload_cyl(mass_g: int, attached: bool = True) -> Path:
    suffix = "attached" if attached else "free"
    name = f"payload_cyl_{mass_g}g_{suffix}"
    model_dir = OUT_DIR / name
    model_dir.mkdir(parents=True, exist_ok=True)

    m = mass_g / 1000.0
    r = 0.030  # D_p = 6 cm
    h = 0.070  # H_p = 7 cm
    ixx = m * (3.0 * r * r + h * h) / 12.0
    izz = 0.5 * m * r * r

    detach_block = ""
    if attached:
        detach_block = """
    <plugin filename="gz-sim-detachable-joint-system"
            name="gz::sim::systems::DetachableJoint">
      <parent_link>link</parent_link>
      <child_model>x500_0</child_model>
      <child_link>base_link</child_link>
      <attach_topic>/payload/attach</attach_topic>
      <detach_topic>/payload/detach</detach_topic>
      <output_topic>/payload/detach_state</output_topic>
    </plugin>"""

    sdf = f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- Auto-generated by scripts/paper_sim/tools/gen_paper_models.py -->
<!-- Paper §3.3: Visually identical short cylinder (D=6cm, H=7cm), m={mass_g}g -->
<sdf version="1.9">
  <model name="payload">
    <link name="link">
      <enable_wind>true</enable_wind>
      <inertial>
        <mass>{m:.4f}</mass>
        <inertia>
          <ixx>{ixx:.6e}</ixx><iyy>{ixx:.6e}</iyy><izz>{izz:.6e}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        <surface>
          <friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>
          <bounce><restitution_coefficient>0.02</restitution_coefficient><threshold>100.0</threshold></bounce>
          <contact><ode><kp>1200.0</kp><kd>60.0</kd></ode></contact>
        </surface>
      </collision>
      <visual name="visual">
        <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        <material>
          <ambient>0.96 0.42 0.08 1</ambient>
          <diffuse>0.96 0.42 0.08 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
        </material>
      </visual>
    </link>

    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_topic>/payload/odom</odom_topic>
      <dimensions>3</dimensions>
    </plugin>{detach_block}
  </model>
</sdf>
"""
    (model_dir / "model.sdf").write_text(sdf, encoding="utf-8")
    _write_model_config(
        model_dir,
        name,
        f"Paper §3.3 short cylindrical payload ({mass_g}g, {suffix})",
    )
    return model_dir / "model.sdf"


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    generated = [gen_x500_soft_net()]
    for mass_g in (100, 200, 300, 500):
        generated.append(gen_payload_cyl(mass_g, attached=True))
        generated.append(gen_payload_cyl(mass_g, attached=False))
    print(f"[gen_paper_models] Generated {len(generated)} SDF models under {OUT_DIR}")


if __name__ == "__main__":
    main()
