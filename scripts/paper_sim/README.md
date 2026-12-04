# Paper Gazebo GUI Simulation Suite (`scripts/paper_sim`)

Organized launcher suite for reproducing the experiments in `docs/paper_draft/manuscript_cn.md` with Gazebo GUI (`handoff_arena.sdf`) + RViz2 theory overlay (`handoff_viz_node`).

## Directory Structure
- `run_paper_gui.sh` — Single unified CLI entry point (`gui` or `headless`)
- `presets/` — Paper scenarios `scene1_nominal.env` .. `scene4_abort_failsafe.env`
- `lib/` — Modular helpers (`common.sh`, `gz_sitl.sh`, `method_profiles.sh`)
- `tools/gen_paper_models.py` — Deterministic SDF generator for `x500_soft_net` and visually identical `100/200/300/500g` cylinders

## Quick Commands (in Ubuntu-22.04 WSLg terminal)
```bash
# Scene 1: Full proposed framework (300g, d=0.20s, Gazebo GUI + RViz2)
SCENE=1 METHOD=full bash scripts/paper_sim/run_paper_gui.sh gui

# Scene 2: Ablation / Baseline comparison (state_only | no_debias | abs_sigma | pure_mpc | spherical_cbf | fixed_pid)
SCENE=2 METHOD=spherical_cbf bash scripts/paper_sim/run_paper_gui.sh gui

# Scene 3: Blind variable mass (100/200/300/500g) + 15% packet loss
SCENE=3 MASS_G=500 LOSS=0.15 bash scripts/paper_sim/run_paper_gui.sh gui

# Scene 4: Fault-injection ABORT & timeout failsafe demo
SCENE=4 bash scripts/paper_sim/run_paper_gui.sh gui
```
