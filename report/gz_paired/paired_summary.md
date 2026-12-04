# PX4-1.16 + Gazebo 同工况配对物理闭环对照结果

> 统一物理工况：`MODE=paper`（`A_ALT=3.25 m`, `B_ALT=1.80 m`, `d=0.20 s`, 盲接 + 温和下潜 + 6 平面围栏）

| Method | Outcome | Released | XY Err (cm) | Rel. v (m/s) | min ‖r‖ (m) | min h_est | z_B_min (m) | Failsafe |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Full Proposed (C1-C5) | Captured | Yes | 11.2 | --- | 1.587 | +1.081 | 1.440 | No |
| Abl: State-Only (No Intent) | Captured | Yes | 8.2 | --- | 1.548 | +0.980 | 1.260 | No |
| Abl: No Aero Debias | Safe Abort | No | --- | --- | 5.026 | +19.877 | --- | Yes |
| Ext2: Undelayed Sph. CBF | Missed | Yes | --- | --- | 1.470 | +0.786 | 1.780 | No |
| Abl: Abs-Sigma (T=0) | Refused (T=0) | No | --- | --- | 1.357 | +0.522 | 1.670 | No |
