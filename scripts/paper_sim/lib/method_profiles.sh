#!/usr/bin/env bash
# scripts/paper_sim/lib/method_profiles.sh — Paper §5.1 7-method ROS 2 launch argument builder.

paper_sim_method_args() {
  local method="$1"
  METHOD_LABEL="Full_Proposed"
  CBF_SHAPE="ellipsoid"
  METHOD_EXTRA_ARGS=""

  case "$method" in
    full|Full_Proposed)
      METHOD_LABEL="Full_Proposed"
      CBF_SHAPE="ellipsoid"
      METHOD_EXTRA_ARGS="coord_mode:=handshake use_intent:=true aero_debias_enable:=true sigma_model:=relative sigma_sensor:=0.025 gate_use_relative:=true sensor_use_ekf_sigma:=false use_abs_sigma:=false release_gate_mode:=certificate keepout_mode:=cbf online_mass_id:=true adaptive_gap_enable:=true weight_loss_ff_enable:=true escape_pitch_forward:=true admittance_soft_catch:=true blind_ballistic_intercept:=true track_payload:=false"
      ;;
    state_only|Abl_StateOnly)
      METHOD_LABEL="Abl_StateOnly"
      CBF_SHAPE="ellipsoid"
      METHOD_EXTRA_ARGS="coord_mode:=handshake use_intent:=false aero_debias_enable:=false sigma_model:=relative sigma_sensor:=0.025 gate_use_relative:=true sensor_use_ekf_sigma:=false use_abs_sigma:=false release_gate_mode:=certificate keepout_mode:=cbf online_mass_id:=true adaptive_gap_enable:=true weight_loss_ff_enable:=true escape_pitch_forward:=true admittance_soft_catch:=true blind_ballistic_intercept:=true track_payload:=false"
      ;;
    no_debias|Abl_NoAeroDebias)
      METHOD_LABEL="Abl_NoAeroDebias"
      CBF_SHAPE="ellipsoid"
      METHOD_EXTRA_ARGS="coord_mode:=handshake use_intent:=true aero_debias_enable:=false sigma_model:=relative sigma_sensor:=0.025 gate_use_relative:=true sensor_use_ekf_sigma:=false use_abs_sigma:=false release_gate_mode:=certificate keepout_mode:=cbf online_mass_id:=true adaptive_gap_enable:=true weight_loss_ff_enable:=true escape_pitch_forward:=true admittance_soft_catch:=true blind_ballistic_intercept:=true track_payload:=false"
      ;;
    abs_sigma|Abl_AbsSigma)
      METHOD_LABEL="Abl_AbsSigma"
      CBF_SHAPE="ellipsoid"
      METHOD_EXTRA_ARGS="coord_mode:=handshake use_intent:=true aero_debias_enable:=true sigma_model:=legacy sigma_sensor:=0.0 gate_use_relative:=false sensor_use_ekf_sigma:=true use_abs_sigma:=true release_gate_mode:=certificate keepout_mode:=cbf online_mass_id:=true adaptive_gap_enable:=true weight_loss_ff_enable:=true escape_pitch_forward:=true admittance_soft_catch:=true blind_ballistic_intercept:=true track_payload:=false"
      ;;
    pure_mpc|Ext1_PureBallisticMPC)
      METHOD_LABEL="Ext1_PureBallisticMPC"
      CBF_SHAPE="ellipsoid"
      METHOD_EXTRA_ARGS="coord_mode:=direct use_intent:=false aero_debias_enable:=false sigma_model:=relative sigma_sensor:=0.025 gate_use_relative:=true sensor_use_ekf_sigma:=false release_gate_mode:=heuristic keepout_mode:=cbf online_mass_id:=false adaptive_gap_enable:=false weight_loss_ff_enable:=false admittance_soft_catch:=false blind_ballistic_intercept:=true track_payload:=false"
      ;;
    spherical_cbf|Ext2_UndelayedSphericalCBF)
      METHOD_LABEL="Ext2_UndelayedSphericalCBF"
      CBF_SHAPE="sphere"
      METHOD_EXTRA_ARGS="coord_mode:=handshake use_intent:=true aero_debias_enable:=true sigma_model:=relative sigma_sensor:=0.025 gate_use_relative:=true sensor_use_ekf_sigma:=false release_gate_mode:=certificate keepout_mode:=cbf keepout_delay_s:=0.0 ellipsoid_a:=1.10 ellipsoid_c:=1.10 online_mass_id:=true adaptive_gap_enable:=true weight_loss_ff_enable:=true admittance_soft_catch:=true blind_ballistic_intercept:=true track_payload:=false"
      ;;
    fixed_pid|Ext3_FixedPID)
      METHOD_LABEL="Ext3_FixedPID"
      CBF_SHAPE="sphere"
      METHOD_EXTRA_ARGS="coord_mode:=direct use_intent:=false aero_debias_enable:=false sigma_model:=relative sigma_sensor:=0.025 gate_use_relative:=true sensor_use_ekf_sigma:=false release_gate_mode:=heuristic keepout_mode:=heuristic online_mass_id:=false adaptive_gap_enable:=false weight_loss_ff_enable:=false escape_pitch_forward:=false admittance_soft_catch:=false a_dive:=0.0 auto_min_dive:=false blind_ballistic_intercept:=true track_payload:=false"
      ;;
    *)
      echo "[error] Unknown METHOD='$method'. Valid: full, state_only, no_debias, abs_sigma, pure_mpc, spherical_cbf, fixed_pid" >&2
      return 1
      ;;
  esac
}
