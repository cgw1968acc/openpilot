"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.sunnypilot.selfdrive.controls.lib.nnlc.nnlc import NeuralNetworkLateralControl
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext_override import LatControlTorqueExtOverride
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.corrections import LateralPathCorrections
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.curve_bias import apply_curve_outward_bias
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.big_model_centering import InsidePullOut, LeadFollowGuard, OutsideRelief, StraightCentre, inside_lean, \
  outward_keep, tightness_bias
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.model_switch import SmallModelWeight
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.gains import KP_INTERP_TN, get_highway_friction_scale, \
  get_low_speed_ff_gain
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.nnlc_blend import get_nnlc_weight


# tncrb, owner 2026-12-17 ("because of the big model these lateral settings must be switched off first"): the whole
# lateral_path correction chain (lane centering, low-speed lane centering, lane trim, curve outward bias, turn-exit
# limit, low-speed straight hold, straight mode, desired-curvature jerk cap) is OFF; the controller gets the model's
# desired curvature unchanged, as upstream. They were tuned on tncr1 for the earlier model. Route 00000055
# 2026-12-17 21:25:16-18 (big model, left curve at 52 km/h, lane lines at probability 0.1-0.5 in a 4.3 m wide lane):
# the low-speed lane centering +0.36, the outward bias +0.09 and the trim +0.05 m/s^2 pushed towards the outside for
# 2.3 s exactly while the model turned in - its request of -1.31 m/s^2 reached the controller as -0.81 (37 % less),
# the car ran over the right line and the driver corrected. (Replaying the chain on the rlog reproduces the logged
# controller setpoint to 0.008 m/s^2 rms.) To be re-enabled one by one only after tuning against the big model.
# -> 2026-12-18: on for the small model only (lateral_path/model_switch.py); the big model keeps the curve bias alone.
# The curve outward bias alone is back on (owner 2026-12-17, one hour later: "the big model ran very close to the
# inside line in curves twice"). Route 0000005c 22:04:19-22, chain off, left curve at 60 km/h: the car followed the
# model's request (actual lateral accel 0.1-0.2 above the setpoint) and the camera-to-inside-line distance went
# 1.39 -> 1.02 -> 0.50 -> 0.25 m, driver corrected; in curves it sat 0.37 m inside of the lane centre against 0.09 m
# with the chain on (route 00000055; few samples). The bias only scales the commanded curvature down by a speed
# schedule (lateral_path/curve_bias.py: 0 at 30 km/h, 5 % at 40, 6 % at 50, 8.5 % at 60, 9 % at 70, 15.5 % from 90)
# and does not read the lane lines, so it cannot do what the lane centering did at 21:25 (there it was 0.08-0.11 of
# the 0.5 m/s^2 taken away). tncr1's values unchanged; to be tuned for the big model from the next drives.
# -> 2026-12-18: the bias is what the big model gets; the owner's goal for it is "stay centred in curves", the size of
# the bias is to be tuned to that from the measured offset in curves.

# The low-speed feed-forward gain (x1.12 at 30-60 km/h, lateral_path/gains.py) is off. It was added on tncr1
# (2026-10-25) because WITH the lane-line corrections the car ran wide in mountain curves. Here those corrections are
# off and it does the opposite: routes 00000055-66 (2026-12-17), steady curve, no driver torque, actual / setpoint
# lateral accel: 1.065 at 40-50 km/h and 1.064 at 50-60 against 1.03 at 60-90 where the gain is 1. In the 23:28 left
# curve (route 00000066, 49 -> 41 km/h) the outward bias took 7 % off the model's request and the car put 8-10 % back
# on: 0.25-0.40 m from the inside line for 15 s. Owner: "why can it not be centred" -> "do it".
# -> 2026-12-18: the gain belongs to the tncr1 corrections and now follows them: small model only (ff_gain_sp).

class LatControlTorqueExt(NeuralNetworkLateralControl, LatControlTorqueExtOverride):
  def __init__(self, lac_torque, CP, CP_SP, CI):
    NeuralNetworkLateralControl.__init__(self, lac_torque, CP, CP_SP, CI)
    LatControlTorqueExtOverride.__init__(self, CP)

    # tnpb2 additions apply to the stock torque controller (latcontrol_torque.LatControlTorque) only, as before the
    # plug-in refactor; sunnypilot's LatControlTorqueV0 (used when EnforceTorqueControl is off) creates this extension too
    from openpilot.selfdrive.controls.lib.latcontrol_torque import INTERP_SPEEDS, LatControlTorque
    self.tn_stock_controller = isinstance(lac_torque, LatControlTorque)
    # tnpb2: Altis low-speed KP schedule on the stock torque PID (same speed breakpoints as stock)
    if self.tn_stock_controller:
      lac_torque.pid._k_p = [INTERP_SPEEDS, KP_INTERP_TN]
    # tnpb2: corrections to the model's desired curvature (lateral_path/), applied via correct_desired_curvature()
    self.path_corrections = LateralPathCorrections(lac_torque.dt)
    self.small_model_weight = SmallModelWeight(lac_torque.dt)  # which tune: tncr1 (small model) or the big model's line
    self.inside_pull_out = InsidePullOut(lac_torque.dt)  # big model: keeps off the inside line in curves
    self.straight_centre = StraightCentre(lac_torque.dt)  # big model: a little towards the lane centre on straights
    self.lead_follow_guard = LeadFollowGuard(lac_torque.dt)  # big model: not out of the lane after a lead that leaves it
    self.outside_relief = OutsideRelief(lac_torque.dt)  # big model: gives the outward bias back when the car is outside
    self.nnlc_low_speed_handover = self.tn_stock_controller
    # tnpb2: highway friction feed-forward scale (lateral_path/gains.py), applied in update_override_torque_params()
    self.hwy_friction = self.tn_stock_controller
    self._fric_base: float | None = None
    self._fric_applied: float | None = None
    self._v_ego = 0.0

  def update_override_torque_params(self, torque_params) -> bool:
    """sunnypilot hook at the start of LatControlTorque.update(): the override first, then the tnpb2 highway friction
    scale on top of whatever friction is current (torqued / override). Stock = unchanged."""
    changed = LatControlTorqueExtOverride.update_override_torque_params(self, torque_params)
    if not self.hwy_friction:
      return changed
    if self._fric_applied is None or torque_params.friction != self._fric_applied:
      self._fric_base = torque_params.friction  # set by torqued or the override since our last scaling
    torque_params.friction = self._fric_base * get_highway_friction_scale(self._v_ego)
    self._fric_applied = torque_params.friction  # read back: the capnp field is float32
    return changed

  def ff_gain_sp(self, v_ego: float) -> float:
    """gain on the desired-lateral-accel feed-forward of the stock torque controller (lateral_path/gains.py): the
    tncr1 low-speed gain belongs to the tncr1 corrections, so it comes and goes with them (small model only)"""
    if not self.tn_stock_controller:
      return 1.0
    return 1.0 + self.small_model_weight.w * (get_low_speed_ff_gain(v_ego) - 1.0)

  def big_model_curvature_sp(self, desired_curvature: float, CS, active: bool, in_use: bool) -> float:
    """What the big model's request becomes: the speed-scheduled curve bias, the extra bias for a tight slow curve and
    the pull-out from the inside line, which only reduce the turn-in (the bias is given back when the car is measured on
    the outside), then on straights a small pull towards the lane
    centre (lateral_path/big_model_centering.py)."""
    if not active:
      self.inside_pull_out.update(desired_curvature, CS.vEgo, None, False)
      self.straight_centre.update(desired_curvature, CS.vEgo, None, False)
      self.lead_follow_guard.update(desired_curvature, desired_curvature, CS.vEgo, None, False)
      self.outside_relief.update(desired_curvature, desired_curvature, CS.vEgo, None, False)
      return desired_curvature
    curvature = apply_curve_outward_bias(desired_curvature, CS.vEgo) * (1.0 - tightness_bias(desired_curvature, CS.vEgo))
    curvature = desired_curvature + outward_keep(desired_curvature, CS.vEgo) * (curvature - desired_curvature)  # less of it as the model asks more
    lane_changing = self.model_v2 is not None and self.model_v2.meta.laneChangeState != 0
    allowed = in_use and not (CS.steeringPressed or CS.leftBlinker or CS.rightBlinker or lane_changing)
    curvature = self.outside_relief.update(curvature, desired_curvature, CS.vEgo, self.model_v2, allowed)
    curvature += inside_lean(desired_curvature, CS.vEgo) * desired_curvature  # a little to the inside at 55 on the dash only
    curvature = self.inside_pull_out.update(curvature, CS.vEgo, self.model_v2, allowed)
    curvature = self.straight_centre.update(curvature, CS.vEgo, self.model_v2, allowed)
    return self.lead_follow_guard.update(curvature, desired_curvature, CS.vEgo, self.model_v2, allowed)  # with no blinker, not after a lead that leaves the lane

  def correct_desired_curvature(self, desired_curvature: float, CS, active: bool) -> float:
    """Hook called by LatControlTorque.update() before it uses the desired curvature; stock = unchanged.
    Small model: the tncr1 corrections. Big model: the model's line with the curve bias only. In between (FADE_T
    after the model changed) the two are blended, see lateral_path/model_switch.py."""
    self._v_ego = CS.vEgo
    w = self.small_model_weight.update(self.model_v2, active)
    big_model_curvature = self.big_model_curvature_sp(desired_curvature, CS, active, w < 1.0)
    if w <= 0.0:
      self.path_corrections.update(desired_curvature, CS, False, self.model_v2)  # keeps the chain's states reset
      self.set_path_correction(desired_curvature, big_model_curvature, CS.vEgo)
      return big_model_curvature
    if w >= 1.0:
      return self.path_corrections.update(desired_curvature, CS, active, self.model_v2, self.set_path_correction)
    tncr1_curvature = self.path_corrections.update(desired_curvature, CS, active, self.model_v2)
    blended = big_model_curvature + w * (tncr1_curvature - big_model_curvature)
    self.set_path_correction(desired_curvature, blended, CS.vEgo)
    return blended

  def update(self, CS, VM, pid, params, ff, pid_log, setpoint, measurement, calibrated_pose, roll_compensation,
             desired_lateral_accel, actual_lateral_accel, lateral_accel_deadzone, gravity_adjusted_lateral_accel,
             desired_curvature, actual_curvature, steer_limited_by_safety, output_torque):
    # tnpb2: with NNLC on, the low-speed range stays with the torque controller (see lateral_path/nnlc_blend.py)
    nnlc_weight = get_nnlc_weight(CS.vEgo) if (self.nnlc_low_speed_handover and self._nnlc_enabled) else 1.0
    if nnlc_weight <= 0.0:
      return pid_log, output_torque
    torque_output = output_torque
    pid_log, output_torque = self._update(CS, VM, pid, params, ff, pid_log, setpoint, measurement, calibrated_pose,
                                          roll_compensation, desired_lateral_accel, actual_lateral_accel,
                                          lateral_accel_deadzone, gravity_adjusted_lateral_accel, desired_curvature,
                                          actual_curvature, steer_limited_by_safety, output_torque)
    if nnlc_weight < 1.0:
      output_torque = nnlc_weight * output_torque + (1.0 - nnlc_weight) * torque_output
    return pid_log, output_torque

  def _update(self, CS, VM, pid, params, ff, pid_log, setpoint, measurement, calibrated_pose, roll_compensation,
              desired_lateral_accel, actual_lateral_accel, lateral_accel_deadzone, gravity_adjusted_lateral_accel,
              desired_curvature, actual_curvature, steer_limited_by_safety, output_torque):
    self._ff = ff
    self._pid_log = pid_log
    self._setpoint = setpoint
    self._measurement = measurement
    self._roll_compensation = roll_compensation
    self._lateral_accel_deadzone = lateral_accel_deadzone
    self._desired_lateral_accel = desired_lateral_accel
    self._actual_lateral_accel = actual_lateral_accel
    self._desired_curvature = desired_curvature
    self._actual_curvature = actual_curvature
    self._gravity_adjusted_lateral_accel = gravity_adjusted_lateral_accel
    self._steer_limited_by_safety = steer_limited_by_safety
    self._output_torque = output_torque

    self.update_calculations(CS, VM, desired_lateral_accel)
    self.update_jerk_aware_torque_control(CS, roll_compensation, gravity_adjusted_lateral_accel)
    self.update_neural_network_feedforward(CS, params, calibrated_pose)

    return self._pid_log, self._output_torque
