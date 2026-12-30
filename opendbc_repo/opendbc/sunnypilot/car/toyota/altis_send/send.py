# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The Altis Hybrid's send side: dppb's (894c98131, the version the owner drove and accepted on 2026-12-27), whole.

Owner 2026-12-28, after the first drive of tnpbb on the Altis (5872c2ac1a): "the stops are not at dppb's level ... below
10 km/h the brake is not held at one force, it feels like brake - release - brake"; "dppb's way was ideal, follow that
branch". On that drive the Altis ran the Cross's send side (stock PID + soft onset) with one piece of dppb's on top
(the low-speed delivery make-up): the real decel faded over the last two seconds (-0.64 -> -0.36, once -0.08 and a
jolt) where dppb held -0.55 .. -0.6 to the stand, and what was sent on top of the request ended at 4.5 km/h (dppb:
down to 2 km/h). The pieces only work together, so the Altis now gets all of them:

  the long PID            tncr1's TSS2 table (ki by speed) and the 0.45 s decel filter
  before the rate limit   the engage onset, the close stop right after engaging, the soft brake onset
  around the PID          the pitch dead band, the hand-over feed-forward / overshoot limiter (integrator held meanwhile)
  after the PID           the delivery trim, the brake's release hysteresis, the end-force cap below 2 km/h

update_sp() is dppb's carcontroller block line for line (opendbc/car/toyota/carcontroller.py of 894c98131, between
"pcm_accel_cmd = actuators.accel" and the PERMIT_BRAKING decision), with its own PID, filter and previous command;
the modules beside this file are dppb's tncr1_send files unchanged. The Cross does not come through here.
"""
import math

import numpy as np

from opendbc.car import rate_limit, structs, ACCELERATION_DUE_TO_GRAVITY, DT_CTRL
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.common.pid import PIDController
from opendbc.sunnypilot.car.toyota.altis_send.brake_onset import BrakeOnsetShaper, BrakeCommandCorrections, EngageOnsetShaper
from opendbc.sunnypilot.car.toyota.altis_send.delivery_trim import DeliveryTrim
from opendbc.sunnypilot.car.toyota.altis_send.end_force import end_force_cap
from opendbc.sunnypilot.car.toyota.altis_send.engage_close_stop import EngageCloseStop
from opendbc.sunnypilot.car.toyota.altis_send.pitch_compensation import apply_pitch_deadband

LongCtrlState = structs.CarControl.Actuators.LongControlState

DT = DT_CTRL * 3
# the stock carcontroller's own numbers (opendbc/car/toyota/carcontroller.py; test_altis_send.py holds them equal)
ACCEL_WINDUP_LIMIT = 4.0 * DT     # m/s^2 / frame
ACCEL_WINDDOWN_LIMIT = -4.0 * DT  # m/s^2 / frame
ACCEL_PID_UNWIND = 0.03 * DT      # m/s^2 / frame
MAX_PITCH_COMPENSATION = 1.5      # m/s^2
# tncr1's TSS2_LONG_TUNING (dppb get_long_tune; stock: [2, 5] / [0.5, 0.25])
KI_BP = [0.,   0.3,   5.0,   12.,  27.,  36.]
KI_V = [0.50, 0.52, 0.25,  0.23, 0.10, 0.09]
AEGO_TAU = 0.45                   # s (stock 0.25)


def altis_long_tune(params) -> PIDController:
  return PIDController(0.0, (KI_BP, KI_V), k_f=1.0, pos_limit=params.ACCEL_MAX, neg_limit=params.ACCEL_MIN, rate=1 / DT)


class AltisSend:
  def __init__(self, params):
    self.params = params
    self.long_pid = altis_long_tune(params)
    self.aego = FirstOrderFilter(0.0, AEGO_TAU, DT)
    self.prev_accel = 0.0
    self.delivery_trim = DeliveryTrim()
    self.brake_onset = BrakeOnsetShaper(DT, -ACCEL_WINDDOWN_LIMIT / DT)
    self.engage_onset = EngageOnsetShaper(DT, ACCEL_WINDUP_LIMIT / DT)
    self.brake_corrections = BrakeCommandCorrections(DT)
    self.engage_close = EngageCloseStop()

  def update_sp(self, CC, lead_one, CS, stopping: bool, fcw_alert: bool, lead_distance_bars: int, max_brake: bool,
                pitch: float, pitch_hp: float, last_sent: float) -> tuple[float, float]:
    """every third frame, in place of the stock block: (the command for the PCM before its clip, the net request)"""
    actuators = CC.actuators
    pcm_accel_cmd = actuators.accel
    self.engage_onset.cruise_state(CS.out.cruiseState.enabled)
    if CC.longActive:
      self.prev_accel = self.engage_onset.start_accel(self.prev_accel, CS.out.aEgo, CS.out.vEgo)
      self.engage_close.update(lead_one, CS.out.vEgo, CS.out.standstill, pcm_accel_cmd, self.engage_onset.t_since_engage)
      pcm_accel_cmd = self.engage_close.cap(pcm_accel_cmd, lead_one, CS.out.vEgo)
      # a hard request bypasses the soft brake onset, except in the first 0.6 s after engaging (FCW always does)
      urgent = self.brake_onset.is_urgent(pcm_accel_cmd, False) and not self.engage_onset.in_engage_window
      winddown_step = self.brake_onset.down_step(pcm_accel_cmd, self.prev_accel, bypass=fcw_alert, v_ego=CS.out.vEgo,
                                                 urgent=urgent, t_engaged=self.engage_onset.t_since_engage,
                                                 a_ego=CS.out.aEgo, brake_force=CS.brake_force,
                                                 engage_j_down=self.engage_close.j_down if self.engage_close.active else None,
                                                 lead=lead_one)
      windup_step = self.engage_onset.up_step(True)
      pcm_accel_cmd = rate_limit(pcm_accel_cmd, self.prev_accel, winddown_step, windup_step) if not max_brake else max(actuators.accel, self.params.ACCEL_MIN)
    else:
      self.brake_onset.reset()
      self.engage_onset.reset()
      self.engage_close.reset()
    self.prev_accel = pcm_accel_cmd

    accel_due_to_pitch = math.sin(min(pitch, 0.0)) * ACCELERATION_DUE_TO_GRAVITY
    net_acceleration_request = pcm_accel_cmd + accel_due_to_pitch

    # GVC does not overshoot ego acceleration when starting from stop, but still has a similar delay
    a_ego_blended = float(np.interp(CS.out.vEgo, [1.0, 2.0], [CS.gvc, CS.out.aEgo]))

    prev_aego = self.aego.x
    self.aego.update(a_ego_blended)
    j_ego = (self.aego.x - prev_aego) / DT

    future_t = float(np.interp(CS.out.vEgo, [2., 5.], [0.25, 0.5]))
    a_ego_future = a_ego_blended + j_ego * future_t

    if CC.longActive:
      # constantly slowly unwind integral to recover from large temporary errors
      self.long_pid.i -= ACCEL_PID_UNWIND * float(np.sign(self.long_pid.i))

      error_future = pcm_accel_cmd - a_ego_future

      if not stopping:
        pitch_compensation = float(np.clip(math.sin(pitch_hp) * ACCELERATION_DUE_TO_GRAVITY,
                                           -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
        pcm_accel_cmd += apply_pitch_deadband(pitch_compensation)

      freeze_i = self.brake_corrections.condition_pid(self.long_pid, self.prev_accel, CS.out.vEgo)
      freeze_i = freeze_i or self.engage_close.active
      pcm_accel_cmd = self.long_pid.update(error_future,
                                           speed=CS.out.vEgo,
                                           feedforward=pcm_accel_cmd,
                                           freeze_integrator=actuators.longControlState != LongCtrlState.pid or freeze_i or max_brake)
      pcm_accel_cmd = self.brake_corrections.apply(pcm_accel_cmd, self.prev_accel, a_ego_future, CS.out.vEgo, stopping,
                                                   fcw_alert, a_ego=a_ego_blended,
                                                   relaxed=lead_distance_bars == 3,
                                                   handover=not self.engage_close.active)
      pcm_accel_cmd = self.delivery_trim.apply(pcm_accel_cmd, CS.out.vEgo, CS.out.standstill, CC.longActive)
      pcm_accel_cmd = self.brake_corrections.handover.release_ff(pcm_accel_cmd, CS.out.vEgo, (not stopping or not CS.out.standstill) and not fcw_alert and not max_brake)
      pcm_accel_cmd = max(actuators.accel, self.params.ACCEL_MIN) if max_brake else pcm_accel_cmd  # urgent brake as it is
      pcm_accel_cmd = end_force_cap(pcm_accel_cmd, actuators.accel - self.brake_corrections.handover.end_rel, CS.out.vEgo, CS.out.standstill, last_sent, DT)
    else:
      self.long_pid.reset()
      self.brake_corrections.reset()
      self.delivery_trim.reset()
    return pcm_accel_cmd, net_acceleration_request
