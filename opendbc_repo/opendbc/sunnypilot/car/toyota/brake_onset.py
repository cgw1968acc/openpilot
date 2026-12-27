"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import numpy as np

# tncrb (owner 2026-12-17: "the soft first brake of every speed range has to come over too"): this file is the brake
# onset part of tncr1's brake_onset.py, constants and logic unchanged. Ported and in use on this branch: the speed
# schedule (ONSET_*), the gas release, the urgent / FCW bypass and the lead-urgent template. In the file but not fed on
# this branch: the engage schedule (no t_engaged is passed) and the friction entry (no a_ego / brake force is passed).
# Not ported: EngageOnsetShaper, BrakeCommandCorrections, and the planner's light-onset margin (tncr1 long_mpc_ext),
# which gave the soft onset its extra distance - here the MPC only sees the later brake through the car's own speed.
ONSET_T_BP = [0.0, 0.15, 0.6]  # s
# Speed schedule of the brake onset. Below 10 km/h (creep follow: the lead moves a little, the car catches up and
# stops again) the Altis PCM bites hard on a modest request (route 000000ed 04:05:41: output -0.42 -> -1.25 m/s^2,
# 1400 N; five ACC re-stops on 10-03/04 all -0.9..-1.25), so at creep speeds the onset uses the same numbers as the
# engage schedule (driver 2026-10-04 "yes, apply it"): 0.5 m/s^3 for 0.2 s, stock by 0.7 s; from 20 km/h the normal
# 1.0 m/s^3 for 0.1 s, stock by 0.4 s (driver 2026-10-03), interpolated between.
# Driver 2026-10-04 after route 000000f2: "the brake after creeping forward again improved but is still not soft
# enough, softer again" -> below 10 km/h 0.3 m/s^3 for 0.3 s (-0.09 m/s^2 at 0.3 s), stock by 0.9 s.
# Driver 2026-10-05: "at 50 km/h the brake still feels heavy and there was plenty of distance; every brake should start
# extremely light, and if that needs distance, start earlier" -> the creep-speed numbers (0.3 m/s^3 for 0.3 s, stock
# by 0.9 s) now apply at every speed up to 60 km/h, fading to the highway onset (1.0 m/s^3, 0.1 s, stock by 0.4 s) at
# 80 km/h, which stays as it was. The planner's light-onset margin (long_mpc) supplies the extra distance.
# Driver 2026-10-05, same drive: "at 40-50 km/h the build from light to firm is still not smooth, a bit abrupt" -> the
# jerk the onset ramps UP TO is also scheduled: 2.0 m/s^3 up to 60 km/h (was the stock 4.0 from 0.9 s on), stock at 80.
ONSET_V_BP = [16.7, 22.2]  # m/s (60, 80 km/h)
ONSET_T1_V = [0.3, 0.1]
ONSET_T3_V = [0.9, 0.4]
ONSET_J1_V = [0.3, 1.0]  # m/s^3 during the first phase
ONSET_J3_V = [2.0, 4.0]  # m/s^3 the ramp ends at (the shaper never exceeds the stock limit)
ONSET_J_DOWN = [1.0, 1.0, 4.0]  # m/s^3 (reference shape; the first two entries follow ONSET_J1_V)
# Engaging ACC (SET-) while creeping up to a lead (driver 2026-10-04: "the car used to brake hard the moment I press
# SET-; the first ~0.2 s must be a light touch, then blend into the decel the speed needs"). Route 000000ee 11:48:07:
# engaged at 9 km/h 4 m behind a 4 km/h lead, the request went 0 -> -0.42 in 0.2 s and -1.6 by 0.8 s, the car hit
# -2.7 m/s^2 (3280 N). While the engage window is open the down jerk is capped on time SINCE ENGAGING: 0.5 m/s^3 for
# the first 0.2 s (-0.1 m/s^2 at 0.2 s), then rising to stock by 0.7 s; the planner's full request still arrives, just
# later. The normal onset schedule applies on top (the stricter of the two wins).
# Owner 2026-10-14 (route 00000159, true GPS time 08:54:34, SET- while crawling at 9.6 km/h ~10 m behind the lead):
# "clear jolt; the first brake must be the lightest, only about -0.25". The command was light for 0.4 s (-0.07 ->
# -0.21) but the schedule reached the stock 4.0 m/s^3 at 0.7 s, so it went -0.21 -> -0.99 in 0.45 s and the car hit
# -1.2 m/s^2 (1200 N). Now 0.5 m/s^3 for the first 0.5 s (-0.25 at 0.5 s), then a linear build whose jerk rises to
# 1.5 m/s^3 by 1.5 s (about -0.75 at 1.1 s, -1.25 at 1.5 s), then the normal schedule. A genuine emergency (request
# beyond HARD_BRAKE_ACCEL) is not held back by it.
ENGAGE_BRAKE_T_BP = [0.0, 0.5, 1.5]  # s since engaging
ENGAGE_BRAKE_J_DOWN = [0.5, 0.5, 1.5]  # m/s^3
# Owner 2026-10-06: only a plan beyond -3.0 (a genuine emergency) bypasses the soft onset; -2.0 .. -3.0 keep it (at
# 40 km/h -2.5 is reached slowly in ~1.8 s). History: -1.5 until 2026-10-03, -2.0, then -3.5 (= never) on 2026-10-05.
HARD_BRAKE_ACCEL = -3.0
URGENT_T = 0.1  # s
URGENT_J = 1.0  # m/s^3
URGENT_T_RAMP = 0.1  # s
# Lead-urgent onset (tncr, owner 2026-10-15: "even when the lead brakes hard the first brake must be light, then build
# linearly as needed" and "compare my perfect manual stops and use them for the automatic hard brake where it fits").
# The owner's 3-bookmark MANUAL hard stops (11 since 10-01, peak -2.1..-4.2, pedal press = t 0, decel smoothed 0.1 s):
# -0.06..-0.74 at 0.1 s (a light touch), -1 reached at 0.18-0.36 s, the urgent ones -2 at 0.31-0.60 s; then held or
# built further. The automatic 3-bookmark hard stops reached -1 only at 0.7-2.0 s and -2 at 1.1-1.8 s: the soft onset
# below (0.3 m/s^3 for 0.3 s, 2.0 m/s^3 by 0.9 s, friction entry at 0.5 m/s^3) is right for ordinary brakes, but in an
# urgent lead brake it costs ~1 s, the plan then has to brake harder later and ends closer. So while the lead brakes at
# <= LEAD_URGENT_A and the request is <= LEAD_URGENT_REQ (the same event as the MPC emergency trim, long_mpc_ext, and
# stop_gap_hold), the onset follows the manual template: LEAD_URGENT_J over LEAD_URGENT_T_BP - 1.0 m/s^3 for the first
# 0.1 s (-0.1 at 0.1 s, lighter than the owner's own touch), then a linear rise to 4.0 m/s^3 by 0.4 s (about -0.6 at
# 0.3 s, -1.4 at 0.5 s, -2.2 at 0.7 s), without the friction-entry hold-back. Latched for this brake (until the request
# is no longer braking); never inside the engage window (engage_close_stop / the engage schedule own that).
# Owner 2026-10-15 evening (route 00000073 17:16:08, lead braked ~-3 from 34 km/h at 22 m): with the old gate (lead
# <= -1.5 AND request <= -2.0) the template only took over at 02.9 s, when the request had already climbed from -0.26
# to -2.0 under the ordinary soft onset: the sent command lagged the request by ~0.5 s (request -0.88 / sent -0.23)
# and the first brake pressure came 1.5 s after the lead started slowing. Owner: 'brake earlier, and the command the
# system sends must be what the car gets'. So the template now takes over as soon as the lead brakes at <= -1.2
# (aLeadK -1.13 -> -1.53 between 02.16 and 02.26 on that stop) and the request is braking at all (<= -0.3): the sent
# command then follows the MPC's own light-first ramp (-0.6 -> -2.0 over 0.7 s) instead of trailing it.
LEAD_URGENT_A = -1.2      # m/s^2: lead decel (aLeadK); was -1.5
LEAD_URGENT_REQ = -0.3    # m/s^2: our request is braking; was -2.0
LEAD_URGENT_T_BP = [0.0, 0.1, 0.4]  # s
LEAD_URGENT_J = [1.0, 1.0, 4.0]     # m/s^3


# Creep-follow gas release, with the creep-follow stop (see
# stopping_controller.py). Route 0000010d 23:56:59: after a +0.5 launch the plan turned to braking within 0.2 s, but the
# soft onset above treated the drop from +0.5 as the start of a brake (0.3 m/s^3) and the command stayed positive for
# ~0.7 s while the car kept accelerating into a 2 m gap; then the brake bit 0 -> 1640 N. Taking away gas is not
# braking: below CREEP_GAS_V the positive part of the command is now taken away at the stock rate; the soft onset
# starts from zero, where the braking starts.
CREEP_GAS_V = 8.0 / 3.6  # m/s
# Above CREEP_GAS_V the gas is taken away at GAS_RELEASE_J (owner 2026-10-12, route 0000013a 00:01:44: engaged at
# 27 km/h while accelerating, a stopped car seen at 43.5 m at 30 km/h; controlsd went +0.85 -> -1.0 in 1.0 s but the
# soft onset ran from the first down step, so the command stayed positive for 0.9 s (+0.85 -> +0.07) and the car kept
# accelerating: stopped 1.1 m behind the car). Replay with this shaper: gas released at 2.0 m/s^3 -> zero after 0.50 s
# instead of 0.92, stop ~3.3 m behind (4.0 m/s^3: 0.35 s, ~5.3 m). Owner chose 2.0. The soft brake onset still starts
# from zero, where the braking starts, so the brake side is unchanged.
GAS_RELEASE_J = 2.0  # m/s^3


# Friction entry (hybrid). Owner 2026-10-09: "no heavy-press jolt at the start of a brake - this is what I most want
# gone; even -2.6 is fine if it is reached smoothly". On this hybrid the first ~-0.6 m/s^2 of a brake is regen; past it
# the PCM brings in the friction brake (BRAKE 0xA6 BRAKE_FORCE), and how hard that bites depends on how fast the
# command is moving at that moment. 27 engaged onsets with a friction entry, routes 00000109-00000119 (onset_bite.py):
#   command rate at friction entry -1.91 / -1.05 / -0.44 m/s^3 -> delivered jerk -3.70 / -2.22 / -1.22 m/s^3,
#   friction force rate 3067 / 1067 / 533 N/s (r = 0.78; gap command-delivered at entry r = 0.80).
# The onset schedule above opens to 2.0 m/s^3 by 0.9 s - right when the friction usually enters (median 0.9 s), e.g.
# route 00000119 09:23:02 (46 km/h, lead braking to a stop): command -0.9 -> -1.66 smoothly, the car sat at the regen
# limit (-0.55), then the friction came in 680 -> 1520 N and the car went -0.76 -> -1.98 m/s^2 in 0.5 s.
# So while the command is more than ENTRY_GAP beyond what the car delivers and the friction force is still below
# ENTRY_FORCE_N, the command moves at most ENTRY_J: the friction enters slowly and the car catches up. After the entry
# (force established or ENTRY_T_MAX) the command closes the remaining gap at CATCHUP_J, then the normal limits apply.
# Not for FCW / urgent (< HARD_BRAKE_ACCEL) requests, below ENTRY_V_MIN (creep follow has its own onset), or without
# measurements (a_ego None).
ENTRY_GAP = 0.25        # m/s^2 the command may lead the delivered decel before the entry limit applies
ENTRY_FORCE_N = 600.0   # N: friction established
ENTRY_J = 0.5           # m/s^3 while the friction enters
ENTRY_T_MAX = 1.0       # s per brake onset
CATCHUP_J = 1.5         # m/s^3 after the entry until the command reaches the request
ENTRY_V_MIN = 10.0 / 3.6  # m/s


class BrakeOnsetShaper:
  def __init__(self, dt: float, stock_down_jerk: float):
    self.dt = dt
    self.stock_down_jerk = stock_down_jerk
    self.t_onset = 0.0
    self.t_entry = 0.0      # time spent limited by the friction entry in this brake
    self.catchup = False    # after an entry: close the gap gently
    self.friction_in = False
    self.lead_urgent = False  # tncr: this brake follows the manual urgent template (LEAD_URGENT_*)

  def reset(self) -> None:
    self.t_onset = 0.0
    self.lead_urgent = False
    self.t_entry = 0.0
    self.catchup = False
    self.friction_in = False

  def friction_entry_step(self, accel_request: float, prev_accel: float, v_ego: float, a_ego: float | None,
                          brake_force: float) -> float | None:
    """largest down step (> 0, m/s^2 per step) while the friction brake enters, None = no limit"""
    if a_ego is None or v_ego < ENTRY_V_MIN or prev_accel > -0.1:
      self.t_entry, self.catchup, self.friction_in = 0.0, False, False
      return None
    if math.isfinite(brake_force) and brake_force >= ENTRY_FORCE_N:
      self.friction_in = True
    if accel_request >= prev_accel:
      self.catchup = False
      return None
    leading = prev_accel - a_ego < -ENTRY_GAP
    if leading and not self.friction_in and self.t_entry < ENTRY_T_MAX:
      self.t_entry += self.dt
      self.catchup = True
      return ENTRY_J * self.dt
    if self.catchup:
      return CATCHUP_J * self.dt
    return None

  @staticmethod
  def schedule_t(v_ego: float) -> list[float]:
    t1 = float(np.interp(v_ego, ONSET_V_BP, ONSET_T1_V))
    t3 = float(np.interp(v_ego, ONSET_V_BP, ONSET_T3_V))
    return [0.0, t1, t3]

  @staticmethod
  def schedule_j(v_ego: float) -> list[float]:
    j1 = float(np.interp(v_ego, ONSET_V_BP, ONSET_J1_V))
    j3 = float(np.interp(v_ego, ONSET_V_BP, ONSET_J3_V))
    return [j1, j1, j3]

  def down_step(self, accel_request: float, prev_accel: float, bypass: bool = False, v_ego: float = 30.0,
                urgent: bool = False, t_engaged: float | None = None, a_ego: float | None = None,
                brake_force: float = float('nan'), engage_j_down=None, lead=None) -> float:
    if accel_request >= 0.0:
      self.lead_urgent = False
    elif lead is not None and lead.status and lead.aLeadK <= LEAD_URGENT_A and accel_request <= LEAD_URGENT_REQ and \
         not (t_engaged is not None and t_engaged < ENGAGE_BRAKE_T_BP[-1]):
      self.lead_urgent = True
    if bypass:
      self.t_onset = 0.0
      self.t_entry, self.catchup = 0.0, False
      return -self.stock_down_jerk * self.dt
    entry = None if (urgent or self.lead_urgent) else self.friction_entry_step(accel_request, prev_accel, v_ego, a_ego, brake_force)
    step = self._down_step(accel_request, prev_accel, v_ego, urgent, t_engaged, engage_j_down)
    return step if entry is None else -min(-step, entry)

  def _down_step(self, accel_request: float, prev_accel: float, v_ego: float, urgent: bool,
                 t_engaged: float | None, engage_j_down=None) -> float:
    if prev_accel > 0.0 and accel_request < prev_accel:
      # taking away gas is not braking: release it, then start the soft onset from zero
      self.t_onset = 0.0
      j_gas = self.stock_down_jerk if v_ego < CREEP_GAS_V else min(GAS_RELEASE_J, self.stock_down_jerk)
      return -min(j_gas * self.dt, prev_accel - max(accel_request, 0.0))

    if urgent:
      t_bp, j_bp = [0.0, URGENT_T, URGENT_T + max(URGENT_T_RAMP, self.dt)], [URGENT_J, URGENT_J, self.stock_down_jerk]
    elif self.lead_urgent:
      t_bp, j_bp = LEAD_URGENT_T_BP, LEAD_URGENT_J
    else:
      t_bp, j_bp = self.schedule_t(v_ego), self.schedule_j(v_ego)
    gentlest_step = -ONSET_J_DOWN[0] * self.dt
    onset = (accel_request - prev_accel) < gentlest_step - 1e-9
    if onset:
      j_down = float(np.interp(self.t_onset, t_bp, j_bp))
      self.t_onset = min(self.t_onset + self.dt, t_bp[-1])
    else:
      j_down = self.stock_down_jerk
      self.t_onset = max(self.t_onset - self.dt, 0.0)
    if t_engaged is not None and t_engaged < ENGAGE_BRAKE_T_BP[-1] and accel_request >= HARD_BRAKE_ACCEL:
      if engage_j_down is not None:  # close stop after engaging (engage_close_stop.py): linear from the first frame
        j_down = engage_j_down(t_engaged)
      else:
        j_down = min(j_down, float(np.interp(t_engaged, ENGAGE_BRAKE_T_BP, ENGAGE_BRAKE_J_DOWN)))
    return -min(j_down, self.stock_down_jerk) * self.dt

  def is_urgent(self, accel_request: float, fcw: bool) -> bool:
    return fcw or accel_request < HARD_BRAKE_ACCEL

  def winddown_sp(self, accel_request: float, prev_accel: float, long_active: bool, fcw: bool, v_ego: float, lead) -> float:
    """carcontroller's down limit (<= 0, m/s^2 per step) for this frame; the stock limit when long control is off"""
    if not long_active:
      self.reset()
      return -self.stock_down_jerk * self.dt
    return self.down_step(accel_request, prev_accel, bypass=fcw, v_ego=v_ego, urgent=self.is_urgent(accel_request, False), lead=lead)


# ---- Altis Hybrid only: the braking the car does not deliver at low speed (tnpbb, owner 2026-12-27: "move the Altis's
# stop numbers over"). Port of dppb's BrakeHandoverFeedforward (tncr1_send/brake_onset.py), values as in dppb 894c98131,
# the version the owner drove and called "longitudinal about right":
#   - 6-17 km/h (full 10-14): the regen hand-over gives about 0.2 less than sent -> 25 % of the request, at most 0.20;
#   - 4.5-10 km/h: LOW_EXTRA, the part of the deficit that is always there (333 recorded Altis stops, 2026-12-21:
#     +0.24 / +0.18 / +0.15 / +0.07 / 0.00 less than sent at 10 / 8 / 5 / 4 / 3 km/h).
# Without it a held command slows the Altis less and less down to 5 km/h and then bites as the deficit ends below
# 4 km/h. Closed-loop sim of this branch's planner and stop end on the Altis plant (20 recorded lead stops,
# long1224/sim/altis3.py): the real decel firms up by 0.52 on the way from 15 km/h to the stop without it, 0.25 with
# it; stop distance median 3.04 -> 3.55 m, 16 of 20 inside 3.25-3.75 m (2 before).
# The Cross does not under-deliver there (tncr 2026-10-15), so it never gets this: enabled only by the Altis flag.
# No make-up for a request firmer than -1.5 (MAKEUP_REQ_W), none without a braking request, never under FCW.
MAKEUP_MIN_REQUEST = -0.3
MAKEUP_FRAC = 0.25
MAKEUP_MAX = 0.2
MAKEUP_V_BP = [6.0 / 3.6, 8.0 / 3.6, 10.0 / 3.6, 14.0 / 3.6, 17.0 / 3.6]  # m/s
MAKEUP_V_W = [0.0, 0.5, 1.0, 1.0, 0.0]
MAKEUP_REQ_BP = [-1.5, -1.0]
MAKEUP_REQ_W = [0.0, 1.0]
MAKEUP_RATE = 1.0  # m/s^3
LOW_EXTRA_V_BP = [4.5 / 3.6, 5.2 / 3.6, 6.0 / 3.6, 7.0 / 3.6, 8.5 / 3.6, 10.0 / 3.6]  # m/s
LOW_EXTRA = [0.0, 0.08, 0.13, 0.15, 0.10, 0.0]  # m/s^2


class DeliveryMakeUp:
  def __init__(self, dt: float, enabled: bool):
    self.dt = dt
    self.enabled = enabled
    self.extra = 0.0

  def reset(self) -> None:
    self.extra = 0.0

  def apply_sp(self, accel_cmd: float, accel_request: float, v_ego: float, active: bool) -> float:
    """accel_cmd made firmer by what the Altis will not deliver; unchanged on any other car"""
    if not self.enabled:
      return accel_cmd
    target = 0.0
    if active and accel_request < MAKEUP_MIN_REQUEST:
      w_req = float(np.interp(accel_request, MAKEUP_REQ_BP, MAKEUP_REQ_W))
      target = float(np.interp(v_ego, MAKEUP_V_BP, MAKEUP_V_W)) * w_req * min(MAKEUP_MAX, MAKEUP_FRAC * -accel_request)
      target += float(np.interp(v_ego, LOW_EXTRA_V_BP, LOW_EXTRA)) * w_req
    step = MAKEUP_RATE * self.dt
    self.extra = float(np.clip(target, self.extra - step, self.extra + step))
    return accel_cmd - self.extra
