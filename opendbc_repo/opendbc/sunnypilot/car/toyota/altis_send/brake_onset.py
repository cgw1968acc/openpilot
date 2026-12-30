"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from collections import deque

import numpy as np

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
# dppb (Corolla Altis), owner 2026-12-02 on 17:26:22 (route 000001f4: the lead braked -2.7 to a stop from 20 m at 28 km/h):
# "a mid brake as firm as -2.5 does not matter; the first brake must always be on the soft side and then reach the
# firmer brake smoothly". With the lead's real decel seen earlier (radar_match.settled_track) the request went from -1.0
# to -2.0 in 0.4 s and this template passed it at up to 3.3 m/s^3 (the car 3.5). The owner's own builds are 1.5-3: the
# template now ends at 2.5 m/s^3 (the first 0.1 s unchanged at 1.0). A plan beyond HARD_BRAKE_ACCEL and the urgent
# brake switch still go out as they are.
LEAD_URGENT_J = [1.0, 1.0, 2.5]     # m/s^3 (4.0 until 2026-12-02)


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

ENGAGE_T_BP = [0.0, 0.1, 0.6]  # s; the window is still used to keep the soft BRAKE onset for a hard request after engaging
# Driver 2026-10-04: "if Kumar's base added a soft start again, remove it - I want an immediate response, not a lurch,
# following the eco/normal/sport profile". The gas-side engage ramp (0.25 -> 0.6 -> 4.0 m/s^3 over 0.6 s) is gone:
# the up jerk after engaging is the stock windup limit; the accel profile sets how much.
ENGAGE_J_UP = [4.0, 4.0, 4.0]  # m/s^3
# Resume while moving. Owner 2026-10-08: "when resuming the
# speed (RES), can the first 0.4 s accelerate more gently?". Routes 0000010e-00000112, eight RES engagements at 15-61
# km/h: the car was coasting at -0.3..-0.5 m/s^2 (regen), the command started from 0 and reached +0.3..+0.5 within
# 0.4-0.6 s, so in the first 0.4 s the regen vanished AND the gas came in (aEgo -0.43 -> +0.19 in 0.4 s at 23:09:07,
# +0.12 -> +0.64 in 0.6 s at 17:43:01, ~1.5-2 m/s^3). Now, when engaging above RESUME_V_MIN, the command starts from
# the coasting decel (aEgo, clipped to RESUME_START_MIN..0) instead of 0, and rises at RESUME_J_UP: 0.6 m/s^3 for the
# first 0.4 s, opening to the stock limit by 0.8 s. Replays of the logged plans: the command meets the stock one by
# 0.6-0.8 s, identical afterwards (the eco/normal/sport profile is untouched). Standstill launches are not affected.
RESUME_V_MIN = 15.0 / 3.6  # m/s
RESUME_T_BP = [0.0, 0.4, 0.8]  # s since engaging
RESUME_J_UP = [0.6, 0.6, 4.0]  # m/s^3
RESUME_START_MIN = -0.6  # m/s^2
RESUME_EDGE_T = 0.5  # s: the engagement must follow the cruise switching on (not a gas-override release)


class EngageOnsetShaper:
  def __init__(self, dt: float, stock_up_jerk: float):
    self.dt = dt
    self.stock_up_jerk = stock_up_jerk
    self.t_engaged: float | None = None
    self.resume = False
    self.cruise_on_t = 1e9  # s since the PCM cruise went from off to on (RES / SET)
    self.prev_cruise = False

  def reset(self) -> None:
    self.t_engaged = None
    self.resume = False

  def cruise_state(self, cruise_enabled: bool) -> None:
    """called every frame: tracks RES / SET (cruise off -> on), so a gas-override release is not a resume"""
    self.cruise_on_t = 0.0 if (cruise_enabled and not self.prev_cruise) else self.cruise_on_t + self.dt
    self.prev_cruise = cruise_enabled

  def start_accel(self, prev_accel: float, a_ego: float, v_ego: float) -> float:
    """on the first engaged frame of a resume while moving, the command starts from the coasting decel"""
    if self.t_engaged is None and v_ego > RESUME_V_MIN and self.cruise_on_t < RESUME_EDGE_T:
      self.resume = True
      return float(np.clip(a_ego, RESUME_START_MIN, 0.0))
    return prev_accel

  @property
  def in_engage_window(self) -> bool:
    return self.t_engaged is None or self.t_engaged < ENGAGE_T_BP[-1]

  @property
  def t_since_engage(self) -> float | None:
    """seconds since engaging while the engage brake schedule still applies, else None"""
    t = 0.0 if self.t_engaged is None else self.t_engaged
    return t if t < ENGAGE_BRAKE_T_BP[-1] else None

  def up_step(self, active: bool) -> float:
    if not active:
      self.t_engaged = None
      return self.stock_up_jerk * self.dt
    if self.t_engaged is None:
      self.t_engaged = 0.0
    else:
      self.t_engaged += self.dt
    if self.resume:
      if self.t_engaged < RESUME_T_BP[-1]:
        return min(float(np.interp(self.t_engaged, RESUME_T_BP, RESUME_J_UP)), self.stock_up_jerk) * self.dt
      self.resume = False
    if self.t_engaged >= ENGAGE_T_BP[-1]:
      return self.stock_up_jerk * self.dt
    j_up = float(np.interp(self.t_engaged, ENGAGE_T_BP, ENGAGE_J_UP))
    return min(j_up, self.stock_up_jerk) * self.dt

# Hard-brake overshoot limit (owner 2026-10-06, route 00000100 19:41:42-45: the lead braked from 44 km/h at -3.3 m/s^2;
# openpilot asked for -3.49 at most, but the PCM with the hybrid's regen delivered -4.3 m/s^2 for 0.8 s (BRAKE_FORCE
# 4880 N), ~30% more than asked - the last, heaviest part of the "sudden brake" feel. The stock PID only lifted the
# command ~0.3 above the request.) Once the request is a hard brake, the car's own deceleration is watched: when it
# runs OVERSHOOT_DEADBAND past the request (predicted a moment ahead, as the PID does), the command is lifted by
# OVERSHOOT_GAIN times the excess, at most OVERSHOOT_MAX, so the car settles near what openpilot asked for. The request
# itself is never weakened: the limit only takes back braking the car delivered ON TOP of it (an MPC replay of 19:41
# with the asked-for -3.5 ends 4.9 m behind the stopped lead). It never lifts the command above OVERSHOOT_CMD_CEIL.
OVERSHOOT_ACTIVE_ACCEL = -2.5  # m/s^2: the limit works only while the request is harder than this
OVERSHOOT_DEADBAND = 0.2  # m/s^2 of overshoot that is left alone
OVERSHOOT_GAIN = 0.8
OVERSHOOT_MAX = 1.0  # m/s^2 largest lift
OVERSHOOT_RATE_UP = 3.0  # m/s^3 how fast the lift may grow
OVERSHOOT_RATE_DOWN = 2.0  # m/s^3 how fast it is given back (also when the hard request ends)
OVERSHOOT_CMD_CEIL = -1.5  # m/s^2: the lifted command always stays a firm brake
# Moderate band - Corolla Altis Hybrid only (owner 2026-10-07, route 0000010e 17:38:41: "at 50 km/h the braking started
# soft, but the speed dropped too fast, still a bit fierce"). A stopped queue appeared 74 m ahead after a lane change;
# openpilot asked for at most -1.60 m/s^2, the car delivered -1.82..-1.95 (regen on top). Routes 00000100..0000010e:
# above 20 km/h the Altis delivers 0.1-0.4 m/s^2 more than a -1.0..-2.0 request (e.g. 0000010d 15-25 km/h: asked
# -1.68, got -2.05). So above OVERSHOOT_MOD_V the limit also works for requests harder than OVERSHOOT_MOD_ACCEL, with
# a smaller deadband, and the lifted command never gets lighter than OVERSHOOT_MOD_KEEP of the command (the request
# is never weakened by more than a quarter). The hard band above is unchanged for every car.
OVERSHOOT_MOD_ACCEL = -1.0  # m/s^2
OVERSHOOT_MOD_V = 12.0 / 3.6  # m/s (0000010d 23:54:58: asked -1.72 at 17-23 km/h, delivered -1.96..-2.19)
OVERSHOOT_MOD_DEADBAND = 0.15  # m/s^2
OVERSHOOT_MOD_KEEP = 0.75
# The moderate band works as a slow trim, not a fast limiter: a replay of 17:38:36-38 with the hard band's logic
# (predicted aEgo, 3.0 / 2.0 m/s^3) pulsed the command by 0.2-0.3 m/s^2 for 0.2 s at a time on the noisy aEgo (-1.2 ..
# -1.8 at a steady request), and the stock PID was already lifting the command (-1.6 asked, ~-1.1 sent). So the band
# uses the overshoot of the measured aEgo, low-passed over OVERSHOOT_MOD_TAU, and moves at OVERSHOOT_MOD_RATE.
# Relaxed personality only (owner 2026-10-08). A process_replay of 14 Aggressive-mode segments (routes fe/100/101/104/
# 107/109) found the band acting mostly in CLOSE following: 0000109 23:19:44, lead 16 m away and still braking, request
# -1.99/-1.75 at 26-21 km/h, the car delivered -2.73/-2.27 and the band lifted the command by up to 0.35 - taking away a
# margin the close gap needs (open loop, no planner reaction: +6 m travelled). Tonight's Relaxed drives (routes
# 00000112-00000116) never triggered it. Owner: "keep D in Relaxed". The carcontroller passes
# hud_control.leadDistanceBars == 3 (controlsd: personality + 1; relaxed = 2 -> 3 bars).
# OFF since 2026-10-08 (owner: "so D never acted in Relaxed last night? then switch it off and try"): routes
# 00000112-00000116 never triggered it, and in Aggressive close following it removes margin. Kept in the code; set True
# to bring it back (Relaxed only).
OVERSHOOT_MOD_ENABLED = False
OVERSHOOT_MOD_TAU = 0.5  # s
OVERSHOOT_MOD_RATE = 0.5  # m/s^3


class BrakeOvershootLimiter:
  def __init__(self, dt: float, moderate: bool = False):
    self.dt = dt
    self.moderate = moderate  # also the moderate band (OVERSHOOT_MOD_*)
    self.lift = 0.0
    self.in_moderate = False
    self.mod_excess = 0.0

  def reset(self) -> None:
    self.lift = 0.0
    self.in_moderate = False
    self.mod_excess = 0.0

  def update(self, accel_request: float, a_ego_future: float, active: bool = True, v_ego: float = 0.0,
             a_ego: float | None = None, moderate_allowed: bool = True) -> float:
    """returns the lift (>= 0, m/s^2) to add to the command"""
    target = 0.0
    hard = accel_request < OVERSHOOT_ACTIVE_ACCEL
    self.in_moderate = (self.moderate and moderate_allowed and not hard and accel_request < OVERSHOOT_MOD_ACCEL and
                        v_ego > OVERSHOOT_MOD_V)
    if self.in_moderate:
      measured = a_ego_future if a_ego is None else a_ego
      alpha = self.dt / (OVERSHOOT_MOD_TAU + self.dt)
      self.mod_excess += alpha * ((accel_request - measured) - self.mod_excess)
    else:
      self.mod_excess = 0.0
    if active and hard:
      excess = accel_request - a_ego_future - OVERSHOOT_DEADBAND  # > 0: decelerating harder than asked
      target = float(np.clip(OVERSHOOT_GAIN * excess, 0.0, OVERSHOOT_MAX))
    elif active and self.in_moderate:
      target = float(np.clip(OVERSHOOT_GAIN * (self.mod_excess - OVERSHOOT_MOD_DEADBAND), 0.0, OVERSHOOT_MAX))
    if self.in_moderate and not hard:
      step = OVERSHOOT_MOD_RATE * self.dt
      self.lift = float(np.clip(target, self.lift - step, self.lift + step))
    else:
      self.lift = float(np.clip(target, self.lift - OVERSHOOT_RATE_DOWN * self.dt, self.lift + OVERSHOOT_RATE_UP * self.dt))
    return self.lift

  def apply(self, accel_cmd: float) -> float:
    if self.lift <= 0.0:
      return accel_cmd
    ceiling = OVERSHOOT_MOD_KEEP * accel_cmd if self.in_moderate else OVERSHOOT_CMD_CEIL
    return min(accel_cmd + self.lift, max(accel_cmd, ceiling))


# Low-speed regen hand-over feed-forward. History: route 0000010d 23:54:58-23:55:03 - between 20 and 9 km/h the car cut its own
# friction brake (BRAKE 0xA6 BRAKE_FORCE 1640 -> 440 N) and delivered ~70% of the request, felt as "brakes, goes light,
# brakes again". A feedback compensation (shortfall x 0.8 past a 0.2 deadband, 1.0 m/s^3) was the first fix; its
# first drive, route 0000010e 2026-10-07, showed it acting only in 0.1-0.25 m/s^2 pulses that never filled the gap
# (owner: "the stops are sometimes soft, sometimes still not smooth; several stops still braked twice").
# Measured on routes 00000100..0000010e (engaged stops, request / delivered, m/s^2): the request eases smoothly, but the
# delivered decel DIPS at 15-9 km/h (10e: -0.84 asked, -0.61 delivered; 109: -0.87 / -0.69; 107: -1.04 / -0.81) and
# comes back ON TOP of the request at 7-1 km/h (10e: -0.47 / -0.60; 109: -0.54 / -0.80), the second part pushed by the
# PID integrator that wound up during the dip (command - request -0.10..-0.17 there). So, instead of feedback:
#  - a FEED-FORWARD extra brake by speed, the measured dip: HANDOVER_EXTRA_MAX (or HANDOVER_EXTRA_FRAC of a lighter
#    request) at 10-14 km/h, fading to 0 at 6 and 17 km/h, changing at HANDOVER_RATE, only while braking harder than
#    HANDOVER_MIN_REQUEST;
#  - below PID_HOLD_V, while the request brakes, the PID integrator is frozen and bled toward zero (a positive
#    integral, left over from a launch, faster), so the catch-up no longer adds braking at the end of the stop.
# Expected delivered decel on 10e (by speed band 15-12/12-9/9-7/7-5/5-3/3-1 km/h): -0.86/-0.81/-0.75/-0.75/-0.63/-0.48,
# continuous easing, instead of -0.66/-0.61/-0.75/-0.75/-0.71/-0.60.
HANDOVER_V_BP = [6.0 / 3.6, 8.0 / 3.6, 10.0 / 3.6, 14.0 / 3.6, 17.0 / 3.6]  # m/s
HANDOVER_V_W = [0.0, 0.5, 1.0, 1.0, 0.0]
HANDOVER_MIN_REQUEST = -0.3  # m/s^2
HANDOVER_EXTRA_MAX = 0.2  # m/s^2
HANDOVER_EXTRA_FRAC = 0.25  # of the request, for lighter requests
HANDOVER_RATE = 1.0  # m/s^3
# The dip is a moderate-brake effect: at a firm request the regen gives MORE, not less (0000010d 15-12 km/h: asked
# -1.46, delivered -1.72), so the extra fades out between these requests (full at -1.0 and lighter, none at -1.5).
HANDOVER_REQ_BP = [-1.5, -1.0]  # m/s^2
HANDOVER_REQ_W = [0.0, 1.0]
# Owner 2026-10-10 (route 0000011c 00:19:10, Aggressive stop 1.6 m behind the lead): "the end of the stop slides too
# much, the last two metres feel too light". With the PID held below PID_HOLD_V nothing makes up the under-delivery
# below the hand-over band; asked / delivered by band (m/s^2), three stops of 11c (00:18:07 / 00:19:10 / 00:20:58):
#   8-7 km/h -0.75/-0.62  -0.89/-0.58  -0.77/-0.54     6-5 km/h -0.63/-0.45  -0.75/-0.50  -0.66/-0.49
#   5-4 km/h -0.60/-0.40  -0.67/-0.28  -0.64/-0.35     4-3 km/h -0.58/-0.62  -0.62/-0.45  -0.61/-0.57
#   3-2 km/h on target or above. Brake force 650-850 N at 6-4 km/h, below what beats the hybrid creep torque.
# So a second, low-speed feed-forward: LOW_EXTRA at LOW_EXTRA_V_BP (0.25 at 5-6.5 km/h, gone by 3 km/h, led by about
# 0.5 km/h for the ~0.3 s actuator lag), added to the hand-over extra, same request gate and rate.
LOW_EXTRA_V_BP = [4.5 / 3.6, 5.2 / 3.6, 6.0 / 3.6, 7.0 / 3.6, 8.5 / 3.6, 10.0 / 3.6]  # m/s (dppb 2026-12-21, see below)
# tncr (Corolla Cross, owner 2026-10-15 'try A'): the Cross does NOT under-deliver at 4-7 km/h, so this extra was pure
# over-braking there. Route 0000006b, all 9 engaged stops (request / sent 0x343 / delivered 0.3 s later, m/s^2): at
# 4-7 km/h sent = request -0.14..-0.20 and delivered = sent (-0.03..-0.12), i.e. delivered = request -0.18..-0.27,
# brake force 1500-2000 N (creep torque ~800-900 N); at 2-4 km/h delivered = request -0.01..-0.10 with no extra. The
# result was a bump in every stop, even a 3-bookmark one (09:20:54: 10-7 / 7-5 / 3-2 km/h delivered -0.71 / -1.00 /
# -0.73). The 10-14 km/h hand-over extra above is kept: there the car delivers 0.2 less than sent and lands on the
# request (+0.03..+0.11). Altis (tnpb3) keeps 0.25.
# dppb 2026-12-21 (owner, after the 12-20 19:42 / 20:05 bookmarks "why does the stop still jolt" and the numbers: "push
# the suggested candidate, I decide after trying it"). 333 recorded Altis stops (dppb_1220/cmp an3.py / an6.py), real
# decel against the command 0.3 s earlier, fitted per speed band as  deficit = c(v) + K x release:
#   K = 0.17-0.23 in every band from 1.5 to 14 km/h, before and after 12-06 -> REL_K below is right and stays.
#   c(v) = +0.24 / +0.18 / (+0.13..0.19) / +0.15 / +0.07 / 0.00 / -0.05 at 10 / 8 / 6 / 5 / 4 / 3 / 2 km/h: a part
#   that depends on the speed alone (not on the motor force inside a band, corr ~0; the same on tnpb and dppb).
# Zeroing this table on 12-06 ("the old offsets were the release hysteresis in disguise") was therefore half wrong: both
# exist. Since then nothing covered c(v) below 8 km/h (delivery_trim fades out 15 -> 8 km/h, the hand-over extra above
# 10 -> 6), so on the 49 stops since 12-06 the car gave +0.12 / +0.13 / +0.19 / +0.06 / 0.00 less than the plan at
# 8 / 6 / 5 / 4 / 3 km/h: it sags and comes back at 3.5 km/h. That return is the bite - the plan / sent command firms
# again in only 18 % of those stops (median 0.00) while the real decel does in 95 % (median 0.37).
# The table is back with the measured values, ending at 4.5 km/h. The earlier Altis values (0.15 at 4 km/h, 0.25 at
# 5-6.5) were too much low down (real 0.09-0.11 firmer than the plan at 3-4 km/h on tnpb), and a first try ending at
# 3.8 km/h over-delivered 0.10-0.12 at 4-3.5 km/h in the closed loop. The stop slope counts with the new delivery in
# the same commit (stop_approach.SLOPE_DELIVER_*). Closed loop (stopdb/dsim full chain, 7 scenarios x 6 seeds, the
# 12-06 plant / a plant refitted on the 333 stops): gap median 3.46 -> 3.48 / 3.74 -> 3.77 m, inside 3.25-3.75 m
# 26 -> 26 / 20 -> 19 of 42, real - plan from 8 to 3 km/h +0.16 at most -> within +-0.07, regained decel after the
# lightest point median 0.28 -> 0.20 / 0.18, no more roll-on. 133 recorded starts: gap change median 0.00 m (5-95 %:
# -0.21..+0.28), no roll-on; the re-firming of the real decel in the last 2 s does not move (0.37 -> 0.37: the
# per-stop spread, sd 0.13, makes that by itself). So the systematic half is covered, the random half is not: a trial.
# The request gate (HANDOVER_REQ_W: none for a request firmer than -1.5) and HANDOVER_RATE apply as before.
LOW_EXTRA = [0.0, 0.08, 0.13, 0.15, 0.10, 0.0]  # m/s^2 (0 on dppb 12-06..12-21; tnpb Altis: 0.15 / 0.25 / 0.25 at 4 / 5 / 6.5 km/h)
# dppb 2026-12-06 (owner after the 12-03 16:51 / 12-06 10:55 bookmarks: "if the PCM does it, find the root way to overcome
# it - stop adding layers that the PCM then overrides"). The Altis's brake has a release hysteresis: for about 3 s after
# the command was firmer, the car gives LESS than the command by REL_K x (firmest command of the last REL_T s - the
# command now), below ~13 km/h. Fitted on 95 recorded stops (claude_work/dppb_1206 fit5.py / pl3.py: K 0.23-0.26 in
# every band from 1.6 to 9 km/h, no dead zone; decel rms at 3.5-6.5 km/h 0.205 -> 0.155). The old "the car gives
# 0.2-0.3 less at 4-6 km/h" offsets were this in disguise: those speeds are always inside a release. The more the
# middle was braked, the more is missing at the end: 10:55 sent -0.66 at 5 km/h, car -0.15; 16:51 sent -0.33, PCM brake
# force 0, the car sped up 4.8 -> 5.8 km/h. The car rolls on, and the request has to be raised again at 3-4 km/h, where
# the hysteresis has worn off: a bite (closed-loop sim of 22 recorded lead stops with the refitted plant: a re-firming
# above 0.3 m/s^2 in 10 of 22).
# So the command is made firmer by exactly what the hysteresis will take away: the DELIVERED decel is the request. The
# sent number is firmer than the request, the car's decel is not. The stop slope's own delivery tables
# (stop_approach.SLOPE_DELIVER_OFF / END_DELIVER_OFF) lost the same share in the same commit, so the plan counts with
# what the car now gives. Sim, same 22 stops: re-firming above 0.3 in 1 of 22 (median 0.27 -> 0.11), stop distance
# median 3.42 -> 3.33 m, 13 of 22 inside 3.25-3.75 (was 12); REL_K 0.15 / 0.30 against the plant's 0.23: 0 / 1 of 22.
# 133 standing-lead starts: inside 3.25-3.75 m 31 -> 44 %, firming below 5 km/h 25 -> 11 %, 5th percentile 1.75 -> 2.25 m.
REL_K = 0.23            # of the release
REL_T = 3.0             # s
REL_FREE = 0.0          # m/s^2 of release that is left alone (0: all of it is made up)
REL_MAX = 0.6           # m/s^2: most that is added
REL_RATE = 2.0          # m/s^3: the addition changes at most this fast
REL_V_BP = [1.6 / 3.6, 2.5 / 3.6, 9.0 / 3.6, 13.0 / 3.6]  # m/s
REL_W = [0.0, 1.0, 1.0, 0.0]
# tnpbb 2026-12-30 (owner on the 13:06 bookmark, route 0000022a, 84725613d: "the mid brake still joins the end heavy down to
# 5 - 3 km/h, then lets go visibly and creeps to the stop - as little creep as possible, or a smooth decel into the stop").
# 13:06: a lead braked to a stop, the command was -1.9 at 24 - 12 km/h and -1.24 at 4 km/h, the end line took it to -0.40
# at 1 km/h within 0.9 s; the car was down to 0.6 km/h at 3.5 m, then sped up again (+0.2 m/s^2, 1.6 km/h) on -0.37 ..
# -0.46 and rolled 3 s to 2.4 m. The four firm stops of that day (mid -1.8 or more) all did it (3.4 - 4.0 s under
# 2.5 km/h, ending 2.3 - 2.6 m), the light ones did not (1.1 - 1.6 s, 3.6 - 4.2 m); so did dppb's on 12-27 (3 - 4.4 s).
# Cause: the make-up above ended at 1.6 km/h (REL_W 0 there, and end_force_cap takes the rest off below 2 km/h), but the
# hysteresis does not. 284 qlog segments (12-21 .. 12-30, 1632 samples at 0.4 - 2.5 km/h, real decel from the speed):
# deficit = 0.20 x release at 1.0 - 1.6 km/h and 0.21 at 1.6 - 2.5, as higher up; by size of the release at 1.0 - 1.6 km/h
# the car gives -0.26 .. -0.32 for -0.32 .. -0.41 sent while the release is under 1.2, and -0.02 for -0.44 above it.
# So for a large release the make-up stays on down to the wheel stop: REL_LOW_W of it, faded in between REL_LOW_BP of
# release, and end_force_cap lets that part through (end_rel). A stop whose firmest command of the last 3 s is within
# 0.8 of the present one is untouched - the closed loop (stopdb dsim with the low-speed hysteresis in the plant, 133
# recorded starts x 3 plant strengths): stops lighter than -1.2 identical in every one; mid -1.8 .. -2.4: time under
# 2.5 km/h 3.2 -> 1.5 s, gap 3.27 -> 3.68 m, real re-firming inside the last 2 s 0.51 -> 0.31; firmer than -2.4: 3.4 ->
# 1.2 s, 2.73 -> 3.59 m, closer than 3.0 m 14 -> 7 of 20; real decel at the stop instant median -0.32 -> -0.32 / -0.40 ->
# -0.38 (the firmest tenth of the -1.8 .. -2.4 group -0.45 -> -0.55). The sent number is firmer than the request below
# 2 km/h (13:06 would have sent about -0.60 for the -0.40 at 1 km/h), the car's decel is the request.
REL_LOW_W = 0.7                 # share of the make-up kept below REL_V_BP[0], down to the wheel stop (0.5 / 0.7 / 1.0: under 2.5 km/h 1.9 / 1.7 / 1.5 s, stop instant -0.34 / -0.37 / -0.41) ...
REL_LOW_BP = [0.8, 1.2]         # m/s^2 ... for a release of this size (none below, all of it above)
PID_HOLD_V = 9.0 / 3.6  # m/s
PID_BLEED_NEG = 0.5  # m/s^2 per s: a braking integral fades this fast
PID_BLEED_POS = 2.0  # m/s^2 per s: a gas integral (left from the launch) fades this fast

class BrakeHandoverFeedforward:
  def __init__(self, dt: float):
    self.dt = dt
    self.extra = 0.0
    self.rel = 0.0  # release hysteresis feed-forward (release_ff), m/s^2 firmer
    self.low = 0.0  # 0..1: how much of it is kept below REL_V_BP[0] (a large release only)
    self.sent = deque(maxlen=max(int(REL_T / dt), 1))  # firmness of the commands sent in the last REL_T s

  def reset(self) -> None:
    self.extra = 0.0
    self.rel = 0.0
    self.low = 0.0
    self.sent.clear()

  def update(self, accel_request: float, v_ego: float, active: bool = True) -> float:
    """returns the extra braking (>= 0, m/s^2) to subtract from the command"""
    target = 0.0
    if active and accel_request < HANDOVER_MIN_REQUEST:
      w = float(np.interp(v_ego, HANDOVER_V_BP, HANDOVER_V_W)) * float(np.interp(accel_request, HANDOVER_REQ_BP, HANDOVER_REQ_W))
      target = w * min(HANDOVER_EXTRA_MAX, HANDOVER_EXTRA_FRAC * -accel_request)
      target += float(np.interp(v_ego, LOW_EXTRA_V_BP, LOW_EXTRA)) * float(np.interp(accel_request, HANDOVER_REQ_BP, HANDOVER_REQ_W))
    step = HANDOVER_RATE * self.dt
    self.extra = float(np.clip(target, self.extra - step, self.extra + step))
    return self.extra

  def apply(self, accel_cmd: float) -> float:
    return accel_cmd - self.extra

  def release_ff(self, accel_cmd: float, v_ego: float, active: bool = True) -> float:
    """the command made firmer by what the brake's release hysteresis will take away (see REL_*)"""
    firmest = max(self.sent) if self.sent else 0.0
    self.low = float(np.interp(firmest + accel_cmd, REL_LOW_BP, [0.0, 1.0])) if active and accel_cmd < 0.0 else 0.0
    w = float(np.interp(v_ego, REL_V_BP, [REL_LOW_W * self.low] + REL_W[1:])) if active and accel_cmd < 0.0 else 0.0
    # delivered = sent + REL_K * (firmest + sent - REL_FREE)  ->  the sent command whose delivery is accel_cmd
    target = float(np.clip(accel_cmd - (accel_cmd - REL_K * (firmest - REL_FREE)) / (1.0 + REL_K), 0.0, REL_MAX)) * w
    self.rel = float(np.clip(target, self.rel - REL_RATE * self.dt, self.rel + REL_RATE * self.dt))
    out = accel_cmd - self.rel
    self.sent.append(-out if active else 0.0)
    return out

  @property
  def end_rel(self) -> float:
    """the part of the make-up that stays on down to the wheel stop (the end-force cap lets it through)"""
    return self.rel * self.low

  def condition_pid(self, pid, accel_request: float, v_ego: float) -> bool:
    """below PID_HOLD_V while braking: bleed the integrator toward zero; returns True = freeze it this step"""
    if v_ego >= PID_HOLD_V or accel_request >= 0.0:
      return False
    if pid.i > 0.0:
      pid.i = max(0.0, pid.i - PID_BLEED_POS * self.dt)
    else:
      pid.i = min(0.0, pid.i + PID_BLEED_NEG * self.dt)
    return True


class BrakeCommandCorrections:
  """tnpb2 corrections to the final braking command."""
  def __init__(self, dt: float):
    self.overshoot = BrakeOvershootLimiter(dt, moderate=OVERSHOOT_MOD_ENABLED)
    self.handover = BrakeHandoverFeedforward(dt)

  def reset(self) -> None:
    self.overshoot.reset()
    self.handover.reset()

  def apply(self, accel_cmd: float, accel_request: float, a_ego_future: float, v_ego: float, stopping: bool, fcw: bool,
            a_ego: float | None = None, relaxed: bool = True, handover: bool = True) -> float:
    # take back braking the car delivers beyond a hard request (never under FCW); the moderate band only in Relaxed
    self.overshoot.update(accel_request, a_ego_future, active=not stopping and not fcw, v_ego=v_ego, a_ego=a_ego,
                          moderate_allowed=relaxed)
    accel_cmd = self.overshoot.apply(accel_cmd)
    # feed-forward the braking the car does not deliver in the low-speed regen hand-over
    self.handover.update(accel_request, v_ego, active=not fcw and handover)
    return self.handover.apply(accel_cmd)

  def condition_pid(self, pid, accel_request: float, v_ego: float) -> bool:
    """called before the stock PID update; True = freeze the integrator this step"""
    return self.handover.condition_pid(pid, accel_request, v_ego)
