# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL

# End-force limit - the owner's end-of-stop rule (2026-10-14 evening, "remember it forever"): the request at the 0 km/h
# stop is always -0.30 (or -0.28), never firmer; a safe, effective stop does all its force modulation ABOVE 2 km/h;
# "if the MPC asks for more than this, always override it". Evidence: route 0000015a 18:51:26 (engaged at 7 km/h behind
# a stopped lead 4 m ahead) stopped at -0.46 with the car at -1.5..-1.9 m/s^2 - "the last moment too strong"; route
# 0000015c 19:35:40 stopped at -0.34.
# So this is the LAST stage of the request (after the stop-gap hold/close, creep-stall guard and boost): below V_LINE the
# request may not be firmer than a line in speed from what it was at V_LINE (a_line) down to END_ACCEL at 0 km/h.
# Lighter is always passed. No exceptions. Once the wheels stop, the request continues from where the line left it and
# may only firm up at HOLD_RATE into whatever holds the car (the standstill hold), so the stop itself has no step.
# Safety valve: if below V_LINE the car is not slowing (aEgo above STALL_A for STALL_T while still rolling above
# STALL_V - the hybrid's creep torque can beat a light request), the line is let go and re-anchored at the current speed
# and request once it slows again: a stall is not "the stop", and it still ends on -0.30 at 0 km/h.
V_LINE = 2.0 / 3.6     # m/s
# dppb (Corolla Altis Hybrid), owner 2026-11-20 on 5b4952184: "the very end still jolts every time. Why not hold -0.32 at the
# very end? The stop itself must RELEASE the brake, never add force." Route 000001dd 22:43:32: -0.91 still asked at 4.6 km/h,
# -0.43 at 1.7, -0.35 at 0 - with the Altis's 0.5 s answer at that speed the car was still at -0.62 at 1.7 km/h.
# The end is now -0.32, held flat from 2 km/h to the stop, and the line above it is lighter so the car has released
# to it before the last second.
END_ACCEL = -0.32      # m/s^2 at 0 km/h. tncr (Corolla Cross): -0.35 -> -0.34 (owner 2026-10-15 evening, "0.01 lighter");
                       # -0.35 was the Cross stop template (stopped at
                       # 800-840 N, no nod); the Altis rule above is -0.30 and stays so on tnpb3
HOLD_RATE = 1.5        # m/s^3: after the stop, toward the standstill hold (0.5 until dpcr 2026-11-08, see POST_*)
# dpcr, owner 2026-11-08 ("analyse it" - after two stops tonight the car moved again): route 000000f3 23:58:49.6 the
# car stopped on -0.35, the hold firmed at 0.5 m/s^3 (-0.44 after 0.25 s), then the body's rebound plus the hybrid's
# creep rolled it forward (+0.9..+1.05 m/s^2, standstill flag off at 0.45 km/h); the ceiling below 3 km/h put the
# request straight back to -0.35 and the car crept 0.7 m at 1.2 km/h for 2 s before stopping again (route f0 23:09:50
# the same, 0.9 m). AFTER the stop (owner rule 0 covers the force before it): the hold firms at HOLD_RATE 1.5 (-0.34 ->
# -1.2 in ~0.6 s), and for POST_T after the first standstill a roll under POST_V counts as still standing - the hold
# keeps firming instead of dropping back to the end ceiling. A launch (request >= 0) ends it at once.
POST_T = 2.0           # s after the first standstill of a stop
POST_V = 2.0 / 3.6     # m/s: a rebound / creep below this is still the stop
# dpcr, owner 2026-11-09 (route 00000000--41925a5692 13:00:17 bookmark: "at the stop point the force suddenly grows -
# the instant of stopping must never get more brake"): with HOLD_RATE 1.5 starting on the first standstill frame the
# request went -0.35 -> -0.45 (stop) -> -0.57 (+0.1 s) -> -0.83 (+0.3) -> -1.20 (+0.7) while the body rebounded (aEgo
# -1.12 -> +0.08); 13:28 / 13:36 the same (-0.36 -> -0.86 in 0.3 s). Owner: "the instant of the stop -0.34". So the
# stop SETTLES first: from the first standstill the request is never firmer than the end value (END_ACCEL, plus the
# approved downhill extra) until the body has settled (|aEgo| < SETTLE_A after SETTLE_MIN, at most SETTLE_MAX), and only
# then firms at HOLD_RATE into the standstill hold. The 11-08 protection stays and acts on what really happens: if the
# wheels roll again during the settle (the standstill flag drops - the wheel-pulse creep; a rebound keeps it set, 13:00
# +0.06 s: vEgo -0.16, flag 1), the settle ends at once and the hold firms at HOLD_RATE as before.
SETTLE_MIN = 0.5       # s
SETTLE_MAX = 1.0       # s
SETTLE_A = 0.1         # m/s^2: |aEgo| below this = the body has settled
# tncr (Corolla Cross), owner 2026-10-15 evening after route 00000073 17:16:08 (a stop that ended with 4120 N at
# 2.7 km/h and -1.67 m/s^2 still on the car as the wheels stopped - the jolt): 'the car must, without exception, stop
# on a force that cannot jolt; the end must ease smoothly down to -0.34 at 0 km/h; 5 km/h may still need a firm brake'.
# So besides the anchored line below V_LINE there is a FIXED ceiling line from CEIL_V down to END_ACCEL at 0 km/h that
# nothing may exceed while the car moves (the roll guard included - controlsd no longer bypasses this stage): -2.0 at
# 5 km/h, -1.34 at 3, -1.0 at 2, -0.67 at 1, -0.34 at 0. An ordinary stop (END curve -0.65 at 5 km/h) never touches
# it; only the hold / guard / boost extras are capped. From 5 km/h at -2.0 (~2800 N) the pressure has to come off at
# ~2000 N/s to follow the line; the Cross released 4120 -> 1400 N in 0.4 s on 17:16:07 (~6800 N/s), so it can.
# Owner, same evening, on 17:16:07.8-08.0 (sent -0.71 at 1.0 km/h, the car stood with -1.67): "the cap for the last
# 1-0 km/h must be below -0.6, best stay at -0.34; at 07.8 the sent -0.71 should already have been back below -0.4; the
# gap was still 2.2 m, so a lighter force was allowed". So the ceiling is a table, not a straight line: -2.0 at 5 km/h,
# -1.2 at 3, -0.60 at 2, -0.38 at 1, -0.34 at 0 (1.4 km/h -0.47, 0.5 km/h -0.36). Note the -1.67 on 17:16 was not a
# request: the request was already -0.75 -> -0.37 over the last 1.4 km/h; it was the pressure left from the 4120 N
# spike at 2.7 km/h (the guard, now capped at 3 km/h to -1.2 ~ 1700 N) that the PCM could not release in 0.3 s.
# tncr 2026-10-22, owner after ed30444a37 (sim of a stop: -0.39 at 3, -0.45 at 2, -0.38 at 1 km/h): "3 km/h -0.37, 2 km/h
# -0.37, 1 km/h -0.36, 0 km/h -0.34 - put it in, I want to see the effect". The ceiling below 3 km/h is now that line
# (was -1.2 / -0.60 / -0.38 / -0.34); 3 -> 5 km/h still opens to -2.0. A ceiling only: a lighter request stays lighter
# (item 0 - nothing raises the force before the stop).
CEIL_BP = [0.0, 1.0 / 3.6, 2.0 / 3.6, 3.0 / 3.6, 5.0 / 3.6]  # m/s
# dppb 11-21: the owner's own manual end (16 three-bookmark stops: -0.85 at 3 km/h, -0.70 at 2, -0.50 at 1, ~-0.5 kept to the
# wheel stop); was -0.32 / -0.32 / -0.44 / -0.44
CEIL_A = [-0.32, -0.40, -0.52, -0.65, -2.0]                 # m/s^2 (CEIL_A[0] must equal END_ACCEL)
# dppb (Corolla Altis Hybrid, 2026-11-20, first drive on the dpcr stack, routes 000001da/db): dpcr's -0.36 / -0.37 /
# -0.37 at 1 / 2 / 3 km/h does not hold the Altis after the release that leads to it. 19:25:50: -1.32 sent at 4.9 km/h,
# -0.36 from 1.35 km/h on - the car SPED UP 1.27 -> 1.87 km/h and rolled from 3.77 m to 1.92 m in 3 s before it stopped
# with a nod; 19:24:22 (2.52 m), 19:13:00 (2.56 m) and 19:26:21 the same - 5 of the 9 stops of the drive. Stop
# scorecard (151 dppb stops): a command of -0.42 or firmer at 1.6 km/h failed to slow the car in 2 % of the stops,
# -0.30..-0.42 in 43 %. So 1-3 km/h is -0.42 / -0.44 / -0.44 on the Altis; the last km/h still eases to -0.34.
CEIL_V = CEIL_BP[-1]
CEIL_TOP = CEIL_A[-1]
STALL_V = 0.5 / 3.6    # m/s
STALL_A = -0.1         # m/s^2
STALL_T = 0.3          # s



# Downhill end braking (tncr, Corolla Cross, owner 2026-10-25, approved as an exception to item 0: "below 30 km/h, stopping on a
# downhill, add a little force step by step with the slope angle; start with 0.01 per degree"). The request AND every
# ceiling above (the end value -0.34 at 0 km/h included) move firmer by the same small amount, so the shape of the stop is
# unchanged and only its level follows the grade; flat roads and uphills are untouched. Pitch: calibrated pose (rad,
# + = nose up); standing on the flat both cars read +0.2..+1.6 deg (Altis routes 173-175 standstill p50 0.2-1.1, Cross
# route a3 stops p50 1.1; auto_brake_hold.FLAT_PITCH_DEG 1.0 from Altis routes ec/ee/f2), so downhill degrees count from
# +1.0 with a 0.5 deg dead band for the road crown and the nose dip under braking. 1 deg of grade is ~0.17 m/s^2 of
# gravity; 0.01 per degree is a first small step.
SLOPE_GAIN = 0.01             # m/s^2 per degree of downhill
SLOPE_FLAT_PITCH_DEG = 1.0    # deg
SLOPE_DEADBAND_DEG = 0.5      # deg
SLOPE_MAX = 0.10              # m/s^2 (reached at ~10.5 deg downhill)
SLOPE_V_BP = [25.0 / 3.6, 30.0 / 3.6]  # m/s: full below 25 km/h, none from 30 (no step at 30)
SLOPE_V_W = [1.0, 0.0]
SLOPE_A_BP = [-0.10, 0.0]     # m/s^2: only on a braking request (fades in from 0 to -0.1, cruise near 0 untouched)
SLOPE_A_W = [1.0, 0.0]


# Dynamic end (tncr, owner 2026-10-28, route 000000bb 09:17:46): the fixed ceiling above cut the request -2.26 -> -0.38
# in 0.4 s between 5.4 and 2.4 km/h while the stopped lead was only 2.5 m ahead (the plan still asked -1.3 .. -1.06); the
# brake let go, the hybrid's creep beat -0.37 (aEgo +0.17) and rolled the car from 2.1 to 1.3 m until the owner braked.
# Owner: the mid phase must blend smoothly into the end, never let go suddenly; only DYNAMIC handling, and ordinary soft
# stops must not change. So the ceiling (and the anchored line) may hold firmer than the table only by what the CURRENT
# state needs: (1) END_NEED - the constant decel that still stops END_GAP_MIN short of a stopped lead from the present
# speed and gap (it shrinks to nothing as the car slows with room to spare, so the end still tapers to END_ACCEL; it
# grows if the car creeps toward the lead); (2) whatever the ceiling / line cuts comes off as a ramp, never a step: at
# END_RELEASE_RATE, or faster when needed so that it is back on the end value just as the wheels stop (the remaining
# excess over the time to stop at the present decel) - the owner's own template (route bb 09:19:40-44, 3 bookmarks)
# releases the same way: -2.2 at 12 km/h, -1.5 at 9, -1.1 at 6, -1.0 at 3, -0.8 at 1.5, ~850 N at the stop, a steady
# 0.4-1.5 m/s^3 with no dip. Firming for (1) is at most END_FIRM_RATE. An ordinary stop arrives at ~-0.6..-0.7 and the
# table takes it to -0.37 over ~0.5 s anyway (09:21:53: 0.74 m/s^3): nothing changes there (C4 sim regression over 23
# stops: max difference 0.00-0.02 on the ordinary ones).
END_GAP_MIN = 2.0          # m: the closest a stop may end (owner: 2 m allowed when it is urgent)
END_LEAD_V_STOPPED = 1.0   # m/s: the lead counts as stopped below this
END_NEED_D_MIN = 0.3       # m: the gap left for the need never taken below this (no division blow-up)
END_NEED_MAX = 1.5         # m/s^2
END_RELEASE_RATE = 2.0     # m/s^3: how fast the held brake may come off
# dppb (Corolla Altis Hybrid, 2026-11-20): the Altis brake under-delivers after a fast release at low speed (stop
# scorecard, 18 of 151 stops: command -1.06 at 3 km/h -> -0.40 at 1.6 km/h, then the car creeps on at ~1 km/h for 2-4 s,
# about 1 m; fitted: it happens where command - 0.3 x (what it was eased by in the last 1 s) < 0.10). The Cross does not
# (it released 4120 -> 1400 N in 0.4 s, see above), so dpcr lets a cut request come off at 2.0 m/s^3, or faster when
# that is what it takes to be back on the end value as the wheels stop. On the Altis that release is the creep
# (closed-loop sim of the dpcr stack on the Altis plant: 41 % of the stops, 1.3 m closer): END_RELEASE_RATE 0.5 with
# END_RELEASE_TO_STOP False ends such a stop a little firm instead (sim, random car response: closest 5 % of the stops
# 1.23 -> 1.72 m, but the felt decel at the stop of the firmest 10 % -0.62 -> -1.11). The owner's order is smooth first
# (2026-11-20), so dppb keeps dpcr's release for the road test; the slow release stays available here.
END_RELEASE_TO_STOP = True
END_FIRM_RATE = 1.0        # m/s^3: how fast it may build (a creep toward the lead)
END_DECEL_MIN = 0.3        # m/s^2: the decel assumed for the time to stop when the car is barely slowing


def end_need(v_ego: float, lead_d: float | None, lead_v: float | None) -> float:
  """the brake (m/s^2, >= 0) the present state needs to stop END_GAP_MIN short of a stopped lead; 0 without one"""
  if lead_d is None or lead_v is None or not math.isfinite(lead_d) or lead_v > END_LEAD_V_STOPPED or v_ego <= 0.0:
    return 0.0
  return min(v_ego ** 2 / (2.0 * max(lead_d - END_GAP_MIN, END_NEED_D_MIN)), END_NEED_MAX)


def downhill_extra(pitch: float | None, v_ego: float, accel: float) -> float:
  """extra braking (m/s^2, >= 0) for the grade; 0 on the flat, uphill, above 30 km/h or without a braking request"""
  if pitch is None or not math.isfinite(pitch) or accel >= 0.0:
    return 0.0
  deg = SLOPE_FLAT_PITCH_DEG - math.degrees(pitch) - SLOPE_DEADBAND_DEG
  if deg <= 0.0:
    return 0.0
  w = float(np.interp(v_ego, SLOPE_V_BP, SLOPE_V_W)) * float(np.interp(accel, SLOPE_A_BP, SLOPE_A_W))
  return min(SLOPE_GAIN * deg, SLOPE_MAX) * w
# The release at the very end (dppb, Altis; owner 2026-12-16). Routes 000001fc..00000203 on b14e6e058, 14 system stops,
# felt decel from the accelerometer (forward axis minus its value at rest): the stops that arrive straight at the stop
# point ("A", 7) are felt at -0.46..-0.63 in the last half second in 5 of 7 (his single bookmark 09:47:28: -0.46, a nod),
# those that roll in at ~1.3 km/h ("B", 5; his triple / double / triple bookmarks) at -0.11..-0.26. The request was
# already down to -0.23..-0.35 for the whole last second of every A stop: the eased end line (-0.65 at 3 km/h ..
# -0.32 at 0) spreads the release over the last 1.5 s and the car is still at ~-0.5 when the wheels stop.
# Owner: "the release is not to come earlier - it belongs in the last ~0.2 s of the stop; I have always asked for the
# very, very end" -> "why not release when the wheel readings are nearly at the stop?" -> "if the release then still
# has a time gap, let us tune that gap until the brake comes off at exactly the right moment".
# So: from the wheel speed and the present decel the time to the stop is v / -a; when it is down to REL_LEAD_T (the
# brake answers ~0.5 s late below 3 km/h, 0.3-0.7 s, so 0.7 s puts the FELT release in the last ~0.2 s) the ceiling
# opens to REL_A at REL_RATE - one release, at the end. It is kept until REL_AFTER_T after the wheels read 0 (the car
# really stands 0.2-0.6 s after that reading) and then the end value END_ACCEL is put back at END_FIRM_RATE for the
# settle and the hold, as before. Not when the dynamic end is holding firmer (the stop is short), not behind a lead
# closer than REL_GAP_MIN, and given up after REL_MAX_T if the wheels still turn (a car that does not stop).
# REL_LEAD_T is the number to tune on the road (and REL_A, the depth).
# 2026-12-16 11:07-11:13, first road drive (route 00000204, c4fa3adc4), owner: "still no good, worse than before; it
# seems it cannot work without the end being held flat". Two system stops, both of the rolling kind:
#  - 11:11:19: the request fell from -0.68 sent at 2 km/h to -0.36 by 1.5 km/h, the car floated on at 1.0 -> 0.65 km/h
#    for 1.2 s (decel 0.13, so "time to the stop" was never 0.7 s) and the release only came 0.1 s before the wheels
#    stopped - not felt. Then -0.15 could not hold the hybrid's creep torque: 0.7 s after the stop the car rolled on
#    (1.0 km/h, +1.3 m/s^2), the re-roll guard stepped to -0.6 and it stopped a second time at -0.9 - a second, hard stop.
#  - 11:13:13: 3 s at 1.3-1.55 km/h on -0.28 (no decel), then -0.45; the release came 0.3 s before the wheel stop
#    (again too late to be felt) and the stop itself was at -0.5..-0.6.
# So: off. The timing from v / -a only holds when the decel is steady to the end (it is not while the end eases and
# the car floats), and a released value below what holds the creep torque must not be kept after the wheels stand.
REL_ENABLED = False
REL_LEAD_T = 0.7            # s before the predicted wheel stop
REL_A = -0.15               # m/s^2 the ceiling opens to
REL_RATE = 2.0              # m/s^3
REL_V_MAX = 2.5 / 3.6       # m/s: only at the very end
REL_DECEL_MIN = 0.15        # m/s^2: the car must really be stopping
REL_AFTER_T = 0.4           # s after the wheels read 0
REL_MAX_T = 1.0             # s from the release: wheels still turning -> back to the end value
# owner 2026-12-16: "no release closer than 2.5 m; I accept a smooth stop ending a little closer - do not fix it at
# 3 m" (3.0 in the first cut)
REL_GAP_MIN = 2.5           # m


class EndForceLimit:
  def __init__(self):
    self.reset()

  def reset(self):
    self.a_line = None   # request at the line's anchor (crossing V_LINE, or the end of a stall)
    self.v_line = V_LINE # speed at the anchor
    self.out = None      # last limited output (None = not limiting)
    self.stall_t = 0.0
    self.sent = None     # last output while moving (for END_RELEASE_RATE / END_FIRM_RATE)
    self.holding = False # the dynamic end is holding firmer than the ceiling / line
    self.post_t = None   # time since the first standstill of this stop (None = not stopped yet)
    self.settle = False  # the stop is settling: no firmer than the end value yet
    self.rel = None      # the release at the very end: None (armed) / 'open' / 'close' / 'used'
    self.rel_t = 0.0
    self.rel_still_t = 0.0
    self.rel_out = 0.0

  def update(self, accel: float, v_ego: float, standstill: bool, long_active: bool, a_ego: float = -1.0,
             pitch: float | None = None, lead_d: float | None = None, lead_v: float | None = None) -> float:
    """pitch: calibrated pose, rad, + = nose up (downhill end braking, see downhill_extra). lead_d / lead_v: radar lead
    (None without one) for the dynamic end (END_*)"""
    if not long_active or accel >= 0.0:
      self.reset()
      return accel
    limited = self._limited(accel, v_ego, standstill, a_ego, pitch, lead_d, lead_v)
    return self._release(limited, accel, v_ego, standstill, a_ego, pitch, lead_d)

  def _release(self, limited: float, accel: float, v_ego: float, standstill: bool, a_ego: float, pitch: float | None,
               lead_d: float | None) -> float:
    """the release at the very end (REL_*): never firmer than `limited`"""
    if not REL_ENABLED or self.rel == 'used':
      return limited
    if self.rel is None:
      near = (not standstill and self.post_t is None and 0.0 < v_ego <= REL_V_MAX and a_ego <= -REL_DECEL_MIN
              and v_ego / -a_ego <= REL_LEAD_T)
      if not near or self.holding or (lead_d is not None and lead_d < REL_GAP_MIN):
        return limited
      self.rel, self.rel_t, self.rel_still_t, self.rel_out = 'open', 0.0, 0.0, limited
    self.rel_t += DT_CTRL
    self.rel_still_t = self.rel_still_t + DT_CTRL if standstill else 0.0
    if self.rel == 'open' and (self.rel_still_t >= REL_AFTER_T or (not standstill and self.rel_t >= REL_MAX_T) or self.holding):
      self.rel = 'close'
    if self.rel == 'close':
      # back to the end value (or to what is asked, if lighter) at END_FIRM_RATE; then the usual settle / hold
      self.rel_out = max(limited, self.rel_out - END_FIRM_RATE * DT_CTRL)
      if self.rel_out <= limited + 1e-6:
        self.rel = 'used'  # once per stop (reset() re-arms it)
        return limited
      return self.rel_out
    target = REL_A - downhill_extra(pitch, v_ego, accel)
    self.rel_out = max(limited, min(target, self.rel_out + REL_RATE * DT_CTRL))
    return self.rel_out

  def _limited(self, accel: float, v_ego: float, standstill: bool, a_ego: float = -1.0,
               pitch: float | None = None, lead_d: float | None = None, lead_v: float | None = None) -> float:
    if standstill and self.post_t is None:
      self.post_t, self.settle = 0.0, True
    if self.post_t is not None:
      self.post_t += DT_CTRL
      if not standstill:
        self.settle = False  # the wheels roll again: no more waiting, the hold firms now (11-08)
      if not standstill and (v_ego > POST_V or self.post_t > POST_T):
        self.post_t, self.settle = None, False
      else:
        standstill = True  # a rebound / creep right after the stop is still the stop: keep the hold firming
    if standstill:
      self.sent, self.holding = None, False
      if self.settle:
        if self.post_t >= SETTLE_MAX or (self.post_t >= SETTLE_MIN and abs(a_ego) < SETTLE_A):
          self.settle = False
        else:
          # the instant of the stop and the body's settle: never firmer than the end value (owner 11-09)
          self.out = max(accel, END_ACCEL - downhill_extra(pitch, v_ego, accel))
          return self.out
      return self._update(accel, v_ego, standstill, a_ego, pitch)
    want = accel - downhill_extra(pitch, v_ego, accel)
    out = self._update(accel, v_ego, standstill, a_ego, pitch)
    need = end_need(v_ego, lead_d, lead_v)
    if out > want:  # the ceiling / line cut the request: never drop it in a step, and hold what the state needs
      held = min(out, -need)
      if self.sent is not None:
        # release just fast enough to be back on the end value as the wheels stop (time to stop at the present decel)
        t_stop = max(v_ego / max(-a_ego, END_DECEL_MIN), DT_CTRL)
        rate = max(END_RELEASE_RATE, (END_ACCEL - self.sent) / t_stop) if END_RELEASE_TO_STOP else END_RELEASE_RATE
        held = float(np.clip(held, self.sent - END_FIRM_RATE * DT_CTRL, self.sent + rate * DT_CTRL))
      held = max(want, held)
      self.holding = held < out - 1e-3
      if self.holding:
        out = self.out = held  # the standstill hold then continues from what was really sent
    else:
      self.holding = False
    self.sent = out
    return out

  def _update(self, accel: float, v_ego: float, standstill: bool, a_ego: float, pitch: float | None) -> float:
    # downhill (owner-approved exception to item 0): the request and every end value below sit `extra` firmer
    extra = downhill_extra(pitch, v_ego, accel)
    accel -= extra
    end_accel = END_ACCEL - extra

    if standstill:
      if self.out is None:
        return accel
      self.out = max(accel, self.out - HOLD_RATE * DT_CTRL)
      if self.out <= accel + 1e-6:
        self.out = None
        return accel
      return self.out

    ceil_in = accel
    if v_ego <= CEIL_V:  # the fixed ceiling line (never firmer, whatever asked for it)
      ceil = float(np.interp(max(v_ego, 0.0), CEIL_BP, CEIL_A)) - extra
      if accel < ceil:
        accel = ceil
    if v_ego >= V_LINE:
      self.a_line, self.v_line, self.out, self.stall_t = accel, V_LINE, None, 0.0
      self.out = accel if accel > ceil_in else None
      return accel

    self.stall_t = self.stall_t + DT_CTRL if (v_ego > STALL_V and a_ego > STALL_A) else 0.0
    if self.a_line is None or self.stall_t >= STALL_T:  # braking started below the line, or a stall: anchor here
      self.a_line, self.v_line = accel, max(v_ego, STALL_V)
      if self.stall_t >= STALL_T:
        self.out = None
        return accel
    a_top = min(self.a_line, end_accel)
    floor = end_accel + (a_top - end_accel) * min(max(v_ego, 0.0) / self.v_line, 1.0)
    if accel < floor:
      self.out = floor
      return floor
    self.out = accel if accel > ceil_in else None
    return accel
