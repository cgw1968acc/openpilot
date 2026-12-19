# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Follow a lead that drives off at once (owner 2026-12-17, tncrb route 00000047: "this version also starts too slowly, I
want dpcr's follow-the-lead-at-launch setting"). Port of the dragonpilot dpcr branch (cf90de9cf + ab5e076c0), same
constants.

Route 00000047, two launches behind a lead, no pedal (times relative to the lead passing 1 km/h):
  +0.0 s   lead > 1 km/h, we stand 3.4 / 4.4 m behind it; plan source lead0, aTarget +0.00 .. +0.05
  +0.9 s   the plan lets go (shouldStop off, +0.4): the MPC waited for the lead to pull out towards STOP_DISTANCE (6 m)
  +1.5 s   the command sent to the car is positive: the held -2.0 unwinds through carcontroller's 4 m/s^3 limit
  +2.3 s   the car moves

Three parts, as on dpcr:
1. LaunchGap (long_mpc): stopped closer than STOP_DISTANCE and the radar lead has moved away above LAUNCH_V for
   LAUNCH_T (radar noise with both stopped: 99.9 % <= 0.33 m/s, single spikes to 0.6), the lead obstacle is moved out
   by the shortfall to STOP_DISTANCE plus LAUNCH_EXTRA, so the MPC follows the lead's own motion at once. The offset
   fades at LAUNCH_FADE once we move, at LAUNCH_FADE_STOPPED if the lead stops again, and is reset without a lead.
   Nothing changes while the lead is stopped or beyond STOP_DISTANCE.
2. LaunchStart (planner): should_stop is "own speed below 0.3 m/s and target below 0.1"; while we are stopped, a lead
   tracked faster than LEAD_V for T_ON and a positive plan clear it, so the controller starts on the plan's own small
   acceleration. A negative plan still holds.
3. toyota carcontroller (one line there): at standstill the held negative command is released to zero at once when the
   plan lets go - the car does not move, nothing is felt; the drive side keeps the 4 m/s^3 wind-up limit.

4. Launch floor (owner 2026-12-19: "starting from 0, every delay has to be cut to the minimum or to none"). Routes
   00000076 / 78, 17 launches behind a lead, medians from the lead passing 0.3 m/s: +0.21 s the command is positive
   (parts 1 - 3 work), but +1.63 s until the car moves: the plan asks +0.12 after 0.1 s, +0.22 after 0.3 s, +0.30 after
   0.5 s, and the hybrid does not leave on that. The two launches where the plan asked +0.55 after 0.3 s moved 0.9 s
   after the first positive command, the others 1.2 - 1.7 s. So once LaunchStart has let go, a positive plan is at
   least floor = (lead speed - own speed) / T_MATCH, between FLOOR_MIN and FLOOR_MAX, never above the drive mode's
   own ceiling, scaled out linearly to FADE_V. Numbers: tncr1 lead_start_assist.py, road-tested there since
   2026-10-22. It ends when the lead stands again, is lost or inside GAP_MIN, when we are faster than the lead, at
   FADE_V or after T_MAX; a plan that brakes (a_target <= 0: the model, a cut-in) is never lifted.
"""
LAUNCH_V = 0.25             # m/s
LAUNCH_T = 0.15             # s
LAUNCH_FADE = 0.5           # m/s
LAUNCH_FADE_STOPPED = 2.0   # m/s
LAUNCH_EGO_V = 0.3          # m/s: "we are stopped"
LAUNCH_EXTRA = 0.5          # m beyond the gap we stopped at, so a lead creeping off slowly is followed at once

LEAD_V = 0.3     # m/s
T_ON = 0.2       # s the lead must be tracked faster than LEAD_V
V_EGO = 0.3      # m/s: "we are stopped" (as should_stop)

T_MATCH = 0.5            # s: the floor asks for the speed difference to the lead within this time ...
FLOOR_MIN = 0.5          # m/s^2 ... at least this ...
FLOOR_MAX = 0.8          # m/s^2 ... and at most this
FADE_V = 20.0 / 3.6      # m/s: the floor is scaled from full at 0 to nothing here
GAP_MIN = 2.3            # m: no floor towards a lead this close
CLOSING_V = -0.25        # m/s: we are clearly faster than the lead - done
T_MAX = 8.0              # s


class LaunchGap:
  def __init__(self, dt: float, stop_distance: float):
    self.dt = dt
    self.stop_distance = stop_distance
    self.t = 0.0
    self.offset = 0.0

  def update(self, lead, v_ego: float) -> float:
    """m to add to the lead position the MPC sees"""
    if not lead.present:
      self.t, self.offset = 0.0, 0.0
      return 0.0
    if v_ego < LAUNCH_EGO_V and self.offset == 0.0:
      self.t = self.t + self.dt if lead.vLead > LAUNCH_V else 0.0
      if self.t >= LAUNCH_T and lead.dRel < self.stop_distance:
        self.offset = self.stop_distance - lead.dRel + LAUNCH_EXTRA
    elif self.offset > 0.0:
      fade = LAUNCH_FADE_STOPPED if lead.vLead < LAUNCH_V else (LAUNCH_FADE if v_ego >= LAUNCH_EGO_V else 0.0)
      self.offset = max(self.offset - fade * self.dt, 0.0)
      if self.offset == 0.0:
        self.t = 0.0
    return self.offset


class LaunchStart:
  def __init__(self, dt: float):
    self.dt = dt
    self.t = 0.0
    self.t_floor: float | None = None  # s since the launch, while the floor is active

  def update(self, should_stop: bool, v_ego: float, lead, a_target: float) -> bool:
    if v_ego < V_EGO and lead is not None and lead.present and lead.vLead > LEAD_V:
      self.t += self.dt
    else:
      self.t = 0.0
    if self.t >= T_ON - 1e-6 and a_target > 0.0:
      if self.t_floor is None:
        self.t_floor = 0.0
      return False
    return should_stop

  def floor(self, a_target: float, v_ego: float, lead, a_max: float) -> float:
    """the plan's acceleration during a launch behind a lead that drives off: never less than the launch floor"""
    if self.t_floor is None:
      return a_target
    self.t_floor += self.dt
    if (lead is None or not lead.present or lead.vLead < LEAD_V or lead.dRel < GAP_MIN or lead.vRel < CLOSING_V or
        v_ego >= FADE_V or self.t_floor > T_MAX):
      self.t_floor = None
      return a_target
    if a_target <= 0.0:
      return a_target
    want = min(max((lead.vLead - v_ego) / T_MATCH, FLOOR_MIN), FLOOR_MAX, max(a_max, 0.0))
    return max(a_target, want * (1.0 - v_ego / FADE_V))
