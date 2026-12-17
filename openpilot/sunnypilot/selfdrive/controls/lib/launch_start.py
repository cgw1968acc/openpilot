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

  def update(self, should_stop: bool, v_ego: float, lead, a_target: float) -> bool:
    if v_ego < V_EGO and lead is not None and lead.present and lead.vLead > LEAD_V:
      self.t += self.dt
    else:
      self.t = 0.0
    if should_stop and self.t >= T_ON - 1e-6 and a_target > 0.0:
      return False
    return should_stop
