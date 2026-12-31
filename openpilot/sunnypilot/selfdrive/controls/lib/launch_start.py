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

   A lead that leaves briskly (owner 2026-12-28: "in eco, when the lead starts from standstill I want the acceleration
   quicker"). 32 launches of 2026-12-25 (7 eco, 25 normal), medians: the plan is 0.66 - 0.86 for the first 5 s in
   either mode, from the lead MPC, while the drive mode's ceiling is 1.3 - 1.9 - the floor above (0.8, gone at 20
   km/h: 0.55 at 3 s) is what the launch runs on, and the lead is 5 km/h faster with the gap going from 4 to 8 m. So
   the floor grows with the speed difference: up to BRISK_DV[0] everything is as before, at BRISK_DV[1] the most it
   asks is FLOOR_MAX_BRISK and it is scaled out to FADE_V_BRISK instead of FADE_V. A lead that only moves up slowly
   gets what it got.

5. CreepUp - the lead moves up a little and stops again (owner 2026-12-19: "when the lead moves only a little I want
   the car to creep after it, moving off smoothly and stopping smoothly, above all in a drive-through lane"; threshold
   "try 4.3"). The MPC is content with anything up to STOP_DISTANCE (6 m) behind a standing lead: route 00000076
   10:10 stood 28 s at 4.9 m, 10:53 at 5.5 m; parts 1 - 4 only act while the lead is moving. So: we stand, the lead
   has moved away by CREEP_MOVED from the closest it was while we stood, and it is CREEP_TRIGGER (4.3 m) or more
   ahead for CREEP_T -> the plan becomes a small speed law towards CREEP_TARGET:
     v_des = min(CREEP_V_MAX, sqrt(2 * CREEP_BRAKE * room)),  a = (v_des - v) / CREEP_TAU, within -CREEP_A_MIN .. CREEP_A_GO
   so 0.8 m of room is a 2.4 kph creep, and the brake at the end stays around -0.35 (StopEndHold then holds it as in
   any stop). It is over when the car stands again at the target, the lead is lost, something jumps in (the gap drops
   by CREEP_JUMP in one step), the rest of the plan brakes harder than CREEP_ABORT_A, or after CREEP_T_MAX. A lead
   that did not move is never approached (owner 2026-11-20: no closing up after a stop), and the next creep needs
   the lead to move again. A lead that drives off is still followed by parts 1 - 4 (the larger request wins).
   Motorcycles (owner 2026-12-25, route 00000095 15:01: "stopped behind motorcycles the car moved again several
   times - can it hold on to the one straight ahead and not move about?"): we stood 3.9 m behind one bike, the radar
   lead flipped more than five times in 15 s between it (3.5 - 4.0 m) and a target at 7.3 - 8.4 m, and each flip to
   the far one read as "the lead moved up": two creeps of +0.40, one ending 2.8 m behind the near bike. So the target
   we stand behind is the closest gap seen while standing, and it has "moved up" only when
     - the gap grew without a step: a step of CREEP_JUMP between two cycles is another target; after a step to a
       farther one nothing is triggered until the radar is back on the near one, and
     - the lead's own measured speed (above LAUNCH_V, the radar's standing noise) accounts for at least CREEP_TRAVEL
       of the growth - a standing target farther away does not.
   A running creep ends on a step in either direction.

6. A launch that the lead takes back (owner 2026-12-31, route 000000c5 11:59:22 bookmark: "crept a tiny bit, then a
   jolt at the stop"). The lead inched: 5.0 -> 5.5 m in a second at 1.0 - 1.4 kph, part 2 let go (0.3 m/s for T_ON)
   and part 4 asked +0.70; 0.6 s later the lead read 0.8 kph, the floor ended and the plan was a stop again. The
   brake was gone and +0.7 .. +0.8 had been sent for 0.5 s, so the car was rolling (accelerometer +0.12 m/s^2 for a
   second, too slow for the wheel speeds and under one encoder step) when the brake came back at -0.25 .. -0.44: 0.46
   m/s^2 of deceleration for 0.1 s and a rebound - the jolt. Same route 11:59:49, 4.2 m behind the same car: +0.67.
   Backup 2026-12-29 / 30 plus today, 72 launches behind a lead: 8 taken back within 3 s, 5 of them a frame or two
   long with the real launch right behind, 3 with the car set rolling and caught (0.45 - 0.67 m/s^2).
   The lead's speed at the moment of letting go does not tell them apart (0.30 - 0.35 m/s here; 7 launches that went
   on to 5 - 8 kph began the same, and asking for 0.5 m/s costs the others 0.10 s median, 0.49 s at the 90th
   percentile), and a rolling car cannot be stopped without a nod. So the launch is not taken back when there is
   room: the lead stands again while we still read standing, on the same target (no step in the gap, as in part 5)
   and CREEP_TRIGGER or more ahead -> CreepUp takes the car on to its usual place behind the lead, at its own pace
   and with its own soft stop. That is what part 5 is for; only its proof that the lead moved (CREEP_MOVED,
   CREEP_TRAVEL) is replaced by part 2's. Closer than CREEP_TRIGGER nothing changes.
"""
import numpy as np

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
BRISK_DV = [0.5, 1.5]          # m/s the lead is faster than we are: as before -> the brisk numbers. We start ~1.1 s
                               # after the lead, so a lead at 0.5 m/s^2 stays ~0.5 ahead in speed, one at 1.4 m/s^2 ~1.5
FLOOR_MAX_BRISK = 1.2          # m/s^2
FADE_V_BRISK = 30.0 / 3.6      # m/s
GAP_MIN = 2.3            # m: no floor towards a lead this close
CLOSING_V = -0.25        # m/s: we are clearly faster than the lead - done
T_MAX = 8.0              # s

CREEP_TRIGGER = 4.3      # m: the lead must be at least this far ahead (owner 2026-12-19)
CREEP_MOVED = 0.5        # m it must have moved away from the closest gap while we stood
CREEP_T = 0.3            # s both must hold
CREEP_TARGET = 3.9       # m the speed law aims at; the brake's delay takes the car on to 3.2 - 3.5 m (sim)
CREEP_V_MAX = 4.0 / 3.6  # m/s
CREEP_BRAKE = 0.35       # m/s^2: the decel the approach speed is planned for
CREEP_TAU = 0.8          # s
CREEP_A_GO = 0.40        # m/s^2: enough for the hybrid to let go of the brake and roll
CREEP_A_MIN = -0.60      # m/s^2
CREEP_JUMP = 1.0         # m: a step this large in the gap is another target
CREEP_TRAVEL = 0.4       # share of the gap's growth that the lead's own measured speed must account for
CREEP_ABORT_A = -1.0     # m/s^2: the rest of the plan brakes this hard - not our business any more
CREEP_T_MAX = 15.0       # s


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


class CreepUp:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.gap_min: float | None = None  # the closest the lead was while we stood: the target we stand behind
    self.gap_last: float | None = None
    self.other = False                 # the radar is on another, farther target than the one we stand behind
    self.travel = 0.0                  # m the lead itself was measured to move since gap_min
    self.t_trig = 0.0
    self.t_active: float | None = None
    self.gap_prev = 0.0
    self.moved = False                 # the car has rolled during this creep

  def take_over(self, gap: float) -> bool:
    """a launch behind this lead has just been given up because it stands again: creep on to it, if it is the target
    we stood behind and far enough ahead"""
    if self.t_active is not None or self.other or gap < CREEP_TRIGGER:
      return False
    self.t_active, self.gap_prev, self.moved = 0.0, gap, False
    return True

  def _standing(self, gap: float, v_lead: float) -> bool:
    """we stand: has the target we stand behind moved up?"""
    if self.gap_last is not None and abs(gap - self.gap_last) >= CREEP_JUMP:
      self.other = gap > self.gap_last  # a step in the gap is another target, not a lead that moved
    self.gap_last = gap
    if self.other:
      return False
    if self.gap_min is None or gap < self.gap_min:
      self.gap_min, self.travel = gap, 0.0
    if v_lead > LAUNCH_V:
      self.travel += v_lead * self.dt
    grown = gap - self.gap_min
    return gap >= CREEP_TRIGGER and grown >= CREEP_MOVED and self.travel >= CREEP_TRAVEL * grown

  def update(self, v_ego: float, lead, a_target: float) -> float | None:
    """the plan's acceleration while creeping up, or None"""
    if lead is None or not lead.present:
      self.reset()
      return None
    gap = lead.dRel
    if self.t_active is None:
      if v_ego >= V_EGO:
        self.reset()
        return None
      self.t_trig = self.t_trig + self.dt if self._standing(gap, lead.vLead) else 0.0
      if self.t_trig < CREEP_T:
        return None
      self.t_active, self.gap_prev, self.moved = 0.0, gap, False
    self.t_active += self.dt
    jumped = abs(self.gap_prev - gap) >= CREEP_JUMP  # another target, nearer or farther
    self.gap_prev = gap
    self.moved |= v_ego >= V_EGO
    room = gap - CREEP_TARGET
    if (jumped or a_target < CREEP_ABORT_A or self.t_active > CREEP_T_MAX or v_ego > 2.0 * CREEP_V_MAX or
        (self.moved and v_ego < V_EGO and room < 0.3) or (not self.moved and room < 0.3)):
      self.reset()
      self.gap_min = self.gap_last = gap  # the next creep needs the lead to move again
      return None
    v_des = min(CREEP_V_MAX, (2.0 * CREEP_BRAKE * max(room, 0.0)) ** 0.5)
    return min(max((v_des - v_ego) / CREEP_TAU, CREEP_A_MIN), CREEP_A_GO)


class LaunchStart:
  def __init__(self, dt: float):
    self.dt = dt
    self.t = 0.0
    self.t_floor: float | None = None  # s since the launch, while the floor is active
    self.creep_up = CreepUp(dt)
    self.creep_a: float | None = None

  def update(self, should_stop: bool, v_ego: float, lead, a_target: float) -> bool:
    if v_ego < V_EGO and lead is not None and lead.present and lead.vLead > LEAD_V:
      self.t += self.dt
    else:
      self.t = 0.0
    if self.t_floor is not None and v_ego < V_EGO and lead is not None and lead.present and lead.vLead < LEAD_V:
      self.creep_up.take_over(lead.dRel)  # the lead that drew us off stands again: creep up to it, do not brake the roll
    self.creep_a = self.creep_up.update(v_ego, lead, a_target)
    if self.t >= T_ON - 1e-6 and a_target > 0.0:
      if self.t_floor is None:
        self.t_floor = 0.0
      return False
    return should_stop and self.creep_a is None

  def floor(self, a_target: float, v_ego: float, lead, a_max: float) -> float:
    """the plan's acceleration during a launch behind a lead that drives off: never less than the launch floor"""
    if self.creep_a is not None:
      a_target = max(a_target, min(self.creep_a, max(a_max, 0.0)))  # the lead moved up a little: creep after it
    if self.t_floor is None:
      return a_target
    self.t_floor += self.dt
    if lead is None or not lead.present or lead.vLead < LEAD_V or lead.dRel < GAP_MIN or lead.vRel < CLOSING_V or self.t_floor > T_MAX:
      self.t_floor = None
      return a_target
    dv = lead.vLead - v_ego
    fade_v = float(np.interp(dv, BRISK_DV, [FADE_V, FADE_V_BRISK]))
    if v_ego >= fade_v:
      self.t_floor = None
      return a_target
    if a_target <= 0.0:
      return a_target
    floor_max = float(np.interp(dv, BRISK_DV, [FLOOR_MAX, FLOOR_MAX_BRISK]))
    want = min(max(dv / T_MATCH, FLOOR_MIN), floor_max, max(a_max, 0.0))
    return max(a_target, want * (1.0 - v_ego / fade_v))
