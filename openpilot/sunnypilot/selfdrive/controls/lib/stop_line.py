# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
A stop the model makes with no lead ends LINE_MARGIN before the model's own stop point (owner 2026-12-25, Corolla
Cross, route 00000091 bookmark 14:00: "at a red light the system took the white line nearer the junction, not the
nearer line of the motorcycle box - can it take the nearer one?").

The model has no stop-line output (lane lines, road edges, leads, its own plan - nothing across the road), so a line
cannot be chosen. What it does give is where its plan stops: route 91, the owner braked himself at 14.4 kph and stood
1.9 - 2.3 m before the point the model was aiming at. The same was built twice before, on other planners:
dpcr exp_stop_line.py (36872bca / 16ebbe5, 2026-11-08: "stop inside the first white line, not more than 2 m back")
and tncr1 e2e_stop_anchor (ef0ddb3). This is the dpcr design on the chestnut planner.

The stop point, as on dpcr: the model's planned position where its planned speed first drops under STOP_V, kept as a
position on the car's own odometer, median of the last MED_N model frames, frozen once the car is within FREEZE_D
(close in the model re-plans towards the car). The driver's gas clears it; LOST_N frames without a planned stop drop
it.

What is done with it differs from dpcr (there a virtual stopped lead for stop_approach.py, a layer this base does not
have): it shapes the MODEL'S OWN candidate in the planner's 'lowest wins' list, nothing after the planner.
  room  = stop point - LINE_MARGIN - where the car is
  need  = -v^2 / 2 room          the deceleration that stands the car there
  the model's candidate is lowered towards need, by at most EXTRA_MAX, moving at RATE; never raised.
LINE_MARGIN and EXTRA_MAX fade in from V_BP[1] to V_BP[0] (above it the output is the model's own, exactly): above 40 kph the model's point is still 7 - 22 m off (routes 6a, 91),
below 30 kph it is within about a metre.
Standing at the aim, the model would roll on to its own point (dpcr saw 0.7 m of that): while it still plans to stay
(its 10 s plan ends within HOLD_GO of the remembered point) the candidate is held at HOLD_A with should_stop. When its
plan leaves (green light) the hold ends in the same cycle.
Not used: with a lead up to LEAD_FAR beyond the model's stop point (the model plans its stop behind a lead that is
still 15 - 45 m ahead and rolling: a first cut that only excluded a lead nearer than the aim added brake in most
ordinary lead stops of the five backups), on the gas, without a planned stop.
EXTRA_MAX bounds what this can ever add: a stop that cannot be made with it ends a little past the aim, still before
the model's point.
"""
import numpy as np

MAX_X = 80.0        # m: a planned stop farther than this is not used
STOP_V = 0.3        # m/s: the model's planned speed under this marks its stop point
MED_N = 10          # model frames (0.5 s) in the median of the stop position
FREEZE_D = 8.0      # m: closer than this the stop position is frozen
LINE_MARGIN = 2.0   # m before the model's stop point
LOST_N = 20         # frames without a planned stop before the point is dropped (1 s)
V_BP = [30.0 / 3.6, 40.0 / 3.6]  # m/s: all of the margin below, none above
ROOM_MIN = 0.5      # m
EXTRA_MAX = 0.8     # m/s^2 the model's candidate is lowered by at most
RATE = 1.0          # m/s^3
LEAD_FAR = 20.0     # m: a lead up to this far beyond the model's stop point is why it stops - the lead logic's business
V_STAND = 0.3       # m/s
HOLD_A = -0.1       # m/s^2 while standing at the aim
HOLD_GO = 3.0       # m beyond the remembered point the model's plan must reach before the hold ends
ADD_V_BP = [12.0 / 3.6, 15.0 / 3.6]  # m/s: below the first the candidate is not lowered any further, see update()
# Owner 2026-12-30, bookmark 20:59:27 (route 000000bc): the car came down to 1.1 kph, the brake was let go and it
# rolled on at 2 kph for two more seconds before it stood - a stop in two stages. The hold above only begins under
# V_STAND (0.3 m/s = 1.08 kph); a car that arrives at the aim a little faster than that got the model's own request
# again, and the model rolls on to its own point. So the same hold also begins while the car is still rolling, once
# it is within ROOM_MIN of the aim and slower than V_ARRIVE.
V_ARRIVE = 0.8      # m/s (2.9 kph)
# The same stop, from the rlog (modelV2, read when the device came home): the model itself asked a level -1.45 .. -1.61
# from 31 kph down to 12 kph. Its stop point only appeared at 19.5 kph, 9.6 m ahead; standing 2 m before that from
# 5.4 m/s needs -1.93, so this file added -0.16 at 19.5 kph, -0.35 at 16 kph and -0.47 at 12 kph (plan -2.06) on a
# brake that was already firm - "middle and end too heavy". 2 m out of the last 9.6 m cannot be had gently. So what
# may be added shrinks as the model itself brakes firmer: all of EXTRA_MAX up to FIRM_A[1], FIRM_SHARE of it from
# FIRM_A[0]. Such a stop ends a little past the aim, still before the model's point (smooth before distance).
FIRM_A = [-1.6, -1.0]  # m/s^2 the model asks
FIRM_SHARE = 0.2


class StopLine:
  def __init__(self, dt: float):
    self.dt = dt
    self.odo = 0.0
    self.frame = None
    self.extra = 0.0  # m/s^2 on the model's candidate, <= 0
    self.plan_end = 0.0  # m: where the model's 10 s plan ends
    self.reset()

  def reset(self) -> None:
    self.hist: list[float] = []
    self.stop_pos: float | None = None
    self.lost = 0
    self.planned = False  # the latest model frame plans a stop

  def _ease(self) -> None:
    self.extra = min(self.extra + RATE * self.dt, 0.0)

  def _read(self, model_v2) -> None:
    vx, px = model_v2.velocity.x, model_v2.position.x
    n = min(len(vx), len(px))
    self.plan_end = float(px[n - 1]) if n else 0.0
    x = next((float(px[i]) for i in range(n) if vx[i] < STOP_V), None)
    self.planned = x is not None and x <= MAX_X
    if not self.planned:
      self.lost += 1
      if self.lost >= LOST_N:
        self.reset()
      return
    self.lost = 0
    if self.stop_pos is None or self.stop_pos - self.odo > FREEZE_D:
      self.hist = (self.hist + [self.odo + x])[-MED_N:]
      self.stop_pos = float(np.median(self.hist))

  def update(self, a_model: float, should_stop: bool, v_ego: float, model_v2, gas_pressed: bool,
             lead_gap: float | None) -> tuple[float, bool]:
    """the model's candidate and its should_stop, for a stop that ends LINE_MARGIN before the model's point"""
    self.odo += max(v_ego, 0.0) * self.dt
    if gas_pressed or model_v2 is None:
      self.reset()
      self._ease()
      return a_model + self.extra, should_stop
    frame = getattr(model_v2, 'frameId', None)
    if frame is None or frame != self.frame:
      self.frame = frame
      self._read(model_v2)
    if self.stop_pos is None:
      self._ease()
      return a_model + self.extra, should_stop
    ahead = self.stop_pos - self.odo
    if v_ego < V_STAND:
      self.extra = 0.0
      if self.plan_end > ahead + HOLD_GO:  # the model drives on: so do we, at once
        self.reset()
        return a_model, should_stop
      if lead_gap is None or lead_gap >= ahead + LEAD_FAR:
        return min(a_model, HOLD_A), True
      return a_model, should_stop
    w = float(np.interp(v_ego, V_BP, [1.0, 0.0]))
    room = ahead - LINE_MARGIN * w
    if not self.planned or (lead_gap is not None and lead_gap < ahead + LEAD_FAR):
      self._ease()
      return a_model + self.extra, should_stop
    if room <= ROOM_MIN and v_ego < V_ARRIVE and self.plan_end <= ahead + HOLD_GO:
      return min(a_model + self.extra, HOLD_A), True  # arriving at the aim: stop here, do not roll on to the model's point
    need = -v_ego ** 2 / (2.0 * max(room, ROOM_MIN))
    target = float(np.clip(need - a_model, -EXTRA_MAX * w * float(np.interp(a_model, FIRM_A, [FIRM_SHARE, 1.0])), 0.0))
    add_rate = RATE * float(np.interp(v_ego, ADD_V_BP, [0.0, 1.0]))  # close to the stop: what is there stays or eases
    self.extra += float(np.clip(target - self.extra, -add_rate * self.dt, RATE * self.dt))
    return a_model + self.extra, should_stop
