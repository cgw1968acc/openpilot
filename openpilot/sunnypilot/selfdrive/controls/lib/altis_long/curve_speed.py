"""
dragonpilot (dppb, Corolla Altis; owner 2026-11-11): slow a little for a sharp curve ahead - the smallest amount.

Route 000001a7 21:45:42-51: a left curve tightening to R 65 m was entered at 59 km/h with no slowing at all (dppb has
no curve speed control outside experimental mode); the model wanted 3.1-4.1 m/s^2 of lateral acceleration, the Altis
EPS tops out near 2.7, the torque sat at 1.0 and "Turn Exceeds Steering Limit" ended in a takeover. Owner: "curve
slowing, but only the smallest amount - I do not want to slow much".

The model's predicted path (orientationRate.z and velocity.x over the next PREVIEW_T s) gives the curvature at each
point ahead; the speed that keeps the lateral acceleration at LAT_MAX there, carried back to now with a gentle
PRE_DECEL, is the most the car should be doing now. Only a LOWER cruise target goes to the planner (in front of
cruise_decel, which then slows with its own gentle schedule, ~-0.3..-0.5 m/s^2), never below V_FLOOR, only from
V_ACTIVE up, and it rises again at RISE once the curve is passed. A lead, a stop, the set speed and everything else
are untouched; with a straight road ahead the target is the set speed itself (identical output).

2026-12-16 (owner, route 0000020c 15:56:18-29, two bookmarks: "the car could not stay in the curve, nearly over the
outside line - important, must be fixed"): a left curve of R 77 m taken at 57 km/h; the command reached 3.2 m/s^2,
the steering torque sat at 100 % for 1.8 s and the car ran short of the commanded curvature. The target above only
went below the car's speed 2 s AFTER the turn-in, for two reasons, both fixed here:
  - LAT_MAX 2.5 sits right at what the Altis EPS can hold (~2.7): now 2.0 (R 77 m: 45 km/h instead of 50);
  - the model's path sees a curve ahead flatter than it is (94 m out it read R 106-134 m, R 78 m only 5-10 m before
    it; its path cuts the corner), while the lane lines already show R 95-106 m at 40-60 m, 2 s earlier. The curvature
    of the two lane lines (a quadratic over LANE_WIN windows; both lines trusted, bending the same way, the FLATTER of
    the two - so a split or merge where one line bends away counts for nothing) is used next to the path's.
Replay of that curve (recorded model, car slowing at 0.7 m/s^2): the slowing starts 0.9 s before the turn-in instead
of 2.0 s after, 49.6 km/h at the apex instead of 56.4, lateral acceleration 3.38 -> 2.64 m/s^2. 71 min of lateral
control at 40 km/h and up (346 segments): the target acts 0.76 % -> 1.69 % of the time, 21 -> 24 curves, the ones
not followed by a real curve (>= 1.5 m/s^2 within 8 s) 4 -> 4.
"""
import numpy as np

# Owner 2026-12-16 evening, after driving the 2.0 (route 0000020d): "I set the entry speed of a curve myself and push it
# to the limit; the automatic slowing often goes too low - make it smaller, it must not slow too much." Back to 2.5
# (2.0 for one drive): on 71 min of lateral control at 40 km/h and up the target is below the car's speed 0.77 % of
# the time (2.0: 1.69 %), asking 3.9 km/h less at the median (2.0: 7.6). The lane lines' curvature stays in use next
# to the path's; at 2.5 it changes almost nothing (0.76 -> 0.77 %). The 15:56 curve above is then NOT slowed for in
# time again (replay: 55.9 km/h at the apex, 3.32 m/s^2) - by the owner's choice, he sets that speed himself.
LAT_MAX = 2.5            # m/s^2 at the sharpest point ahead
PRE_DECEL = 0.5          # m/s^2: how the curve's speed is carried back to now
PREVIEW_T = 6.0          # s of the model's path used
V_ACTIVE = 40.0 / 3.6    # m/s: no curve target below this speed
V_FLOOR = 30.0 / 3.6     # m/s: never a target below this
RISE = 1.0               # m/s^2: how fast the target may rise again
K_MIN = 1e-4             # 1/m: below this a point is straight
LANE_WIN = [(10.0, 40.0), (25.0, 55.0), (40.0, 70.0), (55.0, 85.0), (70.0, 100.0)]  # m ahead: lane line curvature windows
LANE_PROB = 0.7          # both lane lines at least this sure


def lane_curvature(model_v2, x_max: float) -> list[tuple[float, float]]:
  """(distance, |curvature|) of the lane ahead from the two lane lines, window by window up to x_max: the flatter of
  the two lines where both bend the same way, nothing otherwise"""
  try:
    lines, probs = model_v2.laneLines, model_v2.laneLineProbs
    if len(lines) < 4 or len(probs) < 4 or probs[1] < LANE_PROB or probs[2] < LANE_PROB:
      return []
    x = np.asarray(lines[1].x, dtype=float)
    yl = np.asarray(lines[1].y, dtype=float)
    yr = np.asarray(lines[2].y, dtype=float)
  except (AttributeError, IndexError, TypeError):
    return []
  if len(x) < 4 or len(yl) != len(x) or len(yr) != len(x):
    return []
  out = []
  for lo, hi in LANE_WIN:
    xm = 0.5 * (lo + hi)
    m = (x >= lo) & (x <= hi)
    if xm > x_max or np.count_nonzero(m) < 4:
      continue
    ks = []
    for y in (yl, yr):
      c = np.polyfit(x[m], y[m], 2)
      d1 = 2.0 * c[0] * xm + c[1]
      ks.append(2.0 * c[0] / (1.0 + d1 * d1) ** 1.5)
    if ks[0] * ks[1] > 0.0:
      out.append((xm, min(abs(ks[0]), abs(ks[1]))))
  return out


class CurveSpeed:
  def __init__(self, dt: float):
    self.dt = dt
    self.v_target: float | None = None  # last curve target (None: inactive)

  def allowed(self, model_v2) -> float | None:
    """the highest speed now that keeps the curve ahead at LAT_MAX (None: no curve / no model)"""
    try:
      yaw = np.abs(np.asarray(model_v2.orientationRate.z, dtype=float))
      vel = np.asarray(model_v2.velocity.x, dtype=float)
      pos = np.asarray(model_v2.position.x, dtype=float)
      t = np.asarray(model_v2.position.t, dtype=float)
    except AttributeError:
      return None
    n = min(len(yaw), len(vel), len(pos), len(t))
    if n < 4:
      return None
    m = t[:n] <= PREVIEW_T
    k = yaw[:n][m] / np.maximum(vel[:n][m], 5.0)
    d = np.maximum(pos[:n][m], 0.0)
    lane = lane_curvature(model_v2, max(float(vel[0]), 8.0) * PREVIEW_T)
    if lane:
      d = np.concatenate([d, [x for x, _ in lane]])
      k = np.concatenate([k, [kl for _, kl in lane]])
    k, d = k[k > K_MIN], d[k > K_MIN]
    if not len(k):
      return None
    return float(np.min(np.sqrt(LAT_MAX / k + 2.0 * PRE_DECEL * d)))

  def update(self, model_v2, v_ego: float, v_cruise: float) -> float:
    a = self.allowed(model_v2) if v_ego >= V_ACTIVE else None
    if a is None or a >= v_cruise:
      if self.v_target is not None:  # rise back to the set speed at RISE, then hand it back
        self.v_target += RISE * self.dt
        if self.v_target >= v_cruise:
          self.v_target = None
      return v_cruise if self.v_target is None else min(v_cruise, self.v_target)
    a = max(a, V_FLOOR)
    self.v_target = a if self.v_target is None or a < self.v_target else min(a, self.v_target + RISE * self.dt)
    return min(v_cruise, self.v_target)
