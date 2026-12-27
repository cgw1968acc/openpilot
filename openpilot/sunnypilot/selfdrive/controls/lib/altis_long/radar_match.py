"""
dragonpilot (dppb, Corolla Altis; owner 2026-11-11): do not pair the camera's lead with a radar track in another lane.

Route 000001a7 21:25:40, 123 km/h: the camera saw the lead in our lane (y ~0.1-0.25 m, ~110 m, ~116 km/h, prob 0.5-0.6)
and radard's match_vision_to_track paired it with radar track 9780 in the LEFT lane (yRel -3.8 m, 93 m, 81 km/h): the
stock match has no lateral check and its speed check passes any moving target (v_ego + vRel > 3). The planner then
saw a car 93 m ahead closing at 42 km/h and sent -1.74 (actual -2.62, 123 -> 116.5 km/h) for ~0.5 s - a phantom brake.

A track is not offered to the match when it is clearly ANOTHER object than the camera's lead - all three at once:
farther than FAR_D, more than LAT_D to the side of the camera's lead, and its speed more than DV from the camera's.
Then the best of the remaining tracks is matched, or - none left - the camera's own lead is used (the lead is never
dropped). Within FAR_D everything is as stock, and the low-speed override still sees every track.
11-10/11-11 rlogs (101 min of radar leads): 152 frames (7.6 s) qualify, all slower tracks in an adjacent lane; of the
36 tracks 3 later cut into our lane and were matched again as soon as they were in it (closest 56 / 21 / 15 m).
"""
FAR_D = 40.0          # m
LAT_D = 2.5           # m
DV = 15.0 / 3.6       # m/s


def plausible_tracks(v_ego: float, lead, tracks: dict) -> dict:
  """the tracks the camera's lead may be matched with (radard RADAR_TO_CAMERA offset is within the 40 m margin)"""
  y_cam, v_cam = -float(lead.y[0]), float(lead.v[0])
  return {k: c for k, c in tracks.items()
          if not (c.dRel > FAR_D and abs(c.yRel - y_cam) > LAT_D and abs(c.vRel + v_ego - v_cam) > DV)}



"""
dragonpilot (dppb; owner 2026-12-02): a stationary radar point on a spot the lead has just driven over is not a lead.

Route 000001f4 17:23:13 (seg 5, 56.8-59.8 s): following a slowing car (track 2012, camera prob 1.0) to a red light at
20 km/h. Radar track 2082 appeared 11.6 m ahead in our path (y -0.2 m) while the car we followed was 17.6 m ahead - a
stationary return from the road surface the lead had driven over 2.5 s earlier (the camera shows an empty road). The
moment v_ego fell below 4 m/s the stock low-speed override ("stop for stuff in front of you ... even without model
confirmation": the closest track within 1 m of the path) made it leadOne at 5.6 m: the plan went -1.3 -> -3.0, the
too-close correction added up to -3.46 at 5 km/h and the car stopped 1.0 m from the point, 10 m behind the real lead
(owner: "braked too early, as if it had detected something; the end too strong"). 11-10..12-02 qlogs (1204 segments):
27 such override leads in front of a camera-confirmed lead, 7 while engaged, two of them on 12-02.

The override stays as stock. Only a track that is ALL of this is passed over, and only while the camera still confirms
a lead (prob > 0.5) and that lead's own radar track is still there beyond the point:
- it has been stationary (|v| < OVER_V) and at the same lateral place (drift < OVER_DRIFT) since it was first seen,
  and that is at least OVER_AGE ago;
- it was first seen close (<= OVER_FIRST_D) and already in the path (|y| < OVER_Y) - a road-surface return shows up
  late and in place; a car or scooter is tracked from farther out or while it still moves, a person walks in sideways;
- the lead's radar track has been seen BEHIND that spot (by OVER_MARGIN, within OVER_LAT of it sideways) and is now
  beyond it (by OVER_GAP), and the point was first seen no later than OVER_T after the lead crossed it - what a car
  has just driven over is not an obstacle, and there was no time for anything else to come to rest there.
Anything else - no lead track history behind the spot, a point that moved, appeared from the side or far out, no
camera lead - is stock.
"""
OVER_V = 1.0          # m/s
OVER_DRIFT = 0.3      # m
OVER_AGE = 0.5        # s
OVER_FIRST_D = 13.0   # m
OVER_Y = 1.0          # m
OVER_MARGIN = 1.0     # m
OVER_LAT = 1.0        # m
OVER_GAP = 3.0        # m
OVER_T = 5.0          # s
OVER_HIST_T = 12.0    # s of track history kept


class DrivenOverGuard:
  def __init__(self, dt: float):
    self.dt = dt
    self.t = 0.0
    self.s = 0.0          # distance driven
    self.seen = {}        # track id -> [t first seen, first dRel, first yRel, stationary and in place so far]
    self.hist = {}        # track id -> [(t, position along the road, yRel)]

  def _track(self, v_ego: float, tracks: dict) -> None:
    self.t += self.dt
    self.s += v_ego * self.dt
    for k in [k for k in self.seen if k not in tracks]:
      del self.seen[k], self.hist[k]
    for k, c in tracks.items():
      if k not in self.seen:
        self.seen[k] = [self.t, c.dRel, c.yRel, True]
        self.hist[k] = []
      i = self.seen[k]
      i[3] = i[3] and abs(c.vLead) < OVER_V and abs(c.yRel - i[2]) < OVER_DRIFT
      h = self.hist[k]
      h.append((self.t, self.s + c.dRel, c.yRel))
      if h[0][0] < self.t - OVER_HIST_T:
        del h[0]

  def _crossed(self, lead_id: int, x: float, y: float, t_seen: float) -> bool:
    """the lead's track was behind x and has crossed it within OVER_LAT of y, no more than OVER_T before t_seen"""
    h = self.hist[lead_id]
    if h[0][1] > x - OVER_MARGIN:
      return False
    t_cross, y_cross = next(((t, yl) for t, xl, yl in h if xl >= x), (None, None))
    return t_cross is not None and abs(y_cross - y) <= OVER_LAT and t_seen - t_cross <= OVER_T

  def update(self, v_ego: float, lead: dict, tracks: dict, lead_prob: float, prev: dict | None) -> dict:
    self._track(v_ego, tracks)
    tid = lead.get('radarTrackId', -1) if lead['present'] and lead.get('radar', False) else -1
    if tid not in tracks or lead.get('modelProb', 1.0) > 0.0 or lead_prob <= 0.5:
      return lead           # not the low-speed override's pick, or no camera lead
    t_seen, d_first, y_first, still = self.seen[tid]
    if not (still and self.t - t_seen >= OVER_AGE and d_first <= OVER_FIRST_D and abs(y_first) < OVER_Y):
      return lead
    c = tracks[tid]
    x = self.s + c.dRel
    # the lead we had first, then any other track that drove over the spot (the radar renumbers a car now and then)
    had = prev.get('radarTrackId', -1) if prev is not None and prev['present'] and prev.get('radar', False) else -1
    for k in [had] + sorted((k for k in tracks if k != had), key=lambda k: tracks[k].dRel):
      if k in tracks and k != tid and tracks[k].dRel > c.dRel + OVER_GAP and self._crossed(k, x, c.yRel, t_seen):
        return tracks[k].get_RadarState(lead_prob)
    return lead


"""
dragonpilot (dppb; owner 2026-11-16): a sudden switch to a much SLOWER radar track BEHIND the radar lead we have must be
seen for JUMP_T first.

Route 000001ba 13:36:19.69, 46 km/h: the lead was radar track 424 (28.2 m, 46 km/h). For ONE radarState frame the
camera's lead was matched with stationary track 447 (34.9 m, 2.8 km/h, y -0.4 - a return 6.7 m BEYOND the car we were
following; the stock vel_sane passed it at 9.5 < 10 m/s), the next frame was back on track 424. That one frame made the
planner ask -1.60 and the car slowed at -0.83 for ~1 s - a phantom brake. Route 000001c5 20:45:39.54, 64 km/h: the
same, track 1394 (58.6 m, 78 km/h) -> stationary track 1521 at 77.4 m for one frame, aTarget -2.64.

Stationary tracks cannot simply be ignored: ~half of the 11-15 "radar stopped / camera moving" switches were real
stopped cars the camera's speed caught up with only ~1 s later - but those are switches from the CAMERA's own lead (no
radar track yet) to a radar track, and they are left exactly as stock. Only when the lead we have is a radar track
that is still there, and the new one is another radar track more than JUMP_DD farther and more than JUMP_DV slower,
the radar track we had is kept until the new one has been chosen JUMP_T in a row (3 model frames: at most 0.10 s held).
A real slower object beyond the lead (the lead changing lanes in front of it) is used 0.10 s later.
11-15 replay (all 280 segments, 321682 frames): leadOne held in 23 places, none longer than 0.10 s.
"""
JUMP_DD = 1.0         # m
JUMP_DV = 5.0         # m/s
JUMP_T = 0.15         # s
JUMP_V_EGO = 5.0      # m/s


"""
dragonpilot (dppb; owner 2026-12-02): a newborn radar track on the car we follow reports that car's settled track.

Route 000001f4 17:26:22 (seg 9, 6.5-9.5 s): the lead (20 m ahead at 28 km/h) braked to a stop at -2.7 m/s^2. Two radar
tracks had been on it for 8 s (3229 / 3230); 1.3 s into its brake the radar gave birth to a third one on the same car
(3291, 0.0-0.3 m and 0.1-0.5 km/h from 3230) and the camera match took that one for most of the next 0.8 s. A track's
acceleration comes from a Kalman filter on its own speed history, which a newborn track does not have: leadOne.aLeadK
fell from -1.5 to -0.13 (aLeadTau back to 1.5) and was -0.4 / -0.8 / -1.0 / -1.5 / -2.0 at 7.98 / 8.13 / 8.19 / 8.33 /
8.58 s while track 3230, at the same place, had -2.2 / -2.5 / -2.5 / -2.6 / -2.7. The planner therefore still asked
only -1.1 at 8.0 s (the stop already needed 1.6) and had to hold -2.5..-2.6 down to 10 km/h afterwards; the car was
nearly at rest 4.6 m back, crept on and stood at 3.0 m (owner: "the end felt too strong").

While the chosen lead is a radar track younger than SETTLE_N frames and another track that is at least that old sits
at the same place with the same speed (SAME_D / SAME_Y / SAME_V - the same car), that settled track is reported
instead: position and speed are the same within those bounds, the acceleration is the one that has a history. Only
toward the brake: when the settled track does not show a lower acceleration than the newborn one (a lead pulling away,
a launch), nothing changes. A newborn track with no settled track beside it, and every settled track, are stock.
"""
SETTLE_N = 30         # radar frames (1.5 s): the track's Kalman acceleration has converged (3291: 75 % at 20, 90 % at 30)
SAME_D = 1.0          # m
SAME_Y = 1.0          # m
SAME_V = 1.5          # m/s


def settled_track(lead: dict, tracks: dict) -> dict:
  tid = lead.get('radarTrackId', -1)
  if not (lead['present'] and lead.get('radar', False) and tid in tracks) or getattr(tracks[tid], 'cnt', SETTLE_N) >= SETTLE_N:
    return lead
  c = tracks[tid]
  same = [o for k, o in tracks.items() if k != tid and getattr(o, 'cnt', 0) >= SETTLE_N and abs(o.dRel - c.dRel) < SAME_D
          and abs(o.yRel - c.yRel) < SAME_Y and abs(o.vLead - c.vLead) < SAME_V]
  if not same:
    return lead
  o = min(same, key=lambda o: abs(o.vLead - c.vLead))
  if o.aLeadK >= c.aLeadK:
    return lead
  return o.get_RadarState(lead['modelProb'])


class LeadJumpGuard:
  def __init__(self, dt: float):
    self.n_need = max(int(round(JUMP_T / dt)), 1)
    self.out = None
    self.cnt = 0
    self.over = DrivenOverGuard(dt)

  def update(self, v_ego: float, lead: dict, tracks: dict, lead_prob: float) -> dict:
    lead = self.over.update(v_ego, lead, tracks, lead_prob, self.out)
    lead = settled_track(lead, tracks)
    prev, tid = self.out, (self.out or {}).get('radarTrackId', -1)
    if (prev is not None and prev['present'] and prev.get('radar', False) and tid in tracks and v_ego > JUMP_V_EGO and
        lead['present'] and lead.get('radar', False) and lead['radarTrackId'] != tid and
        lead['dRel'] > tracks[tid].dRel + JUMP_DD and lead['vLead'] < tracks[tid].vLead - JUMP_DV):
      self.cnt += 1
      if self.cnt < self.n_need:
        self.out = tracks[tid].get_RadarState(lead_prob)
        return self.out
    else:
      self.cnt = 0
    self.out = lead
    return lead
