from types import SimpleNamespace as N

from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.radar_match import plausible_tracks, LeadJumpGuard

V_EGO = 123 / 3.6


def test_other_lane_slower_track_is_not_offered():
  # route 1a7 21:25:40: camera lead in our lane ~110 m at 116 km/h; radar track 93 m, 3.8 m left, 81 km/h
  lead = N(y=[0.2], v=[116 / 3.6])
  tracks = {9780: N(dRel=93.0, yRel=-3.8, vRel=(81 - 123) / 3.6), 1: N(dRel=105.0, yRel=-0.3, vRel=(115 - 123) / 3.6)}
  assert set(plausible_tracks(V_EGO, lead, tracks)) == {1}


def test_any_one_condition_alone_keeps_the_track():
  lead = N(y=[0.0], v=[100 / 3.6])
  near = {1: N(dRel=35.0, yRel=-3.8, vRel=-40 / 3.6)}                   # within 40 m: stock
  same_lane = {1: N(dRel=90.0, yRel=-1.0, vRel=-40 / 3.6)}              # not to the side
  same_speed = {1: N(dRel=90.0, yRel=-3.8, vRel=(100 - 123) / 3.6)}     # speed agrees
  for t in (near, same_lane, same_speed):
    assert plausible_tracks(V_EGO, lead, t) == t


DT_MDL = 0.05


class Tr:
  def __init__(self, tid, d, vl, y=0.0):
    self.tid, self.dRel, self.vLead, self.yRel = tid, d, vl, y

  def get_RadarState(self, prob=0.0):
    return {'present': True, 'radar': True, 'radarTrackId': self.tid, 'dRel': self.dRel, 'vLead': self.vLead, 'modelProb': prob}


def vision(d, vl):
  return {'present': True, 'radar': False, 'radarTrackId': -1, 'dRel': d, 'vLead': vl}


def test_one_frame_jump_to_a_stationary_return_behind_the_lead_is_not_used():
  # route 1ba 13:36:19.69: lead track 424 28.2 m 46 km/h; one frame matched to stationary track 447 at 34.9 m
  g = LeadJumpGuard(DT_MDL)
  car, ghost = Tr(424, 28.2, 46 / 3.6), Tr(447, 34.9, 2.8 / 3.6)
  tracks = {424: car, 447: ghost}
  v = 46 / 3.6
  assert g.update(v, car.get_RadarState(), tracks, 0.9)['radarTrackId'] == 424
  assert g.update(v, ghost.get_RadarState(), tracks, 0.9)['radarTrackId'] == 424
  assert g.update(v, car.get_RadarState(), tracks, 0.9)['radarTrackId'] == 424


def test_a_real_one_is_used_after_two_frames():
  g = LeadJumpGuard(DT_MDL)
  car, stopped = Tr(1, 20.0, 30 / 3.6), Tr(2, 25.0, 0.0)
  tracks = {1: car, 2: stopped}
  g.update(8.0, car.get_RadarState(), tracks, 0.9)
  out = [g.update(8.0, stopped.get_RadarState(), tracks, 0.9)['radarTrackId'] for _ in range(4)]
  assert out == [1, 1, 2, 2]


def test_stock_everywhere_else():
  car, stopped = Tr(1, 20.0, 30 / 3.6), Tr(2, 25.0, 0.0)
  tracks = {1: car, 2: stopped}
  cases = [
    (8.0, vision(30.0, 30 / 3.6), stopped.get_RadarState()),    # camera lead -> radar track: real stops, stock
    (8.0, car.get_RadarState(), Tr(2, 18.0, 0.0).get_RadarState()),   # nearer than the lead: stock
    (8.0, car.get_RadarState(), Tr(2, 25.0, 6.0).get_RadarState()),   # not 5 m/s slower: stock
    (4.0, car.get_RadarState(), stopped.get_RadarState()),       # below 5 m/s: stock
    (8.0, car.get_RadarState(), vision(25.0, 0.0)),              # to the camera's lead: stock
  ]
  for v, first, new in cases:
    g = LeadJumpGuard(DT_MDL)
    g.update(v, first, tracks, 0.9)
    assert g.update(v, new, tracks, 0.9) == new
  g = LeadJumpGuard(DT_MDL)                                      # the lead's track is gone: stock
  g.update(8.0, car.get_RadarState(), tracks, 0.9)
  assert g.update(8.0, stopped.get_RadarState(), {2: stopped}, 0.9)['radarTrackId'] == 2


def over_run(point_y=-0.2, point_first=11.6, lead_first=22.0, point_v=0.0, prob=0.9, point_from=None, frames=120):
  """route 1f4 17:23: ego 25 -> 5 km/h behind a slowing lead; a road-surface point appears between; returns the ids used"""
  g = LeadJumpGuard(DT_MDL)
  v, x_ego, x_lead, v_lead = 25 / 3.6, 0.0, lead_first, 12 / 3.6
  x_point, out, used = None, None, []
  for i in range(frames):
    v = max(v - 0.9 * DT_MDL, 1.0)
    v_lead = max(v_lead - 0.5 * DT_MDL, 0.5)
    x_ego, x_lead = x_ego + v * DT_MDL, x_lead + v_lead * DT_MDL
    tracks = {2012: Tr(2012, x_lead - x_ego, v_lead, 0.1)}
    if i >= 50:                                           # 2.5 s in: the point shows up, the lead is past it
      x_point = x_ego + point_first if x_point is None else x_point + point_v * DT_MDL
      y = point_y if point_from is None else max(point_y, point_from - 1.2 * (i - 50) * DT_MDL)
      if x_point - x_ego > 0.8:
        tracks[2082] = Tr(2082, x_point - x_ego, point_v, y)
    # stock: the camera's lead matched to its track; below 4 m/s the closest track within 1 m of the path
    pick = tracks[2012].get_RadarState(prob) if prob > 0.5 else {'present': False}
    if 2082 in tracks and v < 4.0 and abs(tracks[2082].yRel) < 1.0:
      pick = tracks[2082].get_RadarState()
    out = g.update(v, pick, tracks, prob)
    if 2082 in tracks and v < 4.0:
      used.append(out.get('radarTrackId', -1))
  return used


def test_stationary_point_on_a_spot_the_lead_drove_over_is_not_the_lead():
  used = over_run()
  assert len(used) > 20 and set(used) == {2012}


def test_driven_over_guard_is_stock_everywhere_else():
  assert set(over_run(lead_first=45.0)) == {2082}        # the lead's track was never seen behind the spot
  assert set(over_run(point_first=20.0)) == {2082}       # first seen far out: a real object
  assert 2082 in over_run(point_v=1.5)                   # it moves
  assert 2082 in over_run(point_from=1.6)                # it came in from the side (a person, a scooter)
  assert set(over_run(prob=0.3)) == {2082}               # no camera lead
  assert set(over_run(point_y=-0.7)) == {2012}              # anywhere under the lead that drove over it


def test_a_point_younger_than_over_age_is_still_stock():
  from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.radar_match import DrivenOverGuard, OVER_AGE
  g = DrivenOverGuard(DT_MDL)
  car, point = Tr(1, 3.0, 4.0, 0.0), Tr(2, 6.0, 0.0, 0.0)
  for _ in range(40):                                      # the car's track seen from behind the spot
    car.dRel += 0.2
    g.update(0.0, car.get_RadarState(0.9), {1: car}, 0.9, None)
  tracks = {1: car, 2: point}
  n = int(round(OVER_AGE / DT_MDL))
  out = [g.update(0.0, point.get_RadarState(), tracks, 0.9, None)['radarTrackId'] for _ in range(n + 3)]
  assert out[:n - 1] == [2] * (n - 1) and out[-1] == 1


class Kt(Tr):
  """a track with its filter state: cnt frames old, acceleration a"""
  def __init__(self, tid, d, vl, a, cnt, y=0.0):
    super().__init__(tid, d, vl, y)
    self.aLeadK, self.cnt = a, cnt

  def get_RadarState(self, prob=0.0):
    return dict(super().get_RadarState(prob), aLeadK=self.aLeadK)


def test_newborn_track_on_the_lead_reports_the_settled_track_beside_it():
  # route 1f4 17:26:22, 8.13 s: newborn 3291 (9 frames, -0.97) chosen; 3230 (163 frames, -2.48) 0.2 m / 0.2 km/h from it;
  # 3229 (163 frames) on the same car reads 6.4 km/h faster - not the same speed, not used
  from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.radar_match import settled_track
  tracks = {3229: Kt(3229, 16.7, 19.3 / 3.6, -0.70, 163, 0.1), 3230: Kt(3230, 16.0, 12.7 / 3.6, -2.48, 163, 0.4),
            3291: Kt(3291, 16.2, 12.9 / 3.6, -0.97, 9, 0.4)}
  out = settled_track(tracks[3291].get_RadarState(0.99), tracks)
  assert out['radarTrackId'] == 3230 and out['aLeadK'] == -2.48 and out['modelProb'] == 0.99
  g = LeadJumpGuard(DT_MDL)                                  # and through the hook
  assert g.update(27.0 / 3.6, tracks[3291].get_RadarState(0.99), tracks, 0.99)['radarTrackId'] == 3230


def test_settled_track_is_stock_everywhere_else():
  from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.radar_match import settled_track, SETTLE_N, SAME_D, SAME_Y, SAME_V
  new = Kt(2, 16.2, 3.6, -0.97, 9)

  def used(other, lead=None):
    tracks = {1: other, 2: new}
    return settled_track(lead or new.get_RadarState(0.9), tracks)['radarTrackId']
  assert used(Kt(1, 16.0, 3.5, -2.5, SETTLE_N)) == 1
  assert used(Kt(1, 16.0, 3.5, -2.5, SETTLE_N - 1)) == 2             # the other one is not settled either
  assert used(Kt(1, 16.2 + SAME_D + 0.1, 3.5, -2.5, 100)) == 2       # another place
  assert used(Kt(1, 16.0, 3.5, -2.5, 100, y=SAME_Y + 0.1)) == 2      # beside it
  assert used(Kt(1, 16.0, 3.6 - SAME_V - 0.1, -2.5, 100)) == 2       # another speed
  assert used(Kt(1, 16.0, 3.5, -0.5, 100)) == 2                      # the settled track brakes less: nothing to add
  assert used(Kt(1, 16.0, 3.5, +1.5, 100)) == 2                      # a lead pulling away / a launch: stock
  old = Kt(2, 16.2, 3.6, -0.97, SETTLE_N)
  assert settled_track(old.get_RadarState(0.9), {1: Kt(1, 16.0, 3.5, -2.5, 100), 2: old})['radarTrackId'] == 2   # a settled lead is stock
  assert settled_track(vision(16.2, 3.6), {1: Kt(1, 16.0, 3.5, -2.5, 100)})['radarTrackId'] == -1               # the camera's own lead
  assert settled_track({'present': False}, {})['present'] is False
