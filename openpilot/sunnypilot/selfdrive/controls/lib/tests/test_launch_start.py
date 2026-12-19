# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib import launch_start as ls

DT = 0.05
STOP_DISTANCE = 6.0


def lead(d=3.5, v=0.0, present=True, v_rel=None):
  return SimpleNamespace(present=present, dRel=d, vLead=v, vRel=v if v_rel is None else v_rel)


def test_radar_noise_spikes_do_not_start():
  g = ls.LaunchGap(DT, STOP_DISTANCE)
  for k in range(400):
    v = 0.6 if k % 20 == 0 else (0.3 if k % 20 == 1 else 0.05)  # single spikes, as recorded with both stopped
    assert g.update(lead(v=v), 0.0) == 0.0


def test_lead_moving_away_gives_the_gap():
  g = ls.LaunchGap(DT, STOP_DISTANCE)
  outs = [g.update(lead(v=0.3), 0.0) for _ in range(5)]
  assert outs[1] == 0.0                                     # not after one frame
  k = next(i for i, o in enumerate(outs) if o > 0.0)
  assert (k + 1) * DT <= ls.LAUNCH_T + DT + 1e-9            # within LAUNCH_T
  assert abs(outs[k] - (STOP_DISTANCE - 3.5 + ls.LAUNCH_EXTRA)) < 1e-9


def test_fades_once_moving_and_faster_if_the_lead_stops():
  g = ls.LaunchGap(DT, STOP_DISTANCE)
  for _ in range(5):
    g.update(lead(v=0.5), 0.0)
  o0 = g.offset
  assert g.update(lead(v=0.5), 0.0) == o0                   # still stopped: kept
  o1 = g.update(lead(d=4.0, v=1.0), 0.5)
  assert abs((o0 - o1) - ls.LAUNCH_FADE * DT) < 1e-9        # moving: fades slowly
  o2 = g.update(lead(d=4.0, v=0.0), 0.5)
  assert abs((o1 - o2) - ls.LAUNCH_FADE_STOPPED * DT) < 1e-9  # the lead stopped again: fades fast
  for _ in range(200):
    g.update(lead(d=4.0, v=0.0), 0.2)
  assert g.offset == 0.0 and g.t == 0.0


def test_far_lead_or_no_lead_untouched():
  g = ls.LaunchGap(DT, STOP_DISTANCE)
  for _ in range(20):
    assert g.update(lead(d=8.0, v=0.5), 0.0) == 0.0          # already beyond STOP_DISTANCE
  g = ls.LaunchGap(DT, STOP_DISTANCE)
  for _ in range(20):
    assert g.update(lead(v=0.5, present=False), 0.0) == 0.0


def test_should_stop_cleared_only_for_a_moving_lead_and_a_positive_plan():
  s = ls.LaunchStart(DT)
  for _ in range(100):                                       # lead stopped: holds
    assert s.update(True, 0.0, lead(v=0.1), 0.05) is True
  outs = [s.update(True, 0.0, lead(v=0.5), 0.05) for _ in range(6)]
  assert outs[:3] == [True, True, True] and outs[3] is False  # after T_ON
  assert s.update(True, 0.0, lead(v=0.5), -0.02) is True     # negative plan still holds
  assert s.update(True, 0.0, lead(v=0.5, present=False), 0.05) is True
  s = ls.LaunchStart(DT)
  for _ in range(10):                                        # we are rolling: not this rule's business
    assert s.update(True, 0.5, lead(v=0.5), 0.05) is True
  assert s.update(False, 0.0, lead(v=0.0), 0.0) is False


def launched(v_lead=0.5, d=4.5):
  s = ls.LaunchStart(DT)
  for _ in range(5):
    s.update(True, 0.0, lead(d=d, v=v_lead), 0.05)
  return s


def test_launch_floor_follows_the_lead_and_fades_out():
  s = launched()
  assert s.floor(0.05, 0.0, lead(d=4.5, v=0.35), 1.5) == pytest.approx(0.7)                # a lead creeping off: its speed within T_MATCH
  assert s.floor(0.05, 1.0, lead(d=5.0, v=1.1), 1.5) == pytest.approx(ls.FLOOR_MIN * (1 - 1.0 / ls.FADE_V))  # nearly at its speed: the minimum
  assert s.floor(0.05, 0.0, lead(d=5.0, v=2.0), 1.5) == pytest.approx(ls.FLOOR_MAX)        # a lead leaving briskly
  assert s.floor(1.1, 0.0, lead(d=5.0, v=2.0), 1.5) == 1.1                                 # the plan asks more: untouched
  assert s.floor(0.05, 0.0, lead(d=5.0, v=2.0), 0.6) == pytest.approx(0.6)                 # never above the drive mode's ceiling
  assert s.floor(-0.3, 0.0, lead(d=5.0, v=2.0), 1.5) == -0.3                               # a braking plan is never lifted
  half = s.floor(0.05, ls.FADE_V / 2, lead(d=8.0, v=6.0), 1.5)
  assert half == pytest.approx(ls.FLOOR_MAX / 2)                                           # scaled out with speed
  assert s.floor(0.05, ls.FADE_V, lead(d=12.0, v=8.0), 1.5) == 0.05 and s.t_floor is None  # over at 20 kph


def test_launch_floor_ends_and_never_starts_by_itself():
  s = ls.LaunchStart(DT)
  assert s.floor(0.05, 0.0, lead(d=4.5, v=0.5), 1.5) == 0.05                               # no launch seen: nothing
  for end in (lead(d=4.5, v=0.1), lead(present=False), lead(d=2.2, v=0.5), lead(d=6.0, v=1.0, v_rel=-0.5)):
    s = launched()
    assert s.floor(0.05, 1.0, end, 1.5) == 0.05 and s.t_floor is None                      # stands again / lost / close / we are faster
    assert s.floor(0.05, 1.0, lead(d=6.0, v=2.0), 1.5) == 0.05                             # and it does not come back while rolling
  s = launched()
  for _ in range(int(ls.T_MAX / DT)):
    s.floor(0.05, 1.0, lead(d=6.0, v=1.2, v_rel=0.2), 1.5)
  assert s.floor(0.05, 1.0, lead(d=6.0, v=1.2, v_rel=0.2), 1.5) == 0.05                    # timeout
