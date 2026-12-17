# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.controls.lib import launch_start as ls

DT = 0.05
STOP_DISTANCE = 6.0


def lead(d=3.5, v=0.0, present=True):
  return SimpleNamespace(present=present, dRel=d, vLead=v)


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
