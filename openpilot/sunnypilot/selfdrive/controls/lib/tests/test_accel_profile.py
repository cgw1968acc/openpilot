# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.accel_profile import AccelProfile, ECO, NORMAL, SPORT, RATE, max_accel

DT = 0.05


def test_the_three_lines_are_tncr1s():
  assert [max_accel(ECO, v) for v in (0, 3, 12, 24, 36)] == [1.65, 1.40, 0.45, 0.20, 0.15]
  assert [max_accel(NORMAL, v) for v in (0, 3, 12, 24, 36)] == [1.95, 1.80, 0.70, 0.36, 0.25]
  assert [max_accel(SPORT, v) for v in (0, 3, 12, 24, 36)] == [2.00, 2.00, 1.20, 0.70, 0.50]
  for v in (0., 5., 15., 30., 50.):
    assert 0 < max_accel(ECO, v) <= max_accel(NORMAL, v) <= max_accel(SPORT, v) <= 2.0


def test_no_valid_reading_means_no_ceiling():
  p = AccelProfile(DT, 2.0)
  assert p.update(False, ECO, 10.) == 2.0
  assert p.update(True, 7, 10.) == 2.0
  assert p.update(True, ECO, 10.) == pytest.approx(max_accel(ECO, 10.))   # first valid reading: on the line at once


def test_follows_its_line_exactly_while_the_switch_is_unchanged():
  p = AccelProfile(DT, 2.0)
  for v in (0., 2., 8., 14., 20., 30.):
    assert p.update(True, NORMAL, v) == pytest.approx(max_accel(NORMAL, v))


def test_a_switch_change_moves_the_ceiling_at_rate():
  p = AccelProfile(DT, 2.0)
  p.update(True, SPORT, 12.)
  outs = [p.update(True, ECO, 12.) for _ in range(20)]
  assert outs[0] == pytest.approx(1.20 - RATE * DT)
  assert max(a - b for a, b in zip(outs, outs[1:], strict=False)) <= RATE * DT + 1e-9
  assert outs[-1] == pytest.approx(0.45)                       # 0.75 down in 0.75 s
  assert p.update(True, ECO, 12.) == pytest.approx(0.45) and p.profile == ECO
  up = [p.update(True, SPORT, 12.) for _ in range(20)]
  assert up[0] == pytest.approx(0.45 + RATE * DT) and up[-1] == pytest.approx(1.20)
