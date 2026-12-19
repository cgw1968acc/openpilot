# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import datetime

from openpilot.sunnypilot.system import offroad_shutdown as o

H = 3600


def at(h, m=0):
  return datetime.datetime(2026, 12, 19, h, m, tzinfo=o.TZ)


def test_night_one_hour_day_four_hours():
  for h in (22, 23, 0, 3, 5):
    assert not o.offroad_shutdown(0.9 * H, True, at(h)) and o.offroad_shutdown(1.01 * H, True, at(h))
  for h in (6, 9, 12, 18, 21):
    assert not o.offroad_shutdown(3.9 * H, True, at(h)) and o.offroad_shutdown(4.01 * H, True, at(h))
  assert not o.offroad_shutdown(1.5 * H, True, at(21, 59)) and o.offroad_shutdown(1.5 * H, True, at(22, 0))   # parked at 20:30
  assert o.offroad_shutdown(0.5 * H, True, at(5, 59)) is False and o.offroad_shutdown(0.6 * H, True, at(6, 5)) is False  # parked at 05:30: 09:30


def test_only_after_a_drive_since_this_boot():
  for h in (2, 14):
    assert not o.offroad_shutdown(50 * H, False, at(h))   # switched on by hand: stays on


def test_utc_clock_is_read_as_taiwan_time():
  utc = datetime.datetime(2026, 12, 19, 15, 0, tzinfo=datetime.UTC)   # 23:00 in Taiwan
  assert o.offroad_shutdown(1.1 * H, True, utc)


def test_without_a_valid_clock_the_day_rule_applies(monkeypatch):
  monkeypatch.setattr(o, "system_time_valid", lambda: False)
  assert not o.offroad_shutdown(3.9 * H, True) and o.offroad_shutdown(4.1 * H, True)
