# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
from opendbc.sunnypilot.car.toyota.drive_mode import ECO, NORMAL, SPORT, read_drive_mode, sport_signal


def test_switch_to_profile():
  car = "TOYOTA_COROLLA_TSS2"
  assert read_drive_mode({"SPORT_ON": 0, "ECON_ON": 0}, car) == (True, NORMAL)
  assert read_drive_mode({"SPORT_ON": 0, "ECON_ON": 1}, car) == (True, ECO)
  assert read_drive_mode({"SPORT_ON": 1, "ECON_ON": 0}, car) == (True, SPORT)
  assert read_drive_mode({"SPORT_ON": 1, "ECON_ON": 1}, car) == (True, SPORT)   # sport wins, as on tncr1


def test_other_sport_signal_and_missing_signals():
  assert sport_signal("TOYOTA_RAV4_TSS2") == "SPORT_ON_2" and sport_signal("TOYOTA_COROLLA_TSS2") == "SPORT_ON"
  assert read_drive_mode({"SPORT_ON": 1, "SPORT_ON_2": 0, "ECON_ON": 0}, "TOYOTA_RAV4_TSS2") == (True, NORMAL)
  assert read_drive_mode({"GEAR": 0}, "TOYOTA_COROLLA_TSS2") == (False, NORMAL)
