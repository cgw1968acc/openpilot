# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""the numbers of the set speed box (dial_hud.py), without any drawing so they can be tested off the device"""
from openpilot.sunnypilot.selfdrive.car.cruise_ext import TOYOTA_DIAL_SLOPE, TOYOTA_DIAL_OFFSET_KPH

OFFSET_FULL_KPH = 30.0  # km/h (vEgo) from which the full dial offset applies
HYST = 0.6  # display units
SPEED_LABEL_SIZE = 54  # px, the set speed under the current speed (dpcr)
SPEED_LABEL_RGB = (0, 230, 90)  # green (dpcr)
SET_SPEED_SIZE = 112  # px, the current speed: the stock FONT_SIZES.set_speed (dpcr the same)


def dial_kph(v_ego_kph: float) -> float:
  v = max(v_ego_kph, 0.0)
  return TOYOTA_DIAL_SLOPE * v + TOYOTA_DIAL_OFFSET_KPH * min(v / OFFSET_FULL_KPH, 1.0)


def software_set_speed(CP, CP_SP) -> bool:
  """the condition of selfdrive/car/cruise.py software_pcm_cruise_speed"""
  return (CP is not None and CP_SP is not None and CP.brand == "toyota" and CP.pcmCruise and
          CP.openpilotLongitudinalControl and not CP_SP.pcmCruiseSpeed)


def shown_value(value: float, shown: int) -> int:
  return int(round(value)) if abs(value - shown) >= HYST or value < 0.5 else shown
