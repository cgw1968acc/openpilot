# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Toyota drive-mode switch (ECO / NORMAL / SPORT on the console) read from GEAR_PACKET, for the planner's acceleration
profile (owner 2026-12-17: "tncr1's three acceleration values and their console buttons, on tncrb too").
Same signals and the same priority as tncr1: SPORT wins, then ECO, else NORMAL. The profile travels in carStateSP every
frame (tncr 2026-10-23: a param file written by the car process was not read during a storage stall).
"""
ECO, NORMAL, SPORT = 0, 1, 2
SPORT_ON_2_CARS = ("TOYOTA_RAV4_TSS2", "LEXUS_ES_TSS2", "TOYOTA_HIGHLANDER_TSS2")


def sport_signal(car_fingerprint: str) -> str:
  return "SPORT_ON_2" if str(car_fingerprint) in SPORT_ON_2_CARS else "SPORT_ON"


def drive_mode_profile(sport_on, eco_on) -> int:
  if sport_on == 1:
    return SPORT
  if eco_on == 1:
    return ECO
  return NORMAL


def read_drive_mode(gear_packet, car_fingerprint: str) -> tuple[bool, int]:
  """(valid, profile) from the GEAR_PACKET values; not valid when the message has no such signals"""
  try:
    return True, drive_mode_profile(gear_packet[sport_signal(car_fingerprint)], gear_packet["ECON_ON"])
  except (KeyError, IndexError):
    return False, NORMAL
