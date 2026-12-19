# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Power the device down after the car has been switched off for a while (owner 2026-12-19).

  22:00 - 06:00 (Taiwan time)   off for 1 hour   -> shut down
  the rest of the day           off for 4 hours  -> shut down

Only after a drive: the car must have been started since this boot. A device that was shut down by this rule and then
switched on again by hand stays on until the car has been driven again ("once only"). Without a valid clock the day
rule's 4 hours apply at any hour. The stock conditions around it are unchanged (in the car, not with the ignition on,
DisablePowerDown, the low-voltage and capacity shutdowns, the stock MaxTimeOffroad limit).
"""
import datetime

from openpilot.common.time_helpers import system_time_valid

TZ = datetime.timezone(datetime.timedelta(hours=8))  # Taiwan, no daylight saving
NIGHT_FROM_H = 22
NIGHT_TO_H = 6
NIGHT_OFF_S = 1 * 3600
DAY_OFF_S = 4 * 3600


def is_night(now: datetime.datetime) -> bool:
  return now.hour >= NIGHT_FROM_H or now.hour < NIGHT_TO_H


def offroad_shutdown(offroad_time: float, started_seen: bool, now: datetime.datetime | None = None) -> bool:
  if not started_seen:
    return False
  if now is None:
    now = datetime.datetime.now(TZ) if system_time_valid() else None
  if now is not None and is_night(now.astimezone(TZ)):
    return offroad_time > NIGHT_OFF_S
  return offroad_time > DAY_OFF_S
