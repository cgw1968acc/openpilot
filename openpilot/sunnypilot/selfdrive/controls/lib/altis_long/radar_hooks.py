# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""radard's three hook points for the Altis's radar pairing (radar_match.py, dppb feature list "雷達配對防誤煞")"""
from opendbc.sunnypilot.car.toyota.car_variant import is_altis
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.radar_match import LeadJumpGuard, plausible_tracks


def match_tracks_sp(CP_SP, v_ego: float, lead_msg, tracks: dict) -> dict:
  """the radar points the camera's lead may be paired with: all of them, on the Altis only the plausible ones"""
  return plausible_tracks(v_ego, lead_msg, tracks) if is_altis(CP_SP) and len(tracks) > 0 else tracks


def lead_guards_sp(CP_SP, dt: float) -> list:
  return [LeadJumpGuard(dt) for _ in range(2)] if is_altis(CP_SP) else []


def guard_leads_sp(guards: list, v_ego: float, leads: list, tracks: dict, lead_probs: list) -> list:
  """leads as radard chose them; on the Altis a one-frame jump to a slower return behind the lead is not taken"""
  return [g.update(v_ego, lead, tracks, p) for g, lead, p in zip(guards, leads, lead_probs, strict=True)] if guards else leads
