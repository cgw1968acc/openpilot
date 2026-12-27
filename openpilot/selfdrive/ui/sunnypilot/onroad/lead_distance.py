# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Distance to the lead on the big driving screen (comma 3X), owner 2026-12-27 for tnpbb: "write the distance to the
lead at a fixed place, bottom centre, not drifting, and mark the unit: m".

The stock screen draws a chevron on the lead, which moves with it and carries no number. Here the number stands at
one place: horizontally in the middle of the view, a fixed height above its bottom edge (above the developer UI's
bottom row when that is shown). "8.4 m" below 10 m, "23 m" from 10 m; the number is centred as one piece with its
unit, so neither moves when the lead does.

Value and rounding are the comma four's (mici/onroad/lead_distance.py): radarState.leadOne.dRel, measured from the
front of the car - the number every stop is judged by - with the same hysteresis against flicker. Shown while a
lead is tracked, engaged or not.
"""
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.lead_distance import shown_distance, text

NUMBER_SIZE = 96    # px
UNIT_SIZE = 60      # px
UNIT_GAP = 14       # px between the number and "m"
CENTRE_UP = 96      # px from the bottom edge of the view to the centre of the number
SHADOW = 3          # px: a dark copy behind the text, the road under it may be bright
UNIT = "m"


def label(shown: float) -> str:
  return f"{text(shown)} {UNIT}"


class LeadDistanceBig:
  def __init__(self):
    self.shown: float | None = None

  def update(self, radar_state) -> None:
    lead = radar_state.leadOne if radar_state is not None else None
    self.shown = shown_distance(float(lead.dRel), self.shown) if lead is not None and lead.present else None

  def draw(self, hud, rect, bottom_offset: float = 0.0) -> None:
    if self.shown is None:
      return
    import raylib_nb as rl
    from openpilot.system.ui.lib.text_measure import measure_text_cached
    number = text(self.shown)
    w_n = measure_text_cached(hud._font_bold, number, NUMBER_SIZE).x
    w_u = measure_text_cached(hud._font_medium, UNIT, UNIT_SIZE).x
    x = rect.x + rect.width / 2 - (w_n + UNIT_GAP + w_u) / 2
    y_c = rect.y + rect.height - bottom_offset - CENTRE_UP
    y_n, y_u = y_c - NUMBER_SIZE / 2, y_c + NUMBER_SIZE / 2 - UNIT_SIZE - 6  # the unit sits on the number's baseline
    black, white = rl.Color(0, 0, 0, 200), rl.Color(255, 255, 255, 255)
    for dx, dy, colour in ((SHADOW, SHADOW, black), (0, 0, white)):
      rl.draw_text_ex(hud._font_bold, number, rl.Vector2(x + dx, y_n + dy), NUMBER_SIZE, 0, colour)
      rl.draw_text_ex(hud._font_medium, UNIT, rl.Vector2(x + w_n + UNIT_GAP + dx, y_u + dy), UNIT_SIZE, 0, colour)
