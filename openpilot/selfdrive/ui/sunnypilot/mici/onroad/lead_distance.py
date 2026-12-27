# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Distance to the lead as a number on the comma four's driving screen (owner 2026-12-19: "while following, show the
distance at a fixed place, dead centre of the left / right indicator; it may overlap that indicator").

The stock screen only draws a bar on the lead, which moves sideways with it and carries no number. The number here
sits at one fixed place: horizontally in the middle of the view, vertically on the centre of the steering torque bar
(the arc at the bottom that fills to the left or the right) - where that bar has its centre dot.

The value is the radar distance radarState.leadOne.dRel, measured from the front of the car: the same number every
stop is judged by. Shown while a lead is tracked, engaged or not. Below 10 m one decimal, from 10 m whole metres;
HYST keeps it from flickering between two neighbouring values.
Owner 2026-12-27: the unit "m" follows the number (smaller, on its baseline) and the number is a little smaller
(46 px, was 52); number and unit are centred together.
"""
SIZE = 46          # px (52 until 2026-12-27; owner: a little smaller, and show the unit)
UNIT = "m"
UNIT_SIZE = 30     # px
UNIT_GAP = 6       # px between the number and the unit
CENTRE_UP = 29     # px from the bottom edge of the view to the centre of the number = the torque bar's centre line
HYST = 0.35        # share of one display step the value must pass its rounding edge by before the number changes
DECIMAL_BELOW = 10.0  # m


def shown_distance(d_rel: float, shown: float | None) -> float:
  """the number to draw for d_rel, given the one drawn before (None = nothing drawn)"""
  step = 0.1 if d_rel < DECIMAL_BELOW else 1.0
  new = round(round(d_rel / step) * step, 1)
  if shown is None or abs(new - shown) > step + 1e-9:
    return new
  return shown if abs(d_rel - shown) < step * (0.5 + HYST) else new


def text(shown: float) -> str:
  return f"{shown:.1f}" if shown < DECIMAL_BELOW else f"{shown:.0f}"


class LeadDistance:
  def __init__(self):
    self.shown: float | None = None

  def update(self, radar_state) -> None:
    lead = radar_state.leadOne if radar_state is not None else None
    self.shown = shown_distance(float(lead.dRel), self.shown) if lead is not None and lead.present else None

  def draw(self, hud, rect) -> None:
    if self.shown is None:
      return
    import raylib_nb as rl
    from openpilot.selfdrive.ui.mici.onroad import hud_renderer as H
    from openpilot.system.ui.lib.text_measure import measure_text_cached
    label = text(self.shown)
    w = measure_text_cached(hud._font_bold, label, SIZE).x
    w_unit = measure_text_cached(hud._font_bold, UNIT, UNIT_SIZE).x
    # number and unit are centred as one piece; the unit sits on the number's baseline
    x = rect.x + rect.width / 2 - (w + UNIT_GAP + w_unit) / 2
    y = rect.y + rect.height - CENTRE_UP - SIZE / 2
    H._draw_text(hud._font_bold, label, rl.Vector2(x, y), SIZE, 1.0, rect)
    H._draw_text(hud._font_bold, UNIT, rl.Vector2(x + w + UNIT_GAP, y + SIZE - UNIT_SIZE - 3), UNIT_SIZE, 1.0, rect)
