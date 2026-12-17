# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The set speed box of the mici HUD as on dpcr (owner 2026-12-17: "the C4 must show the set speed and the real speed as
on dpcr; font sizes and colours as on dpcr"). dpcr's dragonpilot/selfdrive/ui/mici/dial_hud.py, itself from tncr1.

While openpilot owns the Toyota set speed (software set speed, CP_SP.pcmCruiseSpeed False) the box in the top left is:
- the large number (112 px, white): the CURRENT speed on the speedometer's scale,
  dial = TOYOTA_DIAL_SLOPE * vEgo + TOYOTA_DIAL_OFFSET_KPH (cruise_ext.py, the same mapping the set speed uses), the
  offset fading in up to OFFSET_FULL_KPH because the dial reads 0 at a standstill; HYST keeps the number from
  flickering between two integers;
- below it, where stock writes MAX: the SET speed (vCruiseCluster, already on the speedometer's scale), 54 px, green;
- the box stays up for the whole engagement instead of fading out 2.5 s after the last change. A driving
  personality change still shows its name there for 2.5 s, as stock.
Other cars keep the stock box.

Differences from dpcr: the text has this UI's drop shadow (hud_renderer._draw_text) instead of dpcr's dark circle
behind the box, and the dial offset is this branch's cruise_ext value.
"""
import numpy as np
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad import hud_renderer as H
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import lane_change_hud
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.dial_speed import SPEED_LABEL_RGB, SPEED_LABEL_SIZE, dial_kph, shown_value, software_set_speed
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

LARGE_LABEL_RAISE = 12  # px
LARGE_LABEL_FREE = 60  # px: labels up to this size fit above the wheel icon unraised
BOX_MARGIN = 10  # px kept free right of the box for a lane change banner (lane_change_hud.py)


class DialHud:
  def __init__(self):
    self.active = False
    self.shown = 0

  def update(self, car_state) -> None:
    self.active = software_set_speed(ui_state.CP, ui_state.CP_SP)
    lane_change_hud.set_active(self.active)
    lane_change_hud.set_room(0.0)  # set again by draw() when the box is on screen
    if not self.active:
      return
    value = dial_kph(car_state.vEgo * CV.MS_TO_KPH)
    if not ui_state.is_metric:
      value *= H.KM_TO_MILE
    self.shown = shown_value(value, self.shown)

  def draw(self, hud, rect: rl.Rectangle) -> None:
    """in place of HudRenderer._draw_set_speed (same position and fonts)"""
    visible = hud._can_draw_top_icons and hud._engaged and hud.is_cruise_set
    show_personality = hud._show_personality and 0 < rl.get_time() - hud._set_speed_changed_time < H.SET_SPEED_PERSISTENCE
    engaged = 1 - hud._status.weight(H.UIStatus.DISENGAGED)
    alpha = hud._set_speed_alpha_filter.update(visible and not show_personality) * engaged
    personality_alpha = hud._personality_alpha_filter.update(visible and show_personality)
    hud._set_speed_alpha = max(alpha, personality_alpha)
    if personality_alpha > 1e-2:
      H._draw_text(hud._font_bold, tr(hud._personality), rl.Vector2(rect.x + 17, rect.y + 6), H.FONT_SIZES.personality, personality_alpha, rect)
      H._draw_text(hud._font_semi_bold, tr("driving personality"), rl.Vector2(rect.x + 17, rect.y + 88), H.FONT_SIZES.max_speed, personality_alpha, rect)
    if alpha < 1e-2:
      lane_change_hud.set_room(0.0)
      return
    x, y = rect.x, rect.y
    big_size = H.FONT_SIZES.set_speed
    H._draw_text(hud._font_display, str(self.shown), rl.Vector2(x + 13 + 4, y + 3 - 8 - 3 + 4), big_size, alpha, rect)

    set_speed = hud.set_speed if ui_state.is_metric else hud.set_speed * H.KM_TO_MILE
    label = str(round(set_speed))
    label_y = y + big_size - 7 + 4 - float(np.clip(SPEED_LABEL_SIZE - LARGE_LABEL_FREE, 0, LARGE_LABEL_RAISE))
    pos = rl.Vector2(x + 25, label_y)
    H._draw_text(hud._font_semi_bold, label, pos, SPEED_LABEL_SIZE, alpha, rect)  # the drop shadow (and a white copy under ...)
    rl.draw_text_ex(hud._font_semi_bold, label, pos, SPEED_LABEL_SIZE, 0, rl.Color(0, 0, 0, int(255 * alpha)))  # ... blacked out ...
    rl.draw_text_ex(hud._font_semi_bold, label, pos, SPEED_LABEL_SIZE, 0, rl.Color(*SPEED_LABEL_RGB, int(255 * 0.9 * alpha)))  # ... green

    lane_change_hud.set_room(self.box_width(hud, label))

  def box_width(self, hud, label: str) -> float:
    """width of the box as drawn above (same x offsets and fonts) plus BOX_MARGIN"""
    w = 17 + measure_text_cached(hud._font_display, str(self.shown), H.FONT_SIZES.set_speed).x
    label_w = 25 + measure_text_cached(hud._font_semi_bold, label, SPEED_LABEL_SIZE).x
    return max(w, label_w) + BOX_MARGIN
