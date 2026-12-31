"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer, SET_SPEED_NA
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.dial_hud import DialHud
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.egpu_temp import EgpuTemp
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.lead_distance import LeadDistance
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.ui_state import ui_state


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicators()
    self._sp_engaged: bool = False
    self.dial_hud = DialHud()  # Toyota software set speed: current speed + set speed box, see dial_hud.py
    self.lead_distance = LeadDistance()  # distance to the lead as a number at a fixed place, see lead_distance.py
    self.egpu_temp = EgpuTemp()  # the eGPU's temperature when it runs hot, see egpu_temp.py

  def _update_state(self) -> None:
    super()._update_state()
    self.blind_spot_indicators.update()
    self.lead_distance.update(ui_state.sm['radarState'] if ui_state.sm.valid['radarState'] else None)
    self.egpu_temp.update(ui_state.sm['chestnutState'] if ui_state.sm.alive['chestnutState'] else None)

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

    if ui_state.received_since_started("carState"):
      self.dial_hud.update(ui_state.sm['carState'])
      if self.dial_hud.active:
        self.is_cruise_set = 0 <= self.set_speed < SET_SPEED_NA  # 0 is the stop target, still a set speed

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    if self.dial_hud.active:
      return self.dial_hud.draw(self, rect)
    super()._draw_set_speed(rect)

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
    self.lead_distance.draw(self, rect)
    self.egpu_temp.draw(self, rect)
