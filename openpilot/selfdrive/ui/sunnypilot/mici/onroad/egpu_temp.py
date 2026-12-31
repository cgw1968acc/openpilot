# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The eGPU's temperature on the comma four's driving screen when it runs hot (owner 2026-12-31: "when the eGPU gets too
hot, does the C4 show it?" - it did not while driving, and he wants it shown).

What exists: hardwared's ChestnutStatus sets Offroad_ChestnutOverheated at GPU_TEMP_LIMIT (100 C) or
MEMORY_TEMP_LIMIT (95 C), 5 C hysteresis. That is an offroad alert: it is read on the home screen, not on the road.

Here: chestnutState (10 Hz, the board's own readings) is watched by the driving HUD. Nothing is drawn while the
temperatures are ordinary. Backup 2026-12-29 / 30 and 2026-12-31, 341 min of driving in December at 59 - 62 W:
GPU median 60, 90th percentile 73, highest 75 C; memory median 73, 90th percentile 84, highest 86 C. So the memory is
the one near its limit, and a warning 10 C under it would already show 1 % of the time in winter:
  warning  GPU >= 90 C (10 under its limit) or memory >= 90 C (5 under): amber  "GPU 91°C" / "MEM 90°C"
  limit    GPU >= 100 C or memory >= 95 C (the stock overheat limits): red
The reading nearer to its own limit is the one shown, next to where the model source icon sits (bottom left), with
the orange eGPU icon. HYST keeps it from flickering at an edge. A stale or missing chestnutState shows nothing.
"""
from openpilot.system.hardware.chestnut.status import GPU_TEMP_LIMIT, MEMORY_TEMP_LIMIT

GPU_WARN = GPU_TEMP_LIMIT - 10.0     # C
MEM_WARN = MEMORY_TEMP_LIMIT - 5.0   # C
HYST = 2.0                           # C under an edge before the level drops again
SIZE = 30                            # px
ICON_GAP = 6                         # px between the icon and the text
AMBER = (255, 176, 0)
RED = (255, 70, 60)
NONE, WARN, LIMIT = 0, 1, 2


def level(temp: float, warn: float, limit: float, was: int) -> int:
  """NONE / WARN / LIMIT for one reading, given the level it had"""
  if temp >= limit or (was == LIMIT and temp >= limit - HYST):
    return LIMIT
  if temp >= warn or (was >= WARN and temp >= warn - HYST):
    return WARN
  return NONE


class EgpuTemp:
  def __init__(self):
    self.gpu = NONE
    self.mem = NONE
    self.label: str | None = None
    self.level = NONE

  def update(self, state) -> None:
    """state: chestnutState, or None when it is missing or stale"""
    if state is None:
      self.gpu = self.mem = self.level = NONE
      self.label = None
      return
    self.gpu = level(state.tempC, GPU_WARN, GPU_TEMP_LIMIT, self.gpu)
    self.mem = level(state.memoryTempC, MEM_WARN, MEMORY_TEMP_LIMIT, self.mem)
    self.level = max(self.gpu, self.mem)
    if self.level == NONE:
      self.label = None
      return
    # the reading at the higher level; at the same level the one nearer to its own limit
    mem_first = (self.mem, state.memoryTempC - MEMORY_TEMP_LIMIT) >= (self.gpu, state.tempC - GPU_TEMP_LIMIT)
    self.label = f"MEM {state.memoryTempC:.0f}°C" if mem_first else f"GPU {state.tempC:.0f}°C"

  def draw(self, hud, rect) -> None:
    if self.label is None:
      return
    import raylib_nb as rl
    icon = hud._txt_chestnut_orange
    x, y = rect.x + 14, rect.y + rect.height - 10 - icon.height
    rl.draw_texture_ex(icon, rl.Vector2(x, y), 0.0, 1.0, rl.WHITE)
    r, g, b = RED if self.level == LIMIT else AMBER
    pos = rl.Vector2(x + icon.width + ICON_GAP, y + (icon.height - SIZE) / 2)
    rl.draw_text_ex(hud._font_bold, self.label, rl.Vector2(pos.x + 2, pos.y + 2), SIZE, 0, rl.Color(0, 0, 0, 160))
    rl.draw_text_ex(hud._font_bold, self.label, pos, SIZE, 0, rl.Color(r, g, b, 255))
