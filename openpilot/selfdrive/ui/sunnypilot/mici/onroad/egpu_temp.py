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
Owner 2026-12-31, after the first version (shown only from the warning on): "I want to see the temperature at all
times". So both readings are always drawn: "G68° M80°" (G the GPU, M its memory), each in its own colour - soft white
while ordinary, amber from its warning, red from its limit. The orange eGPU icon is added in front only from a
warning on. HYST keeps a colour from flickering at an edge. A stale or missing chestnutState shows nothing.

Where: first at the bottom left next to the model source icon (a5eb2dee5) - owner, the same day: "the numbers overlap
the distance below, try the top right". Now right-aligned at the top right, left of the confidence ball's lane.
"""
from openpilot.system.hardware.chestnut.status import GPU_TEMP_LIMIT, MEMORY_TEMP_LIMIT

GPU_WARN = GPU_TEMP_LIMIT - 10.0     # C
MEM_WARN = MEMORY_TEMP_LIMIT - 5.0   # C
HYST = 2.0                           # C under an edge before the level drops again
SIZE = 30                            # px
ICON_GAP = 6                         # px between the icon and the text
PART_GAP = 12                        # px between the two readings
RIGHT_CLEAR = 52                     # px from the right edge: the confidence ball's lane is 42 px wide
TOP = 8                              # px from the top edge
NONE, WARN, LIMIT = 0, 1, 2
COLOURS = {NONE: (235, 235, 235, 200), WARN: (255, 176, 0, 255), LIMIT: (255, 70, 60, 255)}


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
    self.level = NONE
    self.parts: list[tuple[str, int]] = []   # (text, level) per reading; empty = nothing drawn

  def update(self, state) -> None:
    """state: chestnutState, or None when it is missing or stale"""
    if state is None:
      self.gpu = self.mem = self.level = NONE
      self.parts = []
      return
    self.gpu = level(state.tempC, GPU_WARN, GPU_TEMP_LIMIT, self.gpu)
    self.mem = level(state.memoryTempC, MEM_WARN, MEMORY_TEMP_LIMIT, self.mem)
    self.level = max(self.gpu, self.mem)
    self.parts = [(f"G{state.tempC:.0f}°", self.gpu), (f"M{state.memoryTempC:.0f}°", self.mem)]

  def draw(self, hud, rect) -> None:
    if not self.parts:
      return
    import raylib_nb as rl
    from openpilot.system.ui.lib.text_measure import measure_text_cached
    icon = hud._txt_chestnut_orange
    widths = [measure_text_cached(hud._font_bold, text, SIZE).x for text, _ in self.parts]
    total = sum(widths) + PART_GAP * (len(widths) - 1) + (icon.width + ICON_GAP if self.level != NONE else 0)
    x, y = rect.x + rect.width - RIGHT_CLEAR - total, rect.y + TOP
    if self.level != NONE:
      rl.draw_texture_ex(icon, rl.Vector2(x, y + (SIZE - icon.height) / 2), 0.0, 1.0, rl.WHITE)
      x += icon.width + ICON_GAP
    for (text, lvl), w in zip(self.parts, widths, strict=True):
      rl.draw_text_ex(hud._font_bold, text, rl.Vector2(x + 2, y + 2), SIZE, 0, rl.Color(0, 0, 0, 160))
      rl.draw_text_ex(hud._font_bold, text, rl.Vector2(x, y), SIZE, 0, rl.Color(*COLOURS[lvl]))
      x += w + PART_GAP
