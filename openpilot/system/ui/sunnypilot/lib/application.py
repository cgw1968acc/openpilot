"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import os

import raylib_nb as rl

from openpilot.common.swaglog import cloudlog

SHOW_MOUSE_COORDS = os.getenv("SHOW_MOUSE_COORDS") == "1"
SUNNYPILOT_UI = os.getenv("SUNNYPILOT_UI", "1") == "1"


class GuiApplicationExt:
  _width: int
  _scale: float
  _scaled_width: int

  def __init__(self):
    self._show_mouse_coords = SHOW_MOUSE_COORDS

  @staticmethod
  def sunnypilot_ui() -> bool:
    return SUNNYPILOT_UI

  @staticmethod
  def smooth_font_sp(font, big_ui: bool) -> bool:
    """The big screen (comma 3X) draws its text as tnpb3 did: the glyph atlas gets mipmaps and trilinear filtering.
    Owner 2026-12-28 on the 3X: "this version's text is too small and uncomfortable, back to the old tnpb style" - all
    text, thin and unclear. Font files, sizes and the global text scale are the same as on tnpb3; what changed in this
    base is the filter: the atlas is rasterised at 200 px and drawn at 30-80 px with plain bilinear sampling, which
    drops most of each stroke (thin, broken edges). The comma four's small screen is left as it is.
    Returns whether it was applied; any failure leaves the bilinear filter the caller has already set."""
    if not big_ui:
      return False
    try:
      texture = font.texture
      rl.gen_texture_mipmaps(texture)
      if texture.mipmaps <= 1:  # no levels were made (a GPU without mipmap generation): trilinear would sample nothing
        cloudlog.warning("ui: no font mipmaps, the text stays bilinear")
        return False
      font.texture = texture
      rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_TRILINEAR)
      return True
    except Exception:
      cloudlog.exception("ui: font mipmaps failed, the text stays bilinear")
      return False

  def _draw_mouse_coordinates(self, font):
    coords_text = f"X:{int(rl.get_mouse_position().x)}, Y:{int(rl.get_mouse_position().y)}"

    green_color = rl.Color(0, 159, 47, 255)  # Match the green color of FPS counter

    # Calculate text width to position it at the right edge; estimate width based on text length
    # Each character is approximately 10-12 pixels wide at font size 20
    estimated_text_width = len(coords_text) * 11

    # Position text at the top right corner, 10px from the top
    screen_width = self._scaled_width if self._scale != 1.0 else self._width
    text_pos = rl.Vector2(screen_width - estimated_text_width - 10, 6)

    # Draw the text
    rl.draw_text_ex(font, coords_text, text_pos, 20, 0, green_color)

  def set_show_mouse_coords(self, show: bool):
    self._show_mouse_coords = show
