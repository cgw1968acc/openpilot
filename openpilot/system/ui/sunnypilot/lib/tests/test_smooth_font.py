import raylib_nb as rl

from openpilot.system.ui.sunnypilot.lib import application as A


def _font(size=2048):
  font = rl.Font()
  font.texture = rl.Texture(7, size, size, 1, 7)
  return font


def test_no_levels_made_stays_bilinear(monkeypatch):
  # a GPU that cannot generate mipmaps leaves the count at 1: trilinear on such a texture would draw nothing
  calls = []
  monkeypatch.setattr(A.rl, "gen_texture_mipmaps", lambda t: None)
  monkeypatch.setattr(A.rl, "set_texture_filter", lambda t, f: calls.append(f))
  font = _font()
  assert A.GuiApplicationExt.smooth_font_sp(font, True) is False and calls == [] and font.texture.mipmaps == 1


def test_a_count_the_library_set_is_kept(monkeypatch):
  def gen(t):
    t.mipmaps = 9
  seen = []
  monkeypatch.setattr(A.rl, "gen_texture_mipmaps", gen)
  monkeypatch.setattr(A.rl, "set_texture_filter", lambda t, f: seen.append(t.mipmaps))
  font = _font()
  assert A.GuiApplicationExt.smooth_font_sp(font, True) is True and seen == [9] and font.texture.mipmaps == 9
  assert font.texture.id == 7


def test_small_screen_is_left_alone(monkeypatch):
  monkeypatch.setattr(A.rl, "gen_texture_mipmaps", lambda t: 1 / 0)
  font = _font()
  assert A.GuiApplicationExt.smooth_font_sp(font, False) is False and font.texture.mipmaps == 1


def test_a_failure_keeps_the_callers_filter(monkeypatch):
  monkeypatch.setattr(A.rl, "gen_texture_mipmaps", lambda t: 1 / 0)
  font = _font()
  assert A.GuiApplicationExt.smooth_font_sp(font, True) is False and font.texture.mipmaps == 1
