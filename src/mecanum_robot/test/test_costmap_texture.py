"""ADR-026: costmap toàn cục dạng texture mịn kiểu ảnh mẫu Nav2 + nền map trơn."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from mecanum_robot.costmap_texture import (TextureStyle, map_levels_texture, prune_spurs, render_costmap_lut_texture,
                                           render_costmap_texture, write_textured_quad)

RES, SCALE = 0.0125, 4
INSCRIBED, INFLATION = 0.14, 0.30


def _wall_grid():
    """Phòng 3 × 3 m, tường dọc dày 5 ô (6 cm) ở giữa; nửa trên là ô chưa biết."""
    g = np.zeros((240, 240), np.int16)
    g[:, 118:123] = 100
    g[200:, :40] = -1
    return g


@pytest.fixture(scope="module")
def tex():
    return render_costmap_texture(_wall_grid(), RES, INSCRIBED, INFLATION, scale=SCALE,
                                  style=TextureStyle(grid_m=0.0))


def _px(m):
    return int(round(m / (RES / SCALE)))


def test_bands_by_distance(tex):
    style = TextureStyle()
    row = tex[480]                                        # hàng giữa, ảnh phóng ×4
    wall_center = 120 * SCALE + SCALE // 2
    edge = 123 * SCALE                                    # mép phải vùng vật cản
    assert np.allclose(row[edge + _px(0.07)], style.cyan, atol=6)            # trong inscribed ⇒ cyan
    band = row[edge + _px(0.22)].astype(int)                                 # giữa dải inflation ⇒ tím (đỏ→xanh)
    assert band[2] > 140 and band[1] < 110 and band[0] > band[1] + 40
    assert np.allclose(row[edge + _px(0.45)], style.free, atol=4)            # ngoài inflation ⇒ xám sáng
    near = row[wall_center - 3:wall_center + 4].astype(int)                  # đường tường ở giữa (±3 px)
    darkest = near[np.argmin(near[:, 1])]
    assert np.allclose(darkest, style.wall, atol=25)


def test_wall_line_is_thin_and_no_red(tex):
    style = TextureStyle()
    wall = np.all(np.abs(tex.astype(int) - np.array(style.wall)) < 30, axis=2)
    # chỉ trong vùng cyan quanh tường (dải ngoài cùng là xanh RViz gần màu tường — không phải đường tường)
    c0, c1 = 120 * SCALE - _px(INSCRIBED), 123 * SCALE + _px(INSCRIBED)
    widths = wall[:, c0:c1].sum(axis=1)[100:860]
    assert np.median(widths) <= 5                          # đường mảnh (≤ 5 px ở ×4 ≈ 1.6 cm)
    # ADR-091: dải trong cùng là đỏ RViz (249,0,6), không phải đỏ/nâu tùy biến của ảnh mẫu cũ.
    red_band = (tex[..., 0] > 200) & (tex[..., 1] < 20) & (tex[..., 2] < 40)
    assert red_band.any()
    assert not np.any((tex[..., 0] > 140) & (tex[..., 1] > 60) & (tex[..., 2] < 80))  # không có nâu cũ


def test_unknown_uses_background_color(tex):
    assert np.allclose(tex[900, 40], TextureStyle().unknown, atol=4)


def test_lut_texture_uses_sas_preview_tokens():
    from mecanum_robot.costmap_palette import (
        SAS_COSTMAP_FREE_RGB, SAS_COSTMAP_INSCRIBED_RGB, SAS_COSTMAP_LETHAL_RGB,
        SAS_COSTMAP_UNKNOWN_RGB, sas_costmap_level_rgb,
    )
    rgb = render_costmap_lut_texture(np.array([[0, 99, 100, -1, 50]], np.int16), scale=1)
    assert tuple(rgb[0, 0]) == SAS_COSTMAP_FREE_RGB
    assert tuple(rgb[0, 1]) == SAS_COSTMAP_INSCRIBED_RGB
    assert tuple(rgb[0, 2]) == SAS_COSTMAP_LETHAL_RGB
    assert tuple(rgb[0, 3]) == SAS_COSTMAP_UNKNOWN_RGB
    assert tuple(rgb[0, 4]) == sas_costmap_level_rgb(50)


def test_prune_spurs_removes_short_branch():
    sk = np.zeros((40, 80), bool)
    sk[20, 5:75] = True                                    # thân chính
    sk[12:20, 40] = True                                   # gai 8 px
    out = prune_spurs(sk, 12)
    assert out[20, 5:75].all() and not out[12:19, 40].any()


def test_textured_quad_files_and_hash(tmp_path, tex):
    dae = write_textured_quad(tex, 3.0, 3.0, prefix="t", directory=tmp_path)
    root = ET.parse(dae).getroot()
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    png = root.find(".//c:image/c:init_from", ns).text
    assert (tmp_path / png).is_file() and png.endswith(".png")
    assert root.find(".//c:diffuse/c:texture", ns) is not None
    assert root.find(".//c:float_array[@id='uv-a']", ns).text.split() == "0 0 1 0 1 1 0 1".split()
    same = write_textured_quad(tex, 3.0, 3.0, prefix="t", directory=tmp_path)
    assert same == dae
    other = tex.copy()
    other[0, 0] = 0
    assert write_textured_quad(other, 3.0, 3.0, prefix="t", directory=tmp_path) != dae
    for i in range(8):                                     # chỉ giữ 6 bộ gần nhất
        variant = tex.copy()
        variant[1, i] = i
        write_textured_quad(variant, 3.0, 3.0, prefix="t", directory=tmp_path, keep=6)
    assert len(list(tmp_path.glob("t_*.dae"))) == 6


def test_map_background_is_flat():
    g = np.array([[0, 0, 100], [-1, 30, 100]], np.int16)
    img = map_levels_texture(g)
    assert np.all(img[0, 0] == img[1, 1])                  # mọi ô trống cùng một màu (không caro)
    assert np.all(img[1, 0] == TextureStyle().unknown)


def test_visualizer_texture_and_map_markers(tmp_path, monkeypatch):
    pytest.importorskip("visualization_msgs")
    from nav_msgs.msg import OccupancyGrid

    import mecanum_robot.costmap_texture as ct
    from mecanum_robot.costmap_visualizer import map_mesh_marker, texture_marker
    monkeypatch.setattr(ct, "TEXTURE_DIR", tmp_path)
    monkeypatch.setattr(ct.write_textured_quad, "__defaults__", ("costmap", tmp_path, 6))
    msg = OccupancyGrid()
    msg.header.frame_id = "map"
    msg.info.width = msg.info.height = 80
    msg.info.resolution = 0.025
    msg.info.origin.position.x, msg.info.origin.position.y = -1.0, -2.0
    msg.info.origin.orientation.w = 1.0
    grid = np.zeros((80, 80), np.int16)
    grid[:, 40] = 100
    msg.data = grid.ravel().tolist()
    marker = texture_marker(msg, INSCRIBED, INFLATION)
    assert marker.type == marker.MESH_RESOURCE and marker.mesh_resource.startswith("file://")
    assert marker.mesh_use_embedded_materials and marker.color.a == 0.0       # màu 0 ⇒ RViz giữ đúng màu texture
    assert (marker.pose.position.x, marker.pose.position.y) == (-1.0, -2.0)
    mesh = map_mesh_marker(msg)
    assert mesh.type == mesh.TRIANGLE_LIST and len(mesh.points) == len(mesh.colors) > 0


def test_band_colour_order_matches_nav2_reference():
    """Lát cắt ảnh mẫu Nav2 (2026-11-18): sàn → tím-xanh → tím-đỏ → cyan → đường tường. Bản cũ thiếu tông tím-đỏ."""
    import numpy as np

    from mecanum_robot.costmap_texture import TextureStyle, render_costmap_texture
    levels = np.zeros((40, 80), np.int16)
    levels[:, 40] = 100                                       # một tường đứng mảnh, độ phân giải 0.025 m
    rgb = render_costmap_texture(levels, 0.025, 0.14, 0.30, scale=4, style=TextureStyle(grid_m=0)).astype(int)
    row = rgb[80]
    wall_px = 40 * 4 + 2
    sample = {name: row[wall_px - int(d / 0.025 * 4)] for name, d in
              (("cyan", 0.08), ("red_violet", 0.17), ("blue_violet", 0.27), ("floor", 0.45))}
    assert sample["cyan"][1] > 200 and sample["cyan"][2] > 200
    assert sample["red_violet"][0] > sample["red_violet"][2] - 20 and sample["red_violet"][0] > 130    # tông đỏ-tím
    assert sample["blue_violet"][2] > sample["blue_violet"][0] + 30                                      # tông xanh-tím
    assert min(sample["floor"]) > 220


def test_costmap_preview_tool_runs_on_any_map(tmp_path):
    import importlib.util
    from pathlib import Path

    import cv2
    import numpy as np
    img = np.full((60, 60), 254, np.uint8)
    img[30, 10:50] = 0
    cv2.imwrite(str(tmp_path / "m.pgm"), img)
    (tmp_path / "m.yaml").write_text("image: m.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n"
                                     "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    tool = Path(__file__).resolve().parents[3] / "tools" / "costmap_preview.py"
    spec = importlib.util.spec_from_file_location("costmap_preview", tool)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    rgb = mod.preview(tmp_path / "m.yaml", scale=2)
    assert rgb.shape == (120, 120, 3)
    assert (rgb[60, :, 1] > 200).any() and (rgb[60, :, 2] > 200).any()      # có cyan quanh tường


def test_adr138_display_band_covers_unknown_outside_boundary_wall():
    """ADR-138: ô chưa biết sát tường bao hiện dải màu (chỉ hiển thị); xa hơn bán kính vẫn chưa biết; ô gốc không đổi."""
    from mecanum_robot.costmap_texture import display_inflate_levels
    res = 0.0125
    g = np.full((40, 80), -1, np.int16)
    g[:, :40] = 0                       # trong phòng: trống
    g[:, 40] = 100                      # tường bao
    g[:, 41:52] = np.where(np.arange(41, 52) * 0 == 0, 99, 99)   # Nav2: inscribed vào unknown (inflate_unknown=false)
    out = display_inflate_levels(g, res, 0.34, 10.0, 0.14)
    assert out[10, 45] == 99                                  # trong bán kính nội tiếp ⇒ cyan
    assert 1 <= out[10, 55] <= 98                             # 0.19 m ngoài tường ⇒ dải hồng/lavender (trước là −1, xám)
    assert out[10, 75] == -1                                  # 0.44 m > R ⇒ vẫn chưa biết
    assert (out[:, :40] == g[:, :40]).all() and (out[:, 40] == 100).all()
    assert g[10, 55] == -1                                    # không sửa mảng gốc
