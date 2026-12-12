"""ADR-096 — test palette costmap tĩnh + virtual band của SAS Pre-Nav Editor.

Phạm vi (chỉ hiển thị, KHÔNG đổi semantics costmap):
  A. Palette static: 0/1/252/253/254/255 đúng token, gradient đơn điệu, thuần.
  B. Virtual band: thứ tự halo→mid→center, bề rộng tăng dần, sàn zoom, fill 36 %.
  C. Alpha theo mode preview + thứ tự layer.
  D. Guardrail: không ghi file, không đổi cost value / no-entry semantics,
     script order đúng, hook overlay có mặt.
  E. Headless screenshot 1280×800 và 1024×768 (Chrome; skip nếu thiếu Chrome).

Node thuần: module palette là UMD nên test nạp bằng ``require()``.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
WEB = REPO / "src" / "mecanum_robot" / "mecanum_robot" / "sas_map_editor_web"
PALETTE_JS = WEB / "pre_nav_palette.js"
PRE_NAV_JS = WEB / "pre_nav.js"
INDEX_HTML = WEB / "index.html"
NODE = shutil.which("node")

# Tokens theo spec đã chốt (ADR-096).
EXPECT = {
    "free": "#fefefe",
    "lethal": "#450949",      # ADR-137: đo ảnh mẫu arXiv
    "inscribed": "#c3fbfd",
    "near": "#deb6c8",
    "far": "#c8b5e1",
    "unknown": "#b0b0a8",
    "center": "#78f0f0",
    "mid": "#e050e8",
    "halo": "#7048b8",
}

pytestmark = pytest.mark.skipif(
    NODE is None, reason="node không có sẵn — không chạy được palette module"
)


def _node(script: str) -> dict:
    """Chạy ``node -e`` và trả về JSON parse được."""
    env = dict(os.environ, NODE_PATH=str(WEB))
    proc = subprocess.run(
        [NODE, "-e", script],
        cwd=str(WEB),
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert proc.returncode == 0, f"node lỗi:\n{proc.stdout}\n{proc.stderr}"
    return json.loads(proc.stdout)


def _palette(payload: str) -> dict:
    script = (
        "const P=require(" + json.dumps(str(PALETTE_JS)) + ");"
        "const out=(()=>{" + payload + "})();"
        "process.stdout.write(JSON.stringify(out));"
    )
    return _node(script)


@pytest.fixture(scope="module")
def pal() -> dict:
    """Module palette nạp một lần, kèm các probe dùng chung."""
    return _palette(
        """
        const hex = P.staticCostHex;
        const rgb = P.staticCostRgb;
        const d = (a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
        const near = P.hexToRgb(P.STATIC.inflNear);
        return {
          version: P.VERSION,
          tokens: {
            free: P.STATIC.free, unknown: P.STATIC.unknown, lethal: P.STATIC.lethal,
            inscribed: P.STATIC.inscribed, inflNear: P.STATIC.inflNear, inflFar: P.STATIC.inflFar,
            center: P.VIRTUAL.center, mid: P.VIRTUAL.mid, halo: P.VIRTUAL.halo,
          },
          at: {
            c0: hex(0), c1: hex(1), c128: hex(128), c252: hex(252),
            c253: hex(253), c254: hex(254), c255: hex(255),
          },
          rgb: {
            c0: rgb(0), c1: rgb(1), c252: rgb(252),
            c253: rgb(253), c254: rgb(254), c255: rgb(255),
          },
          distToNear: {c1: d(rgb(1), near), c128: d(rgb(128), near), c252: d(rgb(252), near)},
          kinds: {c0: P.costKind(0), c1: P.costKind(1), c252: P.costKind(252),
                  c253: P.costKind(253), c254: P.costKind(254), c255: P.costKind(255)},
          layerOrder: P.layerOrder(),
          alpha: {
            staticFree: P.previewAlpha('static','free'),
            staticUnknown: P.previewAlpha('static','unknown'),
            staticInflation: P.previewAlpha('static','inflation'),
            staticLethal: P.previewAlpha('static','lethal'),
            combinedFree: P.previewAlpha('combined','free'),
            combinedUnknown: P.previewAlpha('combined','unknown'),
            combinedInflation: P.previewAlpha('combined','inflation'),
            combinedLethal: P.previewAlpha('combined','lethal'),
            virtualFree: P.previewAlpha('virtual','free'),
            virtualUnknown: P.previewAlpha('virtual','unknown'),
            editedFree: P.previewAlpha('edited','free'),
          },
          fillRgba: P.VIRTUAL_FILL_RGBA,
          fillAlpha: P.VIRTUAL_FILL_ALPHA,
        };
        """
    )


# --------------------------------------------------------------------------
# A — palette static
# --------------------------------------------------------------------------
def test_a_static_tokens_exact(pal: dict) -> None:
    tokens = {k: v.lower() for k, v in pal["tokens"].items()}
    assert tokens["free"] == EXPECT["free"]
    assert tokens["lethal"] == EXPECT["lethal"]
    assert tokens["inscribed"] == EXPECT["inscribed"]
    assert tokens["inflNear"] == EXPECT["near"]
    assert tokens["inflFar"] == EXPECT["far"]
    assert tokens["unknown"] == EXPECT["unknown"]
    assert tokens["center"] == EXPECT["center"]
    assert tokens["mid"] == EXPECT["mid"]
    assert tokens["halo"] == EXPECT["halo"]


def test_a_cost_boundaries(pal: dict) -> None:
    at = pal["at"]
    assert at["c0"] == EXPECT["free"]
    assert at["c1"] == EXPECT["far"]
    assert at["c252"] == EXPECT["near"]
    assert at["c253"] == EXPECT["inscribed"]
    assert at["c254"] == EXPECT["lethal"]
    assert at["c255"] == EXPECT["unknown"]
    # unknown phải KHÁC free và KHÁC obstacle (đọc được 3 nhóm).
    assert at["c255"] != at["c0"] and at["c255"] != at["c254"]
    # RGB đúng giá trị spec.
    assert pal["rgb"]["c254"] == [69, 9, 73]
    assert pal["rgb"]["c253"] == [195, 251, 253]
    assert pal["rgb"]["c252"] == [222, 182, 200]
    assert pal["rgb"]["c1"] == [200, 181, 225]
    assert pal["rgb"]["c0"] == [254, 254, 254]
    assert pal["rgb"]["c255"] == [176, 176, 168]


def test_a_gradient_monotonic_toward_obstacle(pal: dict) -> None:
    """Cost càng gần 254 thì càng sát màu obstacle (khoảng cách giảm dần)."""
    dist = pal["distToNear"]
    assert dist["c252"] < dist["c128"] < dist["c1"]
    assert dist["c252"] == 0.0


def test_a_cost_kind_mapping(pal: dict) -> None:
    kinds = pal["kinds"]
    assert kinds["c0"] == "free"
    assert kinds["c1"] == "inflation"
    assert kinds["c252"] == "inflation"
    assert kinds["c253"] == "inflation"  # 253 vẫn đi chung nhóm inflation (alpha 0.90)
    assert kinds["c254"] == "lethal"
    assert kinds["c255"] == "unknown"


def test_a_python_runtime_palette_matches_js_tokens() -> None:
    from mecanum_robot.costmap_palette import sas_costmap_byte_rgb
    expected = _palette(
        "return [0,1,50,128,200,252,253,254,255].map(c=>P.staticCostRgb(c));"
    )
    # _palette returns a list here; dict() is not needed.
    assert expected == [list(sas_costmap_byte_rgb(v)) for v in (0, 1, 50, 128, 200, 252, 253, 254, 255)]


def test_a_exact_euclidean_distance_transform() -> None:
    """Diagonal distance must be sqrt(2), not the old chamfer value 2."""
    out = _palette(
        """
        const seed = new Uint8Array(25); seed[12] = 1;  // 5x5 centre
        const d = P.distanceField(seed, 5, 5, 10);
        const at = (x,y)=>+d[y*5+x].toFixed(6);
        const empty = P.distanceField(new Uint8Array(9), 3, 3, 10);
        return {centre: at(2,2), side: at(2,3), diagonal: at(3,3), far: at(4,4),
                emptyFinite: empty.every(v=>!isFinite(v))};
        """
    )
    assert out["centre"] == 0.0
    assert out["side"] == 1.0
    assert abs(out["diagonal"] - 2 ** 0.5) < 1e-6
    assert abs(out["far"] - 8 ** 0.5) < 1e-6
    assert out["emptyFinite"] is True


def test_a_padding_grid_extends_inflation_outside_map() -> None:
    """Display-only padding must let distance/cost continue past the map edge."""
    out = _palette(
        """
        // 3x3 map wall on the top-left cell inside a 7x7 padded grid at (2,2).
        const w = 7, h = 7, seed = new Uint8Array(w*h); seed[2*w+2] = 1;
        const d = P.distanceField(seed, w, h, 10);
        const cost = P.inflateCosts(
          Uint8Array.from([...Array(w*h)].map((_,i)=>i===2*w+2?254:0)),
          d, w, h, 1.0, 10.0, 0.05, 0.14);
        return {outsideLeft: d[2*w+1], outsideTop: d[1*w+2],
                corner: +d[1*w+1].toFixed(6), outsideCost: cost[2*w+1]};
        """
    )
    assert out["outsideLeft"] == 1.0
    assert out["outsideTop"] == 1.0
    assert abs(out["corner"] - 2 ** 0.5) < 1e-6
    assert out["outsideCost"] == 253  # 0.05 m <= inscribed 0.14 m


def test_a_inflation_cost_matches_nav2_formula() -> None:
    """Code-level parity with nav2_costmap_2d/inflation_layer.hpp."""
    out = _palette(
        """
        const seed = new Uint8Array(25); seed[12] = 1;
        const cost = new Uint8Array(25); cost[12] = 254;
        const d = P.distanceField(seed, 5, 5, 10);
        const c = P.inflateCosts(cost, d, 5, 5, 0.5, 10.0, 0.1, 0.1);
        return {seed: c[12], inscribed: c[13], outside: c[0],
                expectedOut: Math.floor(252*Math.exp(-10.0*(Math.SQRT2*0.2-0.1)))};
        """
    )
    # 0.1 m from seed equals inscribed -> 253; corner is sqrt(8) cells away.
    assert out["seed"] == 254
    assert out["inscribed"] == 253
    assert out["outside"] == out["expectedOut"]


def test_a_version_and_purity(pal: dict) -> None:
    assert re.match(r"^\d+\.\d+\.\d+$", pal["version"])
    # Gọi lại 2 lần phải cho cùng kết quả (không có trạng thái ẩn).
    again = _palette("return {a: P.staticCostRgb(200), b: P.staticCostRgb(200)};")
    assert again["a"] == again["b"]
    assert again["a"] != pal["rgb"]["c252"]  # không dùng chung mảng trả về


# --------------------------------------------------------------------------
# B — virtual band
# --------------------------------------------------------------------------
@pytest.mark.parametrize("res,zoom,thickness", [
    (0.0125, 1.0, 0.05),
    (0.0125, 2.04, 0.05),
    (0.05, 1.0, 0.10),
    (0.05, 4.0, 0.02),
])
def test_b_band_order_colors_and_monotonic_width(res: float, zoom: float, thickness: float) -> None:
    out = _palette(
        f"const plan=P.bandPlan({{resolution:{res},zoom:{zoom},thicknessM:{thickness}}});"
        "return {order: plan.map(b=>b.key), colors: plan.map(b=>b.color),"
        " widths: plan.map(b=>b.widthMapPx)};"
    )
    assert out["order"] == ["violet", "magenta", "cyan"]  # halo → mid → center
    assert [c.lower() for c in out["colors"]] == [EXPECT["halo"], EXPECT["mid"], EXPECT["center"]]
    widths = out["widths"]
    assert widths[0] > widths[1] > widths[2] > 0


def test_b_band_widths_in_metres_match_spec() -> None:
    out = _palette(
        "const plan=P.bandPlan({resolution:0.05,zoom:1,thicknessM:0.05});"
        "return {m: plan.map(b=>+b.widthM.toFixed(4)), px: plan.map(b=>+b.widthMapPx.toFixed(4))};"
    )
    # thickness 0.05 → cyan 0.10, magenta 0.16, violet 0.22 (tổng bề rộng, mét).
    assert out["m"] == [0.22, 0.16, 0.10]
    # res 0.05 m/px, zoom 1 → widthMapPx = max(widthM / res, 2.4 / zoom).
    # violet 4.4 và magenta 3.2 vượt sàn; cyan 2.0 bị sàn 2.4 nâng lên.
    assert out["px"] == [4.4, 3.2, 2.4]


def test_b_band_min_screen_floor_when_zoomed_out() -> None:
    """Zoom nhỏ thì bề rộng tối thiểu 2.4 screen-px (2.4/zoom map-px)."""
    out = _palette(
        "const plan=P.bandPlan({resolution:0.5,zoom:0.05,thicknessM:0.01});"
        "return plan.map(b=>+b.widthMapPx.toFixed(3));"
    )
    assert out == [48.0, 48.0, 48.0]  # 2.4 / 0.05 = 48 map-px
    # Ở res thô + zoom 1 thì bề rộng theo mét vẫn nhỏ hơn sàn → sàn thắng.
    normal = _palette(
        "const plan=P.bandPlan({resolution:0.5,zoom:1,thicknessM:0.01});"
        "return plan.map(b=>+b.widthMapPx.toFixed(3));"
    )
    assert normal == [2.4, 2.4, 2.4]


def test_b_thickness_floor_0_06m() -> None:
    out = _palette(
        "const plan=P.bandPlan({resolution:0.05,zoom:1,thicknessM:0.001});"
        "return plan.map(b=>+b.widthM.toFixed(4));"
    )
    assert out[2] == 0.06  # max(2×0.001, 0.06)


def test_b_closed_flag_and_fill() -> None:
    out = _palette(
        """
        const spec = (kind, filled) => P.virtualPathSpec(
          {kind, filled, thickness_m: 0.05}, {resolution: 0.05, zoom: 1});
        return {
          polygon: spec('polygon', false),
          polygonFilled: spec('polygon', true),
          rectFilled: spec('rect', true),
          rectangleFilled: spec('rectangle', true),
          polyline: spec('polyline', false),
          circle: spec('circle', false),
          join: spec('polygon', true).lineJoin,
          cap: spec('polygon', true).lineCap,
        };
        """
    )
    assert out["polygon"]["closed"] is True
    assert out["polygon"]["filled"] is False
    assert out["polygon"]["fillRgba"] is None
    assert out["polygonFilled"]["fillAlpha"] == pytest.approx(0.36)
    assert out["rectFilled"]["fillAlpha"] == pytest.approx(0.36)
    assert out["rectangleFilled"]["fillAlpha"] == pytest.approx(0.36)
    assert out["polyline"]["closed"] is False
    assert out["circle"]["closed"] is True
    assert out["join"] == "round"
    assert out["cap"] == "round"


def test_b_fill_token_is_36_percent_magenta() -> None:
    assert _palette("return {f: P.VIRTUAL_FILL_RGBA, a: P.VIRTUAL_FILL_ALPHA};") == {
        "f": "rgba(224,80,232,0.36)",
        "a": 0.36,
    }


def test_b_band_plan_pure_input_not_mutated() -> None:
    out = _palette(
        """
        const shape = {kind:'polygon', filled:true, thickness_m:0.05, points_px:[[1,2],[3,4]]};
        const before = JSON.stringify(shape);
        P.virtualPathSpec(shape, {resolution:0.05, zoom:1});
        P.bandPlan({resolution:0.05, zoom:1, thicknessM:0.05});
        return {same: JSON.stringify(shape) === before};
        """
    )
    assert out["same"] is True


# --------------------------------------------------------------------------
# C — alpha theo mode + thứ tự layer
# --------------------------------------------------------------------------
def test_c_alpha_table() -> None:
    a = _palette(
        """
        return {
          staticFree: P.previewAlpha('static','free'),
          staticUnknown: P.previewAlpha('static','unknown'),
          staticInflation: P.previewAlpha('static','inflation'),
          staticLethal: P.previewAlpha('static','lethal'),
          combinedFree: P.previewAlpha('combined','free'),
          combinedUnknown: P.previewAlpha('combined','unknown'),
          combinedInflation: P.previewAlpha('combined','inflation'),
          combinedLethal: P.previewAlpha('combined','lethal'),
          virtualFree: P.previewAlpha('virtual','free'),
          virtualUnknown: P.previewAlpha('virtual','unknown'),
          editedFree: P.previewAlpha('edited','free'),
        };
        """
    )
    assert a["staticFree"] == pytest.approx(1.00)      # ADR-137: màu đặc như ảnh mẫu
    assert a["staticUnknown"] == pytest.approx(0.55)
    assert a["staticInflation"] == pytest.approx(1.00)
    assert a["staticLethal"] == pytest.approx(1.00)
    assert a["combinedFree"] == pytest.approx(0.62)
    assert a["combinedUnknown"] == pytest.approx(0.50)
    assert a["combinedInflation"] == pytest.approx(1.00)   # ADR-138
    assert a["combinedLethal"] == pytest.approx(1.00)
    assert a["virtualFree"] == 0.0       # map gốc phải đọc được
    assert a["virtualUnknown"] == pytest.approx(0.35)
    assert a["editedFree"] == 1.0
    # unknown mờ hơn free/lethal trong cùng mode → phân biệt được.
    assert a["staticUnknown"] < a["staticFree"]


def test_c_layer_order() -> None:
    assert _palette("return {order: P.layerOrder()};")["order"] == [
        "map",
        "static",
        "virtual",
        "overlay",
    ]


# --------------------------------------------------------------------------
# D — guardrail: không đổi semantics, không ghi file, hook có mặt
# --------------------------------------------------------------------------
def test_d_palette_module_is_pure_no_fs_no_dom() -> None:
    src = PALETTE_JS.read_text(encoding="utf-8")
    # Bỏ comment để không đếm nhầm câu mô tả "nạp qua window.SASPalette".
    code = "\n".join(
        line for line in src.splitlines()
        if not line.strip().startswith("*") and not line.strip().startswith("/*")
    )
    for banned in ("require('fs')", 'require("fs")', "require('child_process')",
                   "writeFile", "readFile", "document.", "window.", "fetch("):
        assert banned not in code, f"palette module chứa API ngoài phạm vi: {banned}"
    assert "module.exports" in code and "SASPalette" in code


def test_d_collect_virtual_shapes_semantics_unchanged() -> None:
    """Polygon no-entry semantics giữ nguyên: filled/cost chỉ đọc, không bị ghi đè."""
    src = PRE_NAV_JS.read_text(encoding="utf-8")
    assert "filled: s.filled === true" in src
    assert "cost: s.cost || 254" in src
    # Path render (buildPreviewImage … trước renderPreview) chỉ ĐỌC dữ liệu.
    start = src.find("function buildPreviewImage")
    end = src.find("function renderPreview")
    assert start != -1 and end != -1 and start < end
    render_section = src[start:end]
    # Dùng regex để không nhầm "===" với phép gán.
    for pattern in (r"\bs\.filled\s*=(?!=)", r"\bs\.cost\s*=(?!=)",
                    r"\bsh\.filled\s*=(?!=)", r"\bsh\.cost\s*=(?!=)",
                    r"\bfilled\s*=\s*true", r"\.cost\s*=\s*254"):
        assert not re.search(pattern, render_section), (
            f"render path ghi đè dữ liệu: {pattern}"
        )
    # Band là hiển thị: không còn raster virtual trong buildPreviewImage.
    body = src.split("function buildPreviewImage", 1)[1].split("\n  }", 1)[0]
    assert "virtualSeedAndCost" not in body
    assert "inflateCosts" in body  # vẫn tính static inflation


def test_d_index_script_order_and_overlay_hook() -> None:
    html = INDEX_HTML.read_text(encoding="utf-8")
    i_palette = html.find('src="pre_nav_palette.js"')
    i_pre_nav = html.find('src="pre_nav.js"')
    assert i_palette != -1, "thiếu <script> pre_nav_palette.js"
    assert i_pre_nav != -1
    assert i_palette < i_pre_nav, "palette phải nạp TRƯỚC pre_nav.js"
    assert html.count('src="pre_nav_palette.js"') == 1
    # Hook thứ 4: drawShapeOverlay nhường shape virtual cho SASPreNav.
    hook = html[html.find("function drawShapeOverlay"):]
    hook = hook[:hook.find("\nfunction ")] if "\nfunction " in hook else hook[:4000]
    assert "overlayForVirtual" in hook
    assert "s.virtual === true" in hook or "s.target === 'virtual'" in hook


def test_d_pre_nav_uses_palette_tokens_not_legacy_hex() -> None:
    src = PRE_NAV_JS.read_text(encoding="utf-8")
    # Không còn bảng màu cũ.
    for legacy in ("#e123a0", "#ff7800", "#ffcd3c", "#64e63c", "VIRTUAL_STOPS"):
        assert legacy not in src, f"vẫn còn màu legacy: {legacy}"
    assert "PAL.STATIC.lethal" in src and "PAL.VIRTUAL.center" in src
    # Cache key phải kèm palette version để không dùng ảnh cũ sau đổi token.
    assert "PAL.VERSION" in src  # cache key phải kèm palette version


def test_d_map_artifacts_untouched_by_palette_files() -> None:
    """Palette chỉ là file JS tĩnh — không đụng PGM/YAML/costmap plugin."""
    web_files = {p.name for p in WEB.glob("*")}
    assert {"pre_nav_palette.js", "pre_nav.js", "index.html", "pre_nav.css"} <= web_files
    # costmap_palette.py (RViz/dashboard) không bị sửa trong task này.
    costmap_palette = REPO / "src" / "mecanum_robot" / "mecanum_robot" / "costmap_palette.py"
    assert costmap_palette.is_file()


# --------------------------------------------------------------------------
# F — ADR-114 static preview padding ngoài biên (display-only)
# --------------------------------------------------------------------------
def test_f_padding_cells_scale_with_resolution_and_radius() -> None:
    out = _palette(
        """
        const f = P.previewPaddingCells;
        return {
          a: f({resolution:0.05, inflationRadiusM:0.34, extraCells:2}),
          b: f({resolution:0.05, inflationRadiusM:0.24, extraCells:2}),
          c: f({resolution:0.0125, inflationRadiusM:0.55, extraCells:2}),
          zeroRadius: f({resolution:0.05, inflationRadiusM:0}),
          badRes: f({resolution:0, inflationRadiusM:0.34}),
          capped: f({resolution:0.001, inflationRadiusM:5, extraCells:2, maxCells:32}),
        };
        """
    )
    assert out["a"] == 9       # ceil(6.8)+2
    assert out["b"] == 7       # ceil(4.8)+2
    assert out["c"] == 46      # ceil(44)+2
    assert out["zeroRadius"] == 0
    assert out["badRes"] == 9  # fallback res 0.05
    assert out["capped"] == 32


def test_f_renderer_has_bounded_padding_and_fallback_hooks() -> None:
    js = PRE_NAV_JS.read_text(encoding="utf-8")
    assert "staticSeedPadded(" in js
    assert "previewPaddingCells(" in js
    assert "PREVIEW_MAX_PIXELS" in js and "PREVIEW_MAX_PAD_CELLS" in js
    assert "_pnPad" in js
    assert "drawImage(PN.cache.image, -ppad.left, -ppad.top" in js
    assert "fallback W×H" in js
    # padding chỉ là preview: thân buildPreviewImage không ghi state.map.
    start = js.index("function buildPreviewImage(")
    end = js.index("// ------------------------------------------------- ADR-096 virtual bands", start)
    preview_body = js[start:end]
    assert "state.map.data =" not in preview_body and "PN.pendingMap =" not in preview_body
    html = INDEX_HTML.read_text(encoding="utf-8")
    assert "previewPadMapPx" in html and "fitW" in html and "fitH" in html


def test_f_palette_colors_are_unchanged_after_padding_feature() -> None:
    out = _palette(
        "return {static: P.STATIC, alpha: P.ALPHA, version: P.VERSION};"
    )
    static = {k: v.lower() for k, v in out["static"].items()}
    assert static["free"] == EXPECT["free"]
    assert static["unknown"] == EXPECT["unknown"]
    assert static["lethal"] == EXPECT["lethal"]
    assert static["inscribed"] == EXPECT["inscribed"]
    assert static["inflNear"] == EXPECT["near"]
    assert static["inflFar"] == EXPECT["far"]
    assert out["alpha"]["static"]["inflation"] == 1.00
    assert out["alpha"]["combined"]["inflation"] == 1.00   # ADR-138


PADDING_INJECT_JS = """
<script>
(function () {
  function wait(tries) {
    if (tries > 240) { document.title = 'PAD_TIMEOUT'; return; }
    if (!window.SASPreNav || typeof state === 'undefined') {
      return setTimeout(function () { wait(tries + 1); }, 50);
    }
    try {
      var W = 120, H = 80, data = new Uint8Array(W * H); data.fill(254);
      // Walls at all four original-map boundaries + one unknown cell inside.
      for (var x = 0; x < W; x += 1) { data[x] = 0; data[(H - 1) * W + x] = 0; }
      for (var y = 0; y < H; y += 1) { data[y * W] = 0; data[y * W + W - 1] = 0; }
      data[10 * W + 10] = 205;                  // unknown, must stay unknown
      var sumBefore = 0;
      for (var si = 0; si < data.length; si += 1) sumBefore += data[si];
      state.map = { width: W, height: H, data: data };
      state.meta = { resolution: 0.05, origin: [0, 0, 0], negate: 0,
                     occupied_thresh: 0.65, free_thresh: 0.25 };
      state.mapRot = 0;
      var PN = window.SASPreNav;
      PN.previewMode = 'static';
      PN.costmapVisible = true;
      PN.cache.lastKey = '';
      window.redraw();
      var sumAfter = 0;
      for (var ai = 0; ai < data.length; ai += 1) sumAfter += data[ai];
      var im = PN.cache.image;
      if (!im) { document.title = 'PAD_NO_IMAGE'; return; }
      var p = im._pnPad || { left: 0, top: 0 };
      function px(x, y) {
        var d = im.getContext('2d').getImageData(x, y, 1, 1).data;
        return [d[0], d[1], d[2], d[3]];
      }
      document.title = 'PAD_TEST ' + JSON.stringify({
        pad: p, w: im.width, h: im.height,
        leftNear: px(p.left - 2, p.top + 40),
        leftMid: px(p.left - 3, p.top + 40),
        leftFar: px(p.left - 4, p.top + 40),
        leftBeyond: px(0, p.top + 40),
        leftCore: px(p.left, p.top + 40),
        rightNear: px(p.left + W + 1, p.top + 40),
        topNear: px(p.left + 60, p.top - 2),
        bottomNear: px(p.left + 60, p.top + H + 1),
        insideFree: px(p.left + 30, p.top + 40),
        insideUnknown: px(p.left + 10, p.top + 10),
        mapBytes: data.length, mapSumSame: sumBefore === sumAfter,
      });
    } catch (err) { document.title = 'PAD_ERR ' + String(err); }
  }
  wait(0);
})();
</script>
"""


def _build_padding_harness(tmp_path: Path) -> Path:
    harness = tmp_path / "padding"
    shutil.copytree(WEB, harness)
    index = harness / "index.html"
    index.write_text(index.read_text(encoding="utf-8") + PADDING_INJECT_JS, encoding="utf-8")
    return harness


# --------------------------------------------------------------------------
# E — headless screenshot 1280×800 và 1024×768
# --------------------------------------------------------------------------
def _find_chrome() -> str | None:
    for key in ("CHROME_BIN", "CHROMIUM_BIN"):
        val = os.environ.get(key)
        if val and Path(val).is_file():
            return val
    for name in ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser"):
        found = shutil.which(name)
        if found:
            return found
    candidates = [
        "/mnt/c/Program Files/Google/Chrome/Application/chrome.exe",
        "/mnt/c/Program Files (x86)/Google/Chrome/Application/chrome.exe",
        "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    ]
    for path in candidates:
        if Path(path).is_file():
            return path
    return None


def _to_native_path(path: Path) -> str:
    """Chrome.exe chạy qua WSL cần path Windows, không phải /tmp/... POSIX."""
    text = str(path)
    if text.startswith("/mnt/c/"):
        return "C:\\" + text[7:].replace("/", "\\")
    which = shutil.which("wslpath")
    if which:
        proc = subprocess.run([which, "-w", text], capture_output=True, text=True)
        if proc.returncode == 0 and proc.stdout.strip():
            return proc.stdout.strip()
    return text


def _free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


INJECT_JS = """
<script>
(function () {
  function waitFor(fn, cb, tries) {
    tries = tries || 0;
    if (fn()) return cb();
    if (tries > 300) { document.title = 'VIZ_TIMEOUT'; return; }
    setTimeout(function () { waitFor(fn, cb, tries + 1); }, 50);
  }
  function add(id, o) {
    var s = Object.assign({ id: id, name: 'vz' + id, target: 'virtual', virtual: true,
      style: 'stroke', width: 4, cost: 254, filled: false, thickness_m: 0.05,
      enabled: true, uuid: 'uuid-' + id }, o);
    state.shapes.set(id, s);
  }
  fetch('map3_map_normalized_4x.pgm').then(function (r) { return r.arrayBuffer(); })
    .then(function (pgmBuf) {
      return fetch('map3_map_normalized_4x.yaml').then(function (r) { return r.text(); })
        .then(function (yamlText) {
          window.handleFiles([
            new File([yamlText], 'map3_map_normalized_4x.yaml', { type: 'text/yaml' }),
            new File([pgmBuf], 'map3_map_normalized_4x.pgm',
                     { type: 'image/x-portable-graymap' }),
          ]);
          waitFor(function () { return state.map && state.meta; }, function () {
            add(9001, { kind: 'polygon',
                        points: [{x:40,y:250},{x:120,y:150},{x:210,y:265}] });
            add(9002, { kind: 'rect', x: 45, y: 55, w: 80, h: 55 });
            add(9003, { kind: 'polygon', filled: true,
                        points: [{x:215,y:55},{x:300,y:75},{x:285,y:165},{x:220,y:145}] });
            if (typeof updateShapeListUi === 'function') updateShapeListUi();
            var mode = document.getElementById('pn-mode');
            mode.value = 'combined';
            mode.dispatchEvent(new Event('change'));
            if (window.SASPreNav) SASPreNav.costmapVisible = true;
            window.redraw();
            setTimeout(function () {
              document.title = 'VIZ_READY n=' + state.shapes.size + ' mode=' +
                (window.SASPreNav || {}).previewMode;
            }, 1500);
          });
        });
    });
})();
</script>
"""


def _build_harness(tmp_path: Path) -> Path:
    """Copy web editor + map mẫu vào tmp, kèm script nạp 3 virtual shape."""
    harness = tmp_path / "viz"
    shutil.copytree(WEB, harness)
    maps = Path.home() / "maps"
    for name in ("map3_map_normalized_4x.yaml", "map3_map_normalized_4x.pgm"):
        src = maps / name
        if src.is_file():
            shutil.copy(src, harness / name)
    index = harness / "index.html"
    index.write_text(index.read_text(encoding="utf-8") + INJECT_JS, encoding="utf-8")
    return harness


def _wsl_ip() -> str:
    """IP WSL để Chrome.exe trên Windows kết nối thẳng (localhost-forwarding flaky)."""
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=5)
        for token in out.stdout.split():
            if re.match(r"^\d+\.\d+\.\d+\.\d+$", token):
                return token
    except (OSError, subprocess.SubprocessError):
        pass
    return "127.0.0.1"


def _serve(root: Path, bind_ip: str = "127.0.0.1") -> tuple[subprocess.Popen[str], str]:
    """Chrome.exe chạy trên host Windows; dùng server nền của WSL (bind IP WSL)."""
    port = _free_port()
    proc = subprocess.Popen(
        [sys.executable, "-m", "http.server", str(port), "--bind", bind_ip],
        cwd=str(root),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    for _ in range(50):
        try:
            with socket.create_connection((bind_ip, port), timeout=0.2):
                break
        except OSError:
            time.sleep(0.1)
    else:
        proc.terminate()
        raise RuntimeError(f"http.server không listen được port {port}")
    return proc, f"http://{bind_ip}:{port}/"


@pytest.mark.parametrize("size", [(1280, 800), (1024, 768)])
def test_e_headless_screenshot(tmp_path: Path, size: tuple[int, int]) -> None:
    chrome = _find_chrome()
    if chrome is None:
        pytest.skip("Chrome/Chromium không tìm thấy — Test E NOT TESTED trong môi trường này")

    harness = _build_harness(tmp_path)
    if not (harness / "map3_map_normalized_4x.pgm").is_file():
        pytest.skip("map mẫu ~/maps/map3_map_normalized_4x.* không có")

    bind_ip = _wsl_ip() if str(chrome).startswith("/mnt/c/") else "127.0.0.1"
    httpd, url = _serve(harness, bind_ip)
    width, height = size
    shot = tmp_path / f"sas_{width}x{height}.png"
    # Chrome.exe (Windows) không ghi được UNC \\wsl.localhost\... → dùng C:\Users\Public.
    if str(chrome).startswith("/mnt/c/"):
        win_root = Path("/mnt/c/Users/Public")
        shot_win = win_root / f"sas_palette_{width}x{height}.png"
        profile = win_root / f"sas_palette_profile_{width}x{height}"
    else:
        shot_win = tmp_path / f"sas_palette_{width}x{height}.png"
        profile = tmp_path / "chrome-profile"
    shot_native = _to_native_path(shot_win)
    profile_native = _to_native_path(profile)
    try:
        if shot_win.is_file():
            shot_win.unlink()
        proc = subprocess.run(
            [
                chrome,
                "--headless=new",
                "--disable-gpu",
                "--hide-scrollbars",
                "--no-first-run",
                "--no-default-browser-check",
                f"--user-data-dir={profile_native}",
                f"--window-size={width},{height}",
                "--virtual-time-budget=18000",
                f"--screenshot={shot_native}",
                url,
            ],
            capture_output=True,
            text=True,
            timeout=120,
        )
        assert proc.returncode == 0, f"chrome exit {proc.returncode}: {proc.stderr[-800:]}"
        assert shot_win.is_file(), (
            f"chrome không tạo screenshot ({shot_native}); "
            f"stdout={proc.stdout[-400:]!r} stderr={proc.stderr[-800:]!r}"
        )
        shutil.copy(shot_win, shot)
        assert shot.stat().st_size > 40_000, "screenshot quá nhỏ — trang có thể lỗi render"
        # Đọc title qua dump-dom để chắc preview đã sẵn sàng.
        dom = subprocess.run(
            [chrome, "--headless=new", "--disable-gpu", "--no-first-run",
             f"--user-data-dir={profile_native}", "--virtual-time-budget=18000",
             "--dump-dom", url],
            capture_output=True,
            text=True,
            timeout=120,
        )
        title_match = re.search(r"<title>(.*?)</title>", dom.stdout, re.S | re.I)
        assert title_match is not None, "không tìm thấy <title> trong DOM"
        title = title_match.group(1)
        assert "VIZ_READY" in title, f"editor không báo VIZ_READY: {title!r}"
        assert "VIZ_TIMEOUT" not in title, f"map/shape không nạp xong: {title!r}"
    finally:
        httpd.terminate()
        try:
            httpd.wait(timeout=5)
        except subprocess.TimeoutExpired:
            httpd.kill()
    if shot_win.is_file():
        shot_win.unlink()
    if profile.is_dir():
        shutil.rmtree(profile, ignore_errors=True)


def test_e_headless_padding_bands_at_all_edges(tmp_path: Path) -> None:
    """ADR-114: wall ở 4 biên vẫn có band cyan/hồng ở phía ngoài; unknown/free giữ nguyên."""
    chrome = _find_chrome()
    if chrome is None:
        pytest.skip("Chrome/Chromium không tìm thấy — Test padding headless NOT TESTED")
    harness = _build_padding_harness(tmp_path)
    bind_ip = _wsl_ip() if str(chrome).startswith("/mnt/c/") else "127.0.0.1"
    httpd, url = _serve(harness, bind_ip)
    profile = (Path("/mnt/c/Users/Public/sas_pad_profile") if str(chrome).startswith("/mnt/c/")
               else tmp_path / "chrome-profile")
    try:
        dom = subprocess.run(
            [chrome, "--headless=new", "--disable-gpu", "--hide-scrollbars",
             "--no-first-run", "--no-default-browser-check",
             f"--user-data-dir={_to_native_path(profile)}",
             "--virtual-time-budget=15000", "--dump-dom", url],
            capture_output=True, text=True, timeout=120,
        )
        assert dom.returncode == 0, f"chrome exit {dom.returncode}: {dom.stderr[-800:]}"
        match = re.search(r"<title>PAD_TEST (.*?)</title>", dom.stdout, re.S)
        assert match is not None, f"padding probe không chạy: {dom.stdout[-600:]}"
        data = json.loads(match.group(1))
    finally:
        httpd.terminate()
        try:
            httpd.wait(timeout=5)
        except subprocess.TimeoutExpired:
            httpd.kill()
        if str(chrome).startswith("/mnt/c/"):
            shutil.rmtree(profile, ignore_errors=True)
    # pad = ceil(0.34 / 0.05) + 2 = 9 ô mỗi phía
    assert data["pad"]["left"] == 9 and data["w"] == 120 + 18 and data["h"] == 80 + 18
    assert data["mapBytes"] == 120 * 80 and data["mapSumSame"] is True
    # core đúng màu; free/unknown đúng alpha palette
    assert data["leftCore"][:3] == [69, 9, 73]
    assert data["insideFree"][:3] == [254, 254, 254] and data["insideFree"][3] == 255   # ADR-137: alpha 1.0
    assert abs(data["insideUnknown"][0] - 176) <= 2
    assert abs(data["insideUnknown"][1] - 176) <= 2
    assert abs(data["insideUnknown"][2] - 168) <= 2
    assert abs(data["insideUnknown"][3] - 140) <= 2
    # band ngoài biên không bị cắt; xa hơn bán kính thì trong suốt
    def near(rgb, want):
        return all(abs(int(a) - b) <= 2 for a, b in zip(rgb[:3], want))
    assert near(data["leftNear"], [195, 251, 253])      # cyan inner
    assert data["leftMid"][:3] != [0, 0, 0] and data["leftMid"][3] == 255
    assert data["leftFar"][:3] != [0, 0, 0] and data["leftFar"][3] == 255
    assert data["leftBeyond"][3] == 0
    assert near(data["rightNear"], [195, 251, 253])
    assert near(data["topNear"], [195, 251, 253])
    assert near(data["bottomNear"], [195, 251, 253])


def test_adr100_bands_match_arxiv_reference_by_distance() -> None:
    """ADR-137: dải inflation hai tông theo KHOẢNG CÁCH (hồng 43 %, lavender tới mép) — trung bình mỗi dải = màu đo ảnh mẫu."""
    out = _palette(
        """
        P.setInflationParams({radiusM: 0.34, scaling: 10, inscribedM: 0.14});
        const near = [], far = [];
        for (let d = 0.1405; d <= 0.34; d += 0.0005) {
          const c = Math.floor(252 * Math.exp(-10 * (d - 0.14)));
          (P.inflationFraction(c) <= P.INFL_MID_T ? near : far).push(P.staticCostRgb(c));
        }
        const mean = a => [0,1,2].map(i => Math.round(a.reduce((s, v) => s + v[i], 0) / a.length));
        return {near: mean(near), far: mean(far), nearShare: near.length / (near.length + far.length),
                lut: P.staticLut().length};
        """
    )
    assert out["near"] == [220, 182, 202] and out["far"] == [202, 181, 223]
    assert out["nearShare"] == pytest.approx(0.43, abs=0.03)
    assert out["lut"] == 256


def test_adr100_python_lut_matches_js_byte_for_byte() -> None:
    from mecanum_robot.costmap_palette import sas_costmap_byte_rgb
    js = _palette("P.setInflationParams({radiusM: 0.34, scaling: 10, inscribedM: 0.14}); return P.staticLut();")
    assert js == [list(sas_costmap_byte_rgb(c, (0.34, 10.0, 0.14))) for c in range(256)]
