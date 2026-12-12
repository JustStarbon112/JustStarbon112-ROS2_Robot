/* ADR-096 — palette token + hàm thuần cho costmap preview của SAS Pre-Nav Editor.
 *
 * File này CHỈ mô tả màu và hình học hiển thị. Không đọc/ghi map, không gọi ROS,
 * không phụ thuộc DOM. `pre_nav.js` nạp qua `window.SASPalette`; test Python nạp
 * bằng `require()` dưới Node.
 *
 * Byte cost Nav2 vẫn là nguồn chân lý: 0 free, 1..252 inflation, 253 inscribed,
 * 254 lethal, 255 no-information. Palette không bao giờ sửa các giá trị đó.
 */
(function (root, factory) {
  'use strict';
  var api = factory();
  if (typeof module === 'object' && module && module.exports) module.exports = api;
  if (root) root.SASPalette = api;
}(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  var VERSION = '1.3.0';

  // ---------------------------------------------------------------- tokens
  // ADR-137: đo pixel ảnh tham chiếu arXiv "Natural-Language to Nav2" (mặt cắt qua tường, 2026-12-06).
  var STATIC = {
    free:      '#FEFEFE',  // 254,254,254  — free space
    unknown:   '#B0B0A8',  // 176,176,168  — no-information (giữ xám, người dùng chọn)
    lethal:    '#450949',  //  69,  9, 73  — 254 tường (đo ảnh mẫu)
    inscribed: '#C3FBFD',  // 195,251,253  — 253 inscribed (đo ảnh mẫu)
    // Ảnh mẫu có HAI TÔNG tách bạch: hồng ~43 % bề rộng dải, rồi lavender tới mép, cắt gọn sang trắng.
    inflNear:  '#DEB6C8',  // 222,182,200  — dải hồng, sát inscribed
    inflMid:   '#DAB6CC',  // 218,182,204  — dải hồng, cuối (t = 0.43)
    inflFarStart: '#CCB5DD',  // 204,181,221  — dải lavender, đầu (t = 0.43)
    inflFar:   '#C8B5E1',  // 200,181,225  — dải lavender, mép ngoài
  };

  // ADR-137: dải inflation tô theo KHOẢNG CÁCH chuẩn hoá (như ảnh mẫu), không theo cost — cost Nav2 giảm theo hàm mũ nên
  // tô theo cost làm gần cả dải rơi vào màu xa nhạt. t = ln(252/cost) / (k·(R − r_ins)) ∈ [0, 1]. Tham số = Nav2 đang chạy.
  var INFL_MID_T = 0.43;
  var inflParams = { radiusM: 0.34, scaling: 10, inscribedM: 0.14 };

  function setInflationParams(p) {
    p = p || {};
    var r = Number(p.radiusM), k = Number(p.scaling), ins = Number(p.inscribedM);
    inflParams = {
      radiusM: isFinite(r) && r > 0 ? r : inflParams.radiusM,
      scaling: isFinite(k) && k > 0 ? k : inflParams.scaling,
      inscribedM: isFinite(ins) && ins >= 0 ? ins : inflParams.inscribedM,
    };
    return inflParams;
  }

  function inflationFraction(cost, params) {
    var p = params || inflParams;
    var span = p.scaling * Math.max(1e-6, p.radiusM - p.inscribedM);
    var c = Math.max(1, Math.min(252, cost));
    return Math.max(0, Math.min(1, Math.log(252 / c) / span));
  }

  var VIRTUAL = {
    center: '#78F0F0',  // 120,240,240
    mid:    '#E050E8',  // 224, 80,232
    halo:   '#7048B8',  // 112, 72,184
  };

  // Alpha theo chế độ preview. `virtual` free = 0 để map gốc còn nguyên nền.
  var ALPHA = {
    static:   { free: 1.00, unknown: 0.55, inflation: 1.00, lethal: 1.00 },  // ADR-137: màu đặc như ảnh mẫu
    combined: { free: 0.62, unknown: 0.50, inflation: 1.00, lethal: 1.00 },  // ADR-138: dải đậm đều trong/ngoài mép map
    virtual:  { free: 0.00, unknown: 0.35, inflation: 0.00, lethal: 0.00 },
    edited:   { free: 1.00, unknown: 1.00, inflation: 1.00, lethal: 1.00 },
  };

  // Bề rộng TỔNG của 3 dải virtual, tính bằng mét.
  // Sàn đã duyệt: cyan ≥ 0.10, magenta ≥ 0.16, violet ≥ 0.22 (thickness 0.05).
  var BANDS_M = { cyan: 0.10, magenta: 0.16, violet: 0.22 };
  var BAND_MIN_SCREEN_PX = 2.4;            // sàn hiển thị (cả bề rộng, mọi zoom)
  var VIRTUAL_FILL_RGBA = 'rgba(224,80,232,0.36)';  // interior no-entry, 36 %
  var VIRTUAL_FILL_ALPHA = 0.36;

  // Thứ tự vẽ: rộng nhất trước, hẹp nhất sau ⇒ cyan luôn nằm trên cùng.
  var LAYER_ORDER = ['map', 'static', 'virtual', 'overlay'];

  // ------------------------------------------------------------- màu cơ bản
  function hexToRgb(hex) {
    var s = String(hex || '').replace('#', '');
    if (s.length === 3) s = s[0] + s[0] + s[1] + s[1] + s[2] + s[2];
    var n = parseInt(s, 16);
    if (!isFinite(n) || s.length !== 6) return [0, 0, 0];
    return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
  }

  function rgbToHex(rgb) {
    function p(v) {
      var c = Math.max(0, Math.min(255, Math.round(v))).toString(16);
      return c.length === 1 ? '0' + c : c;
    }
    return '#' + p(rgb[0]) + p(rgb[1]) + p(rgb[2]);
  }

  function lerpRgb(a, b, t) {
    var k = Math.max(0, Math.min(1, t));
    return [Math.round(a[0] + (b[0] - a[0]) * k),
            Math.round(a[1] + (b[1] - a[1]) * k),
            Math.round(a[2] + (b[2] - a[2]) * k)];
  }

  function clampCost(value) {
    var n = Math.round(Number(value));
    if (!isFinite(n)) return 0;
    return Math.max(0, Math.min(255, n));
  }

  // ------------------------------------------------ static inflation geometry
  // Exact squared Euclidean distance transform (Felzenszwalb & Huttenlocher,
  // separable 1-D lower envelope).  The old 8-neighbour chamfer propagation
  // overestimated diagonal distance, so the preview bands drifted away from
  // Nav2's Euclidean InflationLayer.  O(W·H), suitable for the padded preview.
  function distanceTransform1D(f, n, d, v, z) {
    var k = 0;
    v[0] = 0;
    z[0] = -Infinity;
    z[1] = Infinity;
    for (var q = 1; q < n; q += 1) {
      var s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
      while (s <= z[k]) {
        k -= 1;
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
      }
      k += 1;
      v[k] = q;
      z[k] = s;
      z[k + 1] = Infinity;
    }
    k = 0;
    for (q = 0; q < n; q += 1) {
      while (z[k + 1] < q) k += 1;
      var delta = q - v[k];
      d[q] = delta * delta + f[v[k]];
    }
  }

  function distanceField(seed, width, height, maxCells) {
    var n = width * height, inf = 1e12;
    var grid = new Float64Array(n), hasSeed = false;
    for (var i = 0; i < n; i += 1) {
      if (seed[i]) { grid[i] = 0; hasSeed = true; }
      else grid[i] = inf;
    }
    if (!hasSeed) {
      var empty = new Float32Array(n);
      for (var e = 0; e < n; e += 1) empty[e] = Infinity;
      return empty;
    }
    var maxLen = Math.max(width, height);
    var f = new Float64Array(maxLen), d1 = new Float64Array(maxLen);
    var v = new Int32Array(maxLen), z = new Float64Array(maxLen + 1);

    var x, y;
    for (x = 0; x < width; x += 1) {
      for (y = 0; y < height; y += 1) f[y] = grid[y * width + x];
      distanceTransform1D(f, height, d1, v, z);
      for (y = 0; y < height; y += 1) grid[y * width + x] = d1[y];
    }
    for (y = 0; y < height; y += 1) {
      var row = y * width;
      for (x = 0; x < width; x += 1) f[x] = grid[row + x];
      distanceTransform1D(f, width, d1, v, z);
      for (x = 0; x < width; x += 1) grid[row + x] = d1[x];
    }

    var out = new Float32Array(n);
    for (var k = 0; k < n; k += 1) {
      var value = Math.sqrt(grid[k]);
      out[k] = value > maxCells ? Infinity : value;
    }
    return out;
  }

  function inflateCosts(seedCost, dist, width, height, radiusM, scaling, resolution, inscribedM) {
    var out = new Uint8Array(width * height), radiusCells = radiusM / resolution;
    // Code-level parity with nav2_costmap_2d/inflation_layer.hpp:
    //   d == 0         -> 254 (seed, preserved)
    //   d <= inscribed -> 253
    //   else           -> round(252 * exp(-k * (d - inscribed)))
    // Nav2 does NOT normalise by (radius - inscribed).
    for (var i = 0; i < out.length; i += 1) {
      var base = seedCost[i];
      if (base) { out[i] = base; continue; }
      var d = dist[i];
      if (d === Infinity || d > radiusCells) continue;
      var dm = d * resolution;
      var c = dm <= inscribedM
        ? 253
        : Math.floor(252 * Math.exp(-scaling * (dm - inscribedM)));
      out[i] = Math.max(1, Math.min(253, c));
    }
    return out;
  }

  // ------------------------------------------------------- static cost → RGB
  // 0 free · 1..252 hồng/tím · 253 cyan · 254 tím đậm · 255 unknown neutral.
  function staticCostRgb(cost, params) {
    var c = clampCost(cost);
    if (c === 0) return hexToRgb(STATIC.free);
    if (c >= 255) return hexToRgb(STATIC.unknown);
    if (c >= 254) return hexToRgb(STATIC.lethal);
    if (c >= 253) return hexToRgb(STATIC.inscribed);
    var t = inflationFraction(c, params);  // 0 sát inscribed → 1 mép ngoài
    if (t <= INFL_MID_T) return lerpRgb(hexToRgb(STATIC.inflNear), hexToRgb(STATIC.inflMid), t / INFL_MID_T);
    return lerpRgb(hexToRgb(STATIC.inflFarStart), hexToRgb(STATIC.inflFar), (t - INFL_MID_T) / (1 - INFL_MID_T));
  }

  // LUT 256 ô (byte cost → RGB) cho một bộ tham số — Python costmap_palette dựng đúng bảng này.
  function staticLut(params) {
    var out = [];
    for (var c = 0; c < 256; c += 1) out.push(staticCostRgb(c, params));
    return out;
  }

  function staticCostHex(cost) {
    return rgbToHex(staticCostRgb(cost));
  }

  // Loại ô để tra alpha: free | unknown | inflation | lethal.
  function costKind(cost) {
    var c = clampCost(cost);
    if (c === 0) return 'free';
    if (c >= 255) return 'unknown';
    if (c >= 254) return 'lethal';
    return 'inflation';
  }

  function previewAlpha(mode, kind) {
    var table = ALPHA[mode] || ALPHA.static;
    var value = table[kind];
    return value === undefined ? 1 : value;
  }

  // RGBA (0..255, alpha 0..1) cho một ô costmap ở mode preview.
  function staticPreviewRgba(cost, mode) {
    var rgb = staticCostRgb(cost);
    var alpha = previewAlpha(mode, costKind(cost));
    return [rgb[0], rgb[1], rgb[2], alpha];
  }

  // ------------------------------------------------------- virtual band plan
  // Bề rộng tính bằng MÉT, quy đổi sang map-px; có sàn screen-px để band không
  // biến mất khi zoom nhỏ. Trả mảng theo đúng thứ tự vẽ (halo → mid → center).
  function bandPlan(opts) {
    opts = opts || {};
    var res = Number(opts.resolution);
    if (!isFinite(res) || res <= 0) res = 0.05;
    var zoom = Number(opts.zoom);
    if (!isFinite(zoom) || zoom <= 0) zoom = 1;
    var thickness = Number(opts.thicknessM);
    if (!isFinite(thickness) || thickness <= 0) thickness = 0.05;

    // cyan = đúng bề rộng vùng cost 254 (2 × thickness). Hai dải ngoài không
    // nhỏ hơn sàn đã duyệt 0.16/0.22 m để halo luôn đọc rõ, nhưng vẫn nới ra
    // khi thickness tăng; không làm dày vùng cấm thật.
    var cyanM = Math.max(2 * thickness, 0.06);
    var magentaM = Math.max(cyanM + 0.04, BANDS_M.magenta);
    var violetM = Math.max(cyanM + 0.08, BANDS_M.violet);
    var specs = [
      { key: 'violet',  color: VIRTUAL.halo,   widthM: violetM },
      { key: 'magenta', color: VIRTUAL.mid,    widthM: magentaM },
      { key: 'cyan',    color: VIRTUAL.center, widthM: cyanM },
    ];

    return specs.map(function (spec) {
      var widthMapPx = Math.max(spec.widthM / res, BAND_MIN_SCREEN_PX / zoom);
      return {
        key: spec.key,
        color: spec.color,
        rgb: hexToRgb(spec.color),
        widthM: spec.widthM,
        widthMapPx: widthMapPx,
      };
    });
  }

  function bandOrder() {
    return ['violet', 'magenta', 'cyan'];
  }

  // ADR-114: số ô padding mỗi phía cho static preview. Tính từ mét/resolution,
  // không hardcode pixel; trần an toàn để canvas khổng lồ không làm treo editor.
  function previewPaddingCells(opts) {
    opts = opts || {};
    var res = Number(opts.resolution);
    if (!isFinite(res) || res <= 0) res = 0.05;
    var radius = Number(opts.inflationRadiusM);
    if (!isFinite(radius) || radius <= 0) return 0;
    var extra = Number(opts.extraCells);
    if (!isFinite(extra) || extra < 0) extra = 2;
    var maxCells = Number(opts.maxCells);
    if (!isFinite(maxCells) || maxCells <= 0) maxCells = 256;
    return Math.max(0, Math.min(Math.floor(maxCells), Math.ceil(radius / res) + Math.floor(extra)));
  }

  // Hình học cho 1 virtual shape. `pointsPx` là [{x,y}] trong map-px.
  function virtualPathSpec(shape, opts) {
    shape = shape || {};
    opts = opts || {};
    var kind = shape.kind || 'polygon';
    // Chấp nhận cả tên gốc của editor (rect/rrect) lẫn tên world (rectangle).
    var isRect = (kind === 'rect' || kind === 'rectangle' || kind === 'rrect');
    var isPoly = (kind === 'polygon' || kind === 'rect' || kind === 'rectangle' ||
                  kind === 'rrect' || kind === 'ellipse');
    var closed = (isPoly || kind === 'circle');
    var fillable = isPoly;
    var filled = shape.filled === true;
    return {
      kind: kind,
      closed: closed,
      filled: filled,
      fillRgba: (filled && fillable) ? VIRTUAL_FILL_RGBA : null,
      fillAlpha: (filled && fillable) ? VIRTUAL_FILL_ALPHA : 0,
      lineJoin: 'round',
      lineCap: closed ? 'round' : 'round',
      bands: bandPlan({
        resolution: opts.resolution,
        zoom: opts.zoom,
        thicknessM: shape.thickness_m,
      }),
    };
  }

  function layerOrder() {
    return LAYER_ORDER.slice();
  }

  return {
    VERSION: VERSION,
    STATIC: STATIC,
    VIRTUAL: VIRTUAL,
    ALPHA: ALPHA,
    BANDS_M: BANDS_M,
    VIRTUAL_FILL_RGBA: VIRTUAL_FILL_RGBA,
    VIRTUAL_FILL_ALPHA: VIRTUAL_FILL_ALPHA,
    BAND_MIN_SCREEN_PX: BAND_MIN_SCREEN_PX,
    hexToRgb: hexToRgb,
    rgbToHex: rgbToHex,
    lerpRgb: lerpRgb,
    clampCost: clampCost,
    staticCostRgb: staticCostRgb,
    staticLut: staticLut,
    setInflationParams: setInflationParams,
    inflationFraction: inflationFraction,
    INFL_MID_T: INFL_MID_T,
    staticCostHex: staticCostHex,
    distanceField: distanceField,
    inflateCosts: inflateCosts,
    costKind: costKind,
    previewAlpha: previewAlpha,
    staticPreviewRgba: staticPreviewRgba,
    bandPlan: bandPlan,
    bandOrder: bandOrder,
    previewPaddingCells: previewPaddingCells,
    virtualPathSpec: virtualPathSpec,
    layerOrder: layerOrder,
  };
}));
