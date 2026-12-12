/* Pre-Navigation Map Editor patch (ADR-094).
 *
 * Chạy SAU index.html. Không thay upstream LUT/project format; mọi dữ liệu mới
 * nằm trong `preNav` của project snapshot. Màu dưới đây CHỈ cho preview.
 */
(function () {
  'use strict';

  var PN = window.SASPreNav = window.SASPreNav || {};
  PN.version = '1.1.0';
  PN.mapVersion = 0;
  PN.previewMode = 'original';
  PN.costmapVisible = false;
  PN.savedMaps = [];
  PN.lastSave = null;
  PN.loadedMapYaml = '';
  PN.savedMapVersion = -1;
  PN.saveBusy = false;
  PN.queryLoaded = false;
  PN.pendingMap = null;
  PN.pendingReport = null;
  PN.roi = null;
  PN.roiArmed = false;
  PN.cache = { key: '', image: null, diffKey: '', diffCanvas: null };
  PN.pendingAccepted = false;
  PN.pendingRevision = 0;
  PN.diffVisible = true;
  PN.pipelineBefore = null;
  PN.undoStack = [];
  // ADR-114: padding CHỈ cho raster static/combined. Có kill switch + trần an toàn.
  PN.previewPaddingEnabled = true;
  var PREVIEW_EXTRA_CELLS = 2;
  var PREVIEW_MAX_PAD_CELLS = 256;
  var PREVIEW_MAX_PIXELS = 32000000;

  var root = document.getElementById('pre-nav-root');
  if (!root) return;

  var COST_LEVELS = [254, 253, 200, 50];
  var MODES = [
    ['original', 'Original'],
    ['edited', 'Edited Static'],
    ['static', 'Static Cost'],
    ['virtual', 'Virtual Cost'],
    ['dynamic', 'Dynamic Config'],
    ['combined', 'Combined'],
  ];
  // ADR-096 — palette token nằm trong pre_nav_palette.js (thuần, test được bằng Node).
  var PAL = window.SASPalette;
  // Bán kính nội tiếp footprint (nav2_params: [[0.19,0.14],…] ⇒ 0.14 m).
  var INSCRIBED_RADIUS_M = 0.14;
  if (!PAL) {
    // Fallback tối thiểu để editor vẫn mở được nếu thiếu file palette.
    PAL = {
      VERSION: '0',
      STATIC: { free: '#FEFEFE', unknown: '#B0B0A8', lethal: '#450949',
                inscribed: '#C3FBFD', inflNear: '#DEB6C8', inflMid: '#DAB6CC', inflFarStart: '#CCB5DD', inflFar: '#C8B5E1' },
      VIRTUAL: { center: '#78F0F0', mid: '#E050E8', halo: '#7048B8' },
      hexToRgb: function (h) {
        var n = parseInt(String(h).replace('#', ''), 16);
        return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
      },
      // Dự phòng tối thiểu (ADR-137): cùng token, chuyển hồng → lavender theo cost (không theo khoảng cách).
      staticCostRgb: function (c) {
        if (c === 0) return [254, 254, 254];
        if (c >= 255) return [176, 176, 168];
        if (c >= 254) return [69, 9, 73];
        if (c >= 253) return [195, 251, 253];
        return c >= 150 ? [220, 182, 202] : [202, 181, 223];
      },
      setInflationParams: function () { return null; },
      costKind: function (c) {
        if (c === 0) return 'free';
        if (c >= 255) return 'unknown';
        if (c >= 254) return 'lethal';
        return 'inflation';
      },
      previewAlpha: function (mode, kind) {
        var table = { static: { free: 0.88, unknown: 0.55, inflation: 0.90, lethal: 1 },
                      combined: { free: 0.62, unknown: 0.50, inflation: 1, lethal: 1 },
                      virtual: { free: 0, unknown: 0.35, inflation: 0, lethal: 0 },
                      edited: { free: 1, unknown: 1, inflation: 1, lethal: 1 } }[mode] ||
                    { free: 1, unknown: 1, inflation: 1, lethal: 1 };
        return table[kind] === undefined ? 1 : table[kind];
      },
      bandPlan: function (o) {
        o = o || {};
        var res = o.resolution > 0 ? o.resolution : 0.05;
        var zoom = o.zoom > 0 ? o.zoom : 1;
        var th = o.thicknessM > 0 ? o.thicknessM : 0.05;
        var cyan = Math.max(2 * th, 0.06);
        return [
          { key: 'violet', color: '#7048B8', rgb: [112, 72, 184],
            widthMapPx: Math.max((cyan + 0.12) / res, 2.4 / zoom) },
          { key: 'magenta', color: '#E050E8', rgb: [224, 80, 232],
            widthMapPx: Math.max((cyan + 0.06) / res, 2.4 / zoom) },
          { key: 'cyan', color: '#78F0F0', rgb: [120, 240, 240],
            widthMapPx: Math.max(cyan / res, 2.4 / zoom) },
        ];
      },
      VIRTUAL_FILL_RGBA: 'rgba(224,80,232,0.36)',
    };
  }
  var STATIC_PALETTE = {
    free: PAL.hexToRgb(PAL.STATIC.free),
    unknown: PAL.hexToRgb(PAL.STATIC.unknown),
  };

  // ------------------------------------------------------------------ DOM
  function h(tag, attrs, children) {
    var node = document.createElement(tag);
    Object.keys(attrs || {}).forEach(function (key) {
      if (key === 'class') node.className = attrs[key];
      else if (key === 'text') node.textContent = attrs[key];
      else if (key === 'html') node.innerHTML = attrs[key];
      else if (key.slice(0, 2) === 'on') node.addEventListener(key.slice(2), attrs[key]);
      else if (attrs[key] !== null && attrs[key] !== undefined) node.setAttribute(key, attrs[key]);
    });
    (children || []).forEach(function (child) {
      if (child) node.appendChild(typeof child === 'string' ? document.createTextNode(child) : child);
    });
    return node;
  }

  function section(title, badge) {
    var head = h('div', {}, [
      h('span', { text: title }),
      badge ? h('span', { class: 'pn-badge ' + badge.cls, text: badge.text }) : null,
    ]);
    head.style.display = 'flex';
    head.style.justifyContent = 'space-between';
    head.style.alignItems = 'center';
    var wrap = h('div', { class: 'pn-panel' }, [h('h3', {}, [head])]);
    return wrap;
  }

  function row(label, input) {
    return h('div', { class: 'pn-row' }, [h('span', { text: label }), input]);
  }

  function numberInput(id, value, min, max, step) {
    return h('input', { type: 'number', id: id, value: value, min: min, max: max, step: step });
  }

  function status(text, cls) {
    var el = document.getElementById('pn-status');
    if (!el) return;
    el.textContent = text || '';
    el.className = 'pn-status' + (cls ? ' ' + cls : '');
  }

  function val(id) {
    var node = document.getElementById(id);
    return node ? node.value : '';
  }

  function checked(id) {
    var node = document.getElementById(id);
    return !!(node && node.checked);
  }

  function syncCostmapButton() {
    var btn = document.getElementById('pn-costmap-toggle');
    if (!btn) return;
    btn.textContent = PN.costmapVisible ? 'Ẩn costmap' : 'Hiện costmap';
    btn.className = 'pn-btn' + (PN.costmapVisible ? ' active' : '');
    btn.setAttribute('aria-pressed', PN.costmapVisible ? 'true' : 'false');
    syncModeChip();
  }

  function syncModeChip() {
    var chip = document.getElementById('pn-mode-chip');
    if (!chip) return;
    chip.textContent = String(PN.previewMode || 'original').toUpperCase();
    chip.className = 'pn-chip accent' + (PN.costmapVisible ? ' live' : '');
  }

  function buildCanvasHud() {
    var area = document.getElementById('canvas-area');
    if (!area || document.getElementById('pn-canvas-hud')) return;
    var hud = h('div', { class: 'pn-canvas-hud', id: 'pn-canvas-hud' }, [
      h('span', { class: 'pn-chip accent', id: 'pn-mode-chip', text: 'ORIGINAL' }),
      h('span', { class: 'pn-chip', text: 'LOCAL PREVIEW' }),
    ]);
    function legendRow(color, text, extra) {
      return h('div', { class: 'pn-legend-row' }, [
        h('span', { class: 'pn-swatch', style: 'background:' + color }), h('span', { text: text }),
        extra ? h('span', { class: 'pn-legend-extra', text: extra }) : null,
      ]);
    }
    var legend = h('div', { class: 'pn-legend', id: 'pn-legend' }, [
      h('div', { class: 'pn-legend-title', text: 'STATIC COSTMAP' }),
      legendRow(PAL.STATIC.lethal, '254 lethal (core)'),
      legendRow(PAL.STATIC.inscribed, '253 inscribed'),
      legendRow(PAL.STATIC.inflNear, '252 inflation (sát)'),
      legendRow(PAL.STATIC.inflFar, 'inflation (mép ngoài)', '→ 1'),
      legendRow(PAL.STATIC.free, '0 free space'),
      legendRow(PAL.STATIC.unknown, '255 unknown'),
      h('div', { class: 'pn-legend-title', style: 'margin-top:6px', text: 'VIRTUAL LAYER' }),
      legendRow(PAL.VIRTUAL.center, 'center line'),
      legendRow(PAL.VIRTUAL.mid, 'magenta band'),
      legendRow(PAL.VIRTUAL.halo, 'violet halo'),
      h('div', { class: 'pn-legend-note', text: 'Band là hiển thị; cost plugin virtual vẫn là 254.' }),
      h('div', { class: 'pn-legend-title', style: 'margin-top:6px', text: 'DIFF PREVIEW' }),
      h('div', { class: 'pn-legend-row' }, [
        h('span', { class: 'pn-swatch', style: 'background:#ef4444' }), h('span', { text: 'xoá vật cản' }),
      ]),
      h('div', { class: 'pn-legend-row' }, [
        h('span', { class: 'pn-swatch', style: 'background:#22c55e' }), h('span', { text: 'thêm vật cản' }),
      ]),
      h('div', { class: 'pn-legend-row' }, [
        h('span', { class: 'pn-swatch', style: 'background:#f59e0b' }), h('span', { text: 'unknown→free' }),
      ]),
      h('div', { class: 'pn-legend-row' }, [
        h('span', { class: 'pn-swatch', style: 'background:#38bdf8' }), h('span', { text: 'free→unknown' }),
      ]),
    ]);
    area.appendChild(hud);
    area.appendChild(legend);
  }

  function setCostmapVisible(visible, mode) {
    PN.costmapVisible = !!visible;
    if (mode && document.getElementById('pn-mode')) {
      PN.previewMode = mode;
      document.getElementById('pn-mode').value = mode;
    }
    if (PN.costmapVisible && PN.previewMode === 'original') {
      PN.previewMode = 'combined';
      if (document.getElementById('pn-mode')) document.getElementById('pn-mode').value = 'combined';
    }
    syncCostmapButton();
    PN.cache.lastKey = '';
    redraw();
  }

  function toggleCostmap() {
    setCostmapVisible(!PN.costmapVisible);
    showHint(PN.costmapVisible
      ? 'Costmap preview đang hiện: ' + PN.previewMode + '. Chỉ màu preview, RViz/DDS không đổi.'
      : 'Đã ẩn costmap preview; map gốc vẫn hiển thị.');
  }

  // -------------------------------------------------------------- preview canvas
  var area = document.getElementById('canvas-area');
  var preview = h('canvas', { id: 'canvas-pre-nav' });
  if (area) area.appendChild(preview);
  var pctx = preview ? preview.getContext('2d') : null;
  var hint = h('div', { id: 'pn-hint', class: 'pn-hint' });
  if (area) area.appendChild(hint);

  function showHint(text) {
    if (!hint) return;
    hint.textContent = text;
    hint.className = 'pn-hint pn-visible';
    clearTimeout(showHint._t);
    showHint._t = setTimeout(function () { hint.className = 'pn-hint'; }, 4200);
  }

  // ------------------------------------------------------------------ UI
  var previewSection = section('PRE-NAVIGATION PREVIEW', { cls: 'static', text: '6 modes' });
  var modeSelect = h('select', { id: 'pn-mode' });
  MODES.forEach(function (pair) {
    modeSelect.appendChild(h('option', { value: pair[0], text: pair[1] }));
  });
  modeSelect.addEventListener('change', function (e) {
    PN.previewMode = e.target.value;
    PN.costmapVisible = PN.previewMode !== 'original';
    syncCostmapButton();
    PN.cache.key = '';
    PN.cache.lastKey = '';
    redraw();
  });
  previewSection.appendChild(row('Mode', modeSelect));
  previewSection.appendChild(h('button', {
    class: 'pn-btn', id: 'pn-costmap-toggle', type: 'button',
    text: 'Hiện costmap', onclick: toggleCostmap,
    style: 'width:100%; margin:6px 0 2px;',
  }));
  previewSection.appendChild(h('div', {
    class: 'pn-note',
    text: 'Chỉ đổi màu preview. Costmap master trong RViz/DDS không đổi (ADR-091).',
  }));

  var cleanSection = section('STATIC CLEANING', { cls: 'static', text: 'outside first' });
  cleanSection.appendChild(h('div', { class: 'pn-note',
    text: 'Mặc định chỉ dọn nhiễu NGOÀI map. Mọi ô bên trong map — kể cả vật cản nhỏ như chai nước — được giữ nguyên. Làm sạch sâu bên trong chỉ dùng khi thật sự muốn.' }));
  cleanSection.appendChild(h('button', {
    class: 'pn-btn primary', id: 'pn-clean-run', type: 'button',
    text: 'LÀM SẠCH NGOÀI MAP', style: 'width:100%; margin-bottom:5px;',
    onclick: function () { runClean('outside_only'); },
  }));
  cleanSection.appendChild(h('button', {
    class: 'pn-btn warn', id: 'pn-clean-deep', type: 'button',
    text: 'LÀM SẠCH SÂU (nội bộ — kiểu cũ)', style: 'width:100%; margin-bottom:5px;',
    onclick: function () { runClean('auto_pipeline'); },
  }));
  cleanSection.appendChild(h('div', { class: 'pn-note',
    text: 'Làm sạch sâu có thể xóa vật cản nhỏ bên trong map. Chỉ dùng khi bạn chấp nhận thay đổi nội bộ.' }));
  cleanSection.appendChild(h('div', { class: 'pn-grid', style: 'margin-top:5px;' }, [
    h('button', { class: 'pn-btn primary', id: 'pn-clean-apply', text: 'Áp dụng preview', disabled: true,
                  onclick: function () { applyClean(false); } }),
    h('button', { class: 'pn-btn', id: 'pn-clean-cancel', text: 'Huỷ', disabled: true, onclick: cancelClean }),
    h('button', { class: 'pn-btn', id: 'pn-clean-undo', text: 'Hoàn tác', disabled: true, onclick: undoPipeline }),
  ]));
  cleanSection.appendChild(h('div', { class: 'pn-grid', style: 'margin-top:5px;' }, [
    h('button', { class: 'pn-btn', id: 'pn-clean-view-before', type: 'button', text: 'Trước',
                  onclick: function () { setCleanView('before'); } }),
    h('button', { class: 'pn-btn', id: 'pn-clean-view-after', type: 'button', text: 'Sau',
                  onclick: function () { setCleanView('after'); } }),
    h('button', { class: 'pn-btn', id: 'pn-clean-view-diff', type: 'button', text: 'Khác biệt',
                  onclick: function () { setCleanView('diff'); } }),
  ]));
  cleanSection.appendChild(h('button', {
    class: 'pn-btn warn', id: 'pn-clean-force', type: 'button', disabled: true,
    text: 'Áp dụng dù bị guardrail chặn', style: 'width:100%; margin-top:5px;',
    onclick: forceClean,
  }));
  cleanSection.appendChild(h('label', { class: 'pn-toggle' }, [
    h('input', { type: 'checkbox', id: 'pn-roi-armed', onchange: function (e) {
      PN.roiArmed = e.target.checked;
      if (!PN.roiArmed) PN.roi = null;
      showHint(PN.roiArmed ? 'Kéo chuột trên map để chọn ROI (chỉ vùng này được làm sạch).' : 'Đã tắt ROI.');
      redraw();
    } }),
    h('span', { text: 'Chọn ROI trên map' }),
  ]));
  cleanSection.appendChild(h('label', { class: 'pn-toggle' }, [
    h('input', { type: 'checkbox', id: 'pn-no-guard' }),
    h('span', { text: 'Bỏ guardrail (chỉ khi đã chọn ROI nhỏ)' }),
  ]));
  cleanSection.appendChild(h('label', { class: 'pn-toggle' }, [
    h('input', { type: 'checkbox', id: 'pn-diff-toggle', checked: true, onchange: function (e) {
      PN.diffVisible = e.target.checked;
      PN.cache.key = '';
      redraw();
    } }),
    h('span', { text: 'Hiện vùng thay đổi (diff)' }),
  ]));
  cleanSection.appendChild(row('Nhiễu tối thiểu (cm²)', numberInput('pn-noise-cm2', 200, 1, 100000, 10)));
  cleanSection.appendChild(row('Dày tường mục tiêu (cm)', numberInput('pn-wall-cm', 3, 1, 30, 0.5)));
  cleanSection.appendChild(row('Khe tối đa (m)', numberInput('pn-gap-m', 0.15, 0.01, 2, 0.01)));
  cleanSection.appendChild(row('Gộp tường đôi (cm)', numberInput('pn-merge-cm', 10, 1, 100, 1)));
  var advanced = h('details', { class: 'pn-advanced' }, [
    h('summary', { text: 'Tham số nâng cao' }),
    row('Dày speck tối đa (cm)', numberInput('pn-speck-thick-cm', 7, 0.5, 100, 0.5)),
    row('Bán kính cô lập (cm)', numberInput('pn-isolation-cm', 10, 0, 100, 1)),
    row('Giảm dày tối đa (%)', numberInput('pn-max-reduction-pct', 50, 1, 90, 1)),
    row('Tường đặc (cm)', numberInput('pn-solid-wall-cm', 25, 5, 200, 1)),
    row('Lấp unknown tối đa (m²)', numberInput('pn-fill-unknown-m2', 0.5, 0.01, 50, 0.01)),
    row('Free speck tối đa (cm²)', numberInput('pn-free-speck-cm2', 0.5, 0.01, 50, 0.01)),
  ]);
  cleanSection.appendChild(advanced);
  cleanSection.appendChild(h('div', { class: 'pn-status', id: 'pn-status', text: 'Chưa có thao tác làm sạch.' }));
  cleanSection.appendChild(h('div', { class: 'pn-detail', id: 'pn-clean-detail' }));

  var costSection = section('COSTMAP SETTINGS', { cls: 'dynamic', text: '3 domains' });
  // Đổi bất kỳ thông số costmap nào ⇒ "có thay đổi chưa lưu" ⇒ nút "Lưu & gửi AMCL/Nav2" sáng (trước chỉ sửa map mới sáng).
  function markCostDirty(ev) {
    if (!ev || !ev.isTrusted) return;           // điền sẵn bằng code khi mở map không tính là thay đổi
    PN.mapVersion += 1;
    updateSaveButtonState();
  }
  costSection.addEventListener('input', markCostDirty);
  costSection.addEventListener('change', markCostDirty);
  costSection.appendChild(h('div', { class: 'pn-note', text: 'Static → InflationLayer global. Dynamic → local costmap / MPPI (không ghi PGM). Virtual → plugin opt-in.' }));
  costSection.appendChild(h('div', { class: 'pn-row' }, [
    h('span', { class: 'pn-badge static', text: 'STATIC' }),
    h('span', { text: 'inflation_radius / cost_scaling_factor' }),
  ]));
  costSection.appendChild(row('Radius (m)', numberInput('pn-static-radius', 0.34, 0, 5, 0.01)));
  costSection.appendChild(row('Scaling', numberInput('pn-static-scaling', 10, 0.1, 1000, 0.5)));
  costSection.appendChild(h('div', { class: 'pn-row' }, [
    h('span', { class: 'pn-badge dynamic', text: 'DYNAMIC' }),
    h('span', { text: 'local costmap / MPPI' }),
  ]));
  costSection.appendChild(row('Local radius (m)', numberInput('pn-dyn-radius', 0.34, 0, 5, 0.01)));
  costSection.appendChild(row('Obstacle range (m)', numberInput('pn-dyn-obstacle', 2.5, 0.1, 50, 0.1)));
  costSection.appendChild(row('Raytrace range (m)', numberInput('pn-dyn-raytrace', 3.0, 0.1, 50, 0.1)));
  costSection.appendChild(h('div', { class: 'pn-row' }, [
    h('span', { class: 'pn-badge virtual', text: 'VIRTUAL' }),
    h('span', { text: 'nav2_virtual_layer opt-in' }),
  ]));
  var vMode = h('select', { id: 'pn-v-mode' }, [
    h('option', { value: 'legacy', text: 'legacy (mặc định)' }),
    h('option', { value: 'independent', text: 'independent (thử nghiệm)' }),
  ]);
  costSection.appendChild(row('cost_mode', vMode));
  costSection.appendChild(row('Virtual radius (m)', numberInput('pn-v-radius', 0, 0, 5, 0.01)));
  costSection.appendChild(row('Virtual scaling', numberInput('pn-v-scaling', 10, 0.1, 1000, 0.5)));
  costSection.appendChild(h('div', { class: 'pn-note', text: 'Plugin upstream CHỈ có 254/253/200/50. updateCosts() lấy max(current, cost); independent tự decay rồi max, khôngInflationLayer thứ hai.' }));
  costSection.appendChild(h('button', {
    class: 'pn-btn', type: 'button', text: 'Cập nhật preview cost', style: 'width:100%;',
    onclick: function () { PN.cache.key = ''; setCostmapVisible(true, 'combined'); showHint('Preview cost đã làm mới.'); },
  }));

  var virtualSection = section('VIRTUAL OBSTACLE EDITOR', { cls: 'virtual', text: 'world frame map' });
  var vbtn = h('button', {
    class: 'icon-btn target-btn pn-btn virtual', id: 'target-virtual', type: 'button',
    title: 'Virtual obstacle zone (map frame)', text: 'V-Obstacle',
  });
  vbtn.addEventListener('click', function () {
    if (typeof setDrawTarget === 'function') setDrawTarget('virtual');
    if (typeof setTool === 'function') setTool('draw');
    showHint('Vẽ vùng ảo; tọa độ lưu theo world frame map. Mặc định là ĐƯỜNG VIỀN (outline) + COST 254.');
  });
  var toolbar = document.getElementById('toolbar');
  if (toolbar) toolbar.insertBefore(vbtn, document.getElementById('tool-measure'));

  var kindGrid = h('div', { class: 'pn-grid three' });
  [['polygon', 'Polygon'], ['rect', 'Rectangle'], ['circle', 'Circle'], ['line', 'Line'], ['polyline', 'Polyline']]
    .forEach(function (pair) {
      kindGrid.appendChild(h('button', {
        class: 'pn-btn virtual', type: 'button', text: pair[1],
        onclick: function () {
          if (typeof setDrawKind === 'function') setDrawKind(pair[0]);
          if (typeof setDrawTarget === 'function') setDrawTarget('virtual');
          if (typeof setTool === 'function') setTool('draw');
        },
      }));
    });
  virtualSection.appendChild(kindGrid);
  virtualSection.appendChild(h('div', { class: 'pn-grid' }, [
    h('button', { class: 'pn-btn', text: 'Chọn / sửa đỉnh', onclick: function () { if (typeof setTool === 'function') setTool('select'); showHint('Chọn shape để kéo handle chỉnh đỉnh.'); } }),
    h('button', { class: 'pn-btn', text: 'Di chuyển', onclick: function () { if (typeof setTool === 'function') setTool('select'); showHint('Kéo shape để di chuyển.'); } }),
    h('button', { class: 'pn-btn', text: 'Resize', onclick: function () { if (typeof setTool === 'function') setTool('select'); showHint('Kéo handle resize của shape đang chọn.'); } }),
    h('button', { class: 'pn-btn', text: '↺ 15°', onclick: function () { rotateSelected(-15); } }),
    h('button', { class: 'pn-btn', text: '↻ 15°', onclick: function () { rotateSelected(15); } }),
    h('button', { class: 'pn-btn', text: 'Nhân bản', onclick: function () { if (typeof duplicateSelectedShapes === 'function') { duplicateSelectedShapes(); if (typeof saveHistory === 'function') saveHistory('Duplicate virtual zone'); } } }),
    h('button', { class: 'pn-btn', text: 'Xoá', onclick: function () { if (typeof deleteSelectedShapes === 'function') { deleteSelectedShapes(); if (typeof saveHistory === 'function') saveHistory('Delete virtual zone'); } } }),
    h('button', { class: 'pn-btn', text: 'Kiểm tra WKT', onclick: validateForms }),
  ]));

  var costSel = h('select', { id: 'pn-z-cost' });
  COST_LEVELS.forEach(function (c) { costSel.appendChild(h('option', { value: c, text: String(c) })); });
  virtualSection.appendChild(h('div', { class: 'pn-note', text: 'Zone properties (áp dụng cho shape ảo đang chọn):' }));
  virtualSection.appendChild(row('COST', costSel));
  virtualSection.appendChild(h('label', { class: 'pn-toggle' }, [
    h('input', { type: 'checkbox', id: 'pn-z-filled' }), h('span', { text: 'Tô kín vùng (No-Entry)' }),
  ]));
  virtualSection.appendChild(h('div', {
    class: 'pn-note',
    text: 'Mặc định là đường viền. Bật “Tô kín” sẽ chặn toàn bộ diện tích polygon; chỉ dùng cho vùng cấm thật.',
  }));
  virtualSection.appendChild(h('label', { class: 'pn-toggle' }, [
    h('input', { type: 'checkbox', id: 'pn-z-enabled', checked: true }), h('span', { text: 'Enabled' }),
  ]));
  virtualSection.appendChild(row('Thickness / bán kính (m)', numberInput('pn-z-thickness', 0.05, 0.005, 10, 0.005)));
  virtualSection.appendChild(row('Duration (s, 0=tắt)', numberInput('pn-z-duration', 0, 0, 86400, 1)));
  virtualSection.appendChild(row('Tên zone', h('input', { type: 'text', id: 'pn-z-name', value: '' })));
  virtualSection.appendChild(h('div', { class: 'pn-status', id: 'pn-v-status', text: 'Chưa chọn virtual zone.' }));

  // ADR-139: chọn map SLAM / bản đã sửa ngay ở panel FILES bên trái (trước nằm khuất trong tab "Lưu"); chọn là mở luôn.
  var savedSection = section('BẢN ĐỒ TRONG ~/maps', { cls: 'static', text: 'chọn để mở' });
  var savedSelect = h('select', { id: 'pn-map-select', style: 'width:100%;' });
  savedSelect.addEventListener('change', function () {
    if (savedSelect.value !== '') openSelectedSavedMap();
  });
  savedSection.appendChild(row('Map đã lưu', savedSelect));
  savedSection.appendChild(h('div', { class: 'pn-grid' }, [
    h('button', { class: 'pn-btn', type: 'button', id: 'pn-map-refresh', text: 'Tải lại ~/maps', onclick: refreshSavedMaps }),
    h('button', { class: 'pn-btn primary', type: 'button', id: 'pn-map-open', text: 'Mở map đã chọn', onclick: openSelectedSavedMap }),
  ]));
  savedSection.appendChild(h('div', {
    class: 'pn-note',
    text: 'Map SLAM gốc không bao giờ bị ghi đè: lần lưu đầu tạo một bản "[Đã sửa]" cố định, các lần sau lưu đè đúng bản đó.',
  }));
  savedSection.appendChild(h('div', { class: 'pn-status', id: 'pn-map-status', text: 'Chưa tải danh sách map.' }));

  var saveSection = section('SAVE / BACKUP', { cls: 'static', text: 'atomic' });
  saveSection.appendChild(h('div', {
    class: 'pn-note',
    text: 'Lưu đè một map duy nhất: map.yaml + map.pgm trong thư mục đang mở. Không tạo thư mục timestamp mới. Nếu map là bản SLAM gốc, lần đầu sẽ dùng một thư mục _edited cố định.',
  }));
  saveSection.appendChild(h('button', {
    class: 'pn-btn primary', id: 'pn-save-all', type: 'button', text: 'LƯU MAP (không gửi)', style: 'width:100%;',
    onclick: saveAll,
  }));
  saveSection.appendChild(h('button', {
    class: 'pn-btn', id: 'pn-save-reload', type: 'button', text: 'Tải lại map vừa lưu', style: 'width:100%; margin-top:5px;',
    onclick: loadLastSavedMap,
  }));
  saveSection.appendChild(h('button', {
    class: 'pn-btn', id: 'pn-export-project', type: 'button', text: 'Xuất project (.sasmap.json)', style: 'width:100%; margin-top:5px;',
    onclick: exportProjectJson,
  }));
  saveSection.appendChild(h('div', { class: 'pn-status', id: 'pn-save-status', text: '' }));

  [previewSection, cleanSection, costSection, virtualSection, saveSection].forEach(function (node) {
    root.appendChild(node);
  });
  (function placeMapPicker() {
    var left = document.querySelector('.panel-left');
    if (left) {
      savedSection.classList.add('pn-left-picker');
      left.insertBefore(savedSection, left.firstChild);
    } else {
      root.appendChild(savedSection);
    }
  }());

  TARGET_INFO.virtual = { layer: 'none', value: 254, label: 'Virtual Zone', color: '#D946A6' };

  // --------------------------------------------------------------- hooks
  var _redraw = window.redraw;
  window.redraw = function () {
    if (typeof _redraw === 'function') _redraw.apply(null, arguments);
    renderPreview();
  };
  var _saveHistory = window.saveHistory;
  window.saveHistory = function (label) {
    PN.mapVersion += 1;
    updateSaveButtonState();
    return typeof _saveHistory === 'function' ? _saveHistory(label) : undefined;
  };
  var _snapshot = window.snapshotState;
  window.snapshotState = function () {
    var snap = typeof _snapshot === 'function' ? _snapshot() : {};
    snap.preNav = {
      previewMode: PN.previewMode,
      costmapVisible: PN.costmapVisible,
      costProfiles: readCostProfiles(),
      virtualShapes: collectVirtualShapes(),
    };
    return snap;
  };
  var _restore = window.restoreState;
  window.restoreState = function (snap) {
    if (typeof _restore === 'function') _restore(snap);
    if (snap && snap.preNav) {
      PN.previewMode = snap.preNav.previewMode || 'original';
      PN.costmapVisible = snap.preNav.costmapVisible !== false && PN.previewMode !== 'original';
      modeSelect.value = PN.previewMode;
      writeCostProfiles(snap.preNav.costProfiles || {});
    }
    syncCostmapButton();
    PN.mapVersion += 1;
    PN.cache.key = '';
    redraw();
  };
  var _handleFiles = window.handleFiles;
  window.handleFiles = function () {
    resetPendingClean();
    PN.pipelineBefore = null;
    PN.undoStack = [];
    PN.loadedMapYaml = '';
    PN.savedMapVersion = -1;
    updateSaveButtonState();
    updateUndoButton();
    PN.roi = null;
    PN.roiArmed = false;
    var roiToggle = document.getElementById('pn-roi-armed');
    if (roiToggle) roiToggle.checked = false;
    return typeof _handleFiles === 'function' ? _handleFiles.apply(window, arguments) : undefined;
  };
  var _newShapeBase = window.newShapeBase;
  window.newShapeBase = function (kind) {
    var s = typeof _newShapeBase === 'function' ? _newShapeBase(kind) : { kind: kind };
    if (state.currentTarget === 'virtual') decorateVirtual(s);
    return s;
  };
  var _rasterize = window.rasterizeShape;
  window.rasterizeShape = function (shape, map, mask) {
    if (shape && (shape.virtual || shape.target === 'virtual')) return;
    if (typeof _rasterize === 'function') return _rasterize(shape, map, mask);
  };

  // --------------------------------------------------------- virtual model
  function uuid() {
    if (window.crypto && crypto.randomUUID) return crypto.randomUUID();
    return 'vz-' + Date.now().toString(36) + '-' + Math.random().toString(36).slice(2, 10);
  }

  function decorateVirtual(s) {
    s.virtual = true;
    s.target = 'virtual';
    s.uuid = s.uuid || uuid();
    s.cost = 254;
    // Outline là mặc định: giống cost zone dạng đường viền của plugin,
    // không biến cả tam giác thành No-Entry ngoài ý muốn.
    s.filled = false;
    s.thickness_m = 0.05;
    s.duration_s = null;
    s.enabled = true;
    s.group_id = '';
    s.name = 'Virtual zone ' + s.id;
    return s;
  }

  function selectedVirtual() {
    var out = [];
    state.selection.forEach(function (id) {
      var s = state.shapes.get(id);
      if (s && (s.virtual || s.target === 'virtual')) out.push(s);
    });
    return out;
  }

  function syncZonePanel() {
    var list = selectedVirtual();
    var el = document.getElementById('pn-v-status');
    if (!el) return;
    if (!list.length) { el.textContent = 'Chưa chọn virtual zone.'; el.className = 'pn-status'; return; }
    var s = list[0];
    el.textContent = list.length + ' zone(s) · ' + (s.name || s.uuid || s.id) +
      ' · ' + (s.filled === true ? 'tô kín' : 'đường viền') +
      ' · world ' + (s.uuid || s.id);
    el.className = 'pn-status ok';
    if (document.activeElement !== document.getElementById('pn-z-name')) document.getElementById('pn-z-name').value = s.name || '';
    document.getElementById('pn-z-cost').value = String(s.cost || 254);
    var filledBox = document.getElementById('pn-z-filled');
    var canFill = list.every(function (sh) {
      return sh.kind === 'polygon' || sh.kind === 'rect' || sh.kind === 'rrect';
    });
    filledBox.checked = s.filled === true;
    filledBox.disabled = !canFill;
    document.getElementById('pn-z-enabled').checked = s.enabled !== false;
    document.getElementById('pn-z-thickness').value = s.thickness_m || 0.05;
    document.getElementById('pn-z-duration').value = s.duration_s || 0;
  }

  ['pn-z-cost', 'pn-z-filled', 'pn-z-enabled', 'pn-z-thickness', 'pn-z-duration', 'pn-z-name'].forEach(function (id) {
    var node = document.getElementById(id);
    if (!node) return;
    node.addEventListener('change', function () {
      var list = selectedVirtual();
      if (!list.length) return;
      list.forEach(function (s) {
        s.cost = parseInt(val('pn-z-cost'), 10) || 254;
        s.filled = checked('pn-z-filled');
        s.enabled = checked('pn-z-enabled');
        s.thickness_m = parseFloat(val('pn-z-thickness')) || 0.05;
        var d = parseFloat(val('pn-z-duration')) || 0;
        s.duration_s = d > 0 ? d : null;
        s.name = val('pn-z-name');
      });
      if (typeof saveHistory === 'function') saveHistory('Zone properties');
      PN.cache.key = '';
      redraw();
    });
  });

  function rotateSelected(deg) {
    var a = deg * Math.PI / 180;
    var c = Math.cos(a), s = Math.sin(a);
    var list = selectedVirtual();
    if (!list.length) { showHint('Chọn ít nhất một virtual zone để xoay.'); return; }
    list.forEach(function (sh) {
      if (sh.kind === 'circle') return;
      if (sh.theta !== undefined) {
        sh.theta = (sh.theta || 0) + a;
        return;
      }
      var pts = shapePointsPx(sh);
      var cx = pts.reduce(function (t, p) { return t + p.x; }, 0) / pts.length;
      var cy = pts.reduce(function (t, p) { return t + p.y; }, 0) / pts.length;
      pts.forEach(function (p) {
        var dx = p.x - cx, dy = p.y - cy;
        p.x = cx + c * dx - s * dy;
        p.y = cy + s * dx + c * dy;
      });
      writePointsPx(sh, pts);
    });
    if (typeof saveHistory === 'function') saveHistory('Rotate virtual zone');
    PN.cache.key = '';
    redraw();
  }

  function shapePointsPx(s) {
    switch (s.kind) {
      case 'line': return [{ x: s.p1.x, y: s.p1.y }, { x: s.p2.x, y: s.p2.y }];
      case 'polyline': case 'polygon': case 'freepath':
        return (s.points || []).map(function (p) { return { x: p.x, y: p.y }; });
      case 'rect':
        return [{ x: s.x, y: s.y }, { x: s.x + s.w, y: s.y },
                { x: s.x + s.w, y: s.y + s.h }, { x: s.x, y: s.y + s.h }];
      case 'rrect': case 'ellipse': {
        var co = Math.cos(s.theta || 0), si = Math.sin(s.theta || 0);
        var hx = (s.w || s.rx || 0) / 2, hy = (s.h || s.ry || 0) / 2;
        return [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]].map(function (q) {
          return { x: s.cx + q[0] * co - q[1] * si, y: s.cy + q[0] * si + q[1] * co };
        });
      }
      case 'circle':
        return [{ x: s.cx, y: s.cy }, { x: s.cx + s.r, y: s.cy }];
      default: return [];
    }
  }

  function writePointsPx(s, pts) {
    if (s.kind === 'line' && pts.length >= 2) { s.p1 = pts[0]; s.p2 = pts[1]; return true; }
    if (s.kind === 'polyline' || s.kind === 'polygon' || s.kind === 'freepath') { s.points = pts; return true; }
    if (s.kind === 'rect' && pts.length >= 2) {
      var xs = pts.map(function (p) { return p.x; }), ys = pts.map(function (p) { return p.y; });
      s.x = Math.min.apply(null, xs); s.y = Math.min.apply(null, ys);
      s.w = Math.max.apply(null, xs) - s.x; s.h = Math.max.apply(null, ys) - s.y;
      return true;
    }
    return false;
  }

  function collectVirtualShapes() {
    if (!state.map || !state.meta) return [];
    var res = parseFloat(state.meta.resolution) || 0.05;
    var out = [];
    state.shapes.forEach(function (s) {
      if (!s.virtual && s.target !== 'virtual') return;
      var ptsPx = shapePointsPx(s);
      var points = ptsPx.map(function (p) {
        var w = mapPxToWorld(p.x, p.y);
        return [+w.x.toFixed(4), +w.y.toFixed(4)];
      });
      var kind = 'polygon';
      var radius_m = 0;
      if (s.kind === 'circle') { kind = 'circle'; radius_m = +(Math.abs(s.r) * res).toFixed(4); }
      else if (s.kind === 'line') kind = 'line';
      else if (s.kind === 'polyline' || s.kind === 'freepath') kind = 'polyline';
      else if (s.kind === 'rect' || s.kind === 'rrect') kind = 'rectangle';
      out.push({
        id: s.virtualId || s.id,
        uuid: s.uuid || '',
        name: s.name || '',
        kind: kind,
        points_world: points,
        points_px: ptsPx.map(function (p) { return [+p.x.toFixed(2), +p.y.toFixed(2)]; }),
        cost: s.cost || 254,
        filled: s.filled === true,
        thickness_m: s.thickness_m || 0.05,
        radius_m: radius_m,
        duration_s: s.duration_s || null,
        enabled: s.enabled !== false,
        group_id: s.group_id || '',
        source: 'sas_pre_nav',
      });
    });
    return out;
  }

  // --------------------------------------------------------------- profiles
  function readCostProfiles() {
    return {
      static: {
        inflation_radius_m: parseFloat(val('pn-static-radius')) || 0.34,
        cost_scaling_factor: parseFloat(val('pn-static-scaling')) || 10,
      },
      dynamic: {
        inflation_radius_m: parseFloat(val('pn-dyn-radius')) || 0.34,
        obstacle_range_m: parseFloat(val('pn-dyn-obstacle')) || 2.5,
        raytrace_range_m: parseFloat(val('pn-dyn-raytrace')) || 3.0,
        observation_sources: ['scan'],
      },
      virtual: {
        cost_mode: val('pn-v-mode') || 'legacy',
        inflation_radius_m: parseFloat(val('pn-v-radius')) || 0,
        cost_scaling_factor: parseFloat(val('pn-v-scaling')) || 10,
        enabled: true,
      },
    };
  }

  // Điền ô Costmap settings bằng thông số đã lưu của map (đúng file Nav2 sẽ đọc).
  function loadSavedCostProfile(mapPath) {
    if (!mapPath) return Promise.resolve(false);
    return fetch('/api/cost-profile?path=' + encodeURIComponent(mapPath), { cache: 'no-store' })
      .then(function (r) { return r.json(); })
      .then(function (res) {
        if (res && res.ok && res.found && res.profile) {
          writeCostProfiles(res.profile);
          PN.cache.key = '';
          if (typeof redraw === 'function') redraw();
          return true;
        }
        return false;
      })
      .catch(function () { return false; });
  }

  function writeCostProfiles(p) {
    p = p || {};
    var s = p.static || {}, d = p.dynamic || {}, v = p.virtual || {};
    function put(id, value) { var n = document.getElementById(id); if (n && value !== undefined && value !== null) n.value = value; }
    put('pn-static-radius', s.inflation_radius_m);
    put('pn-static-scaling', s.cost_scaling_factor);
    put('pn-dyn-radius', d.inflation_radius_m);
    put('pn-dyn-obstacle', d.obstacle_range_m);
    put('pn-dyn-raytrace', d.raytrace_range_m);
    put('pn-v-mode', v.cost_mode || 'legacy');
    put('pn-v-radius', v.inflation_radius_m);
    put('pn-v-scaling', v.cost_scaling_factor);
  }

  // ------------------------------------------------------------------ API
  function bytesToB64(bytes) {
    var out = '', chunk = 0x8000;
    for (var i = 0; i < bytes.length; i += chunk) {
      out += String.fromCharCode.apply(null, bytes.subarray(i, i + chunk));
    }
    return btoa(out);
  }

  function b64ToBytes(text) {
    var raw = atob(text), out = new Uint8Array(raw.length);
    for (var i = 0; i < raw.length; i += 1) out[i] = raw.charCodeAt(i);
    return out;
  }

  function api(path, body) {
    return fetch(path, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
    }).then(function (response) {
      return response.json().catch(function () { return { ok: false, error: 'HTTP ' + response.status }; });
    });
  }

  function basePayload() {
    // Cleaning/preview luôn tính từ map đã commit, không chain qua preview
    // đang chờ. Muốn thử op khác thì chạy lại từ bản gốc hoặc Apply trước.
    var map = state.map && state.map.data;
    if (!map || !state.meta) throw new Error('Chưa nạp map — hãy mở .yaml/.pgm trước.');
    var meta = Object.assign({}, state.meta, { width: state.map.width, height: state.map.height });
    return {
      meta: meta,
      map_data_b64: bytesToB64(map),
      mask_data_b64: state.mask ? bytesToB64(state.mask.data) : null,
      virtual_shapes: collectVirtualShapes(),
      cost_profiles: readCostProfiles(),
      name: (state.fileNames.pgm || 'sas_pre_nav').replace(/\.(pgm|yaml)$/i, ''),
    };
  }

  function numOr(id, fallback) {
    var n = parseFloat(val(id));
    return isFinite(n) ? n : fallback;
  }

  function cleanOptions() {
    return {
      min_noise_area_cm2: numOr('pn-noise-cm2', 200),
      max_speck_thickness_cm: numOr('pn-speck-thick-cm', 7),
      speck_isolation_cm: numOr('pn-isolation-cm', 10),
      target_wall_thickness_cm: numOr('pn-wall-cm', 3),
      max_reduction_pct: numOr('pn-max-reduction-pct', 50),
      max_gap_m: numOr('pn-gap-m', 0.15),
      merge_double_wall_cm: numOr('pn-merge-cm', 10),
      solid_wall_cm: numOr('pn-solid-wall-cm', 25),
      fill_unknown_m2: numOr('pn-fill-unknown-m2', 0.5),
      free_speck_cm2: numOr('pn-free-speck-cm2', 0.5),
    };
  }

  function cleanMessage(op, result) {
    var report = result.report || {};
    var diff = report.proposed_diff || report.diff || {};
    var changed = report.proposed_cells_changed;
    if (changed === undefined || changed === null) changed = report.cells_changed || 0;
    var opLabel = op === 'outside_only' ? 'Làm sạch ngoài map'
      : (op === 'auto_pipeline' ? 'Làm sạch sâu' : op);
    var text = opLabel + ': ' +
      (result.accepted ? 'sẽ đổi ' : 'đề xuất ') + changed + ' ô';
    text += ' · vật cản -' + (diff.removed_occupied_cells || 0) + '/+' + (diff.added_occupied_cells || 0);
    text += ' · unknown→free ' + (diff.unknown_to_free_cells || 0);
    text += ' · free→unknown ' + (diff.free_to_unknown_cells || 0);
    if (!result.accepted) {
      var reasons = (report.guardrail_reasons || []).join('; ') || 'guardrail không đạt';
      text += '. BỊ CHẶN: ' + reasons + '. Bật ROI + “Bỏ guardrail” nếu muốn override có xác nhận.';
    }
    return text;
  }

  function escapeDetail(text) {
    return String(text == null ? '' : text).replace(/[&<>"']/g, function (c) {
      return ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c];
    });
  }

  function renderCleanDetail(op, result) {
    var el = document.getElementById('pn-clean-detail');
    if (!el) return;
    var report = result.report || {};
    var rows = [];
    var stages = report.pipeline_stages || (report.pipeline && report.pipeline.stages) || [];
    if (stages.length) {
      rows.push('<div class="pn-detail-title">Pipeline · ' +
        (report.proposed_cells_changed != null ? report.proposed_cells_changed : report.cells_changed || 0) +
        ' ô thay đổi</div>');
      stages.forEach(function (stage) {
        var detail = stage.detail || '';
        rows.push('<div class="pn-detail-row">' +
          '<span>' + escapeDetail(stage.label || stage.stage || '') + '</span>' +
          '<span>' + Number(stage.changed_cells || 0) + ' · ' + escapeDetail(detail) + '</span>' +
          '</div>');
      });
      var stats = result.stats || {};
      if (stats.before && stats.after) {
        rows.push('<div class="pn-detail-row"><span>free / occupied / unknown</span><span>' +
          (stats.before.free || 0) + ' / ' + (stats.before.occupied || 0) + ' / ' + (stats.before.unknown || 0) +
          ' → ' + (stats.after.free || 0) + ' / ' + (stats.after.occupied || 0) + ' / ' + (stats.after.unknown || 0) +
          '</span></div>');
      }
      var pd = report.proposed_diff || report.diff || {};
      rows.push('<div class="pn-detail-row"><span>- / + vật cản</span><span>' +
        (pd.removed_occupied_cells || 0) + ' / ' + (pd.added_occupied_cells || 0) + '</span></div>');
      rows.push('<div class="pn-detail-row"><span>unknown ↔ free</span><span>' +
        (pd.unknown_to_free_cells || 0) + ' / ' + (pd.free_to_unknown_cells || 0) + '</span></div>');
    } else if (op === 'remove_specks' && Array.isArray(report.noise_preview)) {
      var removed = report.noise_preview.filter(function (c) { return c.decision === 'remove'; }).length;
      rows.push('<div class="pn-detail-title">Lọc nhiễu · xoá ' + removed + ' / giữ ' + (report.noise_preview.length - removed) + '</div>');
      report.noise_preview.forEach(function (c) {
        var cls = c.decision === 'remove' ? 'remove' : 'keep';
        rows.push('<div class="pn-detail-row ' + cls + '">' +
          '<span>' + Number(c.area_cm2 || 0).toFixed(1) + ' cm² · ' + Number(c.thickness_m || 0).toFixed(3) + ' m</span>' +
          '<span>' + escapeDetail(c.category || '') + ' · ' + escapeDetail(c.reason || c.decision || '') + '</span>' +
          '</div>');
      });
      if (!report.noise_preview.length) rows.push('<div class="pn-detail-row">Không có component nhiễu.</div>');
    } else {
      var d = report.proposed_diff || report.diff || {};
      rows.push('<div class="pn-detail-title">' + escapeDetail(op) + ' · ' +
        (report.proposed_cells_changed != null ? report.proposed_cells_changed : report.cells_changed || 0) +
        ' ô đề xuất thay đổi</div>');
      rows.push('<div class="pn-detail-row"><span>- vật cản</span><span>' + (d.removed_occupied_cells || 0) + '</span></div>');
      rows.push('<div class="pn-detail-row"><span>+ vật cản</span><span>' + (d.added_occupied_cells || 0) + '</span></div>');
      rows.push('<div class="pn-detail-row"><span>unknown → free</span><span>' + (d.unknown_to_free_cells || 0) + '</span></div>');
      rows.push('<div class="pn-detail-row"><span>free → unknown</span><span>' + (d.free_to_unknown_cells || 0) + '</span></div>');
    }
    if (report.guardrail_reasons && report.guardrail_reasons.length) {
      rows.push('<div class="pn-detail-guard">GUARDRAIL: ' + escapeDetail(report.guardrail_reasons.join('; ')) + '</div>');
    }
    el.innerHTML = rows.join('');
  }

  function runClean(op, applyOnAccept) {
    if (!state.map) { status('Chưa nạp map.', 'err'); return; }
    if (!PN.pendingMap) PN.pipelineBefore = new Uint8Array(state.map.data);
    var payload = basePayload();
    payload.op = op;
    payload.options = cleanOptions();
    payload.no_guard = checked('pn-no-guard');
    if (PN.roi) payload.roi_px = PN.roi;
    if (payload.no_guard && !PN.roi) {
      status('“Bỏ guardrail” chỉ được dùng khi đã chọn ROI. Bật “Chọn ROI trên map” và kéo vùng trước.', 'warn');
      return;
    }
    PN.pendingOp = op;
    status(op === 'outside_only' ? 'Đang dọn nhiễu ngoài map (giữ nguyên bên trong)…'
      : (op === 'auto_pipeline' ? 'Đang chạy làm sạch sâu…' : 'Đang tính preview ' + op + '…'));
    api('/api/clean', payload).then(function (result) {
      if (!result.ok) { status(result.error || 'API lỗi', 'err'); return; }
      // Kể cả khi guardrail chặn, vẫn giữ candidate để vẽ diff và cho override có xác nhận.
      PN.pendingMap = b64ToBytes(result.proposed_map_data_b64 || result.map_data_b64);
      PN.pendingReport = result.report;
      PN.pendingAccepted = !!result.accepted;
      PN.pendingHadRoi = !!payload.roi_px;
      PN.pendingRevision += 1;
      PN.cache.key = '';
      PN.cache.diffKey = '';
      status(cleanMessage(op, result), result.accepted ? 'ok' : 'warn');
      renderCleanDetail(op, result);
      document.getElementById('pn-clean-apply').disabled = !result.accepted;
      document.getElementById('pn-clean-force').disabled = !!result.accepted;
      document.getElementById('pn-clean-cancel').disabled = false;
      PN.diffVisible = true;
      var diffToggle = document.getElementById('pn-diff-toggle');
      if (diffToggle) diffToggle.checked = true;
      setCostmapVisible(true, 'edited');
      if (result.accepted && applyOnAccept) applyClean(true);
    }).catch(function (err) { status('Lỗi API clean: ' + err.message, 'err'); });
  }

  function applyClean(force) {
    if (!PN.pendingMap) return;
    if (!PN.pendingAccepted && !force) {
      status('Preview đang bị guardrail chặn — dùng “Áp dụng dù bị guardrail chặn” nếu thật sự cần.', 'warn');
      return;
    }
    var before = PN.pipelineBefore || new Uint8Array(state.map.data);
    PN.undoStack.push({
      data: before,
      version: PN.mapVersion,
      label: force ? 'Static clean (override)' : 'Static clean pipeline',
    });
    if (PN.undoStack.length > 5) PN.undoStack.shift();
    state.map.data = new Uint8Array(PN.pendingMap);
    state.mapDirty = true;
    PN.mapVersion += 1;
    if (typeof rebuildMapImageData === 'function') rebuildMapImageData();
    if (typeof saveHistory === 'function') saveHistory(force ? 'Static clean (override)' : 'Static clean');
    cancelClean(false);
    PN.pipelineBefore = null;
    PN.cache.key = '';
    PN.cache.lastKey = '';
    updateUndoButton();
    redraw();
    showHint('Đã áp dụng vào map. Có thể bấm “Hoàn tác” hoặc Ctrl+Z.');
  }

  function undoPipeline() {
    var item = PN.undoStack.pop();
    if (!item || !state.map) return;
    state.map.data = new Uint8Array(item.data);
    state.mapDirty = true;
    PN.mapVersion = Math.max(PN.mapVersion + 1, item.version + 1);
    if (typeof rebuildMapImageData === 'function') rebuildMapImageData();
    if (typeof saveHistory === 'function') saveHistory('Undo ' + item.label);
    PN.pendingMap = null;
    PN.pendingReport = null;
    PN.pendingAccepted = false;
    PN.pipelineBefore = null;
    resetPendingClean();
    PN.cache.key = '';
    PN.cache.lastKey = '';
    updateUndoButton();
    redraw();
    status('Đã hoàn tác: ' + item.label + '.', 'ok');
  }

  function updateUndoButton() {
    var button = document.getElementById('pn-clean-undo');
    if (button) button.disabled = !PN.undoStack.length;
  }

  function setCleanView(view) {
    if (!PN.pendingMap) {
      status('Chưa có preview làm sạch để xem.', 'warn');
      return;
    }
    if (view === 'before') {
      PN.costmapVisible = false;
      PN.previewMode = 'original';
      PN.diffVisible = false;
    } else if (view === 'after') {
      PN.costmapVisible = true;
      PN.previewMode = 'edited';
      PN.diffVisible = false;
    } else {
      PN.costmapVisible = true;
      PN.previewMode = 'edited';
      PN.diffVisible = true;
    }
    var mode = document.getElementById('pn-mode');
    if (mode) mode.value = PN.previewMode;
    var diffToggle = document.getElementById('pn-diff-toggle');
    if (diffToggle) diffToggle.checked = PN.diffVisible;
    PN.cache.key = '';
    PN.cache.lastKey = '';
    syncCostmapButton();
    redraw();
  }

  function forceClean() {
    if (!PN.pendingMap || PN.pendingAccepted || !PN.pendingOp) return;
    if (!checked('pn-no-guard')) {
      status('Bật “Bỏ guardrail (chỉ khi đã chọn ROI nhỏ)” trước khi override.', 'warn');
      return;
    }
    if (!PN.roi) {
      status('Override chỉ cho phép trong ROI nhỏ. Bật “Chọn ROI trên map” và kéo vùng trước.', 'warn');
      return;
    }
    if (!window.confirm('Guardrail đã chặn thay đổi này. Tính lại candidate CHỈ trong ROI đã chọn với no_guard và áp dụng?')) return;
    // Không dùng candidate full-map đã bị chặn. Chạy lại op với ROI + no_guard
    // để thay đổi thực sự bị giới hạn trong vùng người dùng đã chọn.
    runClean(PN.pendingOp, true);
  }

  function resetPendingClean() {
    PN.pendingMap = null;
    PN.pendingReport = null;
    PN.pendingAccepted = false;
    PN.pendingOp = null;
    PN.pendingHadRoi = false;
    PN.cache.diffKey = '';
    var a = document.getElementById('pn-clean-apply');
    var b = document.getElementById('pn-clean-cancel');
    var f = document.getElementById('pn-clean-force');
    if (a) a.disabled = true;
    if (b) b.disabled = true;
    if (f) f.disabled = true;
    var detail = document.getElementById('pn-clean-detail');
    if (detail) detail.innerHTML = '';
  }

  function cancelClean(doRedraw) {
    resetPendingClean();
    PN.pipelineBefore = null;
    if (doRedraw !== false) { PN.cache.key = ''; redraw(); }
  }

  function validateForms() {
    var el = document.getElementById('pn-v-status');
    if (!state.map) { el.textContent = 'Chưa nạp map.'; el.className = 'pn-status err'; return; }
    api('/api/validate', basePayload()).then(function (result) {
      el.textContent = result.ok
        ? 'Hợp lệ · ' + result.virtual_shapes + ' shape → ' + result.forms.length + ' form WKT · cost_mode=' + result.cost_mode
        : 'Lỗi: ' + (result.warnings || []).join('; ');
      el.className = 'pn-status ' + (result.ok ? 'ok' : 'err');
    }).catch(function (err) { el.textContent = err.message; el.className = 'pn-status err'; });
  }

  function mapStatus(text, cls) {
    var el = document.getElementById('pn-map-status');
    if (!el) return;
    el.textContent = text || '';
    el.className = 'pn-status' + (cls ? ' ' + cls : '');
  }

  function refreshSavedMaps() {
    var el = document.getElementById('pn-map-select');
    mapStatus('Đang đọc danh sách ~/maps…');
    return fetch('/api/maps', { cache: 'no-store' })
      .then(function (response) { return response.json(); })
      .then(function (result) {
        if (!result || !result.ok) throw new Error((result && result.error) || 'API /api/maps lỗi');
        PN.savedMaps = result.maps || [];
        if (el) el.innerHTML = '';
        if (!PN.savedMaps.length) {
          if (el) el.appendChild(h('option', { value: '', text: '-- ~/maps chưa có map --' }));
          mapStatus('Không tìm thấy map hợp lệ trong ' + (result.root || '~/maps') + '.', 'warn');
          return;
        }
        if (el) el.appendChild(h('option', { value: '', text: '-- Chọn bản đồ để mở --' }));
        var groups = {}, order = [];
        PN.savedMaps.forEach(function (entry, index) {
          var g = entry.group || entry.name;
          if (!groups[g]) { groups[g] = h('optgroup', { label: 'Map SLAM: ' + g }); order.push(g); }
          var label = (entry.kind === 'pre_nav' ? '[Đã sửa] ' : '[SLAM gốc] ') + entry.name +
            ' · ' + Number(entry.resolution || 0.05).toFixed(4) + ' m/ô';
          groups[g].appendChild(h('option', { value: String(index), text: label }));
        });
        if (el) order.forEach(function (g) { el.appendChild(groups[g]); });
        markOpenMap();
        mapStatus('Có ' + PN.savedMaps.length + ' map trong ' + result.root + '.', 'ok');
        loadMapFromQuery();
      })
      .catch(function (err) { mapStatus('Lỗi: ' + err.message, 'err'); });
  }

  // Chọn đúng dòng của map đang mở (theo đường dẫn) để người dùng biết đang sửa bản nào.
  function markOpenMap() {
    var el = document.getElementById('pn-map-select');
    if (!el || !PN.openMapPath) return;
    PN.savedMaps.forEach(function (entry, index) {
      if (String(entry.path || '') === PN.openMapPath) el.value = String(index);
    });
  }

  function openSelectedSavedMap() {
    var el = document.getElementById('pn-map-select');
    var index = parseInt(el ? el.value : '', 10);
    var entry = PN.savedMaps[index];
    if (!entry) { mapStatus('Chọn một map trong danh sách trước.', 'warn'); return; }
    return openSavedMapEntry(entry);
  }

  function fileFromBlob(blob, name, type) {
    if (typeof File === 'function') return new File([blob], name, { type: type });
    var fallback = new Blob([blob], { type: type });
    fallback.name = name;
    return fallback;
  }

  function openSavedMapEntry(entry) {
    if (!entry || !entry.yaml_href || !entry.pgm_href) {
      mapStatus('Entry map không hợp lệ.', 'err');
      return Promise.resolve(false);
    }
    return Promise.all([
      fetch(entry.yaml_href, { cache: 'no-store' }),
      fetch(entry.pgm_href, { cache: 'no-store' }),
    ]).then(function (responses) {
      if (!responses[0].ok || !responses[1].ok) {
        throw new Error('HTTP ' + responses[0].status + '/' + responses[1].status);
      }
      return Promise.all([responses[0].blob(), responses[1].blob()]);
    }).then(function (blobs) {
      var yamlName = String(entry.yaml_path || 'map.yaml').split('/').pop() || 'map.yaml';
      var pgmName = String(entry.pgm_path || 'map.pgm').split('/').pop() || 'map.pgm';
      resetPendingClean();
      PN.pipelineBefore = null;
      PN.undoStack = [];
      updateUndoButton();
      PN.roi = null;
      if (document.getElementById('pn-roi-armed')) document.getElementById('pn-roi-armed').checked = false;
      PN.roiArmed = false;
      state.meta = null;
      state.map = null;
      state.mask = null;
      state.fileNames.yaml = '';
      state.fileNames.pgm = '';
      state.fileNames.maskYaml = '';
      state.fileNames.maskPgm = '';
      return handleFiles([
        fileFromBlob(blobs[0], yamlName, 'application/yaml'),
        fileFromBlob(blobs[1], pgmName, 'image/x-portable-graymap'),
      ]).then(function (ok) {
        if (ok !== false) {
          var entryPath = String(entry.path || entry.yaml_path || '');
          PN.openMapPath = entryPath;
          var parentName = entryPath.replace(/\\/g, '/').split('/').slice(-2, -1)[0] || '';
          var stableTarget = String(entry.kind || '') === 'pre_nav' || /_edited$/.test(parentName);
          // Protect the original SLAM map: its first Save creates one fixed
          // <name>_edited folder.  A SAS/pre_nav map is already a working copy,
          // so subsequent saves update that same pair in place.
          PN.loadedMapYaml = stableTarget ? entryPath : '';
          PN.savedMapVersion = PN.mapVersion;
          updateSaveButtonState();
          loadSavedCostProfile(entryPath);
        }
        return ok;
      });
    }).then(function () {
      mapStatus('Đã mở ' + entry.name + ' (' + entry.kind + ') từ ~/maps.', 'ok');
      if (PN.activateTab) PN.activateTab('clean');
      setCostmapVisible(true, 'combined');
      showHint('Map từ ~/maps đã nạp. Costmap đang hiện ở chế độ Combined.');
      return true;
    }).catch(function (err) {
      mapStatus('Không mở được map: ' + err.message, 'err');
      return false;
    });
  }

  function loadMapFromQuery() {
    if (PN.queryLoaded) return;
    var raw = '';
    try { raw = new URLSearchParams(window.location.search).get('load') || ''; } catch (e) { raw = ''; }
    if (!raw) { PN.queryLoaded = true; return; }
    var target = raw;
    var match = null;
    PN.savedMaps.forEach(function (entry) {
      if (entry.path === target || entry.yaml_path === target) match = entry;
    });
    PN.queryLoaded = true;
    if (match) openSavedMapEntry(match);
    else mapStatus('Dashboard yêu cầu mở map ' + target + ' nhưng không thấy trong ~/maps.', 'warn');
  }

  function loadLastSavedMap() {
    if (!PN.lastSave) {
      var el = document.getElementById('pn-save-status');
      if (el) { el.textContent = 'Chưa có lần lưu map nào trong phiên này.'; el.className = 'pn-status warn'; }
      return Promise.resolve(false);
    }
    var base = String(PN.lastSave).replace(/\/+$/, '');
    function pick() {
      var found = null;
      PN.savedMaps.forEach(function (entry) {
        var p = String(entry.path || '');
        if (p === base + '/map.yaml' || p.indexOf(base + '/') === 0) found = entry;
      });
      return found;
    }
    var match = pick();
    if (match) return openSavedMapEntry(match);
    return refreshSavedMaps().then(function () {
      match = pick();
      if (!match) {
        mapStatus('Không thấy map vừa lưu trong ~/maps.', 'warn');
        return false;
      }
      return openSavedMapEntry(match);
    });
  }

  function writeMapToMaps(sendToDashboard) {
    var el = document.getElementById('pn-save-status');
    if (!state.map || !state.meta) {
      if (el) { el.textContent = 'Chưa nạp map.'; el.className = 'pn-status err'; }
      return Promise.resolve(false);
    }
    if (PN.saveBusy) return Promise.resolve(false);
    if (PN.savedMapVersion === PN.mapVersion) {
      if (el) { el.textContent = 'Không có thay đổi mới để lưu.'; el.className = 'pn-status warn'; }
      return Promise.resolve(false);
    }
    PN.saveBusy = true;
    var saveButton = document.getElementById('btn-save-project');
    if (saveButton) saveButton.disabled = true;
    var payload = basePayload();
    payload.sas_shapes = Array.from(state.shapes.values());
    payload.preview_mode = PN.previewMode;
    payload.save_mode = 'in_place';
    if (PN.loadedMapYaml) payload.target_map_yaml = PN.loadedMapYaml;
    if (sendToDashboard) payload.apply_to_amcl_nav2 = true;
    if (el) {
      el.textContent = sendToDashboard
        ? 'Đang lưu map và gửi sang AMCL + Nav2…'
        : 'Đang lưu map (map.yaml + map.pgm)…';
      el.className = 'pn-status';
    }
    return api('/api/save-all', payload).then(function (result) {
      if (!result.ok) {
        if (el) { el.textContent = result.error || 'Lưu map thất bại'; el.className = 'pn-status err'; }
        return false;
      }
      if (result.status === 'UNCHANGED') {
        // ADR-139: nội dung giống hệt bản đã lưu ⇒ server không ghi, không tạo bản mới.
        PN.savedMapVersion = PN.mapVersion;
        if (el) { el.textContent = 'Map giống hệt bản đã lưu — không ghi, không tạo bản mới.\n' + (result.map_yaml || ''); el.className = 'pn-status warn'; }
        showHint('Không có gì mới để lưu.');
        return false;
      }
      PN.lastSave = result.output_dir;
      PN.loadedMapYaml = result.map_yaml || '';
      PN.openMapPath = result.map_yaml || PN.openMapPath;
      PN.savedMapVersion = PN.mapVersion;
      updateSaveButtonState();
      var mapPath = result.map_yaml || (result.output_dir ? result.output_dir + '/map.yaml' : '');
      var sent = result.dashboard_notified === true;
      var text = result.status + ' · ' + mapPath + '\n' +
        result.form_count + ' form · nav2_params unchanged=' + result.nav2_params_unchanged;
      if (sendToDashboard) {
        text += sent
          ? '\nĐã gửi dashboard: map mới đã được chọn cho AMCL + Nav2.'
          : '\nĐã lưu nhưng chưa thông báo được dashboard; bấm “Tải lại” trong mục Bản đồ (AMCL + Nav2).';
      }
      if (result.warnings && result.warnings.length) text += '\n⚠ ' + result.warnings.join('; ');
      if (el) el.textContent = text;
      if (el) el.className = 'pn-status ' + (result.status === 'PASS' ? 'ok' : 'warn');
      setCostmapVisible(true, 'combined');
      refreshSavedMaps();
      showHint(sendToDashboard
        ? 'Đã lưu & gửi map sang AMCL/Nav2. Nếu AMCL/Nav2 đang chạy, dashboard sẽ hỏi trước khi nạp lại.'
        : 'Save All xong: bản backup đã ghi. Có thể bấm “Tải lại map vừa lưu” để soi artifact thật.');
      return true;
    }).catch(function (err) {
      if (el) { el.textContent = 'Lỗi lưu map: ' + err.message; el.className = 'pn-status err'; }
      return false;
    }).then(function (value) {
      PN.saveBusy = false;
      updateSaveButtonState();
      return value;
    });
  }

  function saveAll() {
    return writeMapToMaps(false);
  }

  function saveAndSendToAmclNav2() {
    return writeMapToMaps(true);
  }

  function exportProjectJson() {
    if (typeof PN._projectExport === 'function') return PN._projectExport.apply(window, arguments);
    status('Không tìm thấy chức năng xuất project upstream.', 'err');
    return undefined;
  }

  function updateSaveButtonState() {
    var dirty = !!state.map && PN.savedMapVersion !== PN.mapVersion;
    var busy = !!PN.saveBusy;
    ['btn-save-project', 'pn-save-all'].forEach(function (id) {
      var button = document.getElementById(id);
      if (button) button.disabled = !dirty || busy;
    });
    var target = document.getElementById('pn-save-status');
    if (target && !dirty && state.map && !busy && !target.textContent) {
      target.textContent = PN.loadedMapYaml
        ? 'Đích lưu: ' + PN.loadedMapYaml
        : 'Đích lưu: thư mục _edited cố định trong ~/maps';
      target.className = 'pn-status';
    }
  }

  function installSaveHooks() {
    if (!PN._projectExport && typeof window.saveProject === 'function') {
      PN._projectExport = window.saveProject;
    }
    var saveButton = document.getElementById('btn-save-project');
    if (saveButton) {
      saveButton.textContent = 'Lưu & gửi AMCL/Nav2';
      saveButton.title = 'Lưu đè map hiện tại (map.yaml + map.pgm) và gửi cho AMCL + Nav2';
      saveButton.onclick = function (event) {
        if (event) event.preventDefault();
        saveAndSendToAmclNav2();
      };
    }
    // Ctrl+S trong index.html gọi saveProject(); ghi đè binding toàn cục để
    // không còn tải .sasmap.json về thư mục Downloads của Windows.
    window.saveProject = saveAndSendToAmclNav2;
  }

  // ------------------------------------------------------------ ROI capture
  if (area && preview) {
    var roiStart = null;
    function localPoint(e) {
      var rect = area.getBoundingClientRect();
      return canvasToMapPx(e.clientX - rect.left, e.clientY - rect.top);
    }
    preview.style.pointerEvents = 'none';
    area.addEventListener('mousedown', function (e) {
      if (!PN.roiArmed) return;
      e.preventDefault(); e.stopImmediatePropagation();
      roiStart = localPoint(e);
    }, true);
    area.addEventListener('mousemove', function (e) {
      if (!PN.roiArmed || !roiStart) return;
      e.preventDefault(); e.stopImmediatePropagation();
      var p = localPoint(e);
      PN.roi = {
        x0: Math.min(roiStart.x, p.x), y0: Math.min(roiStart.y, p.y),
        x1: Math.max(roiStart.x, p.x), y1: Math.max(roiStart.y, p.y),
      };
      PN.cache.key = '';
      redraw();
    }, true);
    area.addEventListener('mouseup', function (e) {
      if (!PN.roiArmed || !roiStart) return;
      e.preventDefault(); e.stopImmediatePropagation();
      roiStart = null;
      showHint('ROI đã chọn: ' + JSON.stringify(PN.roi) + ' (map px)');
    }, true);
  }

  // ---------------------------------------------------------- preview math
  function lerpColor(a, b, t) {
    return [Math.round(a[0] + (b[0] - a[0]) * t),
            Math.round(a[1] + (b[1] - a[1]) * t),
            Math.round(a[2] + (b[2] - a[2]) * t)];
  }

  // ADR-096: static cost → RGB qua token tập trung (0 free, 1..252 hồng/tím,
  // 253 cyan, 254 tím đậm, 255 unknown). Không đổi giá trị cost.
  function staticColor(cost) {
    return PAL.staticCostRgb(cost | 0);
  }

  // Màu legend/overlay cho vùng ảo giữ nguyên cost 254 nhưng KHÔNG còn dùng để
  // tô kín preview; band 3 lớp do drawVirtualBands() vẽ vector.
  function virtualColor() {
    return PAL.hexToRgb(PAL.VIRTUAL.center);
  }

  // Geometry lives in the pure palette module so Node tests can exercise the
  // exact EDT and the Nav2 cost formula without a browser DOM.
  function distanceField(seed, width, height, maxCells) {
    if (typeof PAL.distanceField !== 'function') {
      throw new Error('SASPalette.distanceField thiếu — không dựng được inflation');
    }
    return PAL.distanceField(seed, width, height, maxCells);
  }

  function inflateCosts(seedCost, dist, width, height, radiusM, scaling, resolution, inscribedM) {
    if (typeof PAL.inflateCosts !== 'function') {
      throw new Error('SASPalette.inflateCosts thiếu — không dựng được inflation');
    }
    return PAL.inflateCosts(
      seedCost, dist, width, height, radiusM, scaling, resolution, inscribedM
    );
  }

  function pointInPolygon(x, y, pts) {
    var inside = false;
    for (var i = 0, j = pts.length - 1; i < pts.length; j = i, i += 1) {
      var xi = pts[i][0], yi = pts[i][1], xj = pts[j][0], yj = pts[j][1];
      if (((yi > y) !== (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi)) inside = !inside;
    }
    return inside;
  }

  function distToSegment(px, py, ax, ay, bx, by) {
    var dx = bx - ax, dy = by - ay;
    var len2 = dx * dx + dy * dy;
    var t = len2 ? Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / len2)) : 0;
    return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
  }

  function virtualSeedAndCost(width, height, resolution) {
    var shapes = collectVirtualShapes();
    var seed = new Uint8Array(width * height);
    var seedCost = new Uint8Array(width * height);
    var maxCost = new Uint8Array(width * height);
    shapes.forEach(function (sh) {
      if (sh.enabled === false) return;
      var worldPts = sh.points_world;
      var ptsPx = worldPts.map(function (p) { return worldToMapPx(p[0], p[1]); });
      var cost = sh.cost || 254;
      for (var y = 0; y < height; y += 1) {
        for (var x = 0; x < width; x += 1) {
          var idx = y * width + x;
          var w = mapPxToWorld(x, y);
          var hit = false;
          if (sh.kind === 'circle') {
            hit = Math.hypot(w.x - worldPts[0][0], w.y - worldPts[0][1]) <= (sh.radius_m || 0.05);
          } else if (sh.kind === 'line' || sh.kind === 'polyline') {
            var r = sh.thickness_m || 0.05;
            for (var k = 0; k < ptsPx.length - 1 && !hit; k += 1) {
              hit = distToSegment(w.x, w.y, worldPts[k][0], worldPts[k][1],
                                  worldPts[k + 1][0], worldPts[k + 1][1]) <= r;
            }
          } else if (sh.filled) {
            hit = pointInPolygon(w.x, w.y, worldPts);
          } else {
            var r2 = sh.thickness_m || 0.05;
            for (var m = 0; m < worldPts.length && !hit; m += 1) {
              var a = worldPts[m], b = worldPts[(m + 1) % worldPts.length];
              hit = distToSegment(w.x, w.y, a[0], a[1], b[0], b[1]) <= r2;
            }
          }
          if (hit) { seed[idx] = 1; seedCost[idx] = cost; maxCost[idx] = Math.max(maxCost[idx], cost); }
        }
      }
    });
    return { seed: seed, seedCost: seedCost, maxCost: maxCost };
  }

  function staticSeed(width, height, gray) {
    var seed = new Uint8Array(width * height), seedCost = new Uint8Array(width * height);
    for (var i = 0; i < seed.length; i += 1) {
      if (grayClass(gray[i]) === 'occupied') { seed[i] = 1; seedCost[i] = 254; }
    }
    return { seed: seed, seedCost: seedCost };
  }

  // ADR-114: seed mở rộng — map gốc nằm tại offset (pad,pad), padding ngoài
  // không bao giờ được seed (không tự biến biên ảnh thành vật cản).
  function staticSeedPadded(width, height, gray, pad, wp, hp) {
    var seed = new Uint8Array(wp * hp), seedCost = new Uint8Array(wp * hp);
    for (var y = 0; y < height; y += 1) {
      var row = (y + pad) * wp + pad;
      var src = y * width;
      for (var x = 0; x < width; x += 1) {
        if (grayClass(gray[src + x]) === 'occupied') {
          seed[row + x] = 1;
          seedCost[row + x] = 254;
        }
      }
    }
    return { seed: seed, seedCost: seedCost };
  }

  // Số ô padding mỗi phía; 0 khi mode không phải static/combined hoặc bị tắt.
  // Có trần theo số ô và theo tổng pixel để không allocation canvas quá lớn.
  function previewPadCells(mode) {
    if (!PN.previewPaddingEnabled || !state.map || !state.meta) return 0;
    var m = mode || PN.previewMode;
    if (m !== 'static' && m !== 'combined') return 0;
    var res = parseFloat(state.meta.resolution) || 0.05;
    var profiles;
    try {
      profiles = readCostProfiles();
    } catch (err) {
      return 0;
    }
    if (typeof PAL.previewPaddingCells !== 'function') return 0;
    var pad = PAL.previewPaddingCells({
      resolution: res,
      inflationRadiusM: profiles.static.inflation_radius_m,
      extraCells: PREVIEW_EXTRA_CELLS,
      maxCells: PREVIEW_MAX_PAD_CELLS,
    });
    var w = state.map.width, h = state.map.height;
    while (pad > 0 && (w + 2 * pad) * (h + 2 * pad) > PREVIEW_MAX_PIXELS) pad -= 1;
    return pad;
  }

  function previewPadMapPx() {
    return PN.costmapVisible ? previewPadCells() : 0;
  }
  PN.previewPadMapPx = previewPadMapPx;

  function grayClass(value) {
    var meta = state.meta || {};
    var negate = !!Number(meta.negate || 0);
    if (!negate && value === 205) return 'unknown';
    var occ = negate ? value / 255 : (255 - value) / 255;
    var occupied = parseFloat(meta.occupied_thresh);
    var free = parseFloat(meta.free_thresh);
    if (!isFinite(occupied)) occupied = 0.65;
    if (!isFinite(free)) free = 0.25;
    if (occ > occupied) return 'occupied';
    if (occ < free) return 'free';
    return 'unknown';
  }

  function buildDiffCanvas() {
    if (!PN.pendingMap || !state.map || !PN.diffVisible) return null;
    var width = state.map.width, height = state.map.height;
    var canvas = document.createElement('canvas');
    canvas.width = width; canvas.height = height;
    var c = canvas.getContext('2d');
    var img = c.createImageData(width, height);
    var rgba = img.data;
    var before = state.map.data, after = PN.pendingMap;
    for (var i = 0; i < before.length; i += 1) {
      if (before[i] === after[i]) continue;
      var b = grayClass(before[i]), a = grayClass(after[i]);
      var color = [250, 204, 21];
      if (b === 'occupied' && a !== 'occupied') color = [239, 68, 68];
      else if (b !== 'occupied' && a === 'occupied') color = [34, 197, 94];
      else if (b === 'unknown' && a === 'free') color = [245, 158, 11];
      else if (b === 'free' && a === 'unknown') color = [56, 189, 248];
      else if (b === 'unknown' && a === 'occupied') color = [168, 85, 247];
      rgba[i * 4] = color[0];
      rgba[i * 4 + 1] = color[1];
      rgba[i * 4 + 2] = color[2];
      rgba[i * 4 + 3] = 210;
    }
    c.putImageData(img, 0, 0);
    return canvas;
  }

  // ADR-096: raster chỉ vẽ STATIC inflation; virtual đi qua drawVirtualBands()
  // (vector, band theo mét) để giữ nguyên semantics 254 và tránh tô đặc.
  // ADR-114: grid static/combined được padding display-only để band ngoài biên
  // không bị cắt. Padding trong suốt khi không có inflation; map gốc không đổi.
  function buildPreviewImage(mode, forcePad) {
    if (!state.map) return null;
    var width = state.map.width, height = state.map.height;
    var pad = (forcePad === undefined) ? previewPadCells(mode) : Math.max(0, forcePad | 0);
    try {
      var gray = PN.pendingMap || state.map.data;
      var profiles = readCostProfiles();
      var res = parseFloat(state.meta.resolution) || 0.05;
      var wp = width + 2 * pad, hp = height + 2 * pad;
      var canvas = document.createElement('canvas');
      canvas.width = wp; canvas.height = hp;
      canvas._pnPad = { left: pad, top: pad };
      var c = canvas.getContext('2d');
      var img = c.createImageData(wp, hp);
      var rgba = img.data;
      var base = null;
      var sCost = null;
      var alphaMode = (mode === 'combined') ? 'combined' : 'static';
      var unknownRgb = STATIC_PALETTE.unknown;   // [176,176,168]
      var lethalRgb = PAL.hexToRgb(PAL.STATIC.lethal);
      var freeRgb = STATIC_PALETTE.free;
      var virtualUnknownAlpha = PAL.previewAlpha('virtual', 'unknown');

      if (mode === 'static' || mode === 'combined') {
        base = staticSeedPadded(width, height, gray, pad, wp, hp);
        var sDist = distanceField(base.seed, wp, hp, profiles.static.inflation_radius_m / res + 2);
        var inscribedM = Math.max(res, INSCRIBED_RADIUS_M);
        sCost = inflateCosts(base.seedCost, sDist, wp, hp,
                             profiles.static.inflation_radius_m, profiles.static.cost_scaling_factor,
                             res, inscribedM);
        // ADR-137: màu dải inflation theo khoảng cách ⇒ palette cần đúng tham số Nav2 đang xem trước.
        PAL.setInflationParams({ radiusM: profiles.static.inflation_radius_m,
                                 scaling: profiles.static.cost_scaling_factor, inscribedM: inscribedM });
      }

      for (var y = 0; y < hp; y += 1) {
        for (var x = 0; x < wp; x += 1) {
          var i = y * wp + x;
          var gx = x - pad, gy = y - pad;
          var inside = (gx >= 0 && gx < width && gy >= 0 && gy < height);
          var pixel;
          if (!inside) {
            // ADR-114: ngoài map chỉ vẽ band inflation; không biến thành free/unknown.
            var oc = sCost ? (sCost[i] || 0) : 0;
            if (oc) {
              var okind = PAL.costKind(oc);
              var orgb = staticColor(oc);
              pixel = [orgb[0], orgb[1], orgb[2], PAL.previewAlpha(alphaMode, okind)];
            } else {
              pixel = [0, 0, 0, 0];
            }
          } else {
            var gi = gy * width + gx;
            var cls = grayClass(gray[gi]);
            if (mode === 'virtual') {
              // Chỉ giữ unknown để không lẫn với free; free alpha 0 cho map gốc hiện.
              pixel = (cls === 'unknown') ? [unknownRgb[0], unknownRgb[1], unknownRgb[2], virtualUnknownAlpha]
                                          : [0, 0, 0, 0];
            } else if (mode === 'edited') {
              var eColor = cls === 'unknown' ? unknownRgb
                         : (cls === 'occupied' ? lethalRgb : freeRgb);
              pixel = [eColor[0], eColor[1], eColor[2], 1];
            } else {
              // ADR-138: ô CHƯA BIẾT nằm trong bán kính inflation (phía ngoài tường bao) vẫn hiện dải màu — chỉ hiển thị,
              // byte cost Nav2 không đổi (inflate_unknown=false). Xa hơn bán kính vẫn xám.
              var uc = (cls === 'unknown') ? (sCost[i] || 0) : 0;
              var unknownBand = uc >= 1 && uc <= 253;
              var cost = (cls === 'unknown') ? (unknownBand ? uc : 255) : (sCost[i] || 0);
              var kind = (cls === 'unknown' && !unknownBand) ? 'unknown' : PAL.costKind(cost);
              var rgb = (kind === 'unknown') ? unknownRgb : staticColor(cost);
              pixel = [rgb[0], rgb[1], rgb[2], PAL.previewAlpha(alphaMode, kind)];
            }
          }
          rgba[i * 4] = pixel[0]; rgba[i * 4 + 1] = pixel[1];
          rgba[i * 4 + 2] = pixel[2]; rgba[i * 4 + 3] = Math.round(pixel[3] * 255);
        }
      }
      c.putImageData(img, 0, 0);
      return canvas;
    } catch (err) {
      // ADR-114: lỗi padding không được làm hỏng preview/editor; quay về W×H cũ.
      if (pad !== 0) {
        console.warn('[preview] padding lỗi, fallback W×H:', err);
        return buildPreviewImage(mode, 0);
      }
      console.warn('[preview] không dựng được preview:', err);
      return null;
    }
  }

  // ------------------------------------------------- ADR-096 virtual bands
  // Vẽ 3 dải quanh biên virtual shape, trong CÙNG transform map-px của
  // renderPreview(). Bề rộng theo mét → map-px (bandPlan), nên đúng vật lý ở
  // mọi zoom. Không đụng dữ liệu: shape.filled/cost vẫn như collectVirtualShapes.
  function virtualGeometry(sh) {
    var pts = sh.points_px || [];
    if (sh.kind === 'circle') {
      var res = resOf();
      return { circle: { x: pts[0][0], y: pts[0][1],
                         r: Math.max(1e-6, (sh.radius_m || 0.05) / res) },
               closed: true, pts: [] };
    }
    var closed = (sh.kind === 'polygon' || sh.kind === 'rectangle');
    return { closed: closed, pts: pts };
  }

  function traceVirtualPath(geo) {
    pctx.beginPath();
    if (geo.circle) {
      pctx.arc(geo.circle.x, geo.circle.y, geo.circle.r, 0, Math.PI * 2);
      pctx.closePath();
      return;
    }
    var pts = geo.pts;
    if (!pts || !pts.length) return;
    pctx.moveTo(pts[0][0], pts[0][1]);
    for (var i = 1; i < pts.length; i += 1) pctx.lineTo(pts[i][0], pts[i][1]);
    if (geo.closed && pts.length > 2) pctx.closePath();
  }

  function isVirtualSelected(sh) {
    if (!state.selection || !sh) return false;
    var id = sh.id;
    if (typeof id === 'number' && state.selection.has(id)) return true;
    var ids = String(sh.uuid || '');
    var hit = false;
    state.selection.forEach(function (sid) {
      var s = state.shapes.get(sid);
      if (s && ids && String(s.uuid || '') === ids) hit = true;
    });
    return hit;
  }

  function drawVirtualShapes() {
    var shapes = collectVirtualShapes();
    if (!shapes.length) return 0;
    var res = resOf(), zoom = state.zoom || 1;
    shapes.forEach(function (sh) {
      var geo = virtualGeometry(sh);
      var fillable = (sh.kind === 'polygon' || sh.kind === 'rectangle');
      var wantBands = PN.costmapVisible && PN.previewMode !== 'original' &&
                      (PN.previewMode === 'virtual' || PN.previewMode === 'combined');

      // Nội vùng no-entry: CHỈ một lớp màu 36 % để map nền còn đọc được.
      if (wantBands && sh.filled === true && fillable) {
        traceVirtualPath(geo);
        pctx.fillStyle = PAL.VIRTUAL_FILL_RGBA || 'rgba(224,80,232,0.36)';
        pctx.fill();
      }

      if (wantBands) {
        var plan = PAL.bandPlan({ resolution: res, zoom: zoom,
                                  thicknessM: sh.thickness_m });
        plan.forEach(function (band) {
          traceVirtualPath(geo);
          pctx.lineWidth = band.widthMapPx;
          pctx.strokeStyle = band.color;
          pctx.lineJoin = 'round';
          pctx.lineCap = 'round';
          pctx.stroke();
        });
      } else {
        // Costmap ẩn: vẫn để đường viền mảnh để chọn/kéo shape.
        traceVirtualPath(geo);
        pctx.lineWidth = Math.max(1 / zoom, (sh.thickness_m || 0.05) / res);
        pctx.strokeStyle = PAL.VIRTUAL.center;
        pctx.globalAlpha = 0.75;
        pctx.lineJoin = 'round';
        pctx.lineCap = 'round';
        pctx.stroke();
        pctx.globalAlpha = 1;
      }

    });
    return shapes.length;
  }

  // ADR-096 — overlay chỉ vẽ ring/handle cho virtual; KHÔNG tô đặc shape.
  // Body (band 3 màu) do #canvas-pre-nav vẽ; khi costmap ẩn thì vẽ viền mảnh.
  function overlayForVirtual(s, isSel, isHover) {
    if (!s) return;
    var showBands = PN.costmapVisible && PN.previewMode !== 'original';
    if (!showBands) {
      var pts = shapePointsPx(s);
      if (pts && pts.length) {
        ctxOver.beginPath();
        var first = mapPxToCanvas(pts[0].x, pts[0].y);
        ctxOver.moveTo(first.x, first.y);
        for (var i = 1; i < pts.length; i += 1) {
          var q = mapPxToCanvas(pts[i].x, pts[i].y);
          ctxOver.lineTo(q.x, q.y);
        }
        if (s.kind === 'polygon' || s.kind === 'rect' || s.kind === 'rrect') ctxOver.closePath();
        ctxOver.lineWidth = Math.max(1, (s.thickness_m || 0.05) / resOf() * state.zoom);
        ctxOver.strokeStyle = PAL.VIRTUAL.center;
        ctxOver.lineJoin = 'round';
        ctxOver.lineCap = 'round';
        ctxOver.stroke();
      }
    }
    if (isSel || isHover) {
      ctxOver.save();
      ctxOver.lineWidth = 1.5;
      ctxOver.strokeStyle = isSel ? 'rgba(201, 100, 66, 0.95)' : 'rgba(120, 240, 240, 0.65)';
      ctxOver.setLineDash(isSel ? [] : [4, 3]);
      shapePath(s);
      ctxOver.stroke();
      ctxOver.restore();
      ctxOver.setLineDash([]);
    }
    if (isSel) {
      var handles = shapeHandles(s);
      for (var name in handles) {
        var h = handles[name];
        var cc = mapPxToCanvas(h.x, h.y);
        drawHandle(cc.x, cc.y, '#C96442');
        if (name === 'rot') {
          var cen = mapPxToCanvas(s.cx, s.cy);
          ctxOver.strokeStyle = 'rgba(201,100,66,0.5)';
          ctxOver.setLineDash([3, 3]);
          ctxOver.lineWidth = 1;
          ctxOver.beginPath(); ctxOver.moveTo(cen.x, cen.y); ctxOver.lineTo(cc.x, cc.y); ctxOver.stroke();
          ctxOver.setLineDash([]);
        }
      }
    }
  }

  function renderPreview() {
    if (!preview || !pctx || !state.map) return;
    PN.roiArmed = checked('pn-roi-armed');
    syncModeChip();
    syncZonePanel();
    var showCostmap = PN.costmapVisible && PN.previewMode !== 'original';
    var showDiff = !!(PN.pendingMap && PN.diffVisible);
    if (!showCostmap && !PN.roi && !showDiff) {
      preview.className = '';
      return;
    }
    PN.cache.key = PN.previewMode === 'dynamic'
      ? 'dyn:' + JSON.stringify(readCostProfiles())
      : [PN.previewMode, PAL.VERSION, state.map.width, state.map.height, PN.mapVersion,
         resOf(), previewPadCells(PN.previewMode),
         PN.roi && JSON.stringify(PN.roi), JSON.stringify(readCostProfiles()),
         PN.pendingMap ? 'pending' : 'live',
         JSON.stringify(collectVirtualShapes())].join('|');
    if (!showCostmap) {
      PN.cache.image = null;
    } else if (PN.cache.key !== PN.cache.lastKey) {
      PN.cache.image = PN.previewMode === 'dynamic' ? null : buildPreviewImage(PN.previewMode);
      PN.cache.lastKey = PN.cache.key;
    }
    if (showDiff) {
      var diffKey = [PN.pendingRevision, PN.mapVersion, state.map.width, state.map.height,
                     PN.diffVisible ? 1 : 0].join('|');
      if (PN.cache.diffKey !== diffKey || !PN.cache.diffCanvas) {
        PN.cache.diffCanvas = buildDiffCanvas();
        PN.cache.diffKey = diffKey;
      }
    } else {
      PN.cache.diffCanvas = null;
      PN.cache.diffKey = '';
    }
    preview.className = 'pn-visible';
    var rect = area.getBoundingClientRect();
    var dpr = window.devicePixelRatio || 1;
    if (preview.width !== Math.round(rect.width * dpr) || preview.height !== Math.round(rect.height * dpr)) {
      preview.width = Math.round(rect.width * dpr);
      preview.height = Math.round(rect.height * dpr);
    }
    pctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    pctx.clearRect(0, 0, rect.width, rect.height);
    pctx.imageSmoothingEnabled = false;
    var W = state.map.width, H = state.map.height;
    var dd = dispDims();
    pctx.save();
    pctx.translate(state.pan.x, state.pan.y);
    pctx.scale(state.zoom, state.zoom);
    if (state.mapRot) {
      pctx.translate(dd.w / 2, dd.h / 2);
      pctx.rotate(-mapRotRad());
      pctx.translate(-W / 2, -H / 2);
    }
    if (showCostmap && PN.cache.image) {
      // ADR-114: ảnh có padding display-only; map gốc nằm tại (pad,pad).
      var ppad = PN.cache.image._pnPad || { left: 0, top: 0 };
      pctx.drawImage(PN.cache.image, -ppad.left, -ppad.top,
                     PN.cache.image.width, PN.cache.image.height);
    }
    // ADR-096: band virtual vẽ vector ngay trên raster static, cùng transform.
    if (showCostmap) drawVirtualShapes();
    if (PN.cache.diffCanvas) pctx.drawImage(PN.cache.diffCanvas, 0, 0, W, H);
    if (showCostmap && PN.previewMode === 'dynamic') {
      var prof = readCostProfiles();
      var cw = (parseFloat(val('pn-dyn-obstacle')) || 2.5) * 2 / resOf();
      var ch = cw;
      pctx.fillStyle = 'rgba(255,212,59,0.18)';
      pctx.strokeStyle = 'rgba(255,212,59,0.9)';
      pctx.lineWidth = 1 / state.zoom;
      pctx.fillRect((W - cw) / 2, (H - ch) / 2, cw, ch);
      pctx.strokeRect((W - cw) / 2, (H - ch) / 2, cw, ch);
    }
    if (PN.roi) {
      pctx.strokeStyle = '#ffd43b';
      pctx.lineWidth = 2 / state.zoom;
      pctx.setLineDash([6 / state.zoom, 4 / state.zoom]);
      pctx.strokeRect(PN.roi.x0, PN.roi.y0, PN.roi.x1 - PN.roi.x0, PN.roi.y1 - PN.roi.y0);
      pctx.setLineDash([]);
    }
    pctx.restore();
    if (showCostmap && PN.previewMode === 'dynamic') {
      pctx.save();
      pctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      pctx.fillStyle = '#ffd43b';
      pctx.font = '11px ui-monospace, monospace';
      pctx.fillText('Dynamic: local costmap / MPPI · observation_sources=scan · không ghi vào PGM',
                    12, rect.height - 12);
      pctx.restore();
    }
  }

  function resOf() { return parseFloat(state.meta && state.meta.resolution) || 0.05; }

  function buildInspectorTabs() {
    var panel = document.querySelector('.panel-right');
    if (!panel || document.getElementById('pn-tabbar')) return;
    var shortcutsKbd = document.querySelector('.panel-right .kbd');
    var optionsSection = document.getElementById('opt-snap')
      ? document.getElementById('opt-snap').closest('.panel-section') : null;
    var tabs = [
      ['draw', 'Vẽ', [
        document.getElementById('draw-tool-section'),
        document.getElementById('props-section'),
        optionsSection,
      ]],
      ['zones', 'Vùng ảo', [virtualSection]],
      ['clean', 'Làm sạch', [cleanSection]],
      ['costmap', 'Costmap', [previewSection, costSection]],
      ['save', 'Lưu', [saveSection]],
      ['help', 'Help', [shortcutsKbd ? shortcutsKbd.closest('.panel-section') : null]],
    ];
    var bar = h('div', { class: 'pn-tabbar', id: 'pn-tabbar', role: 'tablist' });
    var content = h('div', { class: 'pn-tab-content', id: 'pn-tab-content' });
    var buttons = {};
    var panels = {};
    tabs.forEach(function (entry) {
      var name = entry[0];
      var button = h('button', {
        class: 'pn-tab', type: 'button', role: 'tab', id: 'pn-tab-' + name,
        'aria-selected': 'false', text: entry[1],
      });
      button.addEventListener('click', function () { activate(name); });
      buttons[name] = button;
      bar.appendChild(button);
      var tabPanel = h('div', { class: 'pn-tab-panel', 'data-pn-panel': name, role: 'tabpanel' });
      entry[2].forEach(function (node) { if (node) tabPanel.appendChild(node); });
      panels[name] = tabPanel;
      content.appendChild(tabPanel);
    });
    panel.insertBefore(bar, panel.firstChild);
    panel.insertBefore(content, bar.nextSibling);

    function activate(name) {
      if (!panels[name]) return;
      Object.keys(panels).forEach(function (key) {
        var active = key === name;
        panels[key].classList.toggle('pn-active', active);
        buttons[key].classList.toggle('pn-active', active);
        buttons[key].setAttribute('aria-selected', active ? 'true' : 'false');
      });
      PN.activeTab = name;
    }
    PN.activateTab = activate;
    activate(state.map ? 'clean' : 'draw');
  }

  // ------------------------------------------------------------------- boot
  vMode.addEventListener('change', function () {
    PN.cache.key = '';
    var independent = val('pn-v-mode') === 'independent';
    if (independent && !(parseFloat(val('pn-v-radius')) > 0)) document.getElementById('pn-v-radius').value = 0.25;
    showHint(independent
      ? 'Independent: plugin chèn SAU inflation, tự decay rồi max — không có InflationLayer thứ hai.'
      : 'Legacy: plugin đứng sau static, trước inflation (hành vi upstream cũ).');
    redraw();
  });

  window.addEventListener('resize', function () { PN.cache.key = ''; });
  PN.overlayForVirtual = overlayForVirtual;
  PN.drawVirtualShapes = drawVirtualShapes;
  PN.api = { basePayload: basePayload, collectVirtualShapes: collectVirtualShapes,
             readCostProfiles: readCostProfiles, renderPreview: renderPreview,
             refreshSavedMaps: refreshSavedMaps, openSavedMapEntry: openSavedMapEntry,
             setCostmapVisible: setCostmapVisible,
             saveAndSendToAmclNav2: saveAndSendToAmclNav2,
             exportProjectJson: exportProjectJson };
  installSaveHooks();
  updateSaveButtonState();
  buildCanvasHud();
  buildInspectorTabs();
  syncCostmapButton();
  updateUndoButton();
  refreshSavedMaps();
  redraw();
}());
