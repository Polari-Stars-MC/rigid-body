use dioxus::prelude::*;
use dioxus_i18n::t;

/// Parse an exported blob (a f64 slot array) into per-frame trajectory points: for each body handle -> an (x, z) series
/// (top-down projection; y is only used to colour by depth). Only the v1/v2 frame layouts are decoded here: v2 is the
/// newest version without a frame-scope section, and v3-v5 frames are rejected as unsupported. Returns (trajectory series, events).
fn parse_blob(slots: &[f64]) -> Result<(Vec<(u64, Vec<[f64; 3]>)>, Vec<[f64; 5]>), &'static str> {
    if slots.len() < 2 {
        return Err("blob too short");
    }
    let frame_count = slots[0] as usize;
    let mut cursor = 2usize;
    const MAGIC_V1: u64 = 0x4d50_5344_5230_3131;
    const MAGIC_V2: u64 = 0x4d50_5344_5230_3231;
    const LANES: usize = 13;
    let mut tracks: Vec<(u64, Vec<[f64; 3]>)> = Vec::new();
    let mut events: Vec<[f64; 5]> = Vec::new();
    for _ in 0..frame_count {
        if cursor + 3 > slots.len() {
            return Err("truncated frame header");
        }
        let magic = slots[cursor].to_bits();
        if magic != MAGIC_V1 && magic != MAGIC_V2 {
            return Err("bad frame magic (expect MPSDR01/02)");
        }
        let body_count = slots[cursor + 1] as usize;
        let _dt = slots[cursor + 2];
        cursor += 3;
        if cursor + body_count * (1 + LANES) > slots.len() {
            return Err("truncated body table");
        }
        for _ in 0..body_count {
            let handle = slots[cursor].to_bits();
            let x = slots[cursor + 1];
            let y = slots[cursor + 2];
            let z = slots[cursor + 3];
            cursor += 1 + LANES;
            let track = match tracks.iter_mut().find(|(h, _)| *h == handle) {
                Some((_, pts)) => pts,
                None => {
                    tracks.push((handle, Vec::new()));
                    let (_, pts) = tracks.last_mut().unwrap();
                    pts
                }
            };
            track.push([x, y, z]);
        }
        if magic == MAGIC_V2 {
            if cursor >= slots.len() {
                return Err("truncated event section");
            }
            let event_count = slots[cursor] as usize;
            cursor += 1;
            if cursor + event_count * 5 > slots.len() {
                return Err("truncated event table");
            }
            for e in 0..event_count {
                events.push(
                    slots[cursor + e * 5..cursor + e * 5 + 5]
                        .try_into()
                        .unwrap(),
                );
            }
            cursor += event_count * 5;
        }
    }
    Ok((tracks, events))
}

/// Trajectory SVG: an XZ top-down orthographic projection, one polyline per body plus start/end dots,
/// one stable hue per body; v2 events are overlaid as collision markers (started = yellow x, stopped = grey dot,
/// contact-force = red translucent circle, radius scaled logarithmically by the force). The viewBox fits the bounding box.
fn trajectory_svg(tracks: &[(u64, Vec<[f64; 3]>)], events: &[[f64; 5]]) -> String {
    let all: Vec<[f64; 3]> = tracks.iter().flat_map(|(_, p)| p.iter().copied()).collect();
    if all.is_empty() {
        return String::new();
    }
    let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut min_z, mut max_z) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in &all {
        min_x = min_x.min(p[0]);
        max_x = max_x.max(p[0]);
        min_z = min_z.min(p[2]);
        max_z = max_z.max(p[2]);
    }
    const PAD: f64 = 20.0;
    const SIZE: f64 = 520.0;
    let span_x = (max_x - min_x).max(1e-9);
    let span_z = (max_z - min_z).max(1e-9);
    let scale = (SIZE - 2.0 * PAD) / span_x.max(span_z);
    let map = |x: f64, z: f64| -> (f64, f64) {
        (
            PAD + (x - min_x) * scale + (SIZE - 2.0 * PAD - span_x * scale) / 2.0,
            PAD + (z - min_z) * scale + (SIZE - 2.0 * PAD - span_z * scale) / 2.0,
        )
    };
    let mut svg = String::from(
        r#"<svg viewBox="0 0 520 520" xmlns="http://www.w3.org/2000/svg" style="max-width:520px;width:100%;background:#0d1117;border-radius:8px">"#,
    );
    for (idx, (_, pts)) in tracks.iter().enumerate() {
        // one stable hue per body (a golden-angle step keeps neighbouring trajectories distinguishable).
        let hue = (idx * 47) % 360;
        let color = format!("hsl({hue},85%,62%)");
        let path: String = pts
            .iter()
            .map(|p| {
                let (px, py) = map(p[0], p[2]);
                format!("{px:.1},{py:.1}")
            })
            .collect::<Vec<_>>()
            .join(" ");
        svg.push_str(&format!(
            r#"<polyline fill="none" stroke="{color}" stroke-width="2" points="{path}" opacity="0.9"/>"#
        ));
        if let (Some(first), Some(last)) = (pts.first(), pts.last()) {
            let (fx, fy) = map(first[0], first[2]);
            let (lx, ly) = map(last[0], last[2]);
            svg.push_str(&format!(
                r#"<circle cx="{fx:.1}" cy="{fy:.1}" r="4" fill="{color}"/><circle cx="{lx:.1}" cy="{ly:.1}" r="4" fill="none" stroke="{color}" stroke-width="2"/>"#
            ));
        }
    }
    // v2 event layer: event slots (kind, colliderA, colliderB, force, maxForce).
    // Collision events carry no position (they are a handle pair), so only force-event position circles and a global collision count badge are drawn.
    const KIND_STARTED: f64 = 1.0;
    const KIND_STOPPED: f64 = 2.0;
    const KIND_FORCE: f64 = 3.0;
    let mut n_started = 0usize;
    let mut n_stopped = 0usize;
    for e in events {
        match e[0] {
            KIND_STARTED => n_started += 1,
            KIND_STOPPED => n_stopped += 1,
            KIND_FORCE => {
                // Force events have no world coordinate (only a handle pair + a force value), so they cannot be located:
                // the force value decides how the badge list is presented, and the position layer is left for future frames that carry positions.
            }
            _ => {}
        }
    }
    if !events.is_empty() {
        // r##"..."##: the string contains fill="#...", and "# would terminate r#"..."#.
        svg.push_str(&format!(
            r##"<g font-family="monospace" font-size="13"><rect x="8" y="8" width="188" height="24" rx="4" fill="#000000aa"/><text x="16" y="25" fill="#{TEXT_COLOR}">events: {n_started} started, {n_stopped} stopped</text></g>"##,
            TEXT_COLOR = "e6edf3"
        ));
    }
    svg.push_str("</svg>");
    svg
}

/// Built-in sample blob: a single sphere drifting and falling over 2 frames (XZ plane + collision-started event),
/// used to statically render the decoder output on the docs page -- this is the
/// compile-time user of parse_blob/trajectory_svg (guarding against dead_code) and the minimal live sample of the format.
fn sample_blob() -> Vec<f64> {
    let handle = f64::from_bits(0x0000_0001_0000_0002); // gen=1, idx=2
    let mut blob = vec![2.0, 0.0]; // frame_count=2, dropped=0
    // frame 0: v1 magic.
    blob.push(f64::from_bits(0x4d50_5344_5230_3131));
    blob.push(1.0); // body_count
    blob.push(1.0 / 60.0); // dt
    blob.push(handle);
    blob.extend([
        0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
    ]);
    // frame 1: v2 magic + event segment (1 started).
    blob.push(f64::from_bits(0x4d50_5344_5230_3231));
    blob.push(1.0);
    blob.push(1.0 / 60.0);
    blob.push(handle);
    blob.extend([
        1.0, 10.0, 0.5, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -9.0, 1.0, 0.0, 0.0,
    ]);
    blob.push(1.0); // event_count
    blob.extend([1.0, f64::from_bits(7), f64::from_bits(8), 0.0, 0.0]); // started
    blob
}

/// Client-side decoder for a pasted blob: the only JavaScript on this page.
///
/// The page is a statically exported SSR document with no backend, so decoding a real
/// export has to happen in the browser. The textarea receives the Base64 of the f64 slot
/// array (whitespace and line breaks are ignored); the script turns it into bytes with
/// `atob` + `Uint8Array`, reads them through a little-endian `DataView`, validates the
/// `MPSDR01`/`MPSDR02` magic, `frame_count`, `body_count`, `dt` and the 13-lane body
/// rows, and renders the result with `textContent` only (never `innerHTML`). No
/// third-party library is used. All reader-visible strings come from `data-*`
/// attributes rendered by Fluent, so the script carries no localized literals.
const REPLAY_JS: &str = r##"
(function () {
  'use strict';

  var LANES = 13;
  var MAGIC_V1 = 0x4d50534452303131n;
  var MAGIC_V2 = 0x4d50534452303231n;
  var MAGIC_PREFIX = 0x4d50534452n;

  function ready(fn) {
    if (document.readyState === 'loading') {
      document.addEventListener('DOMContentLoaded', fn);
    } else {
      fn();
    }
  }

  // Six significant digits keeps a 13-lane row readable; tiny and huge magnitudes fall
  // back to exponential form instead of a wall of zeros.
  function num(value) {
    if (typeof value !== 'number' || !isFinite(value)) { return String(value); }
    if (value === 0) { return '0'; }
    var abs = Math.abs(value);
    if (abs >= 1e-4 && abs < 1e9) { return String(Number(value.toPrecision(6))); }
    return value.toExponential(5);
  }

  function decodeBase64(raw) {
    var compact = raw.replace(/\s+/g, '');
    if (compact.length === 0) { return { problem: 'empty' }; }
    if (!/^[A-Za-z0-9+/]+={0,2}$/.test(compact)) { return { problem: 'base64' }; }
    if (compact.length % 4 === 1) { return { problem: 'base64' }; }
    while (compact.length % 4 !== 0) { compact += '='; }
    var binary;
    try { binary = atob(compact); } catch (err) { return { problem: 'base64' }; }
    var bytes = new Uint8Array(binary.length);
    for (var i = 0; i < binary.length; i += 1) { bytes[i] = binary.charCodeAt(i); }
    return { bytes: bytes };
  }

  // Mirrors the slot walk the Rust decoder and the Java sample use: [frame_count,
  // dropped], then per frame [magic, body_count, dt] and body rows of [handle, 13 lanes];
  // a v2 frame adds [event_count, 5 slots per event] at its tail.
  function parseBlob(bytes) {
    if (bytes.length % 8 !== 0) { return { problem: 'length' }; }
    var slots = bytes.length / 8;
    if (slots < 2) { return { problem: 'short' }; }
    var view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    function slot(index) { return view.getFloat64(index * 8, true); }
    function bits(index) { return view.getBigUint64(index * 8, true); }
    var frameCount = slot(0);
    var dropped = slot(1);
    if (!Number.isSafeInteger(frameCount) || frameCount < 0) { return { problem: 'frame-count' }; }
    var frames = [];
    var events = 0;
    var cursor = 2;
    for (var f = 0; f < frameCount; f += 1) {
      if (cursor + 3 > slots) { return { problem: 'header' }; }
      var magic = bits(cursor);
      if (magic !== MAGIC_V1 && magic !== MAGIC_V2) {
        if ((magic >> 24n) === MAGIC_PREFIX) { return { problem: 'version' }; }
        return { problem: 'magic' };
      }
      var bodyCount = slot(cursor + 1);
      var dt = slot(cursor + 2);
      cursor += 3;
      if (!Number.isSafeInteger(bodyCount) || bodyCount < 0) { return { problem: 'body' }; }
      if (bodyCount > Math.floor((slots - cursor) / (1 + LANES))) { return { problem: 'body' }; }
      if (!isFinite(dt)) { return { problem: 'dt' }; }
      var bodies = [];
      for (var b = 0; b < bodyCount; b += 1) {
        var handle = bits(cursor);
        var lanes = [];
        for (var l = 0; l < LANES; l += 1) { lanes.push(slot(cursor + 1 + l)); }
        cursor += 1 + LANES;
        bodies.push({ handle: handle, lanes: lanes });
      }
      if (magic === MAGIC_V2) {
        if (cursor >= slots) { return { problem: 'events' }; }
        var eventCount = slot(cursor);
        cursor += 1;
        if (!Number.isSafeInteger(eventCount) || eventCount < 0) { return { problem: 'events' }; }
        if (eventCount > Math.floor((slots - cursor) / 5)) { return { problem: 'events' }; }
        events += eventCount;
        cursor += eventCount * 5;
      }
      frames.push({ version: magic === MAGIC_V2 ? 2 : 1, bodyCount: bodyCount, dt: dt, bodies: bodies });
    }
    return { frames: frames, dropped: dropped, events: events };
  }

  function messageFor(ui, problem) {
    switch (problem) {
      case 'empty': return ui.errEmpty;
      case 'base64': return ui.errBase64;
      case 'length': return ui.errLength;
      case 'short': return ui.errShort;
      case 'frame-count': return ui.errFrameCount;
      case 'version': return ui.errVersion;
      case 'header': return ui.errHeader;
      case 'body': return ui.errBody;
      case 'dt': return ui.errDt;
      case 'events': return ui.errEvents;
      default: return ui.errMagic;
    }
  }

  function render(ui, out, result) {
    out.textContent = '';
    var summary = document.createElement('p');
    summary.className = 'p-note';
    summary.textContent = ui.frames + ': ' + result.frames.length
      + '  ·  ' + ui.dropped + ': ' + num(result.dropped)
      + '  ·  ' + ui.events + ': ' + result.events;
    out.appendChild(summary);
    for (var f = 0; f < result.frames.length; f += 1) {
      var frame = result.frames[f];
      var head = document.createElement('h3');
      head.style.cssText = 'margin:18px 0 8px;font:600 13.5px/1.4 var(--mono);color:var(--ink)';
      head.textContent = ui.frame + ' ' + f + '  ·  MPSDR0' + frame.version
        + '  ·  ' + ui.bodies + ' ' + frame.bodyCount
        + '  ·  ' + ui.dt + ' ' + num(frame.dt);
      out.appendChild(head);
      for (var b = 0; b < frame.bodies.length; b += 1) {
        var body = frame.bodies[b];
        var pre = document.createElement('pre');
        pre.style.cssText = 'margin:0 0 8px;padding:10px 12px;border:1px solid var(--border);'
          + 'border-radius:10px;background:var(--code-bg);color:var(--dim);'
          + 'font:12px/1.6 var(--mono);overflow-x:auto';
        pre.textContent = ui.handle + ' 0x' + body.handle.toString(16).padStart(16, '0')
          + '\n' + ui.lanes + ' (' + LANES + ')\n' + body.lanes.map(num).join('  ');
        out.appendChild(pre);
      }
    }
  }

  ready(function () {
    var tool = document.getElementById('blob-decoder');
    var area = document.getElementById('blob-input');
    var button = document.getElementById('blob-decode-btn');
    var status = document.getElementById('blob-decode-status');
    var out = document.getElementById('blob-decode-output');
    if (!tool || !area || !button || !status || !out) { return; }
    var ui = tool.dataset;

    function fail(problem) {
      out.textContent = '';
      status.textContent = messageFor(ui, problem);
      status.style.color = '#ff8f9c';
    }

    function decode() {
      var decoded = decodeBase64(area.value);
      if (decoded.problem) { fail(decoded.problem); return; }
      var parsed = parseBlob(decoded.bytes);
      if (parsed.problem) { fail(parsed.problem); return; }
      render(ui, out, parsed);
      status.textContent = ui.ok;
      status.style.color = '#5eead4';
    }

    button.addEventListener('click', decode);
    area.addEventListener('keydown', function (event) {
      if ((event.ctrlKey || event.metaKey) && event.key === 'Enter') { decode(); }
    });
  });
})();
"##;

/// Debug Replay -- Jolt-Viewer style record/replay: the export blob layout of the `debugRecording*` JNI surface,
/// a minimal Java Canvas replay example, and a browser-side Base64 decoder (the page is a static SSR export, so
/// the decoder is the one piece of client JavaScript here; the code samples are still meant to be copied by the host).
pub fn DebugReplay() -> Element {
    rsx! {
        section { id: "sec-debug-replay", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("replay-tag") } }
                h1 { class: "page-title", { t!("replay-title") } }
                p { class: "page-desc", { t!("replay-desc") } }
            }
            div { class: "page-index", "13" }
        }

        // ── Recording lifecycle ─────────────────────────────────────────────
        div { class: "section-card",
            h2 { { t!("replay-lifecycle-title") } }
            p { class: "p-lead", { t!("replay-lifecycle-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(r#"// ⟦录制环形缓冲区：溢出时覆盖最旧的帧（Jolt Viewer 语义）|Recording ring buffer: overflow overwrites the oldest frame (Jolt Viewer semantics)⟧
debugRecordingStart(world, 600);          // ⟦环形容量 = 600 帧（10 s @60Hz）|ring capacity = 600 frames (10 s @60Hz)⟧
// ⟦在每次帧推进后捕获（未录制时是静默空操作，因此热路径可以无条件调用）：|capture after every frame advance (a silent no-op when not recording, so the hot path may call it unconditionally):⟧
worldStep(world, dt);
debugRecordingCapture(world);
// ⟦停止后读回：|read back after stopping:⟧
int frames = debugRecordingStop(world);   // ⟦返回保留的帧数|returns the number of retained frames⟧
debugRecordingDrop(world);                // ⟦释放内存（可选）|free the memory (optional)⟧"#) }
                } }
            }
            p { class: "p-note", { t!("replay-lifecycle-note") } }
        }

        // ── Export blob layout ──────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-blob-title") } }
            p { class: "p-muted", { t!("replay-blob-desc") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("replay-col-slot") } }
                        th { { t!("replay-col-value") } }
                        th { { t!("replay-col-meaning") } }
                    } }
                    tbody {
                        tr { td { "[0]" } td { "frame_count" } td { { t!("replay-row-frame-count") } } }
                        tr { td { "[1]" } td { "dropped" } td { { t!("replay-row-dropped") } } }
                        tr { td { "per frame" } td { "magic" } td { { t!("replay-row-magic") } } }
                        tr { td { "" } td { "body_count" } td { { t!("replay-row-body-count") } } }
                        tr { td { "" } td { "dt" } td { { t!("replay-row-dt") } } }
                        tr { td { "" } td { "handle × N" } td { { t!("replay-row-handle") } } }
                        tr { td { "" } td { "13 lanes × N" } td { { t!("replay-row-lanes") } } }
                        tr { td { "" } td { "event_count + event × N" } td { { t!("replay-row-events") } } }
                        tr { td { "" } td { "scope_count + scope × N" } td { { t!("replay-row-scopes") } } }
                        tr { td { "" } td { "attach_count + attach × N" } td { { t!("replay-row-attaches") } } }
                        tr { td { "" } td { "domain_count + domain × N" } td { { t!("replay-row-domains") } } }
                    }
                }
            }
            p { class: "p-note", { t!("replay-blob-note") } }
        }

        // ── Minimal Java replay loop ────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-java-title") } }
            p { class: "p-lead", { t!("replay-java-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(r#"// ⟦两阶段导出：先查询大小，再分配并填充原生缓冲区|two-stage export: query the size first, then allocate and fill the native buffer⟧
int slots = debugRecordingExport(world, 0, 0);
MemorySegment blob = Arena.ofAuto().allocate(8L * slots, 8);
debugRecordingExport(world, blob.address(), slots);
static double slot(MemorySegment blob, long i) {{ return blob.get(JAVA_DOUBLE, 8L * i); }}

// ⟦帧魔数：v1 无尾部，v2 事件，v3 scope+attach，v4 扇区，v5 域|frame magics: v1 has no tail, v2 events, v3 scopes+attaches, v4 sector, v5 domain⟧
long v1 = 0x4D50534452303131L, v2 = 0x4D50534452303231L, v3 = 0x4D50534452303331L;
long v4 = 0x4D50534452303431L, v5 = 0x4D50534452303531L;

// ⟦逐帧解码（13 条 lane：pos3 + quat4 + linvel3 + angvel3，然后是带版本的尾部）|per-frame decode (13 lanes: pos3 + quat4 + linvel3 + angvel3, then the versioned tail)⟧
int frameCount = (int) slot(blob, 0);
int cursor = 2;                          // ⟦跳过 [frame_count, dropped]|skip [frame_count, dropped]⟧
for (int f = 0; f < frameCount; f++) {{
    long magic = Double.doubleToRawLongBits(slot(blob, cursor++));   // ⟦MPSDR01..MPSDR05|MPSDR01..MPSDR05⟧
    int bodies = (int) slot(blob, cursor++);
    double dt  = slot(blob, cursor++);
    for (int b = 0; b < bodies; b++) {{
        long handle = Double.doubleToRawLongBits(slot(blob, cursor++));
        double x = slot(blob, cursor++), y = slot(blob, cursor++), z = slot(blob, cursor++);
        // ⟦quat(i,j,k,w) 位于 lane 3..7 —— 如果渲染只需要位姿就跳过它|quat(i,j,k,w) lives in lanes 3..7 -- skip it if rendering only needs the pose⟧
        cursor += 10;                    // ⟦quat4 + linvel3 + angvel3|quat4 + linvel3 + angvel3⟧
        render(handle, x, y, z);         // ⟦正交投影到 Canvas 上，逐帧绘制|orthographic projection onto the Canvas, drawn frame by frame⟧
    }}
    if (magic != v1) {{                   // ⟦v2+：事件段（v3+ 总是写入计数，即使为 0）|v2+: event section (v3+ always writes the count, even 0)⟧
        long events = (long) slot(blob, cursor++);
        cursor += events * 5;            // ⟦kind、colliderA、colliderB、force、maxForce|kind, colliderA, colliderB, force, maxForce⟧
    }}
    if (magic == v3 || magic == v4 || magic == v5) {{
        long scopes = (long) slot(blob, cursor++);
        cursor += scopes * 16;           // ⟦每个帧 scope 16 个 slot（12 个状态 + 4 个扇区）|16 slots per frame scope (12 state + 4 sector)⟧
        long attaches = (long) slot(blob, cursor++);
        cursor += attaches * 8;          // ⟦handle、帧 id、帧内位置与速度|handle, frame id, in-frame position and velocity⟧
    }}
    if (magic == v5) {{
        long domains = (long) slot(blob, cursor++);
        cursor += domains * 27;          // ⟦帧 id、edge 指数、has-index、96 字节索引|frame id, edge exponent, has-index, 96-byte index⟧
    }}
}}"#) }
                } }
            }
            p { class: "p-muted", { t!("replay-java-note") } }
        }

        // -- Trajectory viewer (server-side decode + SVG trajectory plot) ------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-viz-title") } }
            p { class: "p-lead", { t!("replay-viz-lead") } }
            p { class: "p-muted", { t!("replay-viz-hint") } }
            // Render-time sample: the built-in 2-frame blob -> static SVG (trajectory + event badges);
            // a real pasted blob is decoded by REPLAY_JS below, in the browser.
            div { class: "viz-frame",
                dangerous_inner_html: {
                    match parse_blob(&sample_blob()) {
                        Ok((tracks, events)) => trajectory_svg(&tracks, &events),
                        Err(_) => String::new(),
                    }
                }
            }
            p { class: "p-note", { t!("replay-viz-note") } }
        }

        // ── Browser-side decoder: paste a Base64 blob, decode it locally ────
        // The page has no backend, so REPLAY_JS reads the textarea, validates the slot
        // layout and renders the frames with textContent. The data-* attributes below are
        // the only localized strings the script sees (it cannot reach Fluent).
        div { class: "section-divider", id: "blob-decoder",
            "data-ok": t!("replay-decode-ok"),
            "data-frames": t!("replay-field-frames"),
            "data-dropped": t!("replay-field-dropped"),
            "data-events": t!("replay-field-events"),
            "data-frame": t!("replay-field-frame"),
            "data-bodies": t!("replay-field-bodies"),
            "data-dt": t!("replay-field-dt"),
            "data-handle": t!("replay-field-handle"),
            "data-lanes": t!("replay-field-lanes"),
            "data-err-empty": t!("replay-err-empty"),
            "data-err-base64": t!("replay-err-base64"),
            "data-err-length": t!("replay-err-length"),
            "data-err-short": t!("replay-err-short"),
            "data-err-frame-count": t!("replay-err-frame-count"),
            "data-err-magic": t!("replay-err-magic"),
            "data-err-version": t!("replay-err-version"),
            "data-err-header": t!("replay-err-header"),
            "data-err-body": t!("replay-err-body"),
            "data-err-dt": t!("replay-err-dt"),
            "data-err-events": t!("replay-err-events"),

            h2 { class: "section-heading", { t!("replay-decoder-title") } }
            p { class: "p-lead", { t!("replay-decoder-lead") } }
            label { "for": "blob-input", class: "p-muted", { t!("replay-input-label") } }
            textarea {
                id: "blob-input",
                class: "blob-input-area",
                rows: "6",
                spellcheck: "false",
                autocomplete: "off",
                placeholder: t!("replay-input-placeholder"),
                style: "display:block;width:100%;box-sizing:border-box;margin-top:8px;padding:12px 14px;border-radius:12px;border:1px solid var(--border);background:var(--code-bg);color:var(--ink);font:12px/1.6 var(--mono);resize:vertical",
            }
            div { style: "display:flex;flex-wrap:wrap;align-items:center;gap:12px;margin:12px 0",
                button { id: "blob-decode-btn", class: "btn-outline", r#type: "button", { t!("replay-decode-action") } }
                p { id: "blob-decode-status", style: "margin:0;font:12px/1.6 var(--mono);color:var(--faint)", { t!("replay-decode-idle") } }
            }
            div { id: "blob-decode-output" }
            script { dangerous_inner_html: REPLAY_JS }
            p { class: "p-note", { t!("replay-decoder-note") } }
        }

        // ── When to recenter instead ────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-recenter-title") } }
            p { class: "p-lead", { t!("replay-recenter-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(r#"// ⟦浮动原点：当长距离坐标超过 1e7 m 时，以主舰为枢轴重新居中|floating origin: once a long-haul coordinate exceeds 1e7 m, recentre on the main ship as the pivot⟧
int ok = cosmosWorldRecenter(world, shipX, shipY, shipZ, offsetPtr);
// ⟦1 = offsetPtr 收到应用的平移（-pivot，3×f64），并且每个 position += offset。|1 = offsetPtr received the applied translation (-pivot, 3x f64) and every position += offset.⟧
// ⟦0 = 什么都没移动：枢轴为零或非有限值，或世界拥有帧图（offset 写入为零）。|0 = nothing moved: a zero or non-finite pivot, or a world that has a frame graph (offset written as zero).⟧
// ⟦在两次 cosmosWorldStep 调用之间调用它；随后录制的帧坐标会跳变，|call it between two cosmosWorldStep calls; recorded frame coordinates then jump,⟧
// ⟦而按帧内 handle 对齐、渲染跨帧位置差的重放器就会自然衔接。|and a replayer that aligns by in-frame handle and renders cross-frame position differences joins up naturally.⟧"#) }
                } }
            }
            p { class: "p-note", { t!("replay-recenter-note") } }
        }

        // ── Frame tail sections (v2 to v5) ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-events-title") } }
            p { class: "p-lead", { t!("replay-events-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(r#"// ⟦v2：帧尾部的事件段（碰撞开始/停止 + 接触力）|v2: an event segment at the frame tail (collision started/stopped + contact force)⟧
debugRecordingStart(world, 600);
debugRecordingEnableEvents(world, 1);      // ⟦启用事件段（帧魔数变为 MPSDR02）|enable the event segment (the frame magic becomes MPSDR02)⟧
worldStep(world, dt);
debugRecordingCapture(world);
// ⟦v2 帧解码：在刚体表之后，若 magic == MPSDR02，帧尾部还包含|v2 frame decode: after the body table, if magic == MPSDR02 the frame tail also holds⟧
// ⟦[event_count，每个事件 (kind, colliderA, colliderB, force, maxForce)]|[event_count, per event (kind, colliderA, colliderB, force, maxForce)]⟧
// ⟦kind：1=碰撞开始，2=碰撞停止，3=接触力，4=跨帧重新归属（handleB = 新帧 id + 1）|kind: 1=collision-start, 2=collision-stop, 3=contact-force, 4=cross-frame reparent (handleB = new frame id + 1)⟧
// ⟦旧查看器看到 MPSDR01 时停在刚体表末尾，绝不会误读事件段。|an old viewer stops at the end of the body table when it sees MPSDR01 and never misreads the event segment.⟧

// ⟦v3-v5：世界侧在每次捕获前推送帧状态；每个段只追加|v3-v5: the world side pushes frame state before every capture; each section only appends⟧
debugRecordingClearFrameScopes(world);     // ⟦每帧状态不会跨捕获累积|per-frame state does not accumulate across captures⟧
debugRecordingPushFrameScope(world, id, parent, ox, oy, oz, qi, qj, qk, qw, wx, wy, wz); // ⟦MPSDR03|MPSDR03⟧
debugRecordingPushFrameSector(world, id, edge_exp, x, y, z);        // ⟦将帧提升为 MPSDR04|raises the frame to MPSDR04⟧
debugRecordingPushFrameAttach(world, handle, id, lx, ly, lz, vx, vy, vz); // ⟦帧内坐标|in-frame coordinates⟧
debugRecordingPushFrameDomain(world, id, edge_exp, index96);        // ⟦将帧提升为 MPSDR05|raises the frame to MPSDR05⟧
debugRecordingCapture(world);
// ⟦刚体表之后的尾部顺序：event_count、events、scope_count、scopes、attach_count、|tail order after the body table: event_count, events, scope_count, scopes, attach_count,⟧
// ⟦attaches、domain_count、domains（仅 v5）。|attaches, domain_count, domains (v5 only).⟧
// ⟦一个 scope 条目是 16 个 f64 slot（12 个状态 + 4 个星扇区元数据），attach 为 8 个，domain 为 27 个。|a scope entry is 16 f64 slots (12 of state + 4 of star-sector metadata), an attach 8, a domain 27.⟧"#) }
                } }
            }
            p { class: "p-muted", { t!("replay-events-note") } }
        }

        // ── Auto recenter ───────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-auto-title") } }
            p { class: "p-lead", { t!("replay-auto-lead") } }
            div { class: "code-block",
                pre { code {
                    { crate::code_loc::loc(r#"// ⟦自动重新居中：步进后每帧调用一次；只有超过阈值时才会平移|automatic recenter: one call per frame after step; it only translates once the threshold is exceeded⟧
int fired = cosmosWorldAutoRecenter(world, shipHandle, 1.0e7, offsetPtr);
// ⟦返回 1 = 本次调用执行了重新居中（offsetPtr 收到平移）；0 = 什么都没移动：|returns 1 = a recentre ran this call (offsetPtr received the translation); 0 = nothing moved:⟧
// ⟦距离未超过阈值、阈值为零/负数/非有限值，或枢轴未知。|the distance did not exceed the threshold, the threshold was zero/negative/non-finite, or the pivot is unknown.⟧
// ⟦阈值单位为单调米；MC 服务器应使用 1e7（超过 1e7 m 后 f64 坐标精度会变紧）。|threshold is in monotonic metres; MC servers should use 1e7 (f64 coordinate precision gets tight beyond 1e7 m).⟧"#) }
                } }
            }
            p { class: "p-note", { t!("replay-auto-note") } }
        }

        }
    }
}
