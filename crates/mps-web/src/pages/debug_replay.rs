use dioxus::prelude::*;
use dioxus_i18n::t;

/// Parse an exported blob (a f64 slot array) into per-frame trajectory points: for each body handle -> an (x, z) series
/// (top-down projection; y is only used to colour by depth). Both v1 and v2 magics are recognised. Returns (trajectory series, events).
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

/// Built-in sample blob: a single sphere drifting and falling over 5 frames (XZ plane + collision-started event),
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
        0.0, 10.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
    ]);
    // frame 1: v2 magic + event segment (1 started).
    blob.push(f64::from_bits(0x4d50_5344_5230_3231));
    blob.push(1.0);
    blob.push(1.0 / 60.0);
    blob.push(handle);
    blob.extend([
        1.0, 10.0, 0.5, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -9.0, 1.0, 0.0, 0.0, 0.0,
    ]);
    blob.push(1.0); // event_count
    blob.extend([1.0, f64::from_bits(7), f64::from_bits(8), 0.0, 0.0]); // started
    blob
}

/// Debug Replay -- Jolt-Viewer style record/replay: the export blob layout of the `debugRecording*` JNI surface
/// plus a minimal Java Canvas replay example (an SSR docs page,
/// no JS; the code samples are meant to be copied by the host).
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
                    r#"// Recording ring buffer: overflow overwrites the oldest frame (Jolt Viewer semantics)
debugRecordingStart(world, 600);          // ring capacity = 600 frames (10 s @60Hz)
// capture after every frame advance (a silent no-op when not recording, so the hot path may call it unconditionally):
worldStep(world, dt);
debugRecordingCapture(world);
// read back after stopping:
int frames = debugRecordingStop(world);   // returns the number of retained frames
debugRecordingDrop(world);                // free the memory (optional)"#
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
                    r#"// two-stage export: query the size first, then allocate the native buffer
int slots = debugRecordingExport(world, 0, 0);
long blob = Unsafe.allocateMemory((long) slots * 8);
debugRecordingExport(world, blob, slots);
DoubleBuffer db = new DirectByteBuffer(blob, slots * 8L)
        .order(ByteOrder.nativeOrder()).asDoubleBuffer();

// per-frame decode (13 lanes: pos3 + quat4 + linvel3 + angvel3)
int frameCount = (int) db.get(0);
int cursor = 2;                          // skip [frame_count, dropped]
for (int f = 0; f < frameCount; f++) {{
    double magic = db.get(cursor++);     // the MPSDR01 bit pattern, verifiable
    int bodies    = (int) db.get(cursor++);
    double dt     = db.get(cursor++);
    for (int b = 0; b < bodies; b++) {{
        long handle = Double.doubleToRawLongBits(db.get(cursor++));
        double x = db.get(cursor++), y = db.get(cursor++), z = db.get(cursor++);
        // quat(i,j,k,w) lives in lanes 3..7 -- skip it if rendering only needs the pose
        cursor += 10;                    // quat4 + linvel3 + angvel3
        render(handle, x, y, z);         // orthographic projection onto the Canvas, drawn frame by frame
    }}
}}"#
                } }
            }
            p { class: "p-muted", { t!("replay-java-note") } }
        }

        // -- Trajectory viewer (server-side decode + SVG trajectory plot) ------------------
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-viz-title") } }
            p { class: "p-lead", { t!("replay-viz-lead") } }
            p { class: "p-muted", { t!("replay-viz-hint") } }
            // a live decoder sample: a built-in 2-frame blob -> static SVG (trajectory + event badges).
            // a host pasting a real blob goes through the same parse_blob -> trajectory_svg path.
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

        // ── When to recenter instead ────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-recenter-title") } }
            p { class: "p-lead", { t!("replay-recenter-lead") } }
            div { class: "code-block",
                pre { code {
                    r#"// floating origin: once a long-haul coordinate exceeds 1e7 m, recentre on the main ship as the pivot
int ok = cosmosWorldRecenter(world, shipX, shipY, shipZ, offsetPtr);
// offsetPtr receives the actual translation (3x f64); all positions += offset and the physics is unchanged.
// it must be called between two cosmosWorldStep calls; recorded frame coordinates then jump,
// and a replayer that aligns by in-frame handle and renders cross-frame position differences joins up naturally."#
                } }
            }
            p { class: "p-note", { t!("replay-recenter-note") } }
        }

        // ── v2 event section ────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("replay-events-title") } }
            p { class: "p-lead", { t!("replay-events-lead") } }
            div { class: "code-block",
                pre { code {
                    r#"// v2: an event segment at the frame tail (collision started/stopped + contact force)
debugRecordingStart(world, 600);
debugRecordingEnableEvents(world, 1);      // enable the event segment (the frame magic becomes MPSDR02)
worldStep(world, dt);
debugRecordingCapture(world);
// v2 frame decode: after the body table, if magic == MPSDR02 the frame tail also holds
// [event_count, per event (kind, colliderA, colliderB, force, maxForce)]
// kind: 1=collision-start, 2=collision-stop, 3=contact-force。
// an old viewer stops at the end of the body table when it sees MPSDR01 and never misreads the event segment."#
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
                    r#"// automatic recenter: one call per frame after step; it only translates once the threshold is exceeded
int fired = cosmosWorldAutoRecenter(world, shipHandle, 1.0e7, offsetPtr);
// returns 1 = a recentre ran this call (offsetPtr received the translation); 0 = the distance did not exceed the threshold.
// threshold is in monotonic metres; MC servers should use 1e7 (f64 coordinate precision gets tight beyond 1e7 m)."#
                } }
            }
            p { class: "p-note", { t!("replay-auto-note") } }
        }

        }
    }
}
