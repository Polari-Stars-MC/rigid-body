use dioxus::prelude::*;
use dioxus_i18n::{prelude::*, t};

use crate::metrics::VERSION;

/// Sidebar navigation, grouped by crate. Each pair is `(section anchor,
/// Fluent key)`; the scroll spy highlights a link by matching its anchor, so
/// the grouping is free to differ from the document order.
const NAV: &[(&str, &[(&str, &str)])] = &[
    (
        "nav-group-overview",
        &[
            ("sec-home", "nav-home"),
            ("sec-quickstart", "nav-quickstart"),
            ("sec-architecture", "nav-architecture"),
        ],
    ),
    (
        "nav-group-core",
        &[
            ("sec-gravity", "nav-gravity"),
            ("sec-integrators", "nav-integrators"),
            ("sec-voxel", "nav-voxel"),
            ("sec-soft-body", "nav-soft-body"),
            ("sec-character-body", "nav-character-body"),
            ("sec-sensor-zone", "nav-sensor-zone"),
            ("sec-vehicle-controller", "nav-vehicle-controller"),
            ("sec-disasters", "nav-disasters"),
            ("sec-volcano", "nav-volcano"),
            ("sec-changelog", "nav-changelog"),
            ("sec-events", "nav-events"),
            ("sec-force-queue", "nav-force-queue"),
            ("sec-arena", "nav-arena"),
            ("sec-batch", "nav-batch"),
            ("sec-api", "nav-api"),
        ],
    ),
    ("nav-group-formula", &[("sec-formula", "nav-formula")]),
    (
        "nav-group-cosmos",
        &[
            ("sec-cosmos", "nav-cosmos"),
            ("sec-cosmos-world", "nav-cosmos-world"),
            ("sec-cosmos-gravity", "nav-cosmos-gravity"),
            ("sec-cosmos-integrator", "nav-cosmos-integrator"),
            ("sec-cosmos-orbit", "nav-cosmos-orbit"),
            ("sec-cosmos-flight", "nav-cosmos-flight"),
            ("sec-cosmos-arena", "nav-cosmos-arena"),
            ("sec-moons", "nav-moons"),
        ],
    ),
    (
        "nav-group-tutorials-rigid",
        &[
            ("sec-recipes", "nav-recipes"),
            ("sec-tutorial-arena", "nav-tutorial-arena"),
            ("sec-tutorial-formula", "nav-tutorial-formula"),
            ("sec-tutorial-pipeline", "nav-tutorial-pipeline"),
            (
                "sec-tutorial-query-character",
                "nav-tutorial-query-character",
            ),
            (
                "sec-tutorial-vehicle-trigger",
                "nav-tutorial-vehicle-trigger",
            ),
            ("sec-tutorial-fracture-voxel", "nav-tutorial-fracture-voxel"),
            ("sec-tutorial-event-replay", "nav-tutorial-event-replay"),
            ("sec-tutorial-joints", "nav-tutorial-joints"),
            ("sec-tutorial-material", "nav-tutorial-material"),
            ("sec-tutorial-scene", "nav-tutorial-scene"),
            ("sec-tutorial-filters", "nav-tutorial-filters"),
            ("sec-tutorial-ragdoll", "nav-tutorial-ragdoll"),
            ("sec-tutorial-ccd", "nav-tutorial-ccd"),
            ("sec-tutorial-force-field", "nav-tutorial-force-field"),
            ("sec-tutorial-servo", "nav-tutorial-servo"),
            ("sec-tutorial-trajectory", "nav-tutorial-trajectory"),
            ("sec-tutorial-tire", "nav-tutorial-tire"),
        ],
    ),
    (
        "nav-group-tutorials-soft",
        &[
            ("sec-tutorial-fluid", "nav-tutorial-fluid"),
            ("sec-tutorial-cloth", "nav-tutorial-cloth"),
            ("sec-tutorial-jelly", "nav-tutorial-jelly"),
            ("sec-tutorial-rope", "nav-tutorial-rope"),
            ("sec-tutorial-granular", "nav-tutorial-granular"),
            ("sec-tutorial-tear", "nav-tutorial-tear"),
            ("sec-tutorial-terrain", "nav-tutorial-terrain"),
            ("sec-tutorial-hair", "nav-tutorial-hair"),
            ("sec-tutorial-rope-knot", "nav-tutorial-rope-knot"),
            ("sec-tutorial-balloon", "nav-tutorial-balloon"),
            ("sec-tutorial-soft-rigid", "nav-tutorial-soft-rigid"),
        ],
    ),
    (
        "nav-group-tutorials-space",
        &[
            ("sec-tutorial-reentry", "nav-tutorial-reentry"),
            ("sec-tutorial-perturbations", "nav-tutorial-perturbations"),
            ("sec-tutorial-satellite", "nav-tutorial-satellite"),
            ("sec-tutorial-solar", "nav-tutorial-solar"),
            ("sec-tutorial-rocket", "nav-tutorial-rocket"),
            ("sec-tutorial-spectrum", "nav-tutorial-spectrum"),
            ("sec-tutorial-maneuver", "nav-tutorial-maneuver"),
            ("sec-tutorial-moon", "nav-tutorial-moon"),
            ("sec-tutorial-spin", "nav-tutorial-spin"),
            ("sec-tutorial-jupiter", "nav-tutorial-jupiter"),
            ("sec-tutorial-star-blackhole", "nav-tutorial-star-blackhole"),
            (
                "sec-tutorial-black-hole-merger",
                "nav-tutorial-black-hole-merger",
            ),
            ("sec-tutorial-neutron-star", "nav-tutorial-neutron-star"),
            ("sec-tutorial-three-body", "nav-tutorial-three-body"),
            ("sec-tutorial-exoplanet", "nav-tutorial-exoplanet"),
            ("sec-tutorial-roche", "nav-tutorial-roche"),
            ("sec-tutorial-lambert", "nav-tutorial-lambert"),
            ("sec-tutorial-rendezvous", "nav-tutorial-rendezvous"),
            ("sec-tutorial-mars", "nav-tutorial-mars"),
        ],
    ),
    (
        "nav-group-tutorials-hazards",
        &[
            ("sec-tutorial-weather", "nav-tutorial-weather"),
            ("sec-tutorial-volcano", "nav-tutorial-volcano"),
            ("sec-tutorial-city", "nav-tutorial-city"),
            ("sec-tutorial-tornado", "nav-tutorial-tornado"),
            ("sec-tutorial-hail", "nav-tutorial-hail"),
            ("sec-tutorial-timeline", "nav-tutorial-timeline"),
        ],
    ),
    (
        "nav-group-tutorials-host",
        &[
            ("sec-tutorial-ffm-host", "nav-tutorial-ffm-host"),
            ("sec-tutorial-sleep", "nav-tutorial-sleep"),
            ("sec-tutorial-command-ring", "nav-tutorial-command-ring"),
        ],
    ),
    (
        "nav-group-tutorials-performance",
        &[
            ("sec-tutorial-performance", "nav-tutorial-performance"),
            ("sec-tutorial-highrise", "nav-tutorial-highrise"),
        ],
    ),
    (
        "nav-group-tutorials-classic",
        &[
            ("sec-tutorial-kinematics", "nav-tutorial-kinematics"),
            ("sec-tutorial-gravitation", "nav-tutorial-gravitation"),
            ("sec-tutorial-oscillation", "nav-tutorial-oscillation"),
            ("sec-tutorial-rotation", "nav-tutorial-rotation"),
            ("sec-tutorial-collision", "nav-tutorial-collision"),
            ("sec-tutorial-hydrodynamics", "nav-tutorial-hydrodynamics"),
            ("sec-tutorial-materials", "nav-tutorial-materials"),
            (
                "sec-tutorial-advanced-rotation",
                "nav-tutorial-advanced-rotation",
            ),
            (
                "sec-tutorial-fluid-laboratory",
                "nav-tutorial-fluid-laboratory",
            ),
            (
                "sec-tutorial-advanced-materials",
                "nav-tutorial-advanced-materials",
            ),
            ("sec-tutorial-vibration-wave", "nav-tutorial-vibration-wave"),
            (
                "sec-tutorial-engineering-mechanics",
                "nav-tutorial-engineering-mechanics",
            ),
            (
                "sec-tutorial-everyday-mechanics",
                "nav-tutorial-everyday-mechanics",
            ),
        ],
    ),
    (
        "nav-group-tutorials-modern",
        &[
            ("sec-tutorial-modern-physics", "nav-tutorial-modern-physics"),
            (
                "sec-tutorial-magnetic-resonance",
                "nav-tutorial-magnetic-resonance",
            ),
            (
                "sec-tutorial-condensed-matter",
                "nav-tutorial-condensed-matter",
            ),
            (
                "sec-tutorial-nuclear-particle",
                "nav-tutorial-nuclear-particle",
            ),
            (
                "sec-tutorial-optics-frontier",
                "nav-tutorial-optics-frontier",
            ),
        ],
    ),
    (
        "nav-group-tutorials-frontier",
        &[
            (
                "sec-tutorial-extreme-conditions",
                "nav-tutorial-extreme-conditions",
            ),
            (
                "sec-tutorial-quantum-information",
                "nav-tutorial-quantum-information",
            ),
            ("sec-tutorial-modern-optics", "nav-tutorial-modern-optics"),
            (
                "sec-tutorial-frontier-facilities",
                "nav-tutorial-frontier-facilities",
            ),
        ],
    ),
    (
        "nav-group-tutorials-applied",
        &[
            (
                "sec-tutorial-general-applied-physics",
                "nav-tutorial-general-applied-physics",
            ),
            (
                "sec-tutorial-quantum-foundations",
                "nav-tutorial-quantum-foundations",
            ),
            (
                "sec-tutorial-large-facilities-experiments",
                "nav-tutorial-large-facilities-experiments",
            ),
        ],
    ),
    (
        "nav-group-tutorials-supplement",
        &[
            (
                "sec-tutorial-single-photon-magneto-optics",
                "nav-tutorial-single-photon-magneto-optics",
            ),
            (
                "sec-tutorial-noise-lockin-quantum-control",
                "nav-tutorial-noise-lockin-quantum-control",
            ),
            (
                "sec-tutorial-condensed-ultrasound-laser",
                "nav-tutorial-condensed-ultrasound-laser",
            ),
            ("sec-tutorial-forum-tabletop", "nav-tutorial-forum-tabletop"),
            (
                "sec-tutorial-forum-measurement",
                "nav-tutorial-forum-measurement",
            ),
            (
                "sec-tutorial-cross-forum-practicals",
                "nav-tutorial-cross-forum-practicals",
            ),
            (
                "sec-tutorial-cross-forum-physics",
                "nav-tutorial-cross-forum-physics",
            ),
        ],
    ),
    (
        "nav-group-jni",
        &[
            ("sec-debug-replay", "nav-debug-replay"),
            ("sec-jni", "nav-jni"),
        ],
    ),
    ("nav-group-ffm", &[("sec-ffm", "nav-ffm")]),
];

/// Deep-space theme for the single-page documentation: fixed sidebar, content
/// column, on-this-page rail, and a drawer below 960px.
const CSS: &str = include_str!("site.css");

/// Inline client runtime (no hydration / WASM — pure SSR site). It is rendered
/// once, at the very end of the document, so every section is already in the
/// DOM when it runs. Everything it needs from the server-rendered language is
/// read from `data-*` attributes on `#site`, which keeps the script free of
/// localized string literals.
///
/// It provides:
/// - the language toggle: a `lang` cookie + `localStorage`, then a reload, so
///   the URL never changes (the site is exported to GitHub Pages under a
///   `base_path`, and a query-string deep link would hit Pages routing);
/// - the mobile navigation drawer;
/// - the scroll spy: sidebar highlight, top-bar breadcrumb, on-this-page rail;
/// - code frames: language label, copy button, light syntax colouring;
/// - the search dialog: an index built from the rendered DOM, so it can never
///   drift from the content.
const CLIENT_JS: &str = r##"
(function () {
  'use strict';

  function ready(fn) {
    if (document.readyState === 'loading') {
      document.addEventListener('DOMContentLoaded', fn);
    } else {
      fn();
    }
  }

  ready(function () {
    var root = document.documentElement;
    var site = document.getElementById('site');
    if (!site) { return; }
    var ui = site.dataset;

    // ---- Language ---------------------------------------------------------
    // Migrate any legacy ?lang= deep link into cookie + localStorage, then
    // strip the query so the URL stays clean. The click handler is delegated
    // on `document` (not bound per node) so it survives any DOM rebuild.
    function readCookie() {
      try { return document.cookie; } catch (e) { return ''; }
    }
    function writeCookie(lang) {
      try { document.cookie = 'lang=' + lang + ';path=/;max-age=31536000'; } catch (e) {}
    }
    var legacy = new URLSearchParams(location.search).get('lang');
    if (legacy === 'en' || legacy === 'zh-CN') {
      var params = new URLSearchParams(location.search);
      params.delete('lang');
      var cleanUrl = location.pathname + (params.size ? '?' + params.toString() : '') + location.hash;
      writeCookie(legacy);
      try { localStorage.setItem('lang', legacy); } catch (e) {}
      history.replaceState(null, '', cleanUrl);
    }
    var cookie = readCookie().match(/(?:^|;\s*)lang=(en|zh-CN)\b/);
    root.lang = cookie && cookie[1] === 'en' ? 'en' : 'zh-CN';
    document.addEventListener('click', function (e) {
      var menu = e.target.closest ? e.target.closest('.lang-menu') : null;
      if (!menu) {
        var other = document.querySelector('.lang-menu[open]');
        if (other) { other.open = false; }
      }
      var item = e.target.closest ? e.target.closest('.lang-item') : null;
      if (!item) { return; }
      e.preventDefault();
      var lang = item.getAttribute('data-lang') || 'zh-CN';
      writeCookie(lang);
      try { localStorage.setItem('lang', lang); } catch (err) {}
      location.href = '/?lang=' + encodeURIComponent(lang);
    });

    // ---- Mobile drawer ----------------------------------------------------
    var menuBtn = document.getElementById('menu-btn');
    var scrim = document.getElementById('scrim');
    function setNav(open) {
      root.classList.toggle('nav-open', open);
      if (menuBtn) { menuBtn.setAttribute('aria-expanded', open ? 'true' : 'false'); }
    }
    if (menuBtn) {
      menuBtn.addEventListener('click', function () {
        setNav(!root.classList.contains('nav-open'));
      });
    }
    if (scrim) { scrim.addEventListener('click', function () { setNav(false); }); }
    document.addEventListener('click', function (e) {
      if (e.target.closest && e.target.closest('.nav-link')) { setNav(false); }
    });

    // ---- Outline: every section and its headings --------------------------
    var sections = Array.prototype.slice.call(document.querySelectorAll('.doc-section'));
    if (!sections.length) { return; }
    var navLinks = Array.prototype.slice.call(document.querySelectorAll('.nav-link'));
    var crumbGroup = document.getElementById('crumb-group');
    var crumbTitle = document.getElementById('crumb-title');
    var tocNav = document.getElementById('toc-nav');
    var OFFSET = 132;

    var outline = sections.map(function (sec) {
      var titleEl = sec.querySelector('.page-title, .hero-title');
      var heads = Array.prototype.slice.call(sec.querySelectorAll('h2, h3.step-title'));
      heads.forEach(function (h, i) {
        if (!h.id) { h.id = sec.id + '-h' + i; }
      });
      return { sec: sec, id: sec.id, title: titleEl ? titleEl.textContent.trim() : '', heads: heads };
    });

    var activeSection = null;
    function markNav(id) {
      // `spy` runs on every animation frame; without this guard the 30 sidebar
      // links and both breadcrumb labels were rewritten on every frame even
      // though the active section had not changed.
      if (id === activeSection) { return; }
      activeSection = id;
      var link = null;
      navLinks.forEach(function (a) {
        var on = a.getAttribute('href') === '#' + id;
        a.classList.toggle('is-active', on);
        if (on) { link = a; }
      });
      if (!link) { return; }
      var group = link.closest('.nav-group');
      var label = group ? group.querySelector('summary') : null;
      if (crumbGroup && label) { crumbGroup.textContent = label.textContent.trim(); }
      if (crumbTitle) { crumbTitle.textContent = link.textContent.trim(); }
    }

    var tocSection = null;
    var tocActive = null;
    function renderToc(entry) {
      if (!tocNav) { return; }
      tocNav.textContent = '';
      entry.heads.forEach(function (h) {
        var a = document.createElement('a');
        a.className = h.tagName === 'H3' ? 'toc-link is-sub' : 'toc-link';
        a.setAttribute('href', '#' + h.id);
        a.textContent = h.textContent.trim();
        tocNav.appendChild(a);
      });
      // The rail was rebuilt, so the previously highlighted link is gone.
      tocActive = null;
    }
    function markToc(head) {
      if (!tocNav) { return; }
      var id = head ? head.id : null;
      // Without this guard every scroll frame re-queried the rail and toggled a
      // class on every link, which repainted the whole rail on every frame.
      if (id === tocActive) { return; }
      tocActive = id;
      var links = tocNav.querySelectorAll('.toc-link');
      for (var i = 0; i < links.length; i++) {
        links[i].classList.toggle('is-active', links[i].getAttribute('href') === '#' + id);
      }
    }

    // Section and heading positions are cached in document coordinates.
    //
    // The previous loop called `getBoundingClientRect()` on up to 30 sections
    // plus every heading of the active one, on every animation frame. Each call
    // forces a synchronous layout, so scrolling interleaved a layout pass with
    // every paint. Reading `scrollY` against cached offsets needs no layout at
    // all; the cache is rebuilt whenever the geometry can actually change.
    var measured = false;
    function measure() {
      var y = window.scrollY || window.pageYOffset || 0;
      outline.forEach(function (entry) {
        entry.top = entry.sec.getBoundingClientRect().top + y;
        entry.heads.forEach(function (h) {
          h.top = h.getBoundingClientRect().top + y;
        });
      });
      measured = true;
    }

    function spy() {
      if (!measured) { measure(); }
      var y = window.scrollY || window.pageYOffset || 0;
      var limit = y + OFFSET;
      var entry = outline[0];
      var head = null;
      for (var i = 0; i < outline.length; i++) {
        if (outline[i].top <= limit) { entry = outline[i]; } else { break; }
      }
      for (var j = 0; j < entry.heads.length; j++) {
        if (entry.heads[j].top <= limit + 16) { head = entry.heads[j]; } else { break; }
      }
      if (entry.id !== tocSection) { tocSection = entry.id; renderToc(entry); }
      markNav(entry.id);
      markToc(head);
    }

    var ticking = false;
    function onScroll() {
      if (ticking) { return; }
      ticking = true;
      window.requestAnimationFrame(function () { ticking = false; spy(); });
    }
    // Layout changes that the scroll handler cannot observe: a viewport resize,
    // and late web-font / image loading that reflows the column.
    function onReflow() {
      measure();
      onScroll();
    }
    window.addEventListener('scroll', onScroll, { passive: true });
    window.addEventListener('resize', onReflow);
    window.addEventListener('load', onReflow);
    if (document.fonts && document.fonts.ready) {
      document.fonts.ready.then(onReflow).catch(function () {});
    }
    measure();
    spy();

    var topBtn = document.getElementById('top-btn');
    if (topBtn) {
      topBtn.addEventListener('click', function () { window.scrollTo({ top: 0, behavior: 'smooth' }); });
    }

    // ---- Code frames: label, copy button, colouring -----------------------
    function esc(s) {
      return s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    }

    var KEYWORDS = {
      c: 'if else for while do return struct typedef static const void int long double float char unsigned signed sizeof enum union switch case break continue default extern inline goto volatile register NULL TRUE FALSE bool',
      rust: 'fn let mut pub impl struct enum trait use mod match if else for while loop return const static unsafe where as in crate self Self true false move ref dyn',
      java: 'public private protected class interface static final void int long double float boolean char byte short new return if else for while do try catch finally throws throw import package extends implements this super null true false var record switch case break continue native synchronized instanceof',
      shell: 'if then else elif fi for do done case esac while in export set echo cd'
    };

    function detectLang(t) {
      var score = { c: 0, rust: 0, java: 0, shell: 0 };
      if (/^\s*#include\b/m.test(t) || /\b(?:uint32_t|uint64_t|typedef struct)\b/.test(t)) { score.c += 4; }
      if (/\bstruct\s+\w+\s*\{/.test(t)) { score.c += 2; }
      if (/\bprintf\b|\bNULL\b|->/.test(t)) { score.c += 1; }
      if (/\bfn\s+\w+\s*\(|\blet\s+mut\b|\bimpl\b|#\[[a-z]/.test(t)) { score.rust += 4; }
      if (/\bassert!\(|\bvec!\[/.test(t)) { score.rust += 2; }
      if (/\b(?:public|private|protected)\s+(?:class|static|final|void|int|long|double|interface)\b|\bimport\s+java\b|System\.out/.test(t)) { score.java += 4; }
      if (/\b(?:MethodHandle|FunctionDescriptor|MemorySegment|ValueLayout|SymbolLookup|Linker|DirectByteBuffer|ByteBuffer)\b/.test(t)) { score.java += 3; }
      if (/\b(?:RapierNative|MPSNative)\.\w+/.test(t)) { score.java += 3; }
      if (/^\s*(?:\$ |cargo |git |cd |mkdir |curl )/m.test(t)) { score.shell += 4; }
      var best = 'text';
      var top = 0;
      for (var k in score) {
        if (score[k] > top) { top = score[k]; best = k; }
      }
      return best;
    }

    function tokenizer(lang) {
      var kw = KEYWORDS[lang].split(' ').join('|');
      var str = lang === 'rust'
        ? '"(?:\\\\.|[^"\\\\\\n])*"'
        : '"(?:\\\\.|[^"\\\\\\n])*"|\'(?:\\\\.|[^\'\\\\\\n])*\'';
      var com = lang === 'shell' ? '#[^\\n]*' : '\\/\\/[^\\n]*|\\/\\*[\\s\\S]*?\\/';
      return new RegExp(
        '(' + com + ')' +
        '|(' + str + ')' +
        '|(\\b\\d+(?:\\.\\d+)?(?:[eE][+-]?\\d+)?\\b|\\b0x[0-9a-fA-F]+\\b)' +
        '|([ \\t]*#[a-z_]+)' +
        '|\\b(' + kw + ')\\b' +
        '|\\b([A-Z][A-Za-z0-9_]*)\\b',
        'g');
    }

    function highlight(text, lang) {
      var re = tokenizer(lang);
      var out = '';
      var last = 0;
      var m;
      while ((m = re.exec(text)) !== null) {
        if (m[0].length === 0) { re.lastIndex += 1; continue; }
        out += esc(text.slice(last, m.index));
        var cls = m[1] ? 'tok-com' : m[2] ? 'tok-str' : m[3] ? 'tok-num' : m[4] ? 'tok-pre' : m[5] ? 'tok-kw' : m[6] ? 'tok-ty' : '';
        out += '<span class="' + cls + '">' + esc(m[0]) + '</span>';
        last = m.index + m[0].length;
      }
      return out + esc(text.slice(last));
    }

    function copyText(text, done) {
      function fallback() {
        var ta = document.createElement('textarea');
        ta.value = text;
        ta.setAttribute('readonly', '');
        ta.style.position = 'fixed';
        ta.style.opacity = '0';
        document.body.appendChild(ta);
        ta.select();
        try { document.execCommand('copy'); done(); } catch (e) {}
        document.body.removeChild(ta);
      }
      if (navigator.clipboard && navigator.clipboard.writeText) {
        navigator.clipboard.writeText(text).then(done, fallback);
      } else {
        fallback();
      }
    }

    var LANG_LABEL = { c: 'C', rust: 'Rust', java: 'Java', shell: 'Shell' };
    var CODE_LABEL = { c: 'C', jni: 'Java 21', ffm: 'Java 25', rust: 'Rust' };
    var codeLang = 'c';
    try { codeLang = localStorage.getItem('mps-code-lang') || 'c'; } catch (e) {}
    if (!CODE_LABEL[codeLang]) { codeLang = 'c'; }

    function applyCodeLang() {
      var groups = document.querySelectorAll('.code-lang-group');
      Array.prototype.forEach.call(groups, function (group) {
        group.classList.add('is-ready');
        var frames = group.querySelectorAll('.code-frame[data-lang]');
        var match = null, first = null;
        Array.prototype.forEach.call(frames, function (frame) {
          if (!first) { first = frame; }
          if (frame.getAttribute('data-lang') === codeLang) { match = frame; }
        });
        var active = match || first;
        var note = match ? '' : ' (no ' + (CODE_LABEL[codeLang] || codeLang) + ' for this block)';
        Array.prototype.forEach.call(frames, function (frame) {
          frame.classList.toggle('is-active', frame === active);
          var lab = frame.querySelector('.code-lang');
          if (lab) {
            var base = lab.getAttribute('data-base') || lab.textContent || '';
            lab.textContent = base + (frame === active ? note : '');
          }
        });
      });
    }

    Array.prototype.forEach.call(document.querySelectorAll('pre'), function (pre) {
      var code = pre.querySelector('code') || pre;
      var text = code.textContent || '';
      if (!text.trim()) { return; }
      var declared = pre.getAttribute('data-lang');
      var lang = declared || detectLang(text);
      var hl = (declared === 'jni' || declared === 'ffm') ? 'java' : lang;
      var group = pre.closest ? pre.closest('.code-lang-group') : null;
      var frame = document.createElement('div');
      frame.className = 'code-frame';
      var head = document.createElement('div');
      head.className = 'code-head';
      var label = document.createElement('span');
      label.className = 'code-lang';
      label.textContent = CODE_LABEL[declared] || LANG_LABEL[lang] || ui.codeText || 'Text';
      label.setAttribute('data-base', label.textContent);
      var btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'copy-btn';
      btn.textContent = ui.copy || 'Copy';
      head.appendChild(label);
      head.appendChild(btn);
      frame.appendChild(head);
      pre.parentNode.insertBefore(frame, pre);
      frame.appendChild(pre);
      if (declared) {
        frame.setAttribute('data-lang', declared);
        if (group) { frame.classList.toggle('is-active', declared === codeLang); }
      }
      if (hl !== 'text') { code.innerHTML = highlight(text, hl); }
      btn.addEventListener('click', function () {
        copyText(text, function () {
          btn.textContent = ui.copied || 'Copied';
          btn.classList.add('is-done');
          window.setTimeout(function () {
            btn.textContent = ui.copy || 'Copy';
            btn.classList.remove('is-done');
          }, 1600);
        });
      });
    });

    var codePick = document.getElementById('code-lang');
    if (codePick) {
      codePick.value = codeLang;
      codePick.addEventListener('change', function () {
        codeLang = codePick.value;
        try { localStorage.setItem('mps-code-lang', codeLang); } catch (e) {}
        applyCodeLang();
      });
    }
    applyCodeLang();

    // ---- Search -----------------------------------------------------------
    var modal = document.getElementById('search-modal');
    var input = document.getElementById('search-input');
    var list = document.getElementById('search-results');
    var meta = document.getElementById('search-meta');
    var empty = document.getElementById('search-empty');
    var docs = null;
    var hits = [];
    var active = -1;
    var opener = 'search-open';

    function buildDocs() {
      docs = [];
      outline.forEach(function (entry) {
        var head = null;
        var nodes = entry.sec.querySelectorAll('.page-title, .hero-title, h2, h3, p, li, td, th, pre');
        Array.prototype.forEach.call(nodes, function (el) {
          var text = (el.textContent || '').replace(/\s+/g, ' ').trim();
          if (!text) { return; }
          var tag = el.tagName;
          if (tag === 'LI' && el.querySelector('li')) { return; }
          var kind = 1;
          if (el.classList.contains('page-title') || el.classList.contains('hero-title')) { kind = 3; head = el; }
          else if (tag === 'H2' || tag === 'H3') { kind = 2; head = el; }
          docs.push({ el: el, sec: entry, head: head, text: text, lower: text.toLowerCase(), kind: kind });
        });
      });
    }

    function runSearch(query) {
      var needle = query.trim().toLowerCase();
      if (!needle) { return []; }
      var found = [];
      for (var i = 0; i < docs.length; i++) {
        var d = docs[i];
        var pos = d.lower.indexOf(needle);
        if (pos >= 0) { found.push({ d: d, pos: pos, score: d.kind * 40 - Math.min(pos, 160) * 0.1 }); }
      }
      found.sort(function (a, b) { return b.score - a.score; });
      var out = [];
      for (var j = 0; j < found.length && out.length < 10; j++) {
        var el = found[j].d.el;
        var dup = false;
        for (var k = 0; k < out.length; k++) {
          if (out[k].d.el === el) { dup = true; break; }
        }
        if (!dup) { out.push(found[j]); }
      }
      return out;
    }

    function snippet(h, needle) {
      var t = h.d.text;
      var start = Math.max(0, h.pos - 32);
      var end = Math.min(t.length, h.pos + needle.length + 56);
      return (start > 0 ? '…' : '') + esc(t.slice(start, h.pos)) +
        '<mark>' + esc(t.slice(h.pos, h.pos + needle.length)) + '</mark>' +
        esc(t.slice(h.pos + needle.length, end)) + (end < t.length ? '…' : '');
    }

    function render() {
      var needle = input.value.trim().toLowerCase();
      list.textContent = '';
      hits = needle ? runSearch(input.value) : [];
      active = hits.length ? 0 : -1;
      if (empty) { empty.hidden = !needle || hits.length > 0; }
      if (meta) {
        meta.textContent = !needle
          ? (ui.hint || '')
          : hits.length ? (ui.results || '').replace('%n%', String(hits.length)) : '';
      }
      hits.forEach(function (h, i) {
        var li = document.createElement('li');
        li.className = i === active ? 'search-item is-active' : 'search-item';
        li.setAttribute('role', 'option');
        var a = document.createElement('a');
        a.className = 'search-link';
        a.setAttribute('href', '#' + h.d.sec.id);
        var crumb = document.createElement('span');
        crumb.className = 'search-crumb';
        var trail = h.d.head && h.d.head !== h.d.el ? ' › ' + h.d.head.textContent.trim() : '';
        crumb.textContent = h.d.sec.title + trail;
        var body = document.createElement('span');
        body.className = 'search-text';
        body.innerHTML = snippet(h, needle);
        a.appendChild(crumb);
        a.appendChild(body);
        li.appendChild(a);
        li.addEventListener('click', function (e) { e.preventDefault(); go(i); });
        list.appendChild(li);
      });
    }

    function setActive(i) {
      var items = list.querySelectorAll('.search-item');
      if (!items.length) { return; }
      active = (i + items.length) % items.length;
      for (var k = 0; k < items.length; k++) { items[k].classList.toggle('is-active', k === active); }
      if (items[active].scrollIntoView) { items[active].scrollIntoView({ block: 'nearest' }); }
    }

    function go(i) {
      var h = hits[i];
      if (!h) { return; }
      closeSearch();
      var el = h.d.el;
      el.scrollIntoView({ behavior: 'smooth', block: 'center' });
      el.classList.add('is-hit');
      window.setTimeout(function () { el.classList.remove('is-hit'); }, 2400);
      if (history.replaceState) { history.replaceState(null, '', '#' + h.d.sec.id); }
    }

    function openSearch(from) {
      if (!modal || !input) { return; }
      if (from) { opener = from; }
      if (!docs) { buildDocs(); }
      modal.hidden = false;
      root.classList.add('search-open');
      input.value = '';
      render();
      window.setTimeout(function () { input.focus(); }, 0);
    }

    function closeSearch() {
      if (!modal || modal.hidden) { return; }
      modal.hidden = true;
      root.classList.remove('search-open');
      var back = document.getElementById(opener);
      if (back) { back.focus(); }
    }

    ['search-open', 'search-trigger'].forEach(function (id) {
      var b = document.getElementById(id);
      if (b) { b.addEventListener('click', function () { openSearch(id); }); }
    });
    var backdrop = document.getElementById('search-backdrop');
    if (backdrop) { backdrop.addEventListener('click', closeSearch); }
    if (input) {
      input.addEventListener('input', render);
      input.addEventListener('keydown', function (e) {
        if (e.key === 'ArrowDown') { e.preventDefault(); setActive(active + 1); }
        else if (e.key === 'ArrowUp') { e.preventDefault(); setActive(active - 1); }
        else if (e.key === 'Enter') { e.preventDefault(); go(active); }
      });
    }

    document.addEventListener('keydown', function (e) {
      if (e.key === 'Escape') { setNav(false); closeSearch(); return; }
      var tag = (e.target && e.target.tagName) || '';
      var typing = /^(INPUT|TEXTAREA|SELECT)$/.test(tag) || (e.target && e.target.isContentEditable);
      if ((e.ctrlKey || e.metaKey) && (e.key === 'k' || e.key === 'K')) {
        e.preventDefault();
        openSearch('search-open');
      } else if (e.key === '/' && !typing && !e.ctrlKey && !e.metaKey && !e.altKey) {
        e.preventDefault();
        openSearch('search-open');
      }
    });
  });
})();
"##;

/// The theme, inlined once at the top of the page.
#[component]
pub fn Styles() -> Element {
    rsx! {
        style { {CSS} }
    }
}

/// Fixed left sidebar: brand, search trigger, grouped navigation.
///
/// Every link is a plain `<a href="#sec-...">`: the browser performs the scroll
/// natively, so navigation works even before (or without) the client script.
#[component]
pub fn Sidebar() -> Element {
    rsx! {
        aside { class: "sidebar", id: "sidebar",
            div { class: "sidebar-brand",
                a { class: "sb-home", href: "#sec-home",
                    span { class: "sb-mark", "MPS" }
                    span { class: "sb-text",
                        span { class: "sb-name", "Motion Physics System" }
                        span { class: "sb-ver", "v{VERSION}" }
                    }
                }
            }
            button { class: "search-trigger", id: "search-trigger", r#type: "button",
                span { class: "search-ico", "aria-hidden": "true" }
                span { class: "search-trigger-text", { t!("ui-search") } }
                kbd { class: "kbd", "Ctrl K" }
            }
            nav { class: "sidebar-nav", "aria-label": t!("ui-nav"),
                for (group_key, links) in NAV.iter() {
                    details { class: "nav-group", open: true,
                        summary { class: "nav-group-title", { t!(group_key) } }
                        for (anchor, key) in links.iter() {
                            a { class: "nav-link", href: "#{anchor}", { t!(key) } }
                        }
                    }
                }
            }
            div { class: "sidebar-foot",
                p { class: "sidebar-foot-note", "MPS · v{VERSION}" }
            }
        }
    }
}

/// Sticky top bar: drawer button (narrow screens), breadcrumb of the section
/// currently under the reading line, search, language menu, back to top.
#[component]
pub fn TopBar() -> Element {
    rsx! {
        header { class: "topbar",
            button { class: "menu-btn", id: "menu-btn", r#type: "button",
                "aria-label": t!("ui-menu"), "aria-controls": "sidebar", "aria-expanded": "false",
                span { class: "menu-bars", "aria-hidden": "true" }
            }
            nav { class: "crumbs", "aria-label": t!("ui-breadcrumb"),
                span { class: "crumb-group", id: "crumb-group", { t!("nav-group-overview") } }
                span { class: "crumb-sep", "aria-hidden": "true", "/" }
                span { class: "crumb-title", id: "crumb-title", { t!("nav-home") } }
            }
            div { class: "topbar-actions",
                button { class: "search-btn", id: "search-open", r#type: "button", "aria-label": t!("ui-search"),
                    span { class: "search-ico", "aria-hidden": "true" }
                    span { class: "search-btn-text", { t!("ui-search") } }
                    kbd { class: "kbd", "Ctrl K" }
                }
                label { class: "code-lang-pick", title: t!("ui-code-lang"),
                    span { { t!("ui-code-lang") } }
                    select { id: "code-lang", "aria-label": t!("ui-code-lang"),
                        option { value: "c", "C" }
                        option { value: "jni", "Java 21" }
                        option { value: "ffm", "Java 25" }
                        option { value: "rust", "Rust" }
                    }
                }
                LangMenu {}
                button { class: "top-btn", id: "top-btn", r#type: "button", "aria-label": t!("ui-top"), title: t!("ui-top"),
                    span { "aria-hidden": "true", "↑" }
                }
            }
        }
    }
}

/// Language dropdown.
///
/// Open/close is a native `<details>`/`<summary>` (zero client JS needed for
/// the affordance itself). Each option is a real `<a href="/?lang=...">` so a
/// click always navigates even if client JS is unavailable; the inline client
/// script intercepts the click, writes the choice into `localStorage` + a
/// `lang` cookie, and reloads with the URL staying `/` (no visible jump). The
/// server re-renders in the chosen language from either the cookie or the
/// legacy `?lang=` query.
#[component]
pub fn LangMenu() -> Element {
    let i18n = i18n();
    let zh = i18n.language() == "zh-CN";

    rsx! {
        details { class: "lang-menu",
            summary { class: "lang-fab", title: t!("ui-lang"), { if zh { "中" } else { "EN" } } }
            div { class: "lang-list",
                a { class: if zh { "lang-item is-active" } else { "lang-item" }, href: "/?lang=zh-CN", "data-lang": "zh-CN",
                    span { class: "lang-check", "✓" }
                    span { "中文" }
                }
                a { class: if !zh { "lang-item is-active" } else { "lang-item" }, href: "/?lang=en", "data-lang": "en",
                    span { class: "lang-check", "✓" }
                    span { "English" }
                }
            }
        }
    }
}

/// Right-hand rail listing the headings of the section currently being read.
/// The client script fills `#toc-nav` and keeps the active heading highlighted.
#[component]
pub fn TocRail() -> Element {
    rsx! {
        aside { class: "toc-rail", id: "toc-rail", "aria-label": t!("ui-toc"),
            div { class: "toc-head", { t!("ui-toc") } }
            nav { class: "toc-nav", id: "toc-nav" }
        }
    }
}

/// Search dialog. Hidden until the client script opens it; the result list is
/// built from the rendered sections, so there is no separate index to maintain.
#[component]
pub fn SearchModal() -> Element {
    rsx! {
        div { class: "search-modal", id: "search-modal", hidden: "true", role: "dialog", "aria-modal": "true", "aria-label": t!("ui-search"),
            div { class: "search-backdrop", id: "search-backdrop" }
            div { class: "search-panel",
                div { class: "search-row",
                    span { class: "search-ico", "aria-hidden": "true" }
                    input { class: "search-input", id: "search-input", r#type: "search",
                        placeholder: t!("ui-search-placeholder"), autocomplete: "off", spellcheck: "false",
                        "aria-label": t!("ui-search") }
                    kbd { class: "kbd", "Esc" }
                }
                div { class: "search-meta", id: "search-meta" }
                ul { class: "search-results", id: "search-results", role: "listbox" }
                div { class: "search-empty", id: "search-empty", hidden: "true", { t!("ui-search-empty") } }
            }
        }
    }
}

#[component]
pub fn Footer() -> Element {
    rsx! {
        footer { class: "site-footer",
            p {
                { t!("footer-text", version: VERSION) }
                " — "
                a { href: "https://github.com/Polari-Stars-MC/rigid-body", class: "link", "GitHub" }
            }
        }
    }
}

/// The client runtime, rendered once at the end of the document.
#[component]
pub fn ClientScript() -> Element {
    rsx! {
        script { dangerous_inner_html: CLIENT_JS }
    }
}
