// The web mission planner's JavaScript side: what C cannot reach from
// WebAssembly (the pointer, downloads, the clipboard, fetch).
// Files cross between the two through Emscripten's in-memory file
// system; results come back through the web_* functions in main.c.

addToLibrary({
  js_frame_input__deps: ['$sso_input'],
  js_frame_input: function (out) {
    const S = sso_input();
    const f = out >> 2;
    HEAPF32[f + 0] = window.innerWidth;
    HEAPF32[f + 1] = window.innerHeight;
    HEAPF32[f + 2] = window.devicePixelRatio || 1;
    HEAPF32[f + 3] = S.x;
    HEAPF32[f + 4] = S.y;
    HEAPF32[f + 5] = S.down;
    HEAPF32[f + 6] = S.dx;
    HEAPF32[f + 7] = S.dy;
    HEAPF32[f + 8] = S.ctrl;
    HEAPF32[f + 9] = S.presses;
    HEAPF32[f + 10] = S.releases;
    HEAPF32[f + 11] = S.px;
    HEAPF32[f + 12] = S.py;
    HEAPF32[f + 13] = S.rpresses;
    HEAPF32[f + 14] = S.rx;
    HEAPF32[f + 15] = S.ry;
    HEAPF32[f + 16] = S.shift;
    S.dx = S.dy = 0;
    S.ctrl = 0;
    S.presses = S.releases = S.rpresses = 0;
  },

  // The pointer, wheel, paste and file drops, gathered between frames
  $sso_input__deps: ['$sso_clip_begin'],
  $sso_input: function () {
    if (Module.__sso) return Module.__sso;
    const S = { x: 0, y: 0, px: 0, py: 0, down: 0, dx: 0, dy: 0, ctrl: 0, presses: 0, releases: 0, rpresses: 0, rx: 0, ry: 0, shift: 0, paste: '', keys: [], hot: [], pending: null };
    Module.__sso = S;
    const canvas = Module.canvas;
    const at = (e) => {
      const r = canvas.getBoundingClientRect();
      S.x = e.clientX - r.left;
      S.y = e.clientY - r.top;
      S.shift = e.shiftKey ? 1 : 0;
    };
    window.addEventListener('pointermove', at, { passive: true });
    canvas.addEventListener('pointerdown', (e) => {
      at(e);
      // A control-click is the Mac's right click: the menu, not a press
      if (e.button !== 0 || e.ctrlKey) return;
      S.down = 1;
      S.presses++;
      S.px = S.x;
      S.py = S.y;
      try { canvas.setPointerCapture(e.pointerId); } catch (err) { }
      // Buttons act on the press: one on a copy button starts the write
      // now, inside this event, as Safari insists
      const r = (k) => S.hot[k];
      for (let k = 0; k < S.hot.length; k++)
        if (r(k) && S.x >= r(k).x && S.x < r(k).x + r(k).w && S.y >= r(k).y && S.y < r(k).y + r(k).h) { sso_clip_begin(k); break; }
    });
    window.addEventListener('pointerup', (e) => {
      at(e);
      if (e.button !== 0 || !S.down) return;
      S.down = 0;
      S.releases++;
    });
    window.addEventListener('blur', () => { if (S.down) { S.down = 0; S.releases++; } });
    canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      at(e);
      const k = e.deltaMode === 1 ? 16 : e.deltaMode === 2 ? 400 : 1;
      S.dx += e.deltaX * k;
      S.dy += e.deltaY * k;
      if (e.ctrlKey) S.ctrl = 1;
    }, { passive: false });
    window.addEventListener('paste', (e) => {
      S.paste += (e.clipboardData || window.clipboardData).getData('text');
      e.preventDefault();
    });
    // Control keys, queued so a tap between two frames is never lost
    const named = { Escape: 1, Enter: 2, Tab: 3, Backspace: 4, Delete: 5, ArrowLeft: 6, ArrowRight: 7, Home: 8, End: 9 };
    window.addEventListener('keydown', (e) => {
      let code = named[e.key] || 0;
      if (!code && e.key.length === 1 && !e.ctrlKey && !e.metaKey && !e.altKey) code = 1000 + e.key.charCodeAt(0);
      if (code && S.keys.length < 64) S.keys.push(code + (e.shiftKey ? 100000 : 0));
      S.shift = e.shiftKey ? 1 : 0;
    }, true);
    window.addEventListener('keyup', (e) => { S.shift = e.shiftKey ? 1 : 0; }, true);
    // A right click (two fingers on a trackpad, or control-click): where it was
    canvas.addEventListener('contextmenu', (e) => {
      e.preventDefault();
      at(e);
      S.rpresses++;
      S.rx = S.x;
      S.ry = S.y;
    });
    window.addEventListener('dragover', (e) => e.preventDefault());
    window.addEventListener('drop', (e) => {
      e.preventDefault();
      const file = e.dataTransfer && e.dataTransfer.files[0];
      if (file) sso_open_file(file);
    });
    return S;
  },

  $sso_open_file__deps: ['$FS'],
  $sso_open_file: function (file) {
    file.text().then((t) => {
      const path = '/in/' + file.name.replace(/[^\w.\-]/g, '_');
      FS.writeFile(path, t);
      Module.ccall('web_file_opened', null, ['string', 'string'], [path, file.name]);
    });
  },

  js_download__deps: ['$FS', '$UTF8ToString'],
  js_download: function (pathp, namep, mimep) {
    const data = FS.readFile(UTF8ToString(pathp));
    const blob = new Blob([data], { type: UTF8ToString(mimep) });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = UTF8ToString(namep);
    document.body.appendChild(a);
    a.click();
    setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 2000);
  },

  js_copy_file__deps: ['$FS', '$UTF8ToString', '$sso_clip_fill', '$sso_clip_fail'],
  js_copy_file: function (pathp) {
    const text = FS.readFile(UTF8ToString(pathp), { encoding: 'utf8' });
    if (sso_clip_fill({ 'text/plain': new Blob([text], { type: 'text/plain' }) })) return;
    if (navigator.clipboard) navigator.clipboard.writeText(text).catch(sso_clip_fail);
  },

  // ---- the clipboard
  // Safari writes to the clipboard only from inside the click's own event
  // handler, and C sees the click a frame later. So C says each frame
  // where its copy buttons are (js_set_copy_hot); a press on one starts
  // the write there and then with promised contents, which js_copy_* fill
  // when C makes them (or js_copy_cancel drops). Chrome takes either way.
  // A refusal comes back to web_copy_failed.
  $sso_clip_fail: function (e) {
    Module.ccall('web_copy_failed', null, ['string'], [String((e && e.message) || e)]);
  },

  // Slots: 0 the agenda text, 1 and 2 the sheet table, 3 the picture
  $sso_clip_types: function (slot) {
    return slot === 3 ? ['image/png'] : slot === 0 ? ['text/plain'] : ['text/html', 'text/plain'];
  },

  $sso_clip_begin__deps: ['$sso_input', '$sso_clip_fail', '$sso_clip_types'],
  $sso_clip_begin: function (slot) {
    const S = sso_input();
    if (!navigator.clipboard || !window.ClipboardItem) return;
    const types = sso_clip_types(slot);
    const p = { key: types.join(','), waiters: {}, done: false };
    const items = {};
    for (const t of types) items[t] = new Promise((res, rej) => { p.waiters[t] = { res, rej }; });
    S.pending = p;
    navigator.clipboard.write([new ClipboardItem(items)]).catch((e) => { if (!p.dropped) sso_clip_fail(e); });
    // C makes the contents within a frame or two; if it never does, let go
    setTimeout(() => { if (!p.done) { p.dropped = true; p.done = true; for (const t in p.waiters) p.waiters[t].rej(new Error('nothing to copy')); if (S.pending === p) S.pending = null; } }, 4000);
  },

  // Fill the write a click started; false when none is waiting for these types
  $sso_clip_fill__deps: ['$sso_input'],
  $sso_clip_fill: function (blobs) {
    const S = sso_input();
    const p = S.pending;
    if (!p || p.done || p.key !== Object.keys(blobs).join(',')) return false;
    p.done = true;
    S.pending = null;
    for (const t in blobs) p.waiters[t].res(blobs[t]);
    return true;
  },

  $sso_clip_write__deps: ['$sso_clip_fail', '$sso_clip_fill'],
  $sso_clip_write: function (blobs) {
    if (sso_clip_fill(blobs)) return;
    if (!navigator.clipboard || !window.ClipboardItem) {
      sso_clip_fail('this browser cannot put pictures or formatted text on the clipboard');
      return;
    }
    navigator.clipboard.write([new ClipboardItem(blobs)]).catch(sso_clip_fail);
  },

  js_set_copy_hot__deps: ['$sso_input'],
  js_set_copy_hot: function (slot, x, y, w, h) {
    sso_input().hot[slot] = w > 0 ? { x: x, y: y, w: w, h: h } : null;
  },

  js_copy_cancel__deps: ['$sso_input'],
  js_copy_cancel: function () {
    const S = sso_input();
    const p = S.pending;
    if (!p || p.done) return;
    p.dropped = true;
    p.done = true;
    S.pending = null;
    for (const t in p.waiters) p.waiters[t].rej(new Error('nothing to copy'));
  },

  js_copy_rich__deps: ['$FS', '$UTF8ToString', '$sso_clip_write'],
  js_copy_rich: function (htmlp, textp) {
    const html = FS.readFile(UTF8ToString(htmlp), { encoding: 'utf8' });
    const text = FS.readFile(UTF8ToString(textp), { encoding: 'utf8' });
    sso_clip_write({
      'text/html': new Blob([html], { type: 'text/html' }),
      'text/plain': new Blob([text], { type: 'text/plain' }),
    });
  },

  js_copy_png__deps: ['$FS', '$UTF8ToString', '$sso_clip_write'],
  js_copy_png: function (pathp) {
    const data = FS.readFile(UTF8ToString(pathp));
    sso_clip_write({ 'image/png': new Blob([data], { type: 'image/png' }) });
  },

  js_pick_file__deps: ['$sso_open_file'],
  js_pick_file: function () {
    const input = document.createElement('input');
    input.type = 'file';
    input.accept = '.plan,.txt';
    input.onchange = () => { if (input.files[0]) sso_open_file(input.files[0]); };
    input.click();
  },

  js_fetch_tle__deps: ['$FS', '$UTF8ToString'],
  js_fetch_tle: function (urlp) {
    const url = UTF8ToString(urlp);
    fetch(url, { cache: 'no-cache' })
      .then((r) => { if (!r.ok) throw new Error(r.status + ' ' + r.statusText); return r.text(); })
      .then((t) => {
        FS.writeFile('/in/latest.tle', t);
        Module.ccall('web_tle_loaded', null, ['number', 'string'], [1, '/in/latest.tle']);
      })
      .catch((e) => Module.ccall('web_tle_loaded', null, ['number', 'string'], [0, String(e.message || e)]));
  },


  // A text file into the file system, told to web_text_loaded only when it
  // differs from the last copy fetched; a missing file is quietly skipped
  js_fetch_text__deps: ['$FS', '$UTF8ToString'],
  js_fetch_text: function (urlp, pathp, kind) {
    const url = UTF8ToString(urlp), path = UTF8ToString(pathp);
    const seen = (Module.__fetched = Module.__fetched || {});
    fetch(url, { cache: 'no-cache' })
      .then((r) => (r.ok ? r.text() : null))
      .then((t) => {
        if (t === null || seen[path] === t) return;
        seen[path] = t;
        FS.writeFile(path, t);
        Module.ccall('web_text_loaded', null, ['number', 'string'], [kind, path]);
      })
      .catch(() => {});
  },

  js_set_cursor: function (k) {
    const names = ['default', 'pointer', 'text', 'grab', 'grabbing'];
    const c = names[k] || 'default';
    if (Module.canvas.style.cursor !== c) Module.canvas.style.cursor = c;
  },

  // localStorage throws where the browser blocks it: the view is then
  // simple at every load
  js_load_simple: function () {
    try { return localStorage.getItem('planner.view') === 'advanced' ? 0 : 1; } catch (e) { return 1; }
  },

  js_save_simple: function (simple) {
    try { localStorage.setItem('planner.view', simple ? 'simple' : 'advanced'); } catch (e) { }
  },

  js_take_keys__deps: ['$sso_input'],
  js_take_keys: function (out, max) {
    const S = sso_input();
    const n = Math.min(S.keys.length, max);
    for (let i = 0; i < n; i++) HEAP32[(out >> 2) + i] = S.keys[i];
    S.keys.splice(0, n);
    return n;
  },

  js_take_paste__deps: ['$sso_input', '$stringToUTF8', '$lengthBytesUTF8'],
  js_take_paste: function (out, n) {
    const S = sso_input();
    const s = S.paste;
    S.paste = '';
    if (!s) return 0;
    stringToUTF8(s, out, n);
    return Math.min(lengthBytesUTF8(s), n - 1);
  },
});
