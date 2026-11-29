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
    S.dx = S.dy = 0;
    S.ctrl = 0;
    S.presses = S.releases = S.rpresses = 0;
  },

  // The pointer, wheel, paste and file drops, gathered between frames
  $sso_input: function () {
    if (Module.__sso) return Module.__sso;
    const S = { x: 0, y: 0, px: 0, py: 0, down: 0, dx: 0, dy: 0, ctrl: 0, presses: 0, releases: 0, rpresses: 0, rx: 0, ry: 0, paste: '', keys: [] };
    Module.__sso = S;
    const canvas = Module.canvas;
    const at = (e) => {
      const r = canvas.getBoundingClientRect();
      S.x = e.clientX - r.left;
      S.y = e.clientY - r.top;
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
    }, true);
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

  js_copy_file__deps: ['$FS', '$UTF8ToString'],
  js_copy_file: function (pathp) {
    const text = FS.readFile(UTF8ToString(pathp), { encoding: 'utf8' });
    if (navigator.clipboard) navigator.clipboard.writeText(text).catch(() => { });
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


  js_set_cursor: function (k) {
    const names = ['default', 'pointer', 'text', 'grab', 'grabbing'];
    const c = names[k] || 'default';
    if (Module.canvas.style.cursor !== c) Module.canvas.style.cursor = c;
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
