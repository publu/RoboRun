(() => {
  if (document.documentElement.hasAttribute('data-dashboard')) {
    window.discoveryPorts = [...new Set([18130,18120,18121,18122,...(location.hostname==='127.0.0.1'?[Number(location.port)]:[])])];
    window.stationOrigin = value => {
      const u = new URL(value);
      if (!/^http:\/\/(127\.0\.0\.1|localhost):[0-9]+\/?$/.test(value)) throw Error('Enter a loopback HTTP address and port.');
      return u.origin;
    };
    return;
  }
  if (!/(^|\.)roborun\.app$/.test(location.hostname)) return;
  const STORE = 'roborun.local', ADDRESS = '127.0.0.1:8135';
  let link = null;
  try { link = JSON.parse(sessionStorage.getItem(STORE) || 'null'); } catch {}
  const toConnect = () => {
    window.dispatchEvent(new Event('robot-disconnected'));
    try { sessionStorage.removeItem(STORE); } catch {}
    location.replace('/connect?next=' + encodeURIComponent(location.pathname + location.search));
  };
  if (!link || !/^[\w-]{20,}$/.test(link.key || '')) { window.stop(); toConnect(); return; }

  const API = `http://${ADDRESS}/k/${link.key}`;
  const STREAMS = `http://localhost:8135/k/${link.key}`;
  const ROBOT_PATH = /^\/(?:api|v1|internal)(?:\/|$)/, ENDLESS = /\.mjpg$|^\/v1\/robot\/stream$/;
  const robotUrl = (value) => {
    let url;
    try { url = new URL(String(value), location.href); } catch { return value; }
    if (url.origin !== location.origin || !ROBOT_PATH.test(url.pathname)) return value;
    return (ENDLESS.test(url.pathname) ? STREAMS : API) + url.pathname + url.search + url.hash;
  };
  const LOCAL = { credentials: 'omit', targetAddressSpace: 'loopback' };

  const nativeFetch = window.fetch.bind(window);
  window.fetch = (input, init) => {
    const raw = input instanceof Request ? input.url : String(input), url = robotUrl(raw);
    if (url === raw) return nativeFetch(input, init);
    return nativeFetch(input instanceof Request ? new Request(url, input) : url, { ...init, ...LOCAL, mode: 'cors' });
  };
  const NativeEventSource = window.EventSource;
  window.EventSource = class extends NativeEventSource { constructor(url, options) { super(robotUrl(url), options); } };
  const open = XMLHttpRequest.prototype.open;
  XMLHttpRequest.prototype.open = function (method, url, ...rest) { return open.call(this, method, robotUrl(url), ...rest); };
  const beacon = navigator.sendBeacon.bind(navigator);
  navigator.sendBeacon = (url, data) => {
    const target = robotUrl(url);
    if (target === url) return beacon(url, data);
    window.fetch(target, { method: 'POST', body: data, keepalive: true, headers: data?.type ? { 'Content-Type': data.type } : {} }).catch(() => {});
    return true;
  };

  for (const [type, property] of [[HTMLImageElement, 'src'], [HTMLMediaElement, 'src'], [HTMLSourceElement, 'src'], [HTMLVideoElement, 'poster'], [HTMLAnchorElement, 'href']]) {
    const plain = Object.getOwnPropertyDescriptor(type.prototype, property);
    Object.defineProperty(type.prototype, property, { ...plain, set(value) { plain.set.call(this, robotUrl(value)); } });
  }
  const setAttribute = Element.prototype.setAttribute;
  Element.prototype.setAttribute = function (name, value) {
    return setAttribute.call(this, name, /^(?:src|href|poster)$/i.test(name) && this.localName !== 'link' ? robotUrl(value) : value);
  };
  const IN_HTML = /([\s"'](?:src|href|poster)=)(["'])(\/(?:api|v1|internal)\/[^"']*)\2/gi;
  const inHtml = (html) => typeof html === 'string' ? html.replace(IN_HTML, (_, attr, quote, url) => attr + quote + robotUrl(url) + quote) : html;
  for (const property of ['innerHTML', 'outerHTML']) {
    const plain = Object.getOwnPropertyDescriptor(Element.prototype, property);
    Object.defineProperty(Element.prototype, property, { ...plain, set(value) { plain.set.call(this, inHtml(value)); } });
  }
  const insertAdjacentHTML = Element.prototype.insertAdjacentHTML;
  Element.prototype.insertAdjacentHTML = function (where, html) { return insertAdjacentHTML.call(this, where, inHtml(html)); };
  const nativeOpen = window.open;
  window.open = (url, ...rest) => nativeOpen.call(window, url === undefined ? url : robotUrl(url), ...rest);

  document.addEventListener('click', async (event) => {
    const anchor = event.target.closest?.('a[download]');
    if (!anchor || !(anchor.href.startsWith(API) || anchor.href.startsWith(STREAMS))) return;
    event.preventDefault();
    const name = anchor.getAttribute('download') || new URL(anchor.href).pathname.split('/').pop();
    try {
      const response = await nativeFetch(anchor.href, LOCAL);
      if (!response.ok) throw Error(String(response.status));
      const save = document.createElement('a'), url = URL.createObjectURL(await response.blob());
      save.href = url; save.download = name; save.click();
      setTimeout(() => URL.revokeObjectURL(url), 30000);
    } catch { window.message?.('That download is not available.', { tone: 'error', clearAfter: 5000 }); }
  }, true);

  const RESTART = 'roborun.restart';
  const restartUntil = () => { try { return Number(sessionStorage.getItem(RESTART)) || 0; } catch { return 0; } };
  window.roborunLocal = { expectRestart(ms = 180000) { try { sessionStorage.setItem(RESTART, String(Date.now() + ms)); } catch {} } };
  let banner = null;
  const reconnecting = (on, restarting) => {
    if (on && !banner && document.body) {
      banner = document.createElement('div'); banner.id = 'roborun-reconnecting'; banner.setAttribute('role', 'status');
      banner.style.cssText = 'position:fixed;left:50%;top:14px;transform:translateX(-50%);z-index:2147483647;max-width:calc(100% - 32px);'
        + 'padding:9px 15px;border-radius:10px;background:#2a2630;border:1px solid #c3abd155;color:#e8e0f0;font:13px/1.4 Inter,system-ui,sans-serif;'
        + 'box-shadow:0 8px 30px #0008';
      document.body.append(banner);
    } else if (!on && banner) { banner.remove(); banner = null; }
    if (banner) banner.textContent = restarting ? 'The robot is restarting. This page reconnects by itself…' : 'Roborun on this computer is not answering. If you stopped it, start it again with roborun up; this page reconnects by itself.';
  };
  let misses = 0, first = 0;
  setInterval(async () => {
    const patient = restartUntil() > Date.now();
    try {
      const response = await nativeFetch(`http://${ADDRESS}/roborun/hello`, { ...LOCAL, cache: 'no-store', signal: AbortSignal.timeout(2500) });
      const hello = await response.json();
      if (hello.account && link.account && hello.account !== link.account) return toConnect();
      if (hello.key === link.key) {
        misses = 0; first = 0; reconnecting(false);
        try { localStorage.setItem('roborun.reached', '1'); } catch {}     // /connect: this browser reaches Roborun here without a click
        return;
      }
      if (hello.roborun !== 1 || !/^[\w-]{20,}$/.test(hello.key || '')) throw Error('not Roborun');
      if (!hello.ready) { first = first || Date.now(); reconnecting(true, true); if (!patient && Date.now() - first > 60000) toConnect(); return; }
      try {
        sessionStorage.setItem(STORE, JSON.stringify({ ...link, key: hello.key, robot: hello.robot, account: link.account || hello.account }));
        sessionStorage.removeItem(RESTART);
      } catch { return toConnect(); }
      location.reload();
    } catch {
      misses += 1;
      if (misses >= 2) reconnecting(true, patient);
      if (misses >= (patient ? 60 : 10)) toConnect();          // ~30 s, or ~3 min while a restart this page asked for runs
    }
  }, 3000);
})();
