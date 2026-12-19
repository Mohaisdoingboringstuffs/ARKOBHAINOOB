/* CSRF bootstrap for the web ground station (there is NO login: the real
 * gate is the pi's ssh login typed in the header). This script:
 *   1. fetches a per-visitor CSRF token from /api/whoami (the server hands an
 *      anonymous session cookie automatically - no password involved);
 *   2. wraps window.fetch so every POST carries the X-CSRF-Token header, which
 *      stops a hostile web page on ANOTHER site from driving ur sub through
 *      ur browser. Nothing else. */
"use strict";
(function () {
  let csrf = null;
  const realFetch = window.fetch.bind(window);

  window.fetch = function (input, init) {
    init = init || {};
    init.headers = new Headers(init.headers || {});
    if (csrf && !init.headers.has("X-CSRF-Token")) init.headers.set("X-CSRF-Token", csrf);
    return realFetch(input, init);
  };

  fetch("/api/whoami").then(r => r.json()).then(j => {
    if (j && j.csrf) { csrf = j.csrf; window.GS_CSRF = csrf; }
  }).catch(() => { /* offline: the page's Connect button will surface it */ });
})();
