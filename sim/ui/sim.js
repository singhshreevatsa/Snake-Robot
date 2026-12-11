// Simulation-only additions to the VIPER control page (injected by
// sim/run_sim.py; the robot's own static/js/app.js is untouched).
//
// 1. Keep-alive that browsers don't throttle.
//    The page polls /api/status with setInterval, and that poll is what
//    feeds the robot's deadman (2 s). When the 3D viewer window covers the
//    browser, Chrome/Edge treat the tab as hidden and throttle its timers
//    (to 1/s, then to 1/min after a few minutes) -- the poll misses the 2 s
//    window and the deadman stops the snake ("deadman error after ~200 s").
//    A Web Worker's timers are not throttled that way, so it keeps the link
//    alive while the page is merely covered. A phone that locks or a closed
//    tab still stops it, so the deadman still protects the real robot.
//
// 2. RC-style hold-to-drive for the "Drive (RC)" mode.
//    Hold W/A/S/D or the arrow keys (or press and hold the on-screen pad):
//    forward/back go, left/right steer, left/right alone spin in place.
//    Let go and it stops. Other modes keep the normal latch controls.
(() => {
  "use strict";

  // ---------------------------------------------------------------- 1
  try {
    const src = `
      const url = ${JSON.stringify(location.origin + "/api/status")};
      setInterval(() => { fetch(url, {cache: "no-store"}).catch(() => {}); }, 300);
    `;
    const w = new Worker(URL.createObjectURL(new Blob([src], { type: "text/javascript" })));
    window.__simKeepAlive = w;
  } catch (e) {
    console.warn("sim keep-alive worker unavailable:", e);
  }

  // ---------------------------------------------------------------- 2
  const isDrive = () => {
    const on = document.querySelector(".gait.on");
    return !!on && on.dataset.gait === "drive";
  };

  const held = new Set();
  let last = "";

  function send() {
    const up = held.has("up"), down = held.has("down");
    const left = held.has("left"), right = held.has("right");
    const throttle = up && !down ? 1 : down && !up ? -1 : 0;
    const steer = left && !right ? -1 : right && !left ? 1 : 0;
    const key = throttle + "," + steer;
    if (key === last) return;
    last = key;
    fetch("/api/drive", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ throttle, steer }),
    }).catch(() => {});
    hint();
  }

  function releaseAll() {
    if (held.size) { held.clear(); send(); }
  }

  const KEYMAP = {
    ArrowUp: "up", w: "up", W: "up",
    ArrowDown: "down", s: "down", S: "down",
    ArrowLeft: "left", a: "left", A: "left",
    ArrowRight: "right", d: "right", D: "right",
  };

  window.addEventListener("keydown", (e) => {
    if (!isDrive() || e.metaKey || e.ctrlKey || e.altKey) return;
    const tag = document.activeElement && document.activeElement.tagName;
    if (tag === "INPUT" || tag === "TEXTAREA") return;
    if (e.key === " ") { e.preventDefault(); e.stopImmediatePropagation(); held.clear(); send(); return; }
    const k = KEYMAP[e.key];
    if (!k) return;
    e.preventDefault();
    e.stopImmediatePropagation();          // don't let app.js latch it as well
    if (!e.repeat) { held.add(k); send(); }
  }, true);

  window.addEventListener("keyup", (e) => {
    const k = KEYMAP[e.key];
    if (!k || !held.has(k)) return;
    e.preventDefault();
    e.stopImmediatePropagation();
    held.delete(k);
    send();
  }, true);

  // losing focus while a key is held would otherwise leave it "held"
  window.addEventListener("blur", releaseAll);
  document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAll(); });

  // on-screen pad: press-and-hold in Drive mode
  const PAD = { "btn-forward": "up", "btn-backward": "down", "btn-left": "left", "btn-right": "right" };
  Object.entries(PAD).forEach(([id, k]) => {
    const b = document.getElementById(id);
    if (!b) return;
    b.addEventListener("pointerdown", (e) => {
      if (!isDrive()) return;
      e.preventDefault();
      b.setPointerCapture && b.setPointerCapture(e.pointerId);
      held.add(k); send();
    });
    const up = () => { if (held.has(k)) { held.delete(k); send(); } };
    b.addEventListener("pointerup", up);
    b.addEventListener("pointercancel", up);
    b.addEventListener("lostpointercapture", up);
  });
  // swallow the latch-style click handlers of app.js while in Drive mode
  window.addEventListener("click", (e) => {
    if (!isDrive()) return;
    const t = e.target.closest && e.target.closest("#btn-forward, #btn-backward, #btn-left, #btn-right");
    if (t) { e.preventDefault(); e.stopImmediatePropagation(); }
  }, true);

  // hint line under the pad
  const box = document.createElement("p");
  box.className = "hint";
  box.style.marginTop = "8px";
  const pad = document.querySelector(".drive");
  if (pad && pad.parentNode) pad.parentNode.insertBefore(box, pad.nextSibling);
  function hint() {
    if (!isDrive()) {
      box.textContent = "Select “Drive (RC)” to drive by holding the keys like an RC car.";
      return;
    }
    const parts = [];
    if (held.has("up")) parts.push("forward");
    if (held.has("down")) parts.push("reverse");
    if (held.has("left")) parts.push(held.has("up") || held.has("down") ? "steer left" : "spin left");
    if (held.has("right")) parts.push(held.has("up") || held.has("down") ? "steer right" : "spin right");
    box.textContent = "RC drive — hold ↑↓←→ / WASD (or the pad). " +
      (parts.length ? "Now: " + parts.join(" + ") : "Release = stop.");
  }
  // keep the hint in step with gait changes made by clicking the list
  new MutationObserver(() => { if (!isDrive()) releaseAll(); hint(); })
    .observe(document.getElementById("gaits") || document.body,
             { subtree: true, attributes: true, attributeFilter: ["class"] });
  hint();
})();
