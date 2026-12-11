(function () {
  "use strict";

  const cfg = JSON.parse(document.getElementById("robot-config").textContent);
  const JOINT_AXES = cfg.jointAxes;
  const JOINT_COUNT = cfg.jointCount;

  const $ = (id) => document.getElementById(id);

  function post(url, body) {
    return fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body || {}),
    }).then((r) => r.json()).catch(() => null);
  }

  // Sliders fire `input` on every pixel of drag; the Pi does not need 60
  // POSTs a second. Send at most one per interval and always send the last
  // value so the robot ends up on whatever the operator let go of.
  function throttle(fn, ms) {
    let last = 0, timer = null, pending = null;
    return function (arg) {
      pending = arg;
      const now = Date.now();
      if (now - last >= ms) {
        last = now; fn(pending); pending = null;
      } else if (!timer) {
        timer = setTimeout(() => {
          timer = null; last = Date.now();
          if (pending !== null) { fn(pending); pending = null; }
        }, ms - (now - last));
      }
    };
  }

  // =====================================================================
  // body views -- two orthogonal projections of the commanded pose
  // =====================================================================
  const NS = "http://www.w3.org/2000/svg";
  const VB_W = 360, VB_H = 90, PAD = 20;
  const LINK = (VB_W - 2 * PAD) / JOINT_COUNT;

  function buildView(svgId, axis) {
    const svg = $(svgId);

    const axisLine = document.createElementNS(NS, "line");
    axisLine.setAttribute("class", "axis");
    axisLine.setAttribute("x1", 8); axisLine.setAttribute("x2", VB_W - 8);
    axisLine.setAttribute("y1", VB_H / 2); axisLine.setAttribute("y2", VB_H / 2);
    svg.appendChild(axisLine);

    const spine = document.createElementNS(NS, "path");
    spine.setAttribute("class", "spine");
    svg.appendChild(spine);

    const nodes = [];
    for (let i = 0; i < JOINT_COUNT; i++) {
      const c = document.createElementNS(NS, "circle");
      // Only the joints that bend in this plane get a marker -- the others
      // are just passive links as far as this projection is concerned.
      c.setAttribute("class", JOINT_AXES[i] === axis ? "node" : "axis");
      c.setAttribute("r", JOINT_AXES[i] === axis ? 3 : 1.5);
      svg.appendChild(c);
      nodes.push(c);
    }

    const head = document.createElementNS(NS, "circle");
    head.setAttribute("class", "head");
    head.setAttribute("r", 4);
    svg.appendChild(head);

    return function render(angles) {
      // Walk the body link by link, turning by each joint that bends in
      // this plane. Straight body -> straight line; the shape you see is
      // the actual commanded kinematics, not a canned animation.
      let x = 0, y = 0, heading = 0;
      const pts = [[0, 0]];
      for (let i = 0; i < JOINT_COUNT; i++) {
        if (JOINT_AXES[i] === axis) {
          const a = (angles && angles[i]) || 0;
          heading += (a * Math.PI) / 180;
        }
        x += LINK * Math.cos(heading);
        y += LINK * Math.sin(heading);
        pts.push([x, y]);
      }

      // centre the traced shape in the viewbox
      let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
      for (const p of pts) {
        if (p[0] < minX) minX = p[0];
        if (p[0] > maxX) maxX = p[0];
        if (p[1] < minY) minY = p[1];
        if (p[1] > maxY) maxY = p[1];
      }
      const fit = Math.min(1, (VB_H - 16) / Math.max(1e-3, maxY - minY));
      const dx = (VB_W - (maxX - minX) * fit) / 2 - minX * fit;
      const dy = VB_H / 2 - ((minY + maxY) / 2) * fit;

      const d = pts.map((p, i) =>
        (i ? "L " : "M ") + (p[0] * fit + dx).toFixed(1) + "," + (p[1] * fit + dy).toFixed(1)
      ).join(" ");
      spine.setAttribute("d", d);

      head.setAttribute("cx", (pts[0][0] * fit + dx).toFixed(1));
      head.setAttribute("cy", (pts[0][1] * fit + dy).toFixed(1));
      for (let i = 0; i < JOINT_COUNT; i++) {
        nodes[i].setAttribute("cx", (pts[i + 1][0] * fit + dx).toFixed(1));
        nodes[i].setAttribute("cy", (pts[i + 1][1] * fit + dy).toFixed(1));
      }
    };
  }

  const renderTop = buildView("view-top", "yaw");
  const renderSide = buildView("view-side", "pitch");
  renderTop(null);
  renderSide(null);

  function updateChips(angles) {
    if (!angles) return;
    for (let i = 0; i < JOINT_COUNT; i++) {
      const el = $("chip-" + i);
      if (el) el.textContent = Math.round(angles[i] || 0) + "°";
    }
  }

  // =====================================================================
  // status
  // =====================================================================
  const rdLink = $("rd-link"), rdMode = $("rd-mode"), rdBatt = $("rd-batt");
  const driveHint = $("drive-hint");
  const btnEstop = $("btn-estop");
  const btnFwd = $("btn-forward"), btnBack = $("btn-backward");
  const btnLeft = $("btn-left"), btnRight = $("btn-right");
  const teleBus = $("tele-bus"), teleVolt = $("tele-volt"), teleTemp = $("tele-temp");

  const GAIT_NAMES = {};
  document.querySelectorAll(".gait").forEach((b) => {
    GAIT_NAMES[b.dataset.gait] = b.querySelector(".gt-name").textContent;
  });

  function setReadout(el, cls, text) {
    el.className = "rd" + (cls ? " " + cls : "");
    el.querySelector("b").textContent = text;
  }

  // Slider positions are only pushed from the robot on the first poll --
  // after that the operator owns them, otherwise dragging fights the poll.
  let adopted = null;   // params_rev last pulled into the sliders

  function applyStatus(s) {
    if (!s) {
      setReadout(rdLink, "bad", "lost");
      return;
    }
    setReadout(rdLink, s.simulate ? "warn" : "ok", s.simulate ? "sim" : "live");

    const locked = s.estopped || s.battery_cutoff;
    const state = s.battery_cutoff ? "low pack" : s.estopped ? "e-stop"
      : s.running ? "moving" : "idle";
    setReadout(rdMode, locked ? "bad" : s.running ? "ok" : "", state);

    if (s.last_voltage !== null && s.last_voltage !== undefined) {
      const v = s.last_voltage;
      const cls = v <= s.low_voltage_cutoff ? "bad" : v < s.low_voltage_resume ? "warn" : "ok";
      setReadout(rdBatt, cls, v.toFixed(1) + " V");
    } else {
      setReadout(rdBatt, "", "—");
    }

    driveHint.textContent = locked
      ? "torque released"
      : s.running
        ? (GAIT_NAMES[s.gait] || s.gait).toLowerCase() + " · "
          + (s.direction > 0 ? "forward" : "reverse")
          + (s.turn ? ", steering " + (s.turn < 0 ? "left" : "right") : "")
        : "stopped";

    document.querySelectorAll(".gait").forEach((b) => {
      b.classList.toggle("on", b.dataset.gait === s.gait);
    });

    btnFwd.classList.toggle("on", s.running && s.direction > 0);
    btnBack.classList.toggle("on", s.running && s.direction < 0);
    btnLeft.classList.toggle("on", s.turn < 0);
    btnRight.classList.toggle("on", s.turn > 0);
    [btnFwd, btnBack, btnLeft, btnRight].forEach((b) => { b.disabled = locked; });

    renderTop(s.angles);
    renderSide(s.angles);
    updateChips(s.angles);

    // In simulate mode show *why*, not just that. Without this the badge
    // says "simulated" and you are left guessing between a missing SDK
    // and a port that would not open.
    teleBus.textContent = s.simulate ? "simulated" : "live";
    teleBus.title = s.simulate ? (s.simulate_reason || "reason unknown") : "";
    if (s.telemetry) {
      const entries = Object.values(s.telemetry).filter((t) => t && !t.error);
      if (entries.length) {
        const last = entries[entries.length - 1];
        teleVolt.textContent = last.voltage + " V";
        teleTemp.textContent = last.temperature + " °C";
      }
    }

    if (s.battery_cutoff) {
      const recovered = s.last_voltage !== null && s.last_voltage !== undefined
        && s.last_voltage >= s.low_voltage_resume;
      btnEstop.classList.add("tripped");
      btnEstop.disabled = !recovered;
      btnEstop.textContent = recovered ? "Clear (pack ok)" : "Pack low";
    } else if (s.estopped) {
      btnEstop.classList.add("tripped");
      btnEstop.disabled = false;
      btnEstop.textContent = "Clear e-stop";
    } else {
      btnEstop.classList.remove("tripped");
      btnEstop.disabled = false;
      btnEstop.textContent = "E‑STOP";
    }

    // Pull the robot's settings into the sliders on first load, and again
    // whenever the robot changes them itself (selecting a gait loads that
    // gait's tuned preset and bumps params_rev).
    if (s.params && s.params_rev !== adopted) {
      adopted = s.params_rev;
      setSlider(speedIn, valSpeed, Math.round(s.params.freq_hz * 100));
      setSlider(ampYawIn, valAmpYaw, s.params.amplitude_yaw);
      setSlider(ampPitchIn, valAmpPitch, s.params.amplitude_pitch);
      setSlider(lagIn, valLag, s.params.phase_lag);
      setSlider(offsetIn, valOffset, s.params.wave_offset);
      setSlider(biasIn, valBias, s.params.turn_bias);
    }

    if (s.look) applyLook(s.look, s.running || s.mode === "estop");

    if (s.flashlight) {
      $("toggle-flash").checked = s.flashlight.on;
      $("flash-brightness").value = s.flashlight.brightness;
    }
    if (s.eyes) {
      $("toggle-eyes").checked = s.eyes.on;
      $("eye-brightness").value = s.eyes.brightness;
    }
  }

  function poll() {
    fetch("/api/status").then((r) => r.json()).then(applyStatus).catch(() => applyStatus(null));
  }

  // =====================================================================
  // gait selection
  // =====================================================================
  document.querySelectorAll(".gait").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".gait").forEach((b) => b.classList.remove("on"));
      btn.classList.add("on");
      post("/api/gait", { gait: btn.dataset.gait }).then(applyStatus);
    });
  });

  // =====================================================================
  // drive
  // =====================================================================
  function drive(dir) { post("/api/move", { direction: dir }).then(applyStatus); }

  // Steering latches instead of being a press-and-hold: pressing left again
  // straightens out. `engage` makes the robot start moving if it was idle,
  // so "left" on a stopped robot goes left rather than doing nothing.
  let turnState = 0;
  function steer(dir) {
    turnState = (turnState === dir) ? 0 : dir;
    post("/api/turn", { turn: turnState, engage: true }).then(applyStatus);
  }

  btnFwd.addEventListener("click", () => drive("forward"));
  btnBack.addEventListener("click", () => drive("backward"));
  btnLeft.addEventListener("click", () => steer(-1));
  btnRight.addEventListener("click", () => steer(1));

  function stop() { turnState = 0; drive("stop"); }
  $("btn-stop").addEventListener("click", stop);
  $("btn-pause").addEventListener("click", stop);
  $("btn-home").addEventListener("click", () => {
    turnState = 0;
    post("/api/home").then(applyStatus);
  });

  btnEstop.addEventListener("click", () => {
    turnState = 0;
    post(btnEstop.classList.contains("tripped") ? "/api/resume" : "/api/estop").then(applyStatus);
  });

  const KEYS = {
    ArrowUp: () => drive("forward"), w: () => drive("forward"),
    ArrowDown: () => drive("backward"), s: () => drive("backward"),
    ArrowLeft: () => steer(-1), a: () => steer(-1),
    ArrowRight: () => steer(1), d: () => steer(1),
    " ": stop,
  };
  document.addEventListener("keydown", (e) => {
    if (e.repeat || e.metaKey || e.ctrlKey || e.altKey) return;
    const tag = document.activeElement && document.activeElement.tagName;
    if (tag === "INPUT" || tag === "TEXTAREA") return;
    const fn = KEYS[e.key] || KEYS[e.key.toLowerCase()];
    if (fn) { e.preventDefault(); fn(); }
  });

  // =====================================================================
  // gait parameters
  // =====================================================================
  function setSlider(input, out, value) {
    input.value = value;
    out.textContent = format(input, value);
  }
  function format(input, value) {
    if (input.id === "speed") return (Number(value) / 100).toFixed(2) + " Hz";
    return Math.round(Number(value)) + "°";
  }

  function bindParam(inputId, outId, key, transform) {
    const input = $(inputId), out = $(outId);
    const send = throttle((v) => post("/api/params", { [key]: v }), 90);
    input.addEventListener("input", () => {
      const v = Number(input.value);
      out.textContent = format(input, v);
      send(transform ? transform(v) : v);
    });
    return [input, out];
  }

  const [speedIn, valSpeed] = bindParam("speed", "val-speed", "freq_hz", (v) => v / 100);
  const [ampYawIn, valAmpYaw] = bindParam("amp-yaw", "val-amp-yaw", "amplitude_yaw");
  const [ampPitchIn, valAmpPitch] = bindParam("amp-pitch", "val-amp-pitch", "amplitude_pitch");
  const [lagIn, valLag] = bindParam("lag", "val-lag", "phase_lag");
  const [offsetIn, valOffset] = bindParam("offset", "val-offset", "wave_offset");
  const [biasIn, valBias] = bindParam("turnbias", "val-turnbias", "turn_bias");

  // =====================================================================
  // camera
  // =====================================================================
  const feedImg = $("feed");
  const camOffline = $("camera-offline");
  const camTag = $("camera-tag");
  const toggleCamera = $("toggle-camera");

  toggleCamera.addEventListener("change", () => {
    if (toggleCamera.checked) {
      post("/api/camera/start").then((r) => {
        feedImg.src = "/video_feed?t=" + Date.now();
        feedImg.hidden = false;
        camOffline.hidden = true;
        camTag.textContent = r && r.simulate ? "test pattern" : "640 × 480 live";
      });
    } else {
      post("/api/camera/stop").then(() => {
        feedImg.removeAttribute("src");
        feedImg.hidden = true;
        camOffline.hidden = false;
        camTag.textContent = "640 × 480";
      });
    }
  });

  feedImg.addEventListener("error", () => {
    if (toggleCamera.checked) { feedImg.hidden = true; camOffline.hidden = false; }
  });

  // =====================================================================
  // camera steering -- drag on the picture, the head looks that way
  // =====================================================================
  const LOOK_R = 0.46;         // rim of the drawn ellipse, as a fraction of the frame
  const toggleLook = $("toggle-look"), lookPad = $("look-pad");
  const lookDot = $("look-dot"), lookCenter = $("btn-look-center");
  let lookPointer = null;      // pointer currently dragging, if any

  function placeDot(x, y) {
    lookDot.style.left = (50 + 100 * LOOK_R * x) + "%";
    lookDot.style.top = (50 - 100 * LOOK_R * y) + "%";
  }

  function applyLook(look, blocked) {
    toggleLook.checked = look.active;
    toggleLook.disabled = blocked;
    lookPad.hidden = lookCenter.hidden = !look.active;
    if (!look.active) lookPointer = null;
    // while dragging, the finger is ahead of the poll -- don't fight it
    if (lookPointer === null) placeDot(look.x, look.y);
  }

  const sendLook = throttle((p) => post("/api/look", p).then(applyStatus), 60);

  function lookAt(e) {
    const r = lookPad.getBoundingClientRect();
    let x = ((e.clientX - r.left) / r.width - 0.5) / LOOK_R;
    let y = -((e.clientY - r.top) / r.height - 0.5) / LOOK_R;
    const m = Math.max(1, Math.hypot(x, y));
    x /= m; y /= m;
    placeDot(x, y);
    sendLook({ x, y });
  }

  toggleLook.addEventListener("change", () => {
    toggleLook.blur();         // or the drive keys would stay captured by the checkbox
    post("/api/look", { active: toggleLook.checked }).then(applyStatus);
  });
  lookPad.addEventListener("pointerdown", (e) => {
    if (lookPointer !== null || e.button !== 0) return;
    e.preventDefault();
    lookPointer = e.pointerId;
    lookPad.setPointerCapture(e.pointerId);
    lookAt(e);
  });
  lookPad.addEventListener("pointermove", (e) => {
    if (e.pointerId === lookPointer) lookAt(e);
  });
  ["pointerup", "pointercancel", "lostpointercapture"].forEach((ev) =>
    lookPad.addEventListener(ev, (e) => {
      if (e.pointerId === lookPointer) lookPointer = null;
    }));
  lookCenter.addEventListener("click", () => {
    placeDot(0, 0);
    sendLook({ x: 0, y: 0 });
  });

  // =====================================================================
  // lights
  // =====================================================================
  const toggleFlash = $("toggle-flash"), flashBrightness = $("flash-brightness");
  const sendFlash = throttle(() =>
    post("/api/leds/flashlight", {
      on: toggleFlash.checked,
      brightness: Number(flashBrightness.value),
    }), 90);
  toggleFlash.addEventListener("change", () => sendFlash(0));
  flashBrightness.addEventListener("input", () => sendFlash(0));

  const toggleEyes = $("toggle-eyes"), eyeBrightness = $("eye-brightness");
  let eyeColor = "#4dffa8";
  const sendEyes = throttle(() =>
    post("/api/leds/eyes", {
      on: toggleEyes.checked,
      brightness: Number(eyeBrightness.value),
      color: eyeColor,
    }), 90);
  toggleEyes.addEventListener("change", () => sendEyes(0));
  eyeBrightness.addEventListener("input", () => sendEyes(0));

  document.querySelectorAll("#eye-swatches .sw").forEach((sw) => {
    sw.addEventListener("click", () => {
      document.querySelectorAll("#eye-swatches .sw").forEach((s) => s.classList.remove("on"));
      sw.classList.add("on");
      eyeColor = sw.dataset.color;
      sendEyes(0);
    });
  });

  poll();
  setInterval(poll, 200);
})();
