(() => {
  "use strict";
  // Estado e utilitários de interface
  const $ = (id) => document.getElementById(id);
  const canvas = $("telemetryChart");
  const ctx = canvas.getContext("2d");
  const state = {
    running: false,
    hil: false,
    hilReady: false,
    port: null,
    reader: null,
    writer: null,
    reading: false,
    linkTimer: null,
    openedAt: 0,
    lastRxAt: 0,
    lastHandshake: 0,
    telemetryCount: 0,
    serialPwm: null,
    simTime: 0,
    theta: 0,
    reference: 0,
    thetaDot: 0,
    u: 0,
    pidIntegral: 0,
    pidDerivative: 0,
    pidPreviousError: 0,
    controlAccumulator: 0,
    lastCommand: 0,
    hilStartTime: 0,
    lastFrame: 0,
    accumulator: 0,
    stateSendAccumulator: 0,
    lastSample: 0,
    history: [],
    chartSeconds: 10,
    serialBuffer: "",
    params: {
      armJ: 0.018,
      motorGain: 0.3,
      armFriction: 0.003,
      coulombFriction: 0.0001,
      simulationStepMs: 0.1,
      virtualReference: 3.1416,
      pidKp: 80,
      pidKi: 0,
      pidKd: 15,
      pidLimit: 255,
    },
  };
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const fmt = (v, n = 2) =>
    Number.isFinite(v)
      ? (Math.abs(v) < 0.5 * 10 ** -n ? 0 : v).toFixed(n)
      : "0.00";
  const wrapAngle = (v) =>
    ((((v + Math.PI) % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI)) - Math.PI;
  const setText = (id, value) => {
    const el = $(id);
    if (el) el.textContent = value;
  };
  const setChildText = (parent, selector, value) => {
    const el = parent?.querySelector(selector);
    if (el) el.textContent = value;
  };
  const CONTROL_PERIOD = 0.002;

  // Cada planta fornece seu vetor; o enquadramento serial não depende da planta.
  function getPlantStateVector() {
    return [state.theta, state.thetaDot];
  }
  function encodeStatePacket(values) {
    if (!Array.isArray(values) || values.length < 1 || values.length > 255) {
      throw new RangeError("O vetor HIL precisa ter entre 1 e 255 estados.");
    }
    if (!values.every(Number.isFinite)) {
      throw new TypeError("O vetor HIL contém um estado que não é finito.");
    }

    const packet = new Uint8Array(3 + values.length * 4);
    packet[0] = 0xa5;
    packet[1] = 0x5a;
    const view = new DataView(packet.buffer);
    let checksum = 0;
    values.forEach((value, index) => {
      const offset = 2 + index * 4;
      view.setFloat32(offset, value, true);
      for (let byte = 0; byte < 4; byte++) checksum ^= packet[offset + byte];
    });
    packet[packet.length - 1] = checksum;
    return packet;
  }

  // Modelo angular simplificado do motor CC.
  function accelerations(x) {
    const inertia = Math.max(0.00001, state.params.armJ);
    const torque = state.params.motorGain * clamp(x.u, -1, 1);
    const friction =
      state.params.armFriction * x.thetaDot +
      state.params.coulombFriction * Math.sign(x.thetaDot);
    return (torque - friction) / inertia;
  }
  function derivative(x) {
    return {
      theta: x.thetaDot,
      thetaDot: accelerations(x),
    };
  }
  function add(x, k, h) {
    return {
      theta: x.theta + k.theta * h,
      thetaDot: x.thetaDot + k.thetaDot * h,
      u: x.u,
    };
  }
  function integrate(dt) {
    // RK4 com saturação do atuador e limites de curso representativos.
    const x = {
      theta: state.theta,
      thetaDot: state.thetaDot,
      u: state.u,
    };
    const k1 = derivative(x),
      k2 = derivative(add(x, k1, dt / 2)),
      k3 = derivative(add(x, k2, dt / 2)),
      k4 = derivative(add(x, k3, dt));
    state.theta +=
      (dt * (k1.theta + 2 * k2.theta + 2 * k3.theta + k4.theta)) / 6;
    state.thetaDot +=
      (dt * (k1.thetaDot + 2 * k2.thetaDot + 2 * k3.thetaDot + k4.thetaDot)) /
      6;
  }
  function runVirtualPid() {
    const error = state.reference - state.theta;
    const proportional = state.params.pidKp * error;
    state.pidIntegral = clamp(
      state.pidIntegral + state.params.pidKi * CONTROL_PERIOD * error,
      -200,
      200,
    );
    const filter = 10;
    state.pidDerivative =
      (state.pidDerivative + state.params.pidKd * filter * (error - state.pidPreviousError)) /
      (1 + filter * CONTROL_PERIOD);
    state.pidPreviousError = error;
    const pwm = clamp(
      proportional + state.pidIntegral + state.pidDerivative,
      -state.params.pidLimit,
      state.params.pidLimit,
    );
    state.u = pwm / 255;
  }
  // Atualização visual e gráfico de telemetria
  function updateDisplay() {
    const thetaRad = state.theta,
      referenceRad = state.reference,
      thetaForTrack = wrapAngle(state.theta),
      torque = state.params.motorGain * state.u;
    const tipX = 360 + 128 * Math.cos(state.theta),
      tipY = 210 + 128 * Math.sin(state.theta);
    $("armBeamShadow").setAttribute("d", `M360 216 L${tipX} ${tipY + 6}`);
    $("armBeam").setAttribute("d", `M360 210 L${tipX} ${tipY}`);
    $("armTip").setAttribute("cx", String(tipX));
    $("armTip").setAttribute("cy", String(tipY));
    const refX = 360 + 128 * Math.cos(referenceRad),
      refY = 210 + 128 * Math.sin(referenceRad);
    $("referenceBeam").setAttribute("d", `M360 210 L${refX} ${refY}`);
    $("referenceTip").setAttribute("cx", String(refX));
    $("referenceTip").setAttribute("cy", String(refY));
    const armOrbit = $("armOrbit");
    if (armOrbit)
      armOrbit.setAttribute("stroke-dashoffset", String(-state.simTime * 14));
    setText("thetaValue", `${fmt(thetaRad)} rad`);
    setText("torqueValue", `${fmt(torque, 3)} N·m`);
    setText("thetaSignal", `${fmt(thetaRad)} rad`);
    setText("referenceValue", `${fmt(referenceRad)} rad`);
    const controlText = state.hilReady
      ? `${fmt(state.u, 3)} u`
      : state.serialPwm !== null
        ? `${fmt(state.serialPwm, 2)}*`
        : "—";
    setText("thetaDotSignal", `${fmt(state.thetaDot)} rad/s`);
    setText("controlSignal", controlText);
    const controlRow = $("controlSignal")?.closest(".signal-row");
    setChildText(
      controlRow,
      ".signal-name b",
      state.hilReady ? "Comando aplicado à planta" : "Sinal de controle PWM",
    );
    setChildText(
      controlRow,
      ".signal-name small",
      state.hilReady ? "u" : "u",
    );
    setChildText(controlRow, "strong small", state.hilReady ? "u" : "raw");
    $("thetaTrack").style.width =
      `${clamp(50 + (thetaForTrack / (2 * Math.PI)) * 100, 0, 100)}%`;
    $("referenceTrack").style.width =
      `${clamp(50 + (referenceRad / (2 * Math.PI)) * 100, 0, 100)}%`;
    const torquePct = clamp(Math.abs(state.u) * 50, 0, 50);
    $("torqueTrack").style.width = `${torquePct}%`;
    $("torqueTrack").style.marginLeft =
      state.u < 0 ? `${50 - torquePct}%` : "50%";
    const seconds = state.simTime,
      totalTenths = Math.floor(seconds * 10 + 1e-7);
    setText(
      "elapsed",
      `${String(Math.floor(totalTenths / 600)).padStart(2, "0")}:${String(Math.floor(totalTenths / 10) % 60).padStart(2, "0")}.${totalTenths % 10}`,
    );
    setText("chartElapsed", `${fmt(seconds, 1)} s`);
    if (
      state.running &&
      state.hilReady &&
      performance.now() - state.lastCommand > 100
    ) {
      state.u = 0;
      setText(
        "stageHint",
        "Watchdog: comando do Arduino expirou; torque limitado a zero",
      );
    }
  }
  function updateSimulationStepReadout() {
    const stepMs = state.params.simulationStepMs;
    const frequencyKHz = `${(1 / stepMs).toLocaleString("pt-BR", {
      maximumFractionDigits: 2,
    })} kHz`;
    setText(
      "simulationStepValue",
      `${stepMs.toLocaleString("pt-BR", { minimumFractionDigits: 2, maximumFractionDigits: 2 })} ms`,
    );
    setText("simulationFrequencyValue", frequencyKHz);
    setText("connectionFrequencyValue", frequencyKHz);
  }
  function sample() {
    state.history.push({
      t: state.simTime,
      theta: wrapAngle(state.theta),
      reference: state.reference,
    });
    const cutoff = state.simTime - state.chartSeconds;
    while (state.history.length && state.history[0].t < cutoff)
      state.history.shift();
    setText("sampleCount", state.history.length.toLocaleString("pt-BR"));
    drawChart();
  }
  function drawChart() {
    const rect = canvas.getBoundingClientRect(),
      dpr = window.devicePixelRatio || 1;
    if (!rect.width || !rect.height) return;
    if (
      canvas.width !== Math.round(rect.width * dpr) ||
      canvas.height !== Math.round(rect.height * dpr)
    ) {
      canvas.width = Math.round(rect.width * dpr);
      canvas.height = Math.round(rect.height * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const w = rect.width,
      h = rect.height;
    ctx.clearRect(0, 0, w, h);
    const pad = { l: 4, r: 3, t: 5, b: 8 },
      cw = w - pad.l - pad.r,
      ch = h - pad.t - pad.b;
    ctx.strokeStyle = "#2a373c";
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = pad.t + (ch * i) / 4;
      ctx.beginPath();
      ctx.moveTo(pad.l, y);
      ctx.lineTo(w - pad.r, y);
      ctx.stroke();
    }
    const start = state.simTime - state.chartSeconds;
    const plot = (key, color) => {
      if (state.history.length < 2) return;
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.7;
      ctx.beginPath();
      let begun = false;
      for (const p of state.history) {
        const x = pad.l + clamp((p.t - start) / state.chartSeconds, 0, 1) * cw;
        const y =
          pad.t +
          ((Math.PI - clamp(p[key], -Math.PI, Math.PI)) / (2 * Math.PI)) * ch;
        if (!begun) {
          ctx.moveTo(x, y);
          begun = true;
        } else ctx.lineTo(x, y);
      }
      ctx.stroke();
    };
    plot("theta", "#68e3b9");
    plot("reference", "#a2d0c1");
  }
  // Execução, pausa e reinicialização da simulação
  function frame(now) {
    if (!state.running) {
      state.lastFrame = now;
      return;
    }
    if (!state.lastFrame) state.lastFrame = now;
    if (state.hilReady) {
      const t = Math.max(0, (now - state.hilStartTime) / 1000);
      state.reference = (Math.PI / 2) * Math.sin((2 * Math.PI * t) / 10);
    }
    const elapsed = Math.min(0.05, (now - state.lastFrame) / 1000);
    state.lastFrame = now;
    state.accumulator += elapsed;
    let steps = 0;
    const simulationStep = state.params.simulationStepMs / 1000;
    const maxStepsPerFrame = Math.ceil(0.05 / simulationStep);
    while (state.accumulator >= simulationStep && steps < maxStepsPerFrame) {
      if (!state.hil) {
        state.controlAccumulator += simulationStep;
        while (state.controlAccumulator >= CONTROL_PERIOD - 1e-12) {
          state.controlAccumulator -= CONTROL_PERIOD;
          runVirtualPid();
        }
      }
      integrate(simulationStep);
      state.accumulator -= simulationStep;
      state.simTime += simulationStep;
      steps++;
      if (state.hilReady) {
        state.stateSendAccumulator += simulationStep;
        while (state.stateSendAccumulator >= CONTROL_PERIOD - 1e-12) {
          state.stateSendAccumulator -= CONTROL_PERIOD;
          sendState().catch(disconnectSerial);
        }
      }
    }
    while (state.simTime - state.lastSample >= 0.01 - 1e-12) {
      state.lastSample += 0.01;
      sample();
    }
    try {
      updateDisplay();
    } catch (error) {
      setText("stageHint", `Erro ao atualizar a planta: ${error.message}`);
    }
    requestAnimationFrame(frame);
  }
  function setRunning(value) {
    state.running = value;
    document.body.classList.toggle("running", value);
    $("runBtn").innerHTML = value
      ? '<span class="run-symbol">Ⅱ</span> Pausar'
      : '<span class="run-symbol">▶</span> Iniciar';
    setText(
      "systemStatus",
      value ? "Em execução" : "Pausado",
    );
    setText(
      "stageHint",
      value
        ? state.hilReady
          ? "HIL ativo"
          : state.hil
            ? "Serial conectada"
            : "Modo local"
        : "Pressione iniciar",
    );
    state.lastFrame = 0;
    if (value) requestAnimationFrame(frame);
    else state.u = 0;
    updateDisplay();
  }
  function reset() {
    setRunning(false);
    state.simTime = 0;
    state.theta = 0;
    state.reference = 0;
    state.thetaDot = 0;
    state.u = 0;
    state.pidIntegral = 0;
    state.pidDerivative = 0;
    state.pidPreviousError = 0;
    state.controlAccumulator = 0;
    state.stateSendAccumulator = 0;
    state.accumulator = 0;
    state.history = [];
    state.lastSample = 0;
    syncOperationInputs();
    sample();
    updateDisplay();
    setText("systemStatus", "Aguardando");
  }
  // Comunicação serial e protocolo HIL
  function processLine(line) {
    if (line === "HIL_READY") {
      state.hilReady = true;
      state.hilStartTime = performance.now();
      state.reference = 0;
      state.lastCommand = state.hilStartTime;
      setText("controllerPill", "HIL PRONTO");
      $("controllerPill")?.classList.add("online");
      setText("hilState", "HIL ATIVO");
      $("hilState")?.classList.add("online");
      setText("controllerStatus", "Arduino");
      setText("modeLabel", "HARDWARE IN THE LOOP");
      setText("serialSupport", "115200 baud");
      if (!state.running) setRunning(true);
      setText(
        "stageHint",
        "Arduino · 500 Hz",
      );
      return;
    }
    if (line === "REAL_READY") {
      state.hilReady = false;
      return;
    }
    const fastPwm = line.match(/^U,(-?\d+)$/);
    if (fastPwm) {
      const raw = Number(fastPwm[1]);
      state.serialPwm = raw / 255;
      state.telemetryCount++;
      setText("firmwarePwm", String(raw));
      if (state.hilReady) {
        state.u = clamp(raw / 255, -1, 1);
        state.lastCommand = performance.now();
      }
      return;
    }
    const numberPattern = "(-?(?:\\d+\\.?\\d*|\\.\\d+)(?:e[-+]?\\d+)?)";
    const readField = (name) => {
      const match = line.match(
        new RegExp(`(?:^|,)${name}:\\s*${numberPattern}`, "i"),
      );
      return match ? Number(match[1]) : null;
    };
    const ref = readField("Ref"),
      theta1 = readField("Theta_1"),
      omega = readField("Omega"),
      error = readField("Erro"),
      pwm = readField("PWM_norma");
    if (ref !== null) {
      state.reference = ref;
      if (theta1 !== null) state.theta = theta1;
      if (omega !== null) state.thetaDot = omega;
      setText("firmwareRef", fmt(ref, 2));
      setText("firmwareTheta", fmt(theta1 ?? 0, 3));
      setText("firmwareEnergy", fmt(omega ?? 0, 3));
      setText("firmwareError", fmt(error ?? 0, 3));
      updateDisplay();
      drawChart();
    }
    if (pwm !== null) {
      state.serialPwm = pwm;
      state.telemetryCount++;
      setText("firmwarePwm", fmt(pwm, 2));
      if (state.hilReady) {
        state.u = clamp(pwm / 2.55, -1, 1);
        state.lastCommand = performance.now();
      } else {
        setText("controlSignal", `${fmt(pwm, 2)}*`);
      }
    }
  }
  async function readSerial() {
    state.reading = true;
    const decoder = new TextDecoder();
    try {
      while (state.port?.readable && state.reading) {
        state.reader = state.port.readable.getReader();
        try {
          while (state.reading) {
            const { value, done } = await state.reader.read();
            if (done) break;
            if (value) {
              state.lastRxAt = performance.now();
              state.serialBuffer += decoder.decode(value, { stream: true });
              const lines = state.serialBuffer.split(/\r?\n/);
              state.serialBuffer = lines.pop() || "";
              for (const line of lines) {
                try {
                  processLine(line.trim());
                } catch (error) {
                  setText(
                    "stageHint",
                    `Erro ao processar serial: ${error.message}`,
                  );
                }
              }
            }
          }
        } finally {
          state.reader.releaseLock();
          state.reader = null;
        }
      }
    } catch (error) {
      if (state.reading)
        showSerialError(`Leitura serial interrompida: ${error.message}`);
    }
  }
  async function sendState() {
    if (!state.writer || !state.running || !state.hilReady) return;
    await state.writer.write(encodeStatePacket(getPlantStateVector()));
  }
  function showSerialError(message) {
    setText("stageHint", message);
    setText("systemStatus", "Falha na comunicação");
  }
  function setConnection(connected) {
    state.hil = connected;
    state.hilReady = false;
    if (connected) state.u = 0;
    document.querySelectorAll(".operation-grid input").forEach((input) => { input.disabled = connected; });
    $("controllerPill").textContent = connected ? "CONECTADO" : "OFFLINE";
    $("controllerPill").classList.toggle("online", connected);
    $("hilState").textContent = connected
      ? "AGUARDANDO FIRMWARE"
      : "NÃO CONECTADO";
    $("hilState").classList.toggle("online", false);
    $("controllerStatus").textContent = connected
      ? "Serial · aguardando HIL"
      : "Desconectado";
    $("modeLabel").textContent = connected
      ? "SERIAL CONECTADA"
      : "SIMULAÇÃO LOCAL";
    $("connectBtn").innerHTML = connected
      ? "<span>×</span> Desconectar Arduino"
      : "<span>⌘</span> Conectar Arduino";
    $("connectBtn").classList.toggle("connected", connected);
  }
  function updateSerialHealth() {
    if (!state.hil || state.hilReady) return;
    const now = performance.now();
    if (state.writer && now - state.lastHandshake > 700) {
      state.lastHandshake = now;
      state.writer
        .write(new TextEncoder().encode("MODE,HIL\n"))
        .catch(disconnectSerial);
    }
    if (now - state.openedAt > 1800 && !state.lastRxAt) {
      $("hilState").textContent = "SEM MEDIÇÕES";
      setText("serialSupport", "Porta aberta, mas sem dados do Arduino");
      setText(
        "stageHint",
        "Confira se a porta selecionada é do Nano e se o Monitor Serial está fechado.",
      );
      setText("controllerStatus", "Serial sem dados");
    } else if (now - state.openedAt > 1800 && state.telemetryCount > 0) {
      $("hilState").textContent = "HIL NÃO ATIVO";
      setText(
        "serialSupport",
        "Telemetria recebida; firmware HIL não confirmou",
      );
      setText(
        "stageHint",
        "O Nano responde, mas não reconhece MODE,HIL. Carregue a versão HIL atualizada do .ino.",
      );
      setText("controllerStatus", "Sketch sem HIL · PWM não aplicado");
      setText("controllerPill", "FIRMWARE ANTIGO");
    } else if (now - state.openedAt > 1800 && state.lastRxAt) {
      $("hilState").textContent = "DADOS INVÁLIDOS";
      setText("serialSupport", "Recebendo dados sem PWM_norma");
      setText(
        "stageHint",
        "Confira se motor_cc_web_pid_v0.ino foi carregado e se a serial está em 115200 baud.",
      );
      setText("controllerStatus", "Formato inesperado");
    }
  }
  async function connectSerial() {
    if (state.hil) {
      await disconnectSerial();
      return;
    }
    if (!("serial" in navigator)) {
      showSerialError(
        "Web Serial indisponível. Use Chrome ou Edge em localhost/HTTPS.",
      );
      return;
    }
    try {
      const port = await navigator.serial.requestPort();
      await port.open({ baudRate: 115200 });
      state.port = port;
      state.writer = port.writable.getWriter();
      state.serialBuffer = "";
      state.openedAt = performance.now();
      state.lastRxAt = 0;
      state.lastHandshake = performance.now();
      state.telemetryCount = 0;
      setConnection(true);
      setText(
        "serialSupport",
        "Serial aberta · aguardando inicialização do Nano",
      );
      readSerial();
      state.linkTimer = setInterval(updateSerialHealth, 500);
      await state.writer.write(new TextEncoder().encode("MODE,HIL\n"));
      setText("stageHint", "Solicitando modo HIL ao Arduino…");
    } catch (error) {
      showSerialError(
        error.name === "NotFoundError"
          ? "Nenhuma porta selecionada."
          : `Não foi possível conectar: ${error.message}`,
      );
    }
  }
  async function disconnectSerial() {
    state.reading = false;
    state.hilReady = false;
    state.reference = Number($("virtualReference").value) || 0;
    state.u = 0;
    state.serialPwm = null;
    if (state.linkTimer) clearInterval(state.linkTimer);
    state.linkTimer = null;
    try {
      if (state.reader) await state.reader.cancel();
    } catch {}
    try {
      state.writer?.releaseLock();
    } catch {}
    state.writer = null;
    try {
      await state.port?.close();
    } catch {}
    state.port = null;
    setConnection(false);
    setText("serialSupport", "Web Serial · 115200 baud");
    setText(
      "stageHint",
      "Arduino desconectado",
    );
    updateDisplay();
  }
  $("runBtn").addEventListener("click", () => setRunning(!state.running));
  $("resetBtn").addEventListener("click", reset);
  $("connectBtn").addEventListener("click", connectSerial);
  const operationInputs = { virtualReference: "reference", pidKp: "pidKp", pidKi: "pidKi", pidKd: "pidKd", pidLimit: "pidLimit" };
  function syncOperationInputs() {
    $("virtualReference").value = String(state.reference);
    for (const [id, key] of Object.entries(operationInputs)) if (id !== "virtualReference") $(id).value = String(state.params[key]);
  }
  function updateOperationParameter(event) {
    const { id, valueAsNumber: value } = event.currentTarget;
    if (!Number.isFinite(value)) return;
    if (id === "virtualReference") {
      if (Math.abs(value) > 2 * Math.PI) return;
      state.reference = value;
    } else if (id === "pidLimit") {
      if (value < 1 || value > 255) return;
      state.params.pidLimit = value;
    } else {
      if (value < 0) return;
      state.params[operationInputs[id]] = value;
    }
    state.pidIntegral = 0;
    state.pidDerivative = 0;
    state.pidPreviousError = state.reference - state.theta;
    updateDisplay();
  }
  document.querySelectorAll(".operation-grid input").forEach((input) => {
    input.addEventListener("input", updateOperationParameter);
  });
  // Elementos visuais e controles adicionais da interface
  const svgNs = "http://www.w3.org/2000/svg";
  const armOrbit = document.createElementNS(svgNs, "ellipse");
  armOrbit.setAttribute("id", "armOrbit");
  armOrbit.setAttribute("cx", "360");
    armOrbit.setAttribute("cy", "210");
  armOrbit.setAttribute("rx", "150");
  armOrbit.setAttribute("ry", "150");
  armOrbit.setAttribute("fill", "none");
  armOrbit.setAttribute("stroke", "#6ce3bc");
  armOrbit.setAttribute("stroke-width", "1.5");
  armOrbit.setAttribute("stroke-dasharray", "4 6");
  armOrbit.setAttribute("opacity", ".72");


  const svgRoot = document.querySelector(".motor-svg");
  if (svgRoot) {
    svgRoot.insertBefore(armOrbit, $("armGroup"));
  }
  const protocolCaption = document.querySelector("#connection .protocol-box b");
  if (protocolCaption)
    protocolCaption.textContent = "Binário / diagnóstico CSV · 115200 baud";
  const protocolCode = $("protocolExample").querySelector("code");
  protocolCode.textContent =
    "Amostragem do Nano: 2 ms (500 Hz)\nNavegador → Nano: A5 5A | N valores float32 little-endian (N = n_estado configurado em hil.set) | XOR dos 4N bytes\nNano → navegador: U,<PWM inteiro de -255 a +255>\nA quantidade e a ordem dos estados devem corresponder ao vetor recebido no sketch.";
  $("protocolToggle").addEventListener("click", () => {
    const pre = $("protocolExample");
    pre.hidden = !pre.hidden;
    $("protocolToggle").innerHTML = pre.hidden
      ? "Ver formato <span>↗</span>"
      : "Ocultar formato <span>⌃</span>";
  });
  const safetyNote = document.querySelector("#connection .safety-note");
  const diagnostics = document.createElement("div");
  diagnostics.style.cssText =
    "display:grid;grid-template-columns:repeat(5,1fr);gap:5px;margin:0 16px 8px";
  diagnostics.innerHTML =
    '<div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">REF</small><b id="firmwareRef" style="font:9px var(--mono)">—</b></div><div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">THETA₁</small><b id="firmwareTheta" style="font:9px var(--mono)">—</b></div><div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">ENERGIA</small><b id="firmwareEnergy" style="font:9px var(--mono)">—</b></div><div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">ERRO PID</small><b id="firmwareError" style="font:9px var(--mono)">—</b></div><div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">PWM_norma</small><b id="firmwarePwm" style="font:9px var(--mono)">—</b></div>';
  if (safetyNote) safetyNote.before(diagnostics);
  diagnostics.querySelectorAll("small")[2].textContent = "OMEGA";
  const connectionNote = document.querySelector("#connection .safety-note p");
  if (connectionNote)
    connectionNote.textContent = "";
  setText(
    "serialSupport",
    "",
  );
  let edit = false;
  $("paramsToggle").addEventListener("click", () => {
    edit = !edit;
    document
      .querySelectorAll(".param-grid input")
      .forEach((i) => (i.disabled = !edit));
    $("applyParams").disabled = !edit;
    $("paramsToggle").textContent = edit ? "Cancelar" : "Editar";
  });
  $("applyParams").addEventListener("click", () => {
    const parameterMap = {
      armInertia: "armJ",
      motorGain: "motorGain",
      armFriction: "armFriction",
      simulationStep: "simulationStepMs",
    };
    for (const [id, key] of Object.entries(parameterMap)) {
      const input = $(id),
        value = Number(input?.value);
      const isFriction = key === "armFriction";
      const isStep = key === "simulationStepMs";
      const validRange = isStep
        ? value >= 0.01 && value <= 0.5
        : isFriction
          ? value <= 0.1
          : true;
      if (
        Number.isFinite(value) &&
        validRange &&
        (isFriction ? value >= 0 : value > 0)
      ) {
        state.params[key] = value;
        input.value = String(value);
      } else if (input) {
        input.value = String(state.params[key]);
      }
    }
    edit = false;
    document
      .querySelectorAll(".param-grid input")
      .forEach((i) => (i.disabled = true));
    $("applyParams").disabled = true;
    $("paramsToggle").textContent = "Editar";
    updateSimulationStepReadout();
  });
  document.querySelectorAll(".range-btn").forEach((btn) =>
    btn.addEventListener("click", () => {
      document
        .querySelectorAll(".range-btn")
        .forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      state.chartSeconds = Number(btn.dataset.range);
      sample();
    }),
  );
  window.addEventListener("resize", drawChart);
  window.addEventListener("beforeunload", () => {
    state.reading = false;
    state.writer?.releaseLock();
  });
  if (!("serial" in navigator)) {
    setText("serialSupport", "Web Serial indisponível · Chrome/Edge");
  }
  sample();
  updateDisplay();
  updateSimulationStepReadout();
  syncOperationInputs();
})();
