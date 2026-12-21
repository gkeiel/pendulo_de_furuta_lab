(() => {
  "use strict";
  // estado e utilitários de interface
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
    alpha: (-170 * Math.PI) / 180,
    thetaDot: 0,
    alphaDot: 0,
    u: 0,
    virtualController: { reference: 0, limit: 255, kp: 6000, ki: 1000, kd: 1000, kE: 1500, integral: 0, derivative: 0, previousError: 0, filteredVelocity: 0, elapsed: 0 },
    lastCommand: 0,
    lastFrame: 0,
    accumulator: 0,
    stateSendAccumulator: 0,
    lastSample: 0,
    history: [],
    chartSeconds: 10,
    serialBuffer: "",
    params: {
      armRadius: 0.1,
      l: 0.1,
      m: 0.03,
      g: 9.81,
      J: 0.0002,
      armJ: 0.018,
      motorGain: 0.5,
      // atrito viscoso estimado (N·m por rad/s).
      armFriction: 0.001,
      pendulumFriction: 0.0001,
      simulationStepMs: 0.1,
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

  // modelo dinâmico do pêndulo de Furuta
  function accelerations(x) {
    // Coordenadas: theta = braço em torno do eixo vertical; alpha = pêndulo
    // medido da vertical superior (equilíbrio instável alpha=0, como theta_1 do sketch).
    // J, m, l e g seguem os valores declarados no sketch. O r do sketch é a
    // referência angular (0 rad), não o raio geométrico do braço. Ja e torque/PWM
    // não estão no sketch: os defaults abaixo são estimativas editáveis.
    const {
      armRadius,
      l,
      m,
      g,
      J,
      armJ,
      motorGain,
      armFriction,
      pendulumFriction,
    } = state.params;
    // O sketch usa J diretamente em 0,5*J*theta_1_dot²; usamos o mesmo J efetivo.
    const s = Math.sin(x.alpha),
      c = Math.cos(x.alpha),
      pendInertia = J;
    const M11 = armJ + m * armRadius * armRadius + pendInertia * s * s,
      M12 = m * armRadius * l * c,
      M22 = pendInertia;
    const coriolisArm =
      -2 * pendInertia * s * c * x.thetaDot * x.alphaDot -
      m * armRadius * l * s * x.alphaDot * x.alphaDot;
    const coriolisPend = pendInertia * s * c * x.thetaDot * x.thetaDot;
    const gravity = -m * g * l * s;
    const tau = motorGain * clamp(x.u, -1, 1);
    const determinant = Math.max(1e-10, M11 * M22 - M12 * M12);
    // Atrito passivo dissipa energia quando o torque de controle é zero.
    const rhsArm = tau - coriolisArm - armFriction * x.thetaDot,
      rhsPend = -(coriolisPend + gravity) - pendulumFriction * x.alphaDot;
    const thetaDD = (M22 * rhsArm - M12 * rhsPend) / determinant;
    const alphaDD = (M11 * rhsPend - M12 * rhsArm) / determinant;
    return { thetaDD, alphaDD };
  }
  function updateVirtualController(dt) {
    if (state.hilReady) return;
    const controller = state.virtualController;
    const encoder1Map = $("encoder1Map")?.value || "pendulum";
    const inverted = encoder1Map.endsWith("-");
    const theta1 = (inverted ? -1 : 1) * (encoder1Map.startsWith("pendulum") ? state.alpha : state.theta);
    const theta1Dot = (inverted ? -1 : 1) * (encoder1Map.startsWith("pendulum") ? state.alphaDot : state.thetaDot);
    controller.elapsed += dt;
    while (controller.elapsed >= CONTROL_PERIOD - 1e-12) {
      controller.elapsed -= CONTROL_PERIOD;
      controller.filteredVelocity = controller.filteredVelocity * (1 - CONTROL_PERIOD * 10) + theta1Dot * CONTROL_PERIOD * 10;
      let pwm;
      if (theta1 > -0.35 && theta1 < 0.35) {
        const error = controller.reference - theta1;
        const proportional = controller.kp * error;
        controller.integral = clamp(controller.integral + controller.ki * CONTROL_PERIOD * error, -200, 200);
        controller.derivative = (controller.derivative + controller.kd * 10 * (error - controller.previousError)) / (1 + 10 * CONTROL_PERIOD);
        controller.previousError = error;
        pwm = -clamp(proportional + controller.integral + controller.derivative, -controller.limit, controller.limit);
      } else {
        const energy = 0.5 * state.params.J * controller.filteredVelocity ** 2 + state.params.m * state.params.g * state.params.l * (Math.cos(theta1) - 1);
        // O eixo de torque do modelo local tem polaridade oposta à saída PWM do sketch.
        pwm = clamp(controller.kE * energy * controller.filteredVelocity * Math.cos(theta1), -controller.limit, controller.limit);
      }
      state.u = pwm / 255;
    }
  }
  function derivative(x) {
    const a = accelerations(x);
    return {
      theta: x.thetaDot,
      alpha: x.alphaDot,
      thetaDot: a.thetaDD,
      alphaDot: a.alphaDD,
    };
  }
  function add(x, k, h) {
    return {
      theta: x.theta +k.theta*h,
      alpha: x.alpha +k.alpha*h,
      thetaDot: x.thetaDot +k.thetaDot*h,
      alphaDot: x.alphaDot +k.alphaDot*h,
      u: x.u,
    };
  }
  function integrate(dt) {
    // RK4 com saturação do atuador e limites de curso representativos.
    const x = {
      theta: state.theta,
      alpha: state.alpha,
      thetaDot: state.thetaDot,
      alphaDot: state.alphaDot,
      u: state.u,
    };
    const k1 = derivative(x), k2 = derivative(add(x, k1, dt/2)), k3 = derivative(add(x, k2, dt/2)), k4 = derivative(add(x, k3, dt));
    state.theta +=
      (dt*(k1.theta +2*k2.theta +2*k3.theta +k4.theta))/6;
    state.alpha +=
      (dt*(k1.alpha +2*k2.alpha +2*k3.alpha +k4.alpha))/6;
    state.thetaDot +=
      (dt*(k1.thetaDot +2*k2.thetaDot +2*k3.thetaDot +k4.thetaDot))/6;
    state.alphaDot +=
      (dt*(k1.alphaDot +2*k2.alphaDot +2*k3.alphaDot +k4.alphaDot))/6;
    // θ é junta rotativa; α é ângulo do pêndulo em torno da vertical superior.
    // Envolver α mantém o erro do PID coerente ao cruzar ±π sem impor curso fictício.
    state.alpha = wrapAngle(state.alpha);
  }
  // atualização visual e gráfico de telemetria
  function updateDisplay() {
    const thetaRad = state.theta,
      alphaRad = state.alpha,
      thetaForTrack = wrapAngle(state.theta),
      torque = state.params.motorGain * state.u;
    const encoder1Map = $("encoder1Map")?.value || "pendulum";
    // Projeção: a junta J1 gira em torno do eixo vertical central e o braço
    // percorre uma elipse em perspectiva; J2 oscila na ponta do único braço.
    const tipX = 360 + 150 * Math.cos(state.theta),
      tipY = 291 + 25 * Math.sin(state.theta);
    const armIsBehind = tipY < 291;
    $("armGroup").setAttribute("transform", "");
    $("armBeamShadow").setAttribute("d", `M360 297 L${tipX} ${tipY + 6}`);
    $("armBeamShadow").setAttribute("opacity", armIsBehind ? "0.42" : "0.16");
    $("armBeam").setAttribute("d", `M360 291 L${tipX} ${tipY}`);
    $("armBeam").setAttribute("opacity", armIsBehind ? "0.82" : "1");
    $("armTip").setAttribute("cx", String(tipX));
    $("armTip").setAttribute("cy", String(tipY));
    $("armTip").setAttribute("opacity", armIsBehind ? "0.82" : "1");
    $("pendulumGroup").setAttribute(
      "transform",
      `translate(${tipX} ${tipY}) rotate(${(alphaRad * 180) / Math.PI})`,
    );
    const armOrbit = $("armOrbit");
    if (armOrbit)
      armOrbit.setAttribute("stroke-dashoffset", String(-state.simTime * 14));
    setText("thetaRead", `${fmt(thetaRad, 2)} rad`);
    setText("alphaRead", `${fmt(alphaRad, 2)} rad`);
    setText("thetaValue", `${fmt(thetaRad)} rad`);
    setText("alphaValue", `${fmt(alphaRad)} rad`);
    setText("torqueValue", `${fmt(torque, 3)} N·m`);
    setText("thetaSignal", `${fmt(thetaRad)} rad`);
    setText("alphaSignal", `${fmt(alphaRad)} rad`);
    const controlText = state.hilReady || (state.running && !state.hil)
      ? `${fmt(state.u, 3)} u`
      : state.serialPwm !== null
        ? `${fmt(state.serialPwm, 2)}*`
        : "—";
    setText("alphaDotSignal", `${fmt(state.alphaDot)} rad/s`);
    setText("thetaDotSignal", `${fmt(state.thetaDot)} rad/s`);
    setText("controlSignal", controlText);
    setText("torqueSignal", `${fmt(torque, 3)} N·m`);
    const armRow = $("thetaSignal")?.closest(".signal-row"),
      pendulumRow = $("alphaSignal")?.closest(".signal-row");
    setChildText(
      armRow,
      ".signal-name small",
      encoder1Map.startsWith("pendulum") ? "θ₂" : "θ₁",
    );
    setChildText(
      pendulumRow,
      ".signal-name small",
      encoder1Map.startsWith("pendulum")
        ? "θ₁"
        : "θ₂",
    );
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
    $("alphaTrack").style.width =
      `${clamp(50 + (alphaRad / (2 * Math.PI)) * 100, 0, 100)}%`;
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
      alpha: state.alpha,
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
    plot("alpha", "#a2d0c1");
  }
  // Execução, pausa e reinicialização da simulação
  function frame(now) {
    if (!state.running) {
      state.lastFrame = now;
      return;
    }
    if (!state.lastFrame) state.lastFrame = now;
    const elapsed = Math.min(0.05, (now - state.lastFrame) / 1000);
    state.lastFrame = now;
    state.accumulator += elapsed;
    let steps = 0;
    const simulationStep = state.params.simulationStepMs / 1000;
    const maxStepsPerFrame = Math.ceil(0.05 / simulationStep);
    while (state.accumulator >= simulationStep && steps < maxStepsPerFrame) {
      if (!state.hilReady) updateVirtualController(simulationStep);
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
    state.alpha = (-170 * Math.PI) / 180;
    state.thetaDot = 0;
    state.alphaDot = 0;
    state.u = 0;
    state.virtualController.integral = 0;
    state.virtualController.derivative = 0;
    state.virtualController.previousError = 0;
    state.virtualController.filteredVelocity = 0;
    state.virtualController.elapsed = 0;
    state.stateSendAccumulator = 0;
    state.accumulator = 0;
    state.history = [];
    state.lastSample = 0;
    sample();
    updateDisplay();
    setText("systemStatus", "Aguardando");
  }
  // Comunicação serial e protocolo HIL
  function processLine(line) {
    if (line === "HIL_READY") {
      state.hilReady = true;
      state.lastCommand = performance.now();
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
      energy = readField("Energia"),
      error = readField("Erro"),
      pwm = readField("PWM_norma");
    if (ref !== null) {
      setText("firmwareRef", fmt(ref, 2));
      setText("firmwareTheta", fmt(theta1 ?? 0, 3));
      setText("firmwareEnergy", fmt(energy ?? 0, 3));
      setText("firmwareError", fmt(error ?? 0, 3));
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
    // theta_1 e zero na vertical superior, como no offset +pi do encoder do sketch.
    const encoder1Map = $("encoder1Map")?.value || "pendulum";
    const inverted = encoder1Map.endsWith("-");
    const encoder1MapAxis = encoder1Map.startsWith("pendulum")
      ? "pendulum"
      : "arm";
    const encoder1Base =
      encoder1MapAxis === "pendulum" ? state.alpha : state.theta;
    const encoder1dotBase =
      encoder1MapAxis === "pendulum" ? state.alphaDot : state.thetaDot;
    const encoder1 = (inverted ? -1 : 1) * encoder1Base;
    const encoder2 = encoder1MapAxis === "pendulum" ? state.theta : state.alpha;
    const encoder1dot = (inverted ? -1 : 1) * encoder1dotBase;
    const fields = [
      Math.round(encoder1 * 1000),
      Math.round(encoder2 * 1000),
      Math.round(encoder1dot * 100),
    ];
    const packet = new Uint8Array(9);
    packet[0] = 0xa5;
    packet[1] = 0x5a;
    let checksum = 0;
    fields.forEach((value, index) => {
      const bounded = clamp(value, -32768, 32767),
        encoded = bounded < 0 ? bounded + 65536 : bounded,
        lo = encoded & 255,
        hi = encoded >> 8;
      packet[2 + index * 2] = lo;
      packet[3 + index * 2] = hi;
      checksum ^= lo ^ hi;
    });
    packet[8] = checksum;
    await state.writer.write(packet);
  }
  function showSerialError(message) {
    setText("stageHint", message);
    setText("systemStatus", "Falha na comunicação");
  }
  function setConnection(connected) {
    state.hil = connected;
    state.hilReady = false;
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
        "Confira se foi carregado pendulo_invertido_pid.ino e se a serial está em 115200 baud.",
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
  const virtualControllerInputs = {
    virtualReference: "reference",
    pidLimit: "limit",
    pidKp: "kp",
    pidKi: "ki",
    pidKd: "kd",
    pidKE: "kE",
  };
  for (const [id, key] of Object.entries(virtualControllerInputs)) {
    $(id).addEventListener("input", (event) => {
      const value = Number(event.target.value);
      if (!Number.isFinite(value)) return;
      state.virtualController[key] = key === "limit"
        ? clamp(Math.round(value), 1, 255)
        : key === "kE"
          ? Math.max(0, value)
          : value;
    });
  }
  $("runBtn").addEventListener("click", () => setRunning(!state.running));
  $("resetBtn").addEventListener("click", reset);
  $("connectBtn").addEventListener("click", connectSerial);
  // Elementos visuais e controles adicionais da interface
  const svgNs = "http://www.w3.org/2000/svg";
  const armOrbit = document.createElementNS(svgNs, "ellipse");
  armOrbit.setAttribute("id", "armOrbit");
  armOrbit.setAttribute("cx", "360");
    armOrbit.setAttribute("cy", "291");
  armOrbit.setAttribute("rx", "150");
  armOrbit.setAttribute("ry", "25");
  armOrbit.setAttribute("fill", "none");
  armOrbit.setAttribute("stroke", "#6ce3bc");
  armOrbit.setAttribute("stroke-width", "1.5");
  armOrbit.setAttribute("stroke-dasharray", "4 6");
  armOrbit.setAttribute("opacity", ".72");
  const svgRoot = document.querySelector(".furuta-svg");
  if (svgRoot) {
    svgRoot.insertBefore(armOrbit, $("armGroup"));
  }
  const joint1Label = document.querySelector(".axis-label.axis-x");
  if (joint1Label)
    joint1Label.innerHTML = "";
  const joint2Label = document.querySelector(".axis-label.axis-y");
  if (joint2Label)
    joint2Label.innerHTML = "";
  const protocolCaption = document.querySelector("#connection .protocol-box b");
  if (protocolCaption)
    protocolCaption.textContent = "Binário / diagnóstico CSV · 115200 baud";
  const protocolCode = $("protocolExample").querySelector("code");
  protocolCode.textContent =
    "Amostragem do controlador Nano: t_s = 2 ms (500 Hz)\nIntegração da planta: dt = t_s/10 = 0,2 ms (5 kHz)\n\nNavegador → Nano: quadro enviado a cada período de 2 ms (alvo)\nA5 5A | theta_1 (mrad) | theta_2 (mrad) | dtheta_1 (0,01 rad/s) | XOR\n\nNano → navegador a cada período do controlador:\nU,<PWM inteiro de -255 a +255>\n\nDiagnóstico CSV do sketch: 10 Hz";
  $("protocolToggle").addEventListener("click", () => {
    const pre = $("protocolExample");
    pre.hidden = !pre.hidden;
    $("protocolToggle").innerHTML = pre.hidden
      ? "Ver formato <span>↗</span>"
      : "Ocultar formato <span>⌃</span>";
  });
  const mapping = document.createElement("label");
  mapping.style.cssText =
    "display:flex;align-items:center;justify-content:space-between;gap:8px;margin:9px 0 0;color:#879892;font:9px var(--sans)";
  mapping.innerHTML =
    '<span>θ₁</span><select id="encoder1Map" aria-label="Sinal virtual do encoder 1" style="background:#0f171b;color:#c8d8d1;border:1px solid #35433f;border-radius:4px;padding:5px;font:9px var(--sans)"><option value="pendulum">Ângulo do pêndulo α (topo = 0)</option><option value="pendulum-">Ângulo do pêndulo −α</option><option value="arm">Ângulo do braço θ</option><option value="arm-">Ângulo do braço −θ</option></select>';
  const safetyNote = document.querySelector("#connection .safety-note");
  if (safetyNote) safetyNote.before(mapping);
  $("encoder1Map").addEventListener("change", updateDisplay);
  const diagnostics = document.createElement("div");
  diagnostics.style.cssText =
    "display:grid;grid-template-columns:repeat(5,1fr);gap:5px;margin:0 16px 8px";
  diagnostics.innerHTML =
    '<div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">REF</small><b id="firmwareRef" style="font:9px var(--mono)">—</b></div><div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">THETA₁</small><b id="firmwareTheta" style="font:9px var(--mono)">—</b></div><div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">ENERGIA</small><b id="firmwareEnergy" style="font:9px var(--mono)">—</b></div><div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">ERRO PID</small><b id="firmwareError" style="font:9px var(--mono)">—</b></div><div style="border:1px solid #2b373b;border-radius:4px;padding:5px 7px"><small style="display:block;color:#788983;font:7px var(--mono)">PWM_norma</small><b id="firmwarePwm" style="font:9px var(--mono)">—</b></div>';
  if (safetyNote) safetyNote.before(diagnostics);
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
      armLength: "armRadius",
      pendLength: "l",
      pendMass: "m",
      gravity: "g",
      pendInertia: "J",
      armInertia: "armJ",
      motorGain: "motorGain",
      armFriction: "armFriction",
      pendulumFriction: "pendulumFriction",
      simulationStep: "simulationStepMs",
    };
    for (const [id, key] of Object.entries(parameterMap)) {
      const input = $(id),
        value = Number(input?.value);
      const isFriction = key === "armFriction" || key === "pendulumFriction";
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
})();
