export function mountFlight(config, onState) {
  const $ = selector => document.querySelector(selector);
  const dialog = $("#flight-dialog");
  const radioDialog = $("#radio-dialog");
  const radioList = $("#radio-events");
  const radioListen = $("#radio-listen");
  const start = $("#flight-open");
  const land = $("#flight-land");
  const label = $("#flight-status");
  const detectButton = $("#detection-watch");
  const detectResult = $("#detection-result");
  const detectLabel = $("#detection-label");
  const detectDetail = $("#detection-detail");
  let state = null;
  let requestId = 0;
  let appliedId = 0;
  let radioCount = -1;
  let pending = false;
  let checking = false;
  let detectError = "";

  function setText(element, text) {
    if (element.textContent !== text) element.textContent = text;
  }

  function drawDetection() {
    const leader = config.drones[0];
    const watching = state?.active && state.operation === "detect";
    const inFlight = state?.active && state.operation === "flight";
    const result = state?.detection?.ip === leader.ip ? state.detection : null;
    detectButton.disabled = !state || (!watching && (state.active || leader.mode !== "real" || !leader.ip));
    setText(detectButton, watching ? "Остановить проверку" : "Проверить детекцию");
    detectResult.classList.toggle("has-target", result?.present === true);
    if (result?.color) detectResult.style.setProperty("--detected-color", result.color);
    else detectResult.style.removeProperty("--detected-color");
    if (result) {
      setText(detectLabel, result.present ? "Цель есть под ведущим" : "Цели нет под ведущим");
      setText(detectDetail, result.present ? `Пятно занимает ${result.area.toLocaleString("ru-RU")}% кадра.` : "Кадр обработан на борту.");
    } else {
      setText(detectLabel, watching || inFlight ? "Жду данные с ведущего" : "Нет данных с ведущего");
      setText(detectDetail, detectError || (state?.operation === "detect" ? state.message :
        inFlight ? "Результат появится после проверки метки." : "Примените цвет для проверки."));
    }
  }

  async function request(data) {
    const response = await fetch("/api/flight", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(data),
      signal: AbortSignal.timeout(3500),
    });
    if (response.status === 404) throw new Error("Перезапустите локальный сервер, чтобы включить полёт.");
    const result = await response.json();
    if (!response.ok) throw new Error(result.message || "Команда не принята.");
    return result;
  }

  function draw() {
    const blocking = state?.active && state.operation !== "detect";
    start.disabled = !state || blocking || config.drones[0].mode !== "real" || !config.drones[0].ip;
    land.disabled = !state?.active || state.operation !== "flight";
    if (state && (state.operation === "check" || state.operation === "flight")) setText(label, state.message);
    dialog.querySelectorAll('button[type="submit"]').forEach(button => { button.disabled = pending || Boolean(blocking); });
    if (dialog.open && checking && state?.operation === "check") {
      $("#flight-check-status").textContent = state.message;
    }

    const listening = state?.active && state.operation === "listen";
    const physical = config.drones.some(drone => drone.mode === "real" && drone.ip);
    radioListen.disabled = !state || (!listening && (state.active || !physical));
    radioListen.textContent = listening ? "Остановить прослушивание" : "Слушать";
    $("#radio-status").textContent = state?.operation === "listen" ? state.message :
      state?.active ? "Сообщения текущей миссии" : "Общение подключённых физических дронов";
    drawDetection();
    if (!state || state.radio_count === radioCount) return;
    radioCount = state.radio_count;
    const events = (state.radio_log || []).map(event => {
      const item = document.createElement("li");
      const time = document.createElement("time");
      time.textContent = event.time;
      const route = document.createElement("strong");
      const own = `ID ${event.board ?? "?"}`;
      const peer = event.peer == null || event.peer === 255 ? "всем" : `ID ${event.peer}`;
      route.textContent = event.direction === "rx" ? `${peer} → ${own}` : `${own} → ${peer}`;
      const text = document.createElement("span");
      text.textContent = event.message;
      const delivery = document.createElement("small");
      delivery.textContent = event.delivery;
      item.append(time, route, text, delivery);
      return item;
    });
    if (!events.length) {
      const empty = document.createElement("li");
      empty.textContent = "Пока нет сообщений";
      events.push(empty);
    }
    const atBottom = radioList.scrollHeight - radioList.scrollTop - radioList.clientHeight < 32;
    radioList.replaceChildren(...events);
    if (atBottom) radioList.scrollTop = radioList.scrollHeight;
  }

  async function update(data) {
    const id = ++requestId;
    const next = await request(data);
    if (id >= appliedId) {
      appliedId = id;
      state = next;
      draw();
      onState(state);
    }
    return next;
  }

  async function poll() {
    const initialRequest = requestId;
    try {
      await update({ action: "status" });
    } catch (error) {
      if (requestId === initialRequest + 1) {
        state = null;
        label.textContent = error.message;
        draw();
      }
    }
    setTimeout(poll, state?.active ? 450 : 1200);
  }

  async function stopDetection() {
    let response = await update({ action: "stop_detect" });
    const end = performance.now() + 10000;
    while (response.active && response.operation === "detect" && performance.now() < end) {
      await new Promise(resolve => setTimeout(resolve, 300));
      response = await update({ action: "status" });
    }
    if (response.active && response.operation === "detect") {
      throw new Error("Проверка детекции ещё останавливается.");
    }
  }

  async function startDetection(address) {
    detectError = "";
    if (state?.active && state.operation === "detect" && state.detector_ip !== address) await stopDetection();
    return update({ action: "detect", ip: address });
  }

  start.addEventListener("click", () => {
    const { ip, cell } = config.drones[0];
    const marker = String(config.ids[cell]).padStart(2, "0");
    const wing = config.drones[1];
    $("#flight-board").textContent = `${ip} · старт ArUco ${marker}` +
      (wing.mode === "real" ? ` · ведомый ${wing.ip || "без IP"}` : "");
    $("#flight-confirm").checked = false;
    $("#flight-form-error").textContent = "";
    $("#flight-check-status").textContent = "";
    checking = false;
    dialog.showModal();
  });
  $("#flight-close").addEventListener("click", () => dialog.close());
  $("#radio-open").addEventListener("click", () => {
    radioDialog.showModal();
    radioList.scrollTop = radioList.scrollHeight;
  });
  $("#radio-close").addEventListener("click", () => radioDialog.close());
  detectButton.addEventListener("click", async () => {
    detectError = "";
    detectButton.disabled = true;
    try {
      if (state?.active && state.operation === "detect") await stopDetection();
      else await startDetection(config.drones[0].ip);
    } catch (error) {
      detectError = error.message;
    } finally {
      drawDetection();
    }
  });
  radioListen.addEventListener("click", async () => {
    try {
      if (state?.active && state.operation === "listen") await update({ action: "stop_listen" });
      else {
        const ips = config.drones.filter(drone => drone.mode === "real").map(drone => drone.ip);
        await update({ action: "listen", ips });
      }
    } catch (error) {
      $("#radio-status").textContent = error.message;
    }
  });
  land.addEventListener("click", async () => {
    try {
      await update({ action: "land" });
    } catch (error) {
      label.textContent = error.message;
    }
  });
  $("#flight-form").addEventListener("submit", async event => {
    event.preventDefault();
    const action = event.submitter.value;
    $("#flight-form-error").textContent = "";
    const confirmed = $("#flight-confirm").checked;
    if (config.ids.some((id, index) => id !== index) || config.spacing.some(step => step !== 1) ||
        config.origin.some(value => value !== -1.5)) {
      $("#flight-form-error").textContent = "Для реального полёта загрузите TUSUR 4 × 4 в настройках карты.";
      return;
    }
    if (action === "start" && !confirmed) {
      $("#flight-form-error").textContent = "Подтвердите стартовую позицию и свободную зону.";
      return;
    }
    const leader = config.drones[0];
    const wing = config.drones[1];
    pending = true;
    checking = action === "check";
    draw();
    try {
      if (state?.active && state.operation === "detect") await stopDetection();
      await update({
        action, confirmed, ip: leader.ip,
        start: config.ids[leader.cell],
        blocked: config.drones.slice(1).filter(drone => drone.mode === "real").map(drone => config.ids[drone.cell]),
        layout: config.drones.map(drone => ({ marker: config.ids[drone.cell], real: drone.mode === "real" })),
        wing_ip: wing.mode === "real" ? wing.ip : null,
        height: $("#flight-height").valueAsNumber,
        speed: $("#flight-speed").valueAsNumber,
      });
      if (action === "start") dialog.close();
    } catch (error) {
      $("#flight-form-error").textContent = error.message;
    } finally {
      pending = false;
      draw();
    }
  });

  poll();
  return { startDetection };
}
