import { COLORS, DRONE_COLORS, SIZE, createMission, fly } from "./mission.mjs";
import { parseArucoMap } from "./aruco.mjs";
import { mountFlight } from "./flight.mjs";
import { mountProfile } from "./profile.mjs";

const $ = selector => document.querySelector(selector);
const roles = ["Ведущий", "Ведомый 1", "Ведомый 2"];
const number = value => String(value).padStart(2, "0");
const coordinate = new Intl.NumberFormat("ru", { maximumFractionDigits: 3 });
const storageKey = "obrik-snake-v1";
const defaults = {
  ids: Array.from({ length: 16 }, (_, index) => index),
  origin: [-1.5, -1.5],
  spacing: [1, 1],
  drones: [
    { mode: "real", ip: "192.168.1.16", cell: 12 },
    { mode: "sim", ip: "192.168.1.19", cell: 15 },
    { mode: "sim", ip: "192.168.1.30", cell: 3 },
  ],
  detector: { colors: [0, 1, 2], tolerance: 18, area: 0.5, frames: 3 },
};

function load() {
  try {
    const stored = JSON.parse(localStorage.getItem(storageKey));
    if (stored && typeof stored === "object") {
      delete stored.targets;
      for (const slot of [1, 2]) {
        if (stored.drones?.[slot] && !stored.drones[slot].ip) stored.drones[slot].ip = defaults.drones[slot].ip;
      }
      if (stored.ids?.length === 16 && stored.ids.every((id, index) => id === index) &&
          stored.origin?.length === 2 && stored.origin.every(value => value === 0) &&
          stored.spacing?.length === 2 && stored.spacing.every(value => value === 0.5)) {
        stored.origin = [...defaults.origin];
        stored.spacing = [...defaults.spacing];
      }
      return stored;
    }
  } catch {
    // The panel is usable when browser storage is disabled.
  }
  return structuredClone(defaults);
}

const config = load();
const detectorProfile = mountProfile($(".detector"), config.detector, save, address => flight.startDetection(address));
function save() {
  try {
    localStorage.setItem(storageKey, JSON.stringify(config));
  } catch {
    // Keep using the current layout in this tab.
  }
}

let selected = 0;
let model = createMission(config);
let mission = null;
let realFlightActive = false;
let realRun = 0;
let realEvents = 0;
let timeout;
let stepDeadline;
let remainingDelay;
let paused = false;
let finished = false;
let dialogMap;
let mapRead = 0;
let checkInProgress = false;
let repeatCheck = false;
let statuses = {};

const cells = Array.from({ length: 16 }, (_, index) => {
  const cell = document.createElement("button");
  cell.type = "button";
  cell.className = "cell";
  cell.innerHTML = '<span class="marker-icon" aria-hidden="true"></span><span class="marker-id"></span><span class="target-icon" hidden></span>';
  cell.addEventListener("click", () => editCell(index));
  $("#cells").append(cell);
  return cell;
});

const tokens = config.drones.map((_, index) => {
  const token = document.createElement("div");
  token.className = "token";
  token.style.setProperty("--drone", DRONE_COLORS[index]);
  token.innerHTML = `<span class="rotor-icon" aria-hidden="true"></span><span>${number(index + 1)}</span>`;
  $("#fleet-layer").append(token);
  return token;
});

function xy(cell) {
  return [cell % SIZE, SIZE - 1 - Math.floor(cell / SIZE)];
}

function physicalCoords(cell) {
  return xy(cell).map((value, axis) => coordinate.format(config.origin[axis] + value * config.spacing[axis]));
}

function markerName(cell) {
  return `ArUco ${number(config.ids[cell])}`;
}

function drawTrails() {
  const canvas = $("#trails");
  const rect = canvas.getBoundingClientRect();
  const scale = window.devicePixelRatio || 1;
  canvas.width = Math.round(rect.width * scale);
  canvas.height = Math.round(rect.height * scale);
  const ctx = canvas.getContext("2d");
  ctx.scale(scale, scale);
  if (model.rectangle.length) {
    ctx.strokeStyle = "#08797065";
    ctx.lineWidth = 8;
    ctx.beginPath();
    for (const cell of model.rectangle) {
      ctx.lineTo((cell % SIZE + 0.5) * rect.width / SIZE,
        (Math.floor(cell / SIZE) + 0.5) * rect.height / SIZE);
    }
    ctx.closePath();
    ctx.stroke();
  }
  ctx.lineWidth = 2;
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  const recent = model.trails[0].slice(-30);
  ctx.strokeStyle = "#6844bfc0";
  ctx.setLineDash([5, 6]);
  ctx.beginPath();
  for (const cell of recent) {
    const [column, row] = xy(cell);
    ctx.lineTo((column + 0.5) * rect.width / SIZE, (SIZE - row - 0.5) * rect.height / SIZE);
  }
  ctx.stroke();
}

function renderMap() {
  const [dx, dy] = config.spacing.map(value => coordinate.format(value));
  const latest = [...model.found].at(-1);
  renderDiscovery(latest);
  $("#rectangle-key").hidden = !model.rectangle.length;
  $("#map-caption").textContent = dx === dy ?
    `4 × 4 метки · шаг ${dx} м` : `4 × 4 метки · шаг ${dx} × ${dy} м`;
  $("#axis-x").replaceChildren(...Array.from({ length: 4 }, (_, column) => axisLabel(physicalCoords(column)[0])));
  $("#axis-y").replaceChildren(...Array.from({ length: 4 }, (_, row) => axisLabel(physicalCoords(row * SIZE)[1])));
  for (const [index, cell] of cells.entries()) {
    const target = model.found.get(index);
    const occupant = model.positions.findIndex((position, drone) => position === index && model.visible?.[drone] !== false);
    const [x, y] = physicalCoords(index);
    const name = markerName(index);
    cell.querySelector(".marker-id").textContent = name;
    cell.setAttribute("aria-label", `${name}, X ${x} м, Y ${y} м${occupant >= 0 ? `, дрон ${occupant + 1}` : ""}${target ? ", найдена цветная цель" : ""}`);
    cell.classList.toggle("visited", model.visited.has(index));
    cell.classList.toggle("occupied", occupant >= 0);
    cell.classList.toggle("detected", Boolean(target));
    cell.classList.toggle("latest-detection", latest?.[0] === index);
    cell.classList.toggle("chosen", !mission && !realFlightActive && occupant === selected);
    cell.disabled = Boolean(mission || realFlightActive);
    const square = cell.querySelector(".target-icon");
    square.hidden = !target;
    if (target) {
      cell.style.setProperty("--target", target.hex);
      square.title = target.area === undefined ? "Найдена цветная цель" : `Найден квадрат · площадь ${target.area}% кадра`;
    } else {
      cell.style.removeProperty("--target");
      square.removeAttribute("title");
    }
  }

  tokens.forEach((token, index) => {
    const [column, row] = xy(model.positions[index]);
    token.style.left = `${(column + 0.5) * 25}%`;
    token.style.top = `${(SIZE - row - 0.5) * 25}%`;
    token.classList.toggle("flying", model.airborne[index]);
    token.classList.toggle("physical", config.drones[index].mode === "real" && !mission && !finished);
    token.classList.toggle("virtual-flight", model.layout?.[index]?.real === false);
    token.hidden = model.visible?.[index] === false;
  });
  document.querySelectorAll(".drone-location").forEach((label, index) => {
    label.textContent = model.visible?.[index] === false ? "Ожидает" : markerName(model.positions[index]);
  });
  drawTrails();
}

function renderDiscovery(latest) {
  const indicator = $("#map-discovery");
  const title = $("#discovery-title");
  const marker = $("#discovery-marker");
  const count = $("#discovery-count");
  const detected = Boolean(latest);
  const caption = detected ? "Ведущий обнаружил цель" : "Цели ещё не найдены";
  const place = detected ? markerName(latest[0]) : "";
  const total = detected ? `Найдено ${model.found.size}` : "";

  indicator.classList.toggle("has-found", detected);
  if (latest) indicator.style.setProperty("--target", latest[1].hex);
  else indicator.style.removeProperty("--target");

  if (title.textContent !== caption) title.textContent = caption;
  if (marker.textContent !== place) marker.textContent = place;
  if (count.textContent !== total) count.textContent = total;
  marker.hidden = !detected;
  count.hidden = !detected;
}

function axisLabel(value) {
  const span = document.createElement("span");
  span.textContent = value;
  return span;
}

$("#map-options").innerHTML = roles.map((role, index) =>
  `<button type="button" class="pick" data-drone="${index}" aria-label="Дрон ${index + 1}, ${role}" title="${role}" style="--drone:${DRONE_COLORS[index]}">${number(index + 1)}</button>`
).join("");

function renderPlacement() {
  document.querySelectorAll("[data-drone]").forEach((button, index) => {
    button.classList.toggle("picked", index === selected);
    button.setAttribute("aria-pressed", index === selected);
  });
  updateHint();
}

function updateHint(message) {
  $("#map-hint").textContent = message || `Выберите метку для дрона ${number(selected + 1)}.`;
}

function editCell(index) {
  if (mission || realFlightActive) return;
  if (config.drones.some((drone, i) => i !== selected && drone.cell === index)) {
    updateHint("Эта метка уже занята другим дроном.");
    return;
  }
  config.drones[selected].cell = index;
  save();
  resetMission();
}

$("#map-options").addEventListener("click", event => {
  const pick = event.target.closest("[data-drone]");
  if (!pick) return;
  selected = Number(pick.dataset.drone);
  renderPlacement();
  renderMap();
});

function renderDrones() {
  $("#drone-list").innerHTML = config.drones.map((drone, index) => `
    <article class="drone-card" style="--drone:${DRONE_COLORS[index]}">
      <div class="drone-head">
        <span class="drone-symbol"><span class="rotor-icon" aria-hidden="true"></span></span>
        <div><h3>Дрон ${number(index + 1)}</h3><span class="role">${roles[index]}</span></div>
        <span class="status" id="status-${index}"></span>
      </div>
      <div class="drone-fields">
        <select data-mode="${index}" aria-label="Режим дрона ${index + 1}">
          <option value="real" ${drone.mode === "real" ? "selected" : ""}>Физический</option>
          <option value="sim" ${drone.mode === "sim" ? "selected" : ""}>Симуляция</option>
        </select>
        <input data-ip="${index}" type="text" inputmode="decimal" spellcheck="false" autocomplete="off" maxlength="15" placeholder="IPv4" aria-label="IP дрона ${index + 1}">
      </div>
      <div class="drone-foot"><span>Позиция <b class="drone-location"></b></span><a id="link-${index}" target="_blank" rel="noopener noreferrer" hidden>Веб-панель</a></div>
    </article>
  `).join("");
  config.drones.forEach((drone, index) => { $(`[data-ip="${index}"]`).value = drone.ip; });
  renderNetwork();
  renderControls();
  renderMap();
}

function isLan(ip) {
  if (!/^(?:0|[1-9]\d{0,2})(?:\.(?:0|[1-9]\d{0,2})){3}$/.test(ip)) return false;
  const [a, b, c, d] = ip.split(".").map(Number);
  return Math.max(a, b, c, d) <= 255 && (a === 10 || (a === 172 && b >= 16 && b <= 31) || (a === 192 && b === 168));
}

const statusLabels = {
  online: "В сети", offline: "Нет ответа", error: "Нет сервера", invalid: "Неверный IP",
  tcp_only: "TCP доступен", restricted: "Доступ закрыт", unknown: "Проверка…",
  sim: "Симуляция", unset: "Укажите IP", duplicate: "IP повторяется",
};

const statusDetails = {
  tcp_only: "TCP-соединение на порту 80 открыто, HTTP-ответ не получен",
  offline: "Не удалось открыть TCP-соединение на порту 80",
};

function renderNetwork() {
  const physical = config.drones.filter(drone => drone.mode === "real");
  const leader = config.drones[0];
  const address = leader.mode === "real" && isLan(leader.ip) ? leader.ip : null;
  detectorProfile.configure(address);
  $("#real-count").value = physical.length;
  $("#fleet-summary").textContent = `${physical.length} физических · ${3 - physical.length} виртуальных`;
  $("#refresh").disabled = checkInProgress || !physical.some(drone => isLan(drone.ip));
  for (const [index, drone] of config.drones.entries()) {
    const badge = $(`#status-${index}`);
    const hostLink = $(`#link-${index}`);
    const input = $(`[data-ip="${index}"]`);
    const valid = isLan(drone.ip);
    const duplicate = physical.filter(peer => peer.ip === drone.ip).length > 1;
    let state = statuses[drone.ip]?.state || "unknown";
    if (drone.mode === "sim") state = "sim";
    else if (!drone.ip) state = "unset";
    else if (!valid) state = "invalid";
    else if (duplicate) state = "duplicate";
    badge.className = `status ${state}`;
    badge.textContent = statusLabels[state];
    badge.title = state === "online" ? `HTTP ${statuses[drone.ip].http} · ${statuses[drone.ip].ms} мс` :
      statusDetails[state] || statusLabels[state];
    input.disabled = drone.mode === "sim";
    input.setAttribute("aria-invalid", state === "invalid" || state === "duplicate");
    hostLink.hidden = drone.mode === "sim" || !valid;
    if (valid) hostLink.href = `http://${drone.ip}/`;
    else hostLink.removeAttribute("href");
  }
}

async function checkNetwork() {
  if (checkInProgress) {
    repeatCheck = true;
    return;
  }
  const ips = [...new Set(config.drones.filter(drone => drone.mode === "real")
    .map(drone => drone.ip).filter(isLan))];
  if (!ips.length) {
    renderNetwork();
    return;
  }
  checkInProgress = true;
  renderNetwork();
  try {
    const response = await fetch("/api/status", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ ips }),
      signal: AbortSignal.timeout(4500),
    });
    if (!response.ok) throw new Error("Status service unavailable");
    statuses = (await response.json()).results;
  } catch {
    statuses = Object.fromEntries(ips.map(ip => [ip, { state: "error" }]));
  } finally {
    checkInProgress = false;
    renderNetwork();
    if (repeatCheck) {
      repeatCheck = false;
      checkNetwork();
    }
  }
}

$("#refresh").addEventListener("click", checkNetwork);
$("#real-count").addEventListener("change", event => {
  const count = Number(event.target.value);
  config.drones.forEach((drone, index) => { drone.mode = index < count ? "real" : "sim"; });
  save();
  renderDrones();
  checkNetwork();
});
$("#drone-list").addEventListener("change", event => {
  const { mode, ip } = event.target.dataset;
  if (mode !== undefined) config.drones[Number(mode)].mode = event.target.value;
  if (ip !== undefined) {
    const value = event.target.value.trim();
    config.drones[Number(ip)].ip = value;
    event.target.value = value;
  }
  save();
  renderNetwork();
  renderMap();
  checkNetwork();
});
$("#drone-list").addEventListener("keydown", event => {
  if (event.key === "Enter" && event.target.matches("[data-ip]")) event.target.blur();
});

$("#colors").innerHTML = COLORS.map((color, index) => `
  <label class="color-chip" style="--swatch:${color.hex}">
    <input type="checkbox" value="${index}" ${config.detector.colors.includes(index) ? "checked" : ""}>
    <span class="swatch"></span><span>${color.title}</span>
  </label>
`).join("");
$("#colors").addEventListener("change", () => {
  config.detector.colors = [...$("#colors").querySelectorAll(":checked")].map(input => Number(input.value));
  save();
});

function fillDialog(map) {
  $("#ids").value = Array.from({ length: SIZE }, (_, row) =>
    map.ids.slice(row * SIZE, (row + 1) * SIZE).join(" ")
  ).join("\n");
  $("#spacing-x").value = Number(map.spacing[0].toFixed(6));
  $("#spacing-y").value = Number(map.spacing[1].toFixed(6));
  dialogMap = map;
}

$("#map-settings").addEventListener("click", () => {
  fillDialog(config);
  $("#map-file").value = "";
  $("#form-error").textContent = "";
  $("#map-dialog").showModal();
});
$("#cancel-map").addEventListener("click", () => $("#map-dialog").close());
$("#map-dialog").addEventListener("close", () => { mapRead += 1; });

async function loadMap(readText) {
  const request = ++mapRead;
  try {
    const map = parseArucoMap(await readText());
    if (!$("#map-dialog").open || request !== mapRead) return;
    fillDialog(map);
    $("#form-error").textContent = "";
  } catch (error) {
    if ($("#map-dialog").open && request === mapRead) $("#form-error").textContent = error.message;
  }
}

$("#map-file").addEventListener("change", event => {
  const file = event.target.files[0];
  if (!file) return;
  loadMap(() => {
    if (file.size > 65536) throw new Error("Выберите текстовый файл карты размером до 64 КБ.");
    return file.text();
  });
});
$("#load-tusur").addEventListener("click", () => {
  $("#map-file").value = "";
  loadMap(async () => {
    const response = await fetch("/maps/TUSUR.txt");
    if (!response.ok) throw new Error("Не удалось загрузить карту TUSUR.");
    return response.text();
  });
});
$("#map-form").addEventListener("submit", event => {
  event.preventDefault();
  const rows = $("#ids").value.trim().split(/\r?\n/).map(row => row.trim().split(/[\s,]+/));
  const values = rows.flat();
  const ids = values.map(Number);
  if (rows.length !== 4 || rows.some(row => row.length !== 4) ||
      !values.every(value => /^\d+$/.test(value)) || !ids.every(Number.isSafeInteger) ||
      new Set(ids).size !== 16) {
    $("#form-error").textContent = "Введите четыре строки по четыре уникальных целых ID.";
    return;
  }
  config.ids = ids;
  config.origin = [...dialogMap.origin];
  config.spacing = [$("#spacing-x").valueAsNumber, $("#spacing-y").valueAsNumber];
  save();
  $("#map-dialog").close();
  resetMission();
});

function appendEvent(message) {
  const item = document.createElement("li");
  const timestamp = document.createElement("time");
  timestamp.textContent = new Date().toLocaleTimeString("ru-RU");
  const text = document.createElement("span");
  text.textContent = message;
  item.append(timestamp, text);
  $("#events").prepend(item);
}

function renderControls() {
  const active = Boolean(mission);
  $("#run").textContent = active ? (paused ? "Продолжить" : "Пауза") : "Запустить симуляцию";
  $("#run").disabled = realFlightActive;
  $("#reset").disabled = realFlightActive;
  $("#mission-phase").textContent = paused ? "Пауза" : model.phase;
  $("#mission-phase").classList.toggle("running", (active && !paused) || realFlightActive);
  $("#mission-phase").classList.toggle("failed", Boolean(model.failed));
  document.querySelectorAll("#map-settings, .map-tools button, .detector input").forEach(control => {
    control.disabled = active || realFlightActive;
  });
  detectorProfile.setLocked(realFlightActive || active);
}

function renderRealFlight(state) {
  if (!state.layout?.length || (state.run === realRun && state.events.length === realEvents && state.active === realFlightActive)) return;
  if (state.run !== realRun) {
    realRun = state.run;
    realEvents = 0;
    clearTimeout(timeout);
    mission = null;
    paused = false;
    finished = false;
    model = createMission(config);
    model.layout = state.layout;
    model.positions = state.layout.map(drone => config.ids.indexOf(drone.marker));
    model.visible = state.layout.map(drone => drone.real);
    $("#events").replaceChildren();
    updateHint("Позиции обновляются после подтверждения прибытия на метку.");
  }
  for (const event of state.events.slice(realEvents)) {
    const cell = config.ids.indexOf(event.marker);
    if (event.arrived && cell !== -1) {
      model.positions[event.slot] = cell;
      model.trails[event.slot].push(cell);
      model.airborne[event.slot] = true;
      model.visible[event.slot] = true;
      if (event.slot === 0 && event.phase === "search") model.visited.add(cell);
    }
    if (event.slot === 0 && Array.isArray(event.rectangle)) {
      const rectangle = event.rectangle.map(marker => config.ids.indexOf(marker));
      model.rectangle = rectangle.includes(-1) ? [] : rectangle;
    }
    const color = typeof event.color === "string" && /^#[a-f0-9]{6}$/i.test(event.color)
      ? event.color : COLORS[event.color]?.hex;
    if (cell !== -1 && color) {
      model.found.set(cell, { hex: color });
    }
    if (event.phase === "done") model.airborne[event.slot] = false;
    if (event.phase !== "trail" || event.message.includes("присоединился")) appendEvent(event.message);
  }
  realEvents = state.events.length;
  realFlightActive = state.active;
  const interrupted = state.events.some(event => event.phase === "stopping" || event.phase === "error");
  model.failed = !state.active && interrupted;
  if (!state.active && !state.events.some(event => event.phase === "error")) model.airborne.fill(false);
  if (state.active) {
    model.phase = { connect: "Подключение", check: "Предполётная проверка", takeoff: "Взлёт",
      localize: "Переход к карте", stopping: "Миссия прервана", land: "Посадка",
      rectangle: "Прямоугольник вокруг центра", rectangle_move: "Прямоугольник вокруг центра",
      rectangle_unavailable: "Нет свободного контура" }[state.phase] ??
      (model.rectangle.length ? "Прямоугольник вокруг центра" : "Реальный полёт");
  } else if (model.failed) {
    model.phase = state.events.some(event => event.phase === "localize") ? "Полёт прерван" : "Взлёт не подтверждён";
  } else {
    model.phase = "Полёт завершён";
  }
  renderMap();
  renderControls();
}

function tick() {
  const step = mission.next();
  if (step.done) {
    mission = null;
    finished = true;
  } else if (step.value.text) appendEvent(step.value.text);
  renderMap();
  renderControls();
  if (mission) scheduleStep(step.value.delay);
}

function scheduleStep(delay) {
  stepDeadline = performance.now() + delay;
  timeout = setTimeout(tick, delay);
}

function resetMission() {
  clearTimeout(timeout);
  mission = null;
  paused = false;
  finished = false;
  model = createMission(config);
  $("#events").replaceChildren();
  appendEvent("Симуляция готова к запуску.");
  renderMap();
  renderControls();
  updateHint();
}

$("#run").addEventListener("click", () => {
  if (mission) {
    if (paused) {
      paused = false;
      scheduleStep(remainingDelay);
      renderControls();
    } else {
      clearTimeout(timeout);
      remainingDelay = Math.max(0, stepDeadline - performance.now());
      paused = true;
      renderControls();
    }
    return;
  }
  resetMission();
  mission = fly(structuredClone(config), model);
  updateHint("Квадраты появятся на карте после обнаружения.");
  tick();
});
$("#reset").addEventListener("click", resetMission);

renderDrones();
renderPlacement();
resetMission();
const flight = mountFlight(config, renderRealFlight);
checkNetwork();
setInterval(checkNetwork, 5000);
new ResizeObserver(drawTrails).observe($(".arena"));
