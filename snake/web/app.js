"use strict";

const element = id => document.getElementById(id);
const set = (id, value) => { element(id).textContent = value; };
const phaseNames = {
    takeoff: "Взлёт", scan: "Считывание маркера", assemble: "Поиск и сборка",
    figure: "Выполнение фигуры", land: "Возврат и посадка", done: "Миссия завершена",
};
const colors = {
    red: ["Красный", "#ff7373"], yellow: ["Жёлтый", "#ffd86c"], blue: ["Синий", "#6aa5ff"],
};
const clock = seconds => [Math.floor(seconds / 60), seconds % 60]
    .map(value => String(value).padStart(2, "0")).join(":");

function draw(t) {
    const canvas = element("map");
    const ctx = canvas.getContext("2d");
    const pad = 80;
    const step = (canvas.width - 2 * pad) / (t.grid_size - 1);
    const point = ([x, y]) => [pad + x * step, pad + y * step];

    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.font = "17px ui-monospace, monospace";
    ctx.fillStyle = "#a4b0ca";
    ctx.strokeStyle = "#33405b";
    ctx.lineWidth = 1;
    for (let i = 0; i < t.grid_size; i++) {
        const p = pad + i * step;
        ctx.beginPath();
        ctx.moveTo(pad, p);
        ctx.lineTo(canvas.width - pad, p);
        ctx.moveTo(p, pad);
        ctx.lineTo(p, canvas.height - pad);
        ctx.stroke();
        ctx.textAlign = "center";
        ctx.fillText(i, p, pad - 25);
        ctx.fillText(i, pad - 29, p + 5);
    }

    ctx.beginPath();
    t.trail.forEach((cell, index) => {
        if (index === 0) ctx.moveTo(...point(cell));
        else ctx.lineTo(...point(cell));
    });
    ctx.lineWidth = 4;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.strokeStyle = "#589eab";
    ctx.stroke();

    for (const apple of t.apples) {
        const [x, y] = point(apple.cell);
        ctx.fillStyle = colors[apple.color][1];
        ctx.fillRect(x - 23, y - 23, 15, 15);
    }

    for (const drone of [...t.drones].sort((a, b) => a.z_m - b.z_m)) {
        const [x, y] = point(drone.cell);
        ctx.fillStyle = drone.id === 1 ? "#76efd0" : "#aab2ff";
        ctx.strokeStyle = ctx.fillStyle;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(x, y, 13, 0, Math.PI * 2);
        if (drone.z_m > 0) ctx.fill();
        else ctx.stroke();
        if (drone.z_m > 0) ctx.fillStyle = "#101523";
        ctx.textAlign = "center";
        ctx.fillText(drone.id, x, y + 6);
    }
}

function rows(id, items) {
    const list = element(id);
    list.replaceChildren(...items.map(([label, value, color]) => {
        const row = document.createElement("li");
        const name = document.createElement("span");
        const data = document.createElement("span");
        if (color) {
            const dot = document.createElement("i");
            dot.style.backgroundColor = color;
            name.append(dot);
        }
        name.append(label);
        data.textContent = value;
        row.append(name, data);
        return row;
    }));
}

function render(t) {
    set("clock", clock(t.time_s));
    set("phase", phaseNames[t.phase]);
    set("event", t.event);
    set("grid", `${t.grid_size} × ${t.grid_size} · шаг ${t.step_m} м`);
    set("marker", t.marker_id === null ? "—" : `${t.marker_id} · ${t.figure}`);
    set("chain", t.chain.join(" → ") || "—");
    set("distances", t.distances_m.map((d, i) =>
        `${t.chain[i]}–${t.chain[i + 1]}: ${d.toFixed(2)} м`).join(" · ") || "—");
    set("count", t.apples.length);
    rows("drones", t.drones.map(d =>
        [d.role, `(${d.cell.join(", ")}) · ${d.z_m.toFixed(1)} м`, d.id === 1 ? "#76efd0" : "#aab2ff"]));
    rows("apples", t.apples.map(a =>
        [colors[a.color][0], `(${a.cell.join(", ")}) · ${clock(a.detected_s)}`, colors[a.color][1]]));
    draw(t);
}

async function refresh() {
    try {
        const response = await fetch("/telemetry", { cache: "no-store", signal: AbortSignal.timeout(1000) });
        if (!response.ok) throw new Error(response.status);
        const t = await response.json();
        render(t);
        set("connection", "Телеметрия подключена");
    } catch {
        set("connection", "Телеметрия недоступна · показан последний кадр");
    }
    setTimeout(refresh, 400);
}

refresh();
