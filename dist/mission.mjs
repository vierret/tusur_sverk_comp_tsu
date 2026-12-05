export const SIZE = 4;
const TARGET_COUNT = 2;
export const COLORS = [
  { title: "Зелёный", hex: "#158053", shades: ["#187c44", "#0c8163"] },
  { title: "Жёлтый", hex: "#d59d22", shades: ["#ca8b20", "#d4ae24"] },
  { title: "Розовый", hex: "#c33871", shades: ["#bf385a", "#c83e8c"] },
  { title: "Синий", hex: "#2b73c4", shades: ["#2765bf", "#2688c6"] },
];

export const DRONE_COLORS = ["#6844bf", "#087970", "#9d570c"];

const searchOrder = Array.from({ length: 16 }, (_, index) => {
  const row = Math.floor(index / SIZE);
  const column = index % SIZE;
  return (SIZE - 1 - row) * SIZE + (row % 2 ? SIZE - 1 - column : column);
});

function neighbors(cell) {
  const column = cell % SIZE;
  return [
    column < SIZE - 1 ? cell + 1 : -1,
    column > 0 ? cell - 1 : -1,
    cell >= SIZE ? cell - SIZE : -1,
    cell < SIZE * (SIZE - 1) ? cell + SIZE : -1,
  ].filter(next => next >= 0);
}

function* formationPaths(formation, blocked) {
  const queue = [{ formation, path: [] }];
  const seen = new Set([formation.join()]);
  for (const step of queue) {
    yield step;
    const [head] = step.formation;
    for (const next of neighbors(head)) {
      if (blocked.includes(next) || step.formation.includes(next)) continue;
      const moved = [next, ...step.formation.slice(0, -1)];
      const key = moved.join();
      if (seen.has(key)) continue;
      seen.add(key);
      queue.push({ formation: moved, path: [...step.path, next] });
    }
  }
}

function paths(formation, blocked) {
  const reachable = new Map();
  for (const { formation: [head], path } of formationPaths(formation, blocked)) {
    if (!reachable.has(head)) reachable.set(head, path);
  }
  return reachable;
}

function rectanglePlan(formation, parked) {
  const rectangles = [[1, 2, 1, 2], [1, 2, 0, 3], [0, 3, 1, 2], [0, 3, 0, 3]];
  const states = [...formationPaths(formation, parked)];
  for (const [top, bottom, left, right] of rectangles) {
    const ring = [];
    for (let col = left; col <= right; col++) ring.push(top * SIZE + col);
    for (let row = top + 1; row <= bottom; row++) ring.push(row * SIZE + right);
    for (let col = right - 1; col >= left; col--) ring.push(bottom * SIZE + col);
    for (let row = bottom - 1; row > top; row--) ring.push(row * SIZE + left);
    if (ring.some(cell => parked.includes(cell))) continue;
    for (const { formation: body, path } of states) {
      const start = ring.indexOf(body[0]);
      if (start === -1) continue;
      for (const direction of [1, -1]) {
        const lap = [];
        let positions = body;
        const steps = ring.length + body.length - 1;
        for (let step = 1; step <= steps; step++) {
          const index = (start + direction * step) % ring.length;
          const cell = ring[(index + ring.length) % ring.length];
          if (positions.includes(cell)) break;
          lap.push(cell);
          positions = [cell, ...positions.slice(0, -1)];
        }
        if (lap.length === steps) return { ring, route: [...path, ...lap] };
      }
    }
  }
  return null;
}

export function rgbHue(red, green, blue) {
  const high = Math.max(red, green, blue);
  const delta = high - Math.min(red, green, blue);
  if (!delta) return null;
  let sector = (red - green) / delta + 4;
  if (high === red) sector = (green - blue) / delta;
  else if (high === green) sector = (blue - red) / delta + 2;
  return (sector * 60 + 360) % 360;
}

export function hexHue(hex) {
  const [red, green, blue] = hex.slice(1).match(/../g).map(channel => parseInt(channel, 16));
  return rgbHue(red, green, blue);
}

export function hueDistance(a, b) {
  const difference = Math.abs(a - b);
  return Math.min(difference, 360 - difference);
}

export function detects(target, detector) {
  if (!target || target.area < detector.area) return false;
  const tone = hexHue(target.hex);
  if (tone === null) return false;
  return detector.colors.some(index => hueDistance(tone, hexHue(COLORS[index].hex)) <= detector.tolerance);
}

function scatterTargets(startCells) {
  const free = searchOrder.filter(cell => !startCells.includes(cell));
  const targets = new Map();
  for (const { hex, shades } of COLORS) {
    const [cell] = free.splice(Math.floor(Math.random() * free.length), 1);
    const variations = [hex, ...shades];
    targets.set(cell, {
      hex: variations[Math.floor(Math.random() * variations.length)],
      area: 18 + Math.floor(Math.random() * 19),
    });
  }
  return targets;
}

export function createMission(config) {
  return {
    positions: config.drones.map(drone => drone.cell),
    trails: config.drones.map(() => []),
    airborne: [false, false, false],
    visited: new Set(),
    found: new Map(),
    rectangle: [],
    phase: "Готово к старту",
  };
}

export function* fly(config, model) {
  const { positions, trails, airborne, visited, found } = model;
  const targets = scatterTargets(positions);
  const label = cell => `ArUco ${String(config.ids[cell]).padStart(2, "0")}`;
  function move(drone, cell) {
    positions[drone] = cell;
    trails[drone].push(cell);
    return { delay: 360 };
  }

  let length = 1;
  let previous = null;
  let rectangleSteps = null;
  let rectangleCompleted = false;
  airborne[0] = true;
  trails[0].push(positions[0]);
  model.phase = "Поиск целей";
  yield { text: `Ведущий взлетел над ${label(positions[0])}.`, delay: 650 };

  while (true) {
    const cell = positions[0];
    if (found.size < TARGET_COUNT && !visited.has(cell) && previous !== null) {
      visited.add(cell);
      const target = targets.get(cell);
      if (detects(target, config.detector)) {
        model.phase = "Подтверждение цели";
        yield { delay: config.detector.frames * 170 };
        found.set(cell, target);
        model.phase = "Висение";
        yield { text: `Квадрат найден на ${label(cell)}. Ведущий завис.`, delay: 750 };
      }
    }

    const previousLength = length;
    if (found.size >= length && length < positions.length) {
      const rendezvous = previous[length - 1];
      const parked = positions.slice(length + 1);
      const occupied = positions.slice(0, length);
      const path = paths([positions[length]], [...occupied, ...parked]).get(rendezvous);
      if (path) {
        model.phase = "Присоединение";
        airborne[length] = true;
        trails[length].push(positions[length]);
        yield { text: `Дрон 0${length + 1} взлетел и направился к ${label(rendezvous)}.`, delay: 500 };
        for (const next of path) yield move(length, next);
        yield { text: `Дрон 0${length + 1} занял ${label(rendezvous)} и вошёл в змейку.`, delay: 450 };
        length += 1;
      } else if (model.phase === "Висение") {
        yield { text: `Путь к ${label(rendezvous)} занят. Следующий дрон ждёт новой цели.`, delay: 600 };
      }
    }

    let next;
    const formation = positions.slice(0, length);
    const parked = positions.slice(length);
    if (found.size === TARGET_COUNT) {
      model.phase = "Прямоугольник вокруг центра";
      if (!rectangleSteps || length !== previousLength) {
        const plan = rectanglePlan(formation, parked);
        if (!plan) {
          model.rectangle = [];
          yield { text: "Свободного маршрута вокруг центра нет. Перехожу к посадке.", delay: 500 };
          break;
        }
        model.rectangle = plan.ring;
        rectangleSteps = plan.route;
        yield { text: "Поиск закончен. Летим по прямоугольнику вокруг центра.", delay: 500 };
      }
      if (!rectangleSteps.length) {
        rectangleCompleted = true;
        break;
      }
      next = rectangleSteps.shift();
    } else {
      model.phase = length > 1 ? "Полёт змейкой" : "Поиск целей";
      const reachable = paths(formation, parked);
      // The start is observed after an actual step, so a discovery has a preceding marker.
      const nextTarget = searchOrder.find(marker => !visited.has(marker) && reachable.get(marker)?.length);
      if (nextTarget === undefined) break;
      next = reachable.get(nextTarget)[0];
    }
    previous = positions.slice(0, length);
    yield move(0, next);
    for (let drone = 1; drone < length; drone += 1) yield move(drone, previous[drone - 1]);
  }

  model.phase = "Завершено";
  airborne.fill(false);
  const missed = SIZE * SIZE - visited.size;
  yield {
    text: `Посадка. Найдено целей: ${found.size}. ` + (found.size === TARGET_COUNT ?
      (rectangleCompleted ? "Круг вокруг центра завершён." : "") :
      (missed ? `Непроверенные метки: ${missed}.` : "Проверены все метки.")),
    delay: 0,
  };
}
