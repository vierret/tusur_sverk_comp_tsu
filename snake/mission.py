"""Дискретная модель миссии. Все состояния относятся к симуляции."""
from collections import deque
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from typing import TypeVar

from .field import FIGURES, Cell, Field
from .vision import Observation

State = TypeVar("State")
ASSEMBLY_LIMIT_S = 180
MISSION_LIMIT_S = 600


def shortest_path(
    start: State, options: Callable[[State], Iterable[State]], goal: Callable[[State], bool],
) -> list[State] | None:
    queue = deque([start])
    parent = {start: None}
    while queue:
        state = queue.popleft()
        if goal(state):
            path = []
            while state != start:
                path.append(state)
                state = parent[state]
            return path[::-1]
        for neighbor in options(state):
            if neighbor not in parent:
                parent[neighbor] = state
                queue.append(neighbor)
    return None


@dataclass(frozen=True)
class Apple:
    color: str
    cell: Cell
    detected_s: int


@dataclass(frozen=True)
class Drone:
    id: int
    role: str
    cell: Cell
    z_m: float


@dataclass(frozen=True)
class Telemetry:
    time_s: int
    phase: str
    event: str
    grid_size: int
    step_m: float
    marker_id: int | None
    figure: str | None
    chain: tuple[int, ...]
    drones: tuple[Drone, ...]
    trail: tuple[Cell, ...]
    apples: tuple[Apple, ...]
    distances_m: tuple[float, ...]


class Simulation:
    def __init__(self, field: Field, marker: int, observation: Observation):
        if marker not in field.corners or marker not in observation.markers:
            raise ValueError("Стартовый маркер не найден на входном кадре")
        self.field = field
        self.marker = marker
        self.start = field.corners[marker]
        self.homes = (self.start, *(field.from_corner(marker, cell) for cell in field.homes))
        if len(set(self.homes)) != 3:
            raise ValueError("Стоянки должны отличаться от стартового узла")
        self.targets = {}
        for square in observation.squares:
            cell = (round(square.x_m / field.step_m), round(square.y_m / field.step_m))
            if cell in self.targets or square.color in self.targets.values():
                raise ValueError("Для модели нужны уникальные цвета и узлы целей")
            self.targets[cell] = square.color

    def run(self) -> tuple[Telemetry, ...]:
        field = self.field
        route = tuple(field.from_corner(self.marker, cell) for cell in field.routes[self.marker])
        cells = list(self.homes)
        airborne: set[int] = set()
        chain = [0]
        trail = [self.start]
        apples: list[Apple] = []
        frames: list[Telemetry] = []
        marker_id = None

        def emit(phase: str, event: str) -> None:
            drones = tuple(
                Drone(index + 1, "Лидер" if index == 0 else f"Ведомый №{index}",
                      cell, field.height_m if index in airborne else 0.0)
                for index, cell in enumerate(cells)
            )
            distances = tuple(field.distance(cells[a], cells[b]) for a, b in zip(chain, chain[1:]))
            frames.append(Telemetry(
                len(frames), phase, event, field.size, field.step_m, marker_id, FIGURES.get(marker_id),
                tuple(index + 1 for index in chain), drones, tuple(trail), tuple(apples), distances,
            ))

        def move(head: Cell) -> None:
            trail.append(head)
            for offset, index in enumerate(chain, 1):
                cells[index] = trail[-offset]

        def can_move(history: tuple[Cell, ...], head: Cell) -> bool:
            body = history[-len(chain):]
            if head in body:
                return False
            # Противоположные диагонали не должны пересекаться в одном такте.
            a = body[-1]
            if a[0] != head[0] and a[1] != head[1]:
                crossed = {(a[0], head[1]), (head[0], a[1])}
                if any({u, v} == crossed for u, v in zip(body, body[1:])):
                    return False
            return True

        def steps(history: tuple[Cell, ...]):
            for head in field.neighbors(history[-1]):
                if can_move(history, head):
                    yield (*history, head)[-(len(chain) + 2):]

        def approach(history: tuple[Cell, ...]) -> tuple[int, list[Cell]] | None:
            if len(history) < len(chain) + 2:
                return None
            rear, target = history[:2]
            occupied = set(history[2:])
            if rear in occupied or target in occupied:
                return None
            remaining = set(range(1, 3)) - airborne
            follower = min(remaining, key=lambda index: (field.distance(cells[index], target), index))
            start = cells[follower]
            if start in occupied:
                return None

            def free_steps(point: Cell):
                return (cell for cell in field.neighbors(point) if cell not in occupied and cell != target)

            path = shortest_path(start, free_steps, lambda point: point == rear)
            if path is None:
                return None
            return follower, [*path, target]

        emit("takeoff", "Ожидание взлёта лидера")
        airborne.add(0)
        emit("takeoff", "Лидер взлетел")
        marker_id = self.marker
        emit("scan", f"ArUco {marker_id} · {FIGURES[marker_id]}")

        searched: set[Cell] = set()
        found: set[str] = set()
        while len(chain) < 3 and len(frames) < ASSEMBLY_LIMIT_S:
            history = tuple(trail[-(len(chain) + 2):])
            search = shortest_path(
                history, steps, lambda state: state[-1] not in searched and approach(state) is not None,
            )
            if search is None:
                break
            if frames[-1].time_s - 1 + len(search) >= ASSEMBLY_LIMIT_S:
                break
            for state in search:
                move(state[-1])
                emit("assemble", "Поиск квадратов" if len(chain) == 1 else "Поиск след в след")
            cell = trail[-1]
            searched.add(cell)
            color = self.targets.get(cell)
            if color is None or color in found:
                continue
            follower, path = approach(search[-1] if search else history)
            if frames[-1].time_s - 1 + len(path) + 3 > ASSEMBLY_LIMIT_S:
                break
            found.add(color)
            apples.append(Apple(color, cell, len(frames)))
            emit("assemble", f"Квадрат {color} · команда ведомому №{follower}")
            airborne.add(follower)
            emit("assemble", f"Ведомый №{follower} взлетел, цепочка держит узлы")
            for point in path:
                cells[follower] = point
                emit("assemble", f"Ведомый №{follower} выходит в хвост")
            chain.append(follower)
            emit("assemble", f"Ведомый №{follower} подтвердил присоединение")

        if len(chain) < 3:
            while frames[-1].time_s - 1 < ASSEMBLY_LIMIT_S:
                emit("assemble", "Ожидание окончания окна сборки")

        def can_enter(history: tuple[Cell, ...]) -> bool:
            if history[-1] != route[0]:
                return False
            for head in route[1:]:
                if not can_move(history, head):
                    return False
                history = (*history, head)[-len(chain):]
            return True

        history = tuple(trail[-(len(chain) + 2):])
        entry_path = shortest_path(history, steps, can_enter)
        if entry_path is None:
            raise ValueError("Цепочка не может войти в фигуру из текущего положения")
        for state in entry_path:
            move(state[-1])
            emit("figure", "Выход к точке входа")
        for head in route[1:]:
            move(head)
            emit("figure", f"Фигура · {FIGURES[self.marker]}")

        ordered = sorted(airborne)
        return_start = tuple(cells[index] for index in ordered)
        return_goal = tuple(self.homes[index] for index in ordered)

        def landing_steps(positions: tuple[Cell, ...]):
            for index, current in enumerate(positions):
                for cell in field.neighbors(current):
                    if cell not in positions:
                        yield (*positions[:index], cell, *positions[index + 1:])

        landing_path = shortest_path(return_start, landing_steps, lambda state: state == return_goal)
        if landing_path is None:
            raise ValueError("Нет маршрута до точек взлёта")
        chain.clear()
        for state in landing_path:
            for index, cell in zip(ordered, state):
                cells[index] = cell
            emit("land", "Возврат к точкам взлёта")
        airborne.clear()
        emit("land", "Синхронная посадка")
        emit("done", "Миссия завершена")
        if frames[-1].time_s - 1 > MISSION_LIMIT_S:
            raise ValueError("Миссия превысила 10 минут после взлёта лидера")
        return tuple(frames)
