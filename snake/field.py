"""Геометрия поля и проверка конфигурации до запуска."""
import json
import math
from dataclasses import dataclass
from pathlib import Path

Cell = tuple[int, int]
FIGURES = {0: "Квадрат", 42: "Прямоугольник", 48: "Трапеция", 6: "Ромб"}
COLORS = {"red": "Красный", "yellow": "Жёлтый", "blue": "Синий"}


def adjacent(a: Cell, b: Cell) -> bool:
    return max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1


def expand(vertices: list[Cell]) -> tuple[Cell, ...]:
    path = [vertices[0]]
    for (x, y), (u, v) in zip(vertices, vertices[1:]):
        dx, dy = u - x, v - y
        if (dx == dy == 0) or (dx and dy and abs(dx) != abs(dy)):
            raise ValueError("Сегмент должен идти по оси или диагонали сетки")
        sx = (dx > 0) - (dx < 0)
        sy = (dy > 0) - (dy < 0)
        path.extend((x + i * sx, y + i * sy) for i in range(1, max(abs(dx), abs(dy)) + 1))
    return tuple(path)


@dataclass(frozen=True)
class Field:
    size: int
    step_m: float
    height_m: float
    dictionary: str
    marker_side_m: float
    square_side_m: float
    corners: dict[int, Cell]
    routes: dict[int, tuple[Cell, ...]]
    homes: tuple[Cell, Cell]
    squares: dict[str, Cell]

    @classmethod
    def load(cls, path: Path) -> "Field":
        raw = json.loads(path.read_text(encoding="utf-8"))
        size = raw["size"]
        if type(size) is not int or size < 4:
            raise ValueError("Размер поля должен быть целым числом от 4")

        def cell(pair: list[int]) -> Cell:
            if len(pair) != 2 or any(type(value) is not int for value in pair):
                raise ValueError("Узел задаётся парой целых координат")
            return pair[0], pair[1]

        def in_field(point: Cell) -> bool:
            return all(0 <= value < size for value in point)

        corners = {int(key): cell(value) for key, value in raw["corners"].items()}
        expected = {(0, 0), (0, size - 1), (size - 1, 0), (size - 1, size - 1)}
        if corners.keys() != FIGURES.keys() or set(corners.values()) != expected:
            raise ValueError("ID 0, 42, 48 и 6 должны занимать четыре разных угла")

        routes = {}
        for key, values in raw["routes"].items():
            marker = int(key)
            vertices = [cell(value) for value in values]
            entry = vertices[0] if vertices else None
            if len(vertices) < 5 or entry != vertices[-1] or not in_field(entry):
                raise ValueError(f"Маршрут {marker} должен быть замкнут и иметь от 4 сторон")
            if not all(map(in_field, vertices)):
                raise ValueError(f"Маршрут {marker} выходит за поле")
            path_cells = expand(vertices)
            if len(set(path_cells[:-1])) != len(path_cells) - 1 or len(path_cells) < 5:
                raise ValueError(f"Маршрут {marker} пересекает себя или слишком короток для цепочки")
            routes[marker] = path_cells
        if routes.keys() != FIGURES.keys():
            raise ValueError("Нужны маршруты для всех четырёх фигур")

        homes = tuple(map(cell, raw["homes"]))
        squares = {color: cell(value) for color, value in raw["squares"].items()}
        if len(homes) != 2 or len(set(homes)) != 2 or not all(map(in_field, homes)):
            raise ValueError("Нужны две разные стоянки ведомых внутри поля")
        if (squares.keys() != COLORS.keys() or len(set(squares.values())) != 3
                or not all(map(in_field, squares.values()))
                or expected.intersection(squares.values())):
            raise ValueError("Трём цветам нужны разные узлы поля вне углов")
        step, height, marker_side, square_side = (
            float(raw[key]) for key in ("step_m", "height_m", "marker_side_m", "square_side_m")
        )
        if not all(math.isfinite(v) and v > 0 for v in (step, height, marker_side, square_side)):
            raise ValueError("Шаг, высота и размеры объектов должны быть положительными")
        if height > 4 or max(marker_side, square_side) >= step:
            raise ValueError("Высота не более 4 м, размеры объектов меньше шага сетки")
        return cls(size, step, height, raw["dictionary"], marker_side, square_side,
                   corners, routes, homes, squares)

    def neighbors(self, point: Cell):
        x, y = point
        for v in range(max(0, y - 1), min(self.size, y + 2)):
            for u in range(max(0, x - 1), min(self.size, x + 2)):
                if (u, v) != point:
                    yield u, v

    def from_corner(self, marker: int, cell: Cell) -> Cell:
        x, y = self.corners[marker]
        return (x - cell[0] if x else cell[0], y - cell[1] if y else cell[1])

    def distance(self, a: Cell, b: Cell) -> float:
        return self.step_m * math.dist(a, b)
