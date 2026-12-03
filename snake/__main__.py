"""Команды стенда «Змейка»."""
import argparse
import json
import math
from dataclasses import asdict
from pathlib import Path

import cv2

from .field import COLORS, FIGURES, Field
from .mission import Simulation
from .monitor import serve
from .vision import BoardVision

DEFAULT_FIELD = Path(__file__).resolve().parents[1] / "configs" / "demo.json"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--field", type=Path, default=DEFAULT_FIELD)
    commands = parser.add_subparsers(dest="command", required=True)
    board = commands.add_parser("board", help="сгенерировать PNG с четырьмя метками ArUco")
    board.add_argument("output", type=Path)
    board.add_argument("--colors", nargs="+", choices=COLORS, default=tuple(COLORS))

    observe = commands.add_parser("observe", help="прочитать ArUco и найти квадраты на кадре")
    observe.add_argument("image", type=Path)

    for command in ("simulate", "serve"):
        run = commands.add_parser(command, help=("показать ход миссии" if command == "simulate"
                                                  else "открыть локальный веб-монитор"))
        run.add_argument("--marker", type=int, choices=FIGURES, default=0,
                         help="угловой ID, в котором организатор поставил лидера в модели")
        run.add_argument("--colors", nargs=2, choices=COLORS, default=("red", "blue"))
        if command == "simulate":
            run.add_argument("--jsonl", type=Path, help="записать по одному снимку телеметрии на строку")
        else:
            run.add_argument("--port", type=int, default=8765)
            run.add_argument("--speed", type=float, default=1.0)

    args = parser.parse_args()
    try:
        field = Field.load(args.field)
        vision = BoardVision(field)
        if args.command == "observe":
            image = cv2.imread(str(args.image))
            if image is None:
                raise ValueError(f"Не удалось прочитать изображение {args.image}")
            observation = asdict(vision.observe(image))
            observation["figures"] = {key: FIGURES[key] for key in observation["markers"] if key in FIGURES}
            print(json.dumps(observation, ensure_ascii=False, indent=2))
            return

        if len(set(args.colors)) != len(args.colors):
            raise ValueError("Цвета квадратов должны различаться")
        image = vision.board(tuple(args.colors))
        if args.command == "board":
            if not cv2.imwrite(str(args.output), image):
                raise ValueError(f"Не удалось записать карту {args.output}")
            return

        frames = Simulation(field, args.marker, vision.observe(image)).run()
        print(f"ArUco {args.marker} · {FIGURES[args.marker]}", flush=True)
        if args.command == "serve":
            if not math.isfinite(args.speed) or args.speed <= 0:
                raise ValueError("--speed должно быть положительным конечным числом")
            if not 0 <= args.port <= 65535:
                raise ValueError("--port должен быть между 0 и 65535")
            serve(frames, args.port, args.speed)
            return

        for frame in frames:
            print(f"{frame.time_s:03d} с  {frame.event}")
        if args.jsonl:
            with args.jsonl.open("w", encoding="utf-8") as output:
                for frame in frames:
                    output.write(json.dumps(asdict(frame), ensure_ascii=False) + "\n")
    except (OSError, KeyError, TypeError, ValueError, cv2.error) as error:
        parser.exit(2, f"Ошибка: {error}\n")


if __name__ == "__main__":
    main()
