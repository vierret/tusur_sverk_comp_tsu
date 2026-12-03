from itertools import combinations
from pathlib import Path
import unittest

import cv2
import numpy as np

from snake.field import COLORS, FIGURES, Field, adjacent
from snake.mission import Simulation
from snake.vision import BoardVision


class SnakeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.field = Field.load(Path(__file__).resolve().parents[1] / "configs" / "demo.json")
        cls.vision = BoardVision(cls.field)

    def test_recognizes_board_in_perspective(self):
        image = self.vision.board(tuple(COLORS))
        side = self.vision.side - 1
        src = np.float32([[0, 0], [side, 0], [side, side], [0, side]])
        dst = np.float32([[35, 30], [side - 10, 55], [side - 80, side - 10], [55, side - 55]])
        warped = cv2.warpPerspective(image, cv2.getPerspectiveTransform(src, dst), image.shape[1::-1])
        result = self.vision.observe(warped)
        self.assertEqual(set(result.markers), FIGURES.keys())
        self.assertEqual({square.color for square in result.squares}, COLORS.keys())
        for square in result.squares:
            x, y = self.field.squares[square.color]
            self.assertAlmostEqual(square.x_m, x * self.field.step_m, delta=0.03)
            self.assertAlmostEqual(square.y_m, y * self.field.step_m, delta=0.03)

    def test_all_start_corners_and_available_color_pairs(self):
        for count in range(3):
            for colors in combinations(COLORS, count):
                observation = self.vision.observe(self.vision.board(colors))
                for marker in FIGURES:
                    with self.subTest(marker=marker, colors=colors):
                        simulation = Simulation(self.field, marker, observation)
                        frames = simulation.run()
                        self.assertEqual(max(len(frame.chain) for frame in frames), count + 1)
                        self.assertEqual(frames[2].figure, FIGURES[marker])
                        self.assertEqual({apple.color for apple in frames[-1].apples}, set(colors))
                        self.assertEqual(frames[-1].phase, "done")
                        self.assertEqual(tuple(d.cell for d in frames[-1].drones), simulation.homes)
                        self.assertTrue(all(d.z_m == 0 for d in frames[-1].drones))

                        figure = [f.drones[0].cell for f in frames if f.event.startswith("Фигура")]
                        first_figure = next(f for f in frames if f.phase == "figure")
                        if count < 2:
                            self.assertGreater(first_figure.time_s - 1, 180)
                        else:
                            self.assertLess(first_figure.time_s - 1, 180)
                        route = self.field.routes[marker]
                        expected = [self.field.from_corner(marker, cell) for cell in route]
                        self.assertEqual(figure, expected[1:])
                        self.assertEqual(figure[-1], expected[0])

                        for previous, frame in zip(frames, frames[1:]):
                            positions = [d.cell for d in frame.drones if d.z_m > 0]
                            self.assertEqual(len(positions), len(set(positions)))
                            chain = [frame.drones[number - 1] for number in frame.chain]
                            if len(frame.trail) > len(previous.trail):
                                self.assertTrue(adjacent(frame.trail[-2], frame.trail[-1]))
                                for offset, drone in enumerate(chain, 1):
                                    self.assertEqual(drone.cell, frame.trail[-offset])
                            if len(frame.chain) > len(previous.chain):
                                self.assertEqual(frame.trail, previous.trail)
                                self.assertEqual(chain[-1].cell, frame.trail[-len(chain)])
                                self.assertEqual(frame.chain[:-1], previous.chain)
                                follower = min(
                                    (number for number in (2, 3) if number not in previous.chain),
                                    key=lambda number: (
                                        self.field.distance(simulation.homes[number - 1], chain[-1].cell),
                                        number,
                                    ),
                                )
                                self.assertEqual(chain[-1].id, follower)
