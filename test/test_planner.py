import unittest
import math
from fpv_course46.grid_map import GridMap
from fpv_course46.planner import Planner


class PlannerTests(unittest.TestCase):
    def setUp(self):
        self.grid = GridMap(20, 20, 0.1, -1.0, -1.0, [0] * 400)

    def test_coordinates(self):
        self.assertEqual(self.grid.world_to_cell(*self.grid.cell_to_world((3, 7))), (3, 7))

    def test_diagonal(self):
        p = Planner(self.grid, set())
        path = p.find_path((1, 1), (5, 5))
        self.assertEqual(len(path), 5)
        self.assertAlmostEqual(sum(math.dist(a, b) for a, b in zip(path, path[1:])), 4 * math.sqrt(2))

    def test_corner(self):
        p = Planner(self.grid, {(1, 0), (0, 1)})
        self.assertEqual(p.find_path((0, 0), (1, 1)), [])
        self.assertFalse(p.line_is_clear((0, 0), (1, 1)))

    def test_blocked_goal(self):
        self.assertEqual(Planner(self.grid, {(3, 3)}).find_path((0, 0), (3, 3)), [])

    def test_inflation(self):
        self.grid.data[10 * 20 + 10] = 100
        blocked = self.grid.inflate(0.2)
        self.assertIn((12, 10), blocked)
        self.assertNotIn((14, 10), blocked)

    def test_unknown(self):
        	self.grid.data[21] = -1

       		blocked = self.grid.inflate(0)

        	self.assertNotIn((1, 1), blocked)

        	planner = Planner(self.grid, blocked)

        	neighbors = dict(planner.neighbors((0, 1)))

        	self.assertEqual(neighbors[(1, 1)], 3.0)

        	path = planner.find_path((0, 1), (2, 1))

        	self.assertTrue(path)
        	self.assertNotIn((1, 1), path)

    def test_smoothing(self):
        p = Planner(self.grid, set())
        raw = p.find_path((1, 1), (8, 8))
        self.assertEqual(p.smooth_path(raw), [(1, 1), (8, 8)])

    def test_replan(self):
        p = Planner(self.grid, set())
        start, goal = (1, 8), (15, 8)
        path = p.smooth_path(p.find_path(start, goal))
        self.assertEqual(path, [start, goal])
        p.blocked.add((8, 8))
        self.assertFalse(p.line_is_clear(start, goal))
        path = p.smooth_path(p.find_path(start, goal))
        self.assertGreater(len(path), 2)
        self.assertTrue(all(p.line_is_clear(a, b) for a, b in zip(path, path[1:])))

    def test_smoothing_unknown(self):
        self.grid.data[21] = -1

        planner = Planner(
            self.grid,
            self.grid.inflate(0)
        )

        path = [(0, 1), (1, 0), (2, 1)]

        self.assertEqual(
            planner.smooth_path(path),
            path
        )
if __name__ == "__main__":
    unittest.main()
