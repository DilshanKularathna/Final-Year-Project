import unittest
from math import pi

from social import (activity_space, intersects, length_inside, occupancy,
                    budget_cost, assignment_cost, select_responder)


class SocialTests(unittest.TestCase):
    def setUp(self):
        self.zone = activity_space((0, 0), 0.0, "working")   # facing +x

    def test_shape_front_side_back(self):
        self.assertTrue(intersects((-1.7, 0), self.zone))    # behind: 1.8
        self.assertFalse(intersects((1.7, 0), self.zone))    # front: 1.4
        self.assertTrue(intersects((0, 1.5), self.zone))     # side: 1.6

    def test_shape_turns_with_heading(self):
        turned = activity_space((0, 0), pi / 2, "working")   # facing +y
        self.assertTrue(intersects((0, -1.7), turned))
        self.assertFalse(intersects((0, 1.7), turned))

    def test_footprint_and_occupancy(self):
        self.assertEqual(occupancy([(1.45, 0), (3, 0)], self.zone), 1)

    def test_length_inside(self):
        self.assertAlmostEqual(length_inside([(-3, 0), (3, 0)], self.zone), 3.2, delta=0.05)

    def test_budget(self):
        self.assertEqual(budget_cost(0, 1), 0)
        self.assertEqual(budget_cost(1, 1), 5)
        self.assertEqual(budget_cost(2, 1), 10)

    def test_farther_free_robot_beats_near_busy_one(self):
        near_busy = [(-3.0, 0.0), (0.0, -1.1)]       # crosses the space, mid-delivery
        far_free = [(0.0, -4.0), (0.0, -1.1)]        # comes from the side
        costs = {
            "near": assignment_cost(near_busy, 0.45, 10.0, self.zone, [], "working"),
            "far": assignment_cost(far_free, 0.45, 0.0, self.zone, [], "working"),
        }
        self.assertEqual(select_responder(costs), "far")


if __name__ == "__main__":
    unittest.main()
