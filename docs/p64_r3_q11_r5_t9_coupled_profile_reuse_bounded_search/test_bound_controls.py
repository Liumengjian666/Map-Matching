import math
import unittest


class BoundControls(unittest.TestCase):
    def test_ranking_reversal(self):
        coarse, fine = [3, 2], [1, 4]
        self.assertNotEqual(coarse.index(max(coarse)), fine.index(max(fine)))

    def test_cell_switch(self):
        self.assertEqual([math.floor(v) for v in (.9995, 1.0005)], [0, 1])

    def test_cross_block(self):
        def objective(s, u):
            return (s - 2*u)**2

        self.assertAlmostEqual(objective(.08, .04), 0)
        self.assertGreater(objective(0, .04), 0)

    def test_tied_modes(self):
        reward = 4.
        self.assertFalse(reward < reward)

    def test_rotation_envelope(self):
        length, angle = 8, .4
        self.assertGreater(2*length*math.sin(.5*angle), 3)
        self.assertLessEqual(2*length*math.sin(.5*angle), length*angle)

    def test_guard_rejection(self):
        hypotheses = [(4., False), (3., True)]
        self.assertEqual(max(r for r, guard in hypotheses if guard), 3)
        self.assertFalse(max(hypotheses)[1])


if __name__ == "__main__":
    unittest.main()
