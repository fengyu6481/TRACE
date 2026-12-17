import unittest

from arrival_correction import ArrivalCorrection


class ArrivalCorrectionTest(unittest.TestCase):
    def test_corrects_until_both_errors_pass(self):
        check = ArrivalCorrection(.2, .26)
        for pose in ([.5, 0, 0], [.35, 0, 0], [.21, 0, 0], [.1, 0, .3]):
            self.assertFalse(check.observe(pose, [0, 0, 0])['passed'])
        self.assertTrue(check.observe([.1, 0, .1], [0, 0, 0])['passed'])

    def test_repeated_pose_and_back_and_forth_stop(self):
        for poses in (([.3, 0, 0],)*4,
                      ([.3, 0, 0], [-.3, 0, 0], [.3, 0, 0])):
            check = ArrivalCorrection(.2, .26)
            for pose in poses:
                result = check.observe(pose, [0, 0, 0])
            self.assertEqual(result['reason'], 'arrival_correction_oscillating')

    def test_no_improvement_stops(self):
        check = ArrivalCorrection(.2, .26)
        for x in (.3, .4, .5, .6):
            result = check.observe([x, 0, 0], [0, 0, 0])
        self.assertEqual(result['reason'], 'arrival_correction_no_progress')


if __name__ == '__main__':
    unittest.main()
