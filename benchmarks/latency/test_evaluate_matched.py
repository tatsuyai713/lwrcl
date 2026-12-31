import unittest

from evaluate_matched import CASES, ROS, VERSIONS, schedule


class MatchedTest(unittest.TestCase):
    def test_rotation(self):
        jobs = list(schedule(ROS, 3))
        expected = len(ROS) * len(CASES) * len(VERSIONS)
        self.assertEqual(len(jobs), expected * 3)
        self.assertEqual(len(set(jobs)), len(jobs))
        for index in range(0, len(jobs), 3):
            group = jobs[index:index + 3]
            self.assertEqual({job[1] for job in group}, set(VERSIONS))
            self.assertEqual(len({(run, t, p) for run, _, _, t, p in group}), 1)
            by_version = {version: mode for _, version, mode, _, _ in group}
            self.assertEqual(by_version["before"], by_version["after"])
            self.assertEqual(by_version["ros"], ROS[by_version["before"]][0])
        for offset in range(3):
            self.assertEqual(len({job[1:] for job in jobs[offset::3]}), expected)

    def test_only_selected_modes(self):
        jobs = list(schedule(["zenoh"], 1))
        self.assertEqual(len(jobs), 12)
        self.assertEqual({job[2] for job in jobs}, {"zenoh", "ros-z"})

    def test_targeted_rerun(self):
        jobs = list(schedule(["cyclone", "zenoh"], 3, ["local-image"]))
        self.assertEqual(len(jobs), 18)
        self.assertEqual({job[3:] for job in jobs}, {("local", "image")})
