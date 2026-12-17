"""Progress accounting for parked, map-referenced arrival corrections."""
import math


class ArrivalCorrection:
    def __init__(self, position_limit, yaw_limit):
        self.position_limit = position_limit
        self.yaw_limit = yaw_limit
        self.best = math.inf
        self.stalled = 0
        self.poses = []

    def observe(self, pose, target):
        position = math.dist(pose[:2], target[:2])
        yaw = abs(math.remainder(pose[2]-target[2], math.tau))
        score = max(position/self.position_limit, yaw/self.yaw_limit)
        if score <= 1:
            return dict(passed=True, position_m=position, yaw_rad=yaw, score=score)
        improved = score < self.best-.10
        self.stalled = 0 if improved else self.stalled+1
        self.best = min(self.best, score)
        repeated = any(math.dist(pose[:2], old[:2]) < .025
                       and abs(math.remainder(pose[2]-old[2], math.tau)) < .04
                       for old in self.poses[:-1])
        self.poses.append(list(pose))
        reason = ('arrival_correction_oscillating' if repeated and not improved else
                  'arrival_correction_no_progress' if self.stalled >= 3 else None)
        return dict(passed=False, position_m=position, yaw_rad=yaw, score=score,
                    improved=improved, stalled=self.stalled, reason=reason)
