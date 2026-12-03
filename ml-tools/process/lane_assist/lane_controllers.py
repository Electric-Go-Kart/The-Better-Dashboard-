"""Pure-pursuit steering for the lane and planner workflows."""
import math


def clamp(value, low=-1.0, high=1.0):
    return max(low, min(high, value))


class PurePursuit:
    def __init__(self, gain=1.0):
        self.gain = gain

    def update(self, offset, heading, lookahead, curvature, speed, wheelbase, max_steer, dt):
        target = offset + math.tan(heading) * lookahead + 0.5 * curvature * lookahead**2
        alpha = math.atan2(target, lookahead)
        angle = self.gain * math.atan2(
            2 * wheelbase * math.sin(alpha), math.hypot(lookahead, target)
        )
        return clamp(angle / max_steer)
