"""Co-located, level sensors with a 90-degree horizontal camera FOV."""
from math import cos, sin
from statistics import median

WIDTH, HEIGHT = 960, 540
FOCAL = WIDTH / 2


def project(depth, azimuth, altitude):
    x = depth * cos(altitude) * cos(azimuth)
    y = depth * cos(altitude) * sin(azimuth)
    z = depth * sin(altitude)
    if x <= 0:
        return None
    return WIDTH / 2 + FOCAL * y / x, HEIGHT / 2 - FOCAL * z / x, x, y


def associate(boxes, hits):
    groups = [[] for _ in boxes]
    for u, v, x, y in hits:
        candidates = [i for i, (l, t, r, b) in enumerate(boxes)
                      if l <= u <= r and t <= v <= b]
        if len(candidates) == 1:
            groups[candidates[0]].append((x, y))
    estimates = []
    for group in groups:
        if len(group) < 3:
            estimates.append(None)
            continue
        x, y = zip(*group)
        estimates.append((median(x), median(y)))
    return estimates


class WarningMonitor:
    def __init__(self):
        self.history = []

    def update(self, time, estimates):
        targets = [e for e in estimates if e and abs(e[1]) <= 1.6]
        if not targets:
            self.history.clear()
            return None, None, False
        distance, lateral = min(targets)
        if self.history:
            last_time, last_distance, last_y = self.history[-1]
            if time-last_time > 0.3 or abs(distance-last_distance) > 3 or abs(lateral-last_y) > 1:
                self.history.clear()
        self.history.append((time, distance, lateral))
        self.history = [h for h in self.history if time-h[0] <= 0.7]
        start, old_distance, _ = self.history[0]
        elapsed = time-start
        closing = (old_distance-distance)/elapsed if elapsed >= 0.3 else 0
        ttc = distance/closing if closing > 0.5 else None
        return distance, ttc, ttc is not None and ttc <= 3
