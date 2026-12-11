"""Longitudinal controller for the CARLA portfolio simulation."""
class Controller:
    def __init__(self):
        self.emergency = False
        self.seen_target = False

    def update(self, speed, distance, ttc, cruise=7):
        gap = 3 + 1.5 * speed
        if distance is not None:
            self.seen_target = True
            if speed > 1 and (distance < 3 or (ttc is not None and ttc < 1.9)):
                self.emergency = True
        if self.emergency:
            return 'AEB', 0., 1., gap
        if distance is None and self.seen_target:
            return 'TARGET LOST', 0., 0.45, gap
        effort = 0.38 * (cruise-speed)
        mode = 'CRUISE'
        if distance is not None:
            closing = distance/ttc if ttc else 0
            effort = min(effort, 0.18*(distance-gap) - 0.35*closing)
            mode = 'FOLLOW'
        return mode, min(0.75,max(0.,effort)), min(0.5,max(0.,-effort)), gap
