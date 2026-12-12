"""Official-style maze: default forward, turn away from any wall < 0.05 m."""

import configs


class Navigation:
    def __init__(self, movement, sensors):
        self.mov = movement
        self.sensors = sensors

    def tick(self):
        s = self.sensors
        self.mov.forward()

        if s.left < configs.WALL:
            self.mov.turn_right()
        if s.right < configs.WALL:
            self.mov.turn_left()
        if s.front < configs.WALL:
            self.mov.spin()
        if s.front_left < configs.WALL:
            self.mov.turn_right()
        if s.front_right < configs.WALL:
            self.mov.turn_left()
        if s.pit():
            self.mov.spin()
