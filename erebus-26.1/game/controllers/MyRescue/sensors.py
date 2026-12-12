"""Read distance sensors (metres, 0 = touching, 0.8 = nothing)."""

import configs


def _val(dev, default=0.8):
    if dev is None:
        return default
    v = dev.getValue()
    if v is None or v != v:
        return default
    return float(v)


class Sensors:
    def __init__(self, bot):
        self.bot = bot
        self.left = 0.8
        self.front_left = 0.8
        self.front = 0.8
        self.front_right = 0.8
        self.right = 0.8
        self.gray = 255

    def update(self):
        b = self.bot
        self.left = _val(b.ds_left)
        self.front_left = _val(b.ds_front_left)
        self.front = _val(b.ds_front)
        self.front_right = _val(b.ds_front_right)
        self.right = _val(b.ds_right)
        self.gray = self._grey()

    def _grey(self):
        cam = self.bot.colour
        if cam is None:
            return 255
        img = cam.getImage()
        if not img:
            return 255
        try:
            return cam.imageGetGray(img, cam.getWidth(), 0, 0)
        except Exception:
            return 255

    def pit(self):
        # Official sample: gray < 80 is a black hole.
        return self.gray < 80
