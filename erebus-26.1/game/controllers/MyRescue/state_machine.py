"""Arrow-key tiles, F/B/L/R demo, or official wall-avoid."""

from controller import Keyboard

import configs
from utils import RatePrinter

MOVES = ("forward", "back", "left", "right")


class StateMachine:
    def __init__(self, bot, sensors, movement, nav):
        self.bot = bot
        self.sensors = sensors
        self.mov = movement
        self.nav = nav
        self._t0 = None
        self._i = 0
        self._busy = False
        self.debug = RatePrinter(configs.DEBUG_PERIOD)
        print("[sm] MODE=%s" % configs.MODE)
        if configs.MODE == "keys":
            print("[sm] click the Webots 3D window, then use arrows:")
            print("[sm]   UP    = 1 tile forward")
            print("[sm]   DOWN  = 1 tile back")
            print("[sm]   LEFT  = 90 degrees left")
            print("[sm]   RIGHT = 90 degrees right")

    def update(self):
        self.sensors.update()
        if configs.MODE == "keys":
            self._keys()
        elif configs.MODE == "basics":
            self._basics()
        else:
            self.nav.tick()
        if self.debug.ready(self.bot.time()) and configs.MODE != "keys":
            s = self.sensors
            print(
                "[dbg] %s  L=%.2f FL=%.2f F=%.2f FR=%.2f R=%.2f gray=%d" % (
                    self.mov._action, s.left, s.front_left, s.front,
                    s.front_right, s.right, s.gray)
            )

    def _read_key(self):
        kb = self.bot.keyboard
        if kb is None:
            return -1
        key = -1
        k = kb.getKey()
        while k != -1:
            key = k
            k = kb.getKey()
        return key

    def _keys(self):
        key = self._read_key()
        if key == -1:
            self.mov.stop()
            return
        # Ignore leftover hold from the previous command.
        if key == Keyboard.UP:
            print("[sm] UP → forward 1 tile")
            self.mov.drive_tile(+1)
        elif key == Keyboard.DOWN:
            print("[sm] DOWN → back 1 tile")
            self.mov.drive_tile(-1)
        elif key == Keyboard.LEFT:
            print("[sm] LEFT → 90° left")
            self.mov.turn_90(+1)
        elif key == Keyboard.RIGHT:
            print("[sm] RIGHT → 90° right")
            self.mov.turn_90(-1)
        else:
            self.mov.stop()
            return
        # Wait until keys are released so one press = one tile.
        while self.bot.step() != -1:
            if self._read_key() == -1:
                break
        self.mov.stop()

    def _basics(self):
        now = self.bot.time()
        if self._t0 is None:
            self._t0 = now
        if now - self._t0 >= configs.BASICS_HOLD:
            self._t0 = now
            self._i = (self._i + 1) % len(MOVES)
            print("[sm] %s" % MOVES[self._i])
        name = MOVES[self._i]
        if name == "forward":
            self.mov.forward()
        elif name == "back":
            self.mov.backward()
        elif name == "left":
            self.mov.turn_left()
        else:
            self.mov.turn_right()
