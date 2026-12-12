import sys

sys.path.insert(0, r"C:\Users\Marius\Desktop\robocup\erebus-26.1\game\controllers\MyRescue")

from robot import ErebusRobot
from sensors import Sensors
from movement import Movement
from navigation import Navigation
from state_machine import StateMachine


def main():
    bot = ErebusRobot()
    sensors = Sensors(bot)
    movement = Movement(bot)
    nav = Navigation(movement, sensors)
    sm = StateMachine(bot, sensors, movement, nav)
    print("[main] basics controller")
    while bot.step() != -1:
        sm.update()


main()
