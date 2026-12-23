import numpy as np

from mini_vesper.robot import Robot
from mini_vesper.world import create_world

robot, objects = create_world()

walle = Robot(robot, objects)

walle.pick("red_cube")

walle.place_on("blue_cube")
walle.wait(3)