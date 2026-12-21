import numpy as np

from mini_vesper.robot import Robot
from mini_vesper.world import create_world

robot, objects = create_world()

walle = Robot(robot, objects)

walle.open_gripper()

walle.wait(1)

position = walle.get_position("red_cube")

positionn = np.array(position) + np.array([0,0,0.1])



walle.move_to(positionn[0], positionn[1], positionn[2])

walle.wait(1)
position = walle.get_position("red_cube")

walle.move_to(position[0], position[1], position[2])

walle.wait(1)

walle.close_gripper()

walle.wait(1)

walle.move_to(0.5,0.5,0.5)