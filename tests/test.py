from mini_vesper.robot import Robot
from mini_vesper.world import create_world

robot_id, objects = create_world()
robot = Robot(robot_id, objects)

robot.pick("purple_cube")
robot.place_on("green_cube")
robot.pick("blue_cube")
robot.place_on("purple_cube")
robot.pick("red_cube")
robot.place_on("blue_cube")