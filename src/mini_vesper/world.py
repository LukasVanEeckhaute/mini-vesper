import pybullet as p
import pybullet_data

HOME = [0, -0.785, 0, -2.356, 0, 1.571, 0.785]
FINGER_JOINTS = [9,10]

def create_world(gui=True):
    """Starts pybullet and loads the robot map and two cube objects.

    Returns (robot, objects) where objects is a dictionary with name and id.
    """
    p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)

    p.loadURDF("plane.urdf")
    robot = p.loadURDF("franka_panda/panda.urdf", useFixedBase=True)
    for i, angle in enumerate(HOME):
        p.resetJointState(robot, i, angle)
    objects = {
    "red_cube" : p.loadURDF("cube_small.urdf", [0.5,0.1,0.025]),
    "blue_cube" : p.loadURDF("cube_small.urdf", [0.4,-0.2,0.025])
    }
    p.changeVisualShape(objects["red_cube"], -1, rgbaColor=[1, 0, 0, 1])
    p.changeVisualShape(objects["blue_cube"], -1, rgbaColor=[0, 0, 1, 1])
    for object_name in objects:
        p.changeDynamics(objects[object_name], -1, lateralFriction=1.0)

    for finger in FINGER_JOINTS:
        p.changeDynamics(robot, finger, lateralFriction=1.0)
    return robot, objects