import pybullet as p
import pybullet_data

HOME = [0, -0.785, 0, -2.356, 0, 1.571, 0.785]

ARM_JOINTS = [0,1,2,3,4,5,6]
FINGER_JOINTS = [9,10]
TARGET_HAND = 11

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
    "blue_cube" : p.loadURDF("cube_small.urdf", [0.3,-0.4,0.025]),
    "purple_cube" : p.loadURDF("cube_small.urdf", [-0.5,0.1,0.025]),
    "green_cube" : p.loadURDF("cube_small.urdf", [0.1,0.5,0.025]),
    }   
    p.changeVisualShape(objects["red_cube"], -1, rgbaColor=[1, 0, 0, 1])
    p.changeVisualShape(objects["blue_cube"], -1, rgbaColor=[0, 0, 1, 1])
    p.changeVisualShape(objects["purple_cube"], -1, rgbaColor=[0.5, 0, 0.5, 1])
    p.changeVisualShape(objects["green_cube"], -1, rgbaColor=[0, 1, 0, 1])
    for object_name in objects:
        p.changeDynamics(objects[object_name], -1, lateralFriction=1.0)

    return robot, objects

def is_on(objects, object_name1, object_name2, z_tolerance=0.005, tangent_tolerance=0.02):
    """Returns True if object1 is situated on top of object 2, else False"""
    object2_top = get_object_surface(objects, object_name2, "top")
    object1_bottom = get_object_surface(objects, object_name1, "bottom")
    
    if(abs(object1_bottom[2] - object2_top[2]) < z_tolerance) and (abs(object1_bottom[0]-object2_top[0]) < tangent_tolerance and abs(object1_bottom[1]-object2_top[1]) < tangent_tolerance):
        return True
    return False

def get_object_surface(objects, object_name, surface):
        object_bottom, object_top = p.getAABB(objects[object_name])

        mid_x = (object_top[0] + object_bottom[0]) / 2
        mid_y = (object_top[1] + object_bottom[1]) / 2

        if surface == "top":
            surface_coords = [mid_x, mid_y, object_top[2]]
        elif surface == "bottom":
            surface_coords = [mid_x, mid_y, object_bottom[2]]
        else:
            raise ValueError("surface must be a string from this list: ['bottom', 'top']")

        return surface_coords