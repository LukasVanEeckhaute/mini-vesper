import math
import time

import numpy as np
import pybullet as p

from mini_vesper.world import HOME, ARM_JOINTS, FINGER_JOINTS, TARGET_HAND, is_on

GRIPPER_DOWN = p.getQuaternionFromEuler([math.pi, 0, 0])

class Robot:
    def __init__(self, robot, objects, gripper_object=None, max_velocity=1.0, friction=2.0, realtime=True):
        self.robot = robot 
        self.objects = objects
        self.gripper_object = gripper_object
        self.realtime = realtime
        self.velocity = max_velocity

        for arm in ARM_JOINTS:
            p.changeDynamics(self.robot, arm, maxJointVelocity=max_velocity)
        
        for finger in FINGER_JOINTS:
            p.changeDynamics(self.robot, finger, maxJointVelocity=max_velocity, lateralFriction=friction)

        gear = p.createConstraint(
        self.robot, FINGER_JOINTS[0],
        self.robot, FINGER_JOINTS[1],
        jointType=p.JOINT_GEAR,
        jointAxis=[1, 0, 0],
        parentFramePosition=[0, 0, 0],
        childFramePosition=[0, 0, 0],
        )
        p.changeConstraint(gear, gearRatio=-1, erp=0.1, maxForce=50)

        self.go_home()

    def wait(self, seconds):
        """Lets the simulation run a couple of seconds without doing anything."""
        self._step(int(seconds*240))

    def get_gripper_position(self):
        """Returns the coordinates of the point in between the fingers of the 
        gripper as a list
        """
        return list(p.getLinkState(self.robot, TARGET_HAND)[4])

    def get_position(self, object_name):
        """Returns the coordinates of the center of an object with object name:
        object_name
        """
        pos, _ = p.getBasePositionAndOrientation(self.objects[object_name])
        return list(pos)

    def move_to(self, coordinates, L=0.01, timeout=3.0, tolerance=0.005):
        """Moves the gripper of the robot so that the coordinates of the point
        in between the fingers matches the coordinates given in a list [x,y,z] 
        in meters. It does this by moving in an arc around the base of the robot.
        Raises ValueError if target coordinates are closer than 0.3 m or further than
        0.7 m  from base and if x < 0.1.
        
        returns True if it succeeded, else False.
        """
        self._check_workspace(coordinates[0], coordinates[1])

        gripper_x, gripper_y, gripper_z = self.get_gripper_position()
        start_angle, start_r, start_z = [math.atan2(gripper_y,gripper_x), math.hypot(gripper_x, gripper_y), gripper_z]

        target_x, target_y, target_z = coordinates
        end_angle, end_r, end_z = [ math.atan2(target_y, target_x), math.hypot(target_x, target_y), target_z]

        angle_difference = ((end_angle - start_angle) + math.pi) % (2*math.pi) - math.pi
        r_difference = end_r - start_r
        z_difference = end_z - start_z

        travel_distance = math.sqrt((angle_difference*(start_r + r_difference/2))**2 + r_difference**2 + z_difference**2)

        steps = max(1, math.ceil(travel_distance / L))

        for j in range(1, steps+1):
            new_angle, new_r, new_z = [start_angle + j * angle_difference/steps, start_r + j * r_difference / steps, start_z + j * z_difference / steps]
            new_coords = [new_r * math.cos(new_angle), new_r * math.sin(new_angle), new_z]

            tol = tolerance if j == steps else 1.5 * L

            move = self._move_to_point(new_coords, timeout=timeout, tolerance=tol)
            if not(move):
                return False
            
        return True

    def go_home(self, timeout=3.0, tolerance=0.005):
        """Moves the robot with all its joints to the HOME position, this is 
        a neutral position above the table. This cannot be used when the gripper is holding an object!

        Returns True if succeeded, else False
        """
        for j,arm in enumerate(ARM_JOINTS):
            p.setJointMotorControl2(self.robot, arm, p.POSITION_CONTROL, targetPosition=HOME[j])

        t = 0
        while t < timeout:
            distances = [abs(p.getJointState(self.robot, j)[0] - HOME[j]) for j in range(len(ARM_JOINTS))]
            if max(distances) < tolerance:
                return True
            t += 1/240
            self._step()

        return False




    def open_gripper(self, timeout = 1.0, tolerance=0.005):
        """Fully opens the gripper. If the gripper is holding an object, the 
        object is dropped.
        
        Returns True if fingers fully extend, else False
        """
        for finger in FINGER_JOINTS:
            p.setJointMotorControl2(self.robot, finger, p.POSITION_CONTROL, targetPosition=0.04, force=20)

        self._step(10)
        t = 10/240
        while t < timeout:
            position = [p.getJointState(self.robot, f)[0] for f in FINGER_JOINTS]
            velocity = [p.getJointState(self.robot, f)[1] for f in FINGER_JOINTS]

            if all(pos > 0.04 - tolerance for pos in position):
                self.gripper_object = None
                return True
            if all(abs(v) < 0.001 for v in velocity):
                return False
            self._step()
            t += 1/240

        return False

    def close_gripper(self, timeout=1.0, tolerance=0.005):
        """Closes the gripper until the fingers aren't moving.
        
        Returns True if something has been picked up, else False
        """
        for finger in FINGER_JOINTS:
            p.setJointMotorControl2(self.robot, finger, p.POSITION_CONTROL, targetPosition=0.0, force=20)

        self._step(10)
        t = 10/240
        while t < timeout:
            position = [p.getJointState(self.robot, f)[0] for f in FINGER_JOINTS]
            velocity = [p.getJointState(self.robot, f)[1] for f in FINGER_JOINTS]

            if all(pos < tolerance for pos in position):
                return False
            if all(abs(v) < 0.1 for v in velocity):
                return True
            self._step()
            t += 1/240
        return False

    def pick(self, object_name):
        """Returns to HOME position, opens gripper, lowers to 10 cm above the
        object with name object_name, lowers and grips the object and raises 
        to 10 cm above the object again.

        Returns True if succeeded, else False
        """

        if self.gripper_object is not None:
            raise Exception(f"Can't pick up {object_name}, gripper is already holding {self.gripper_object}")

        initial_home_position = self.go_home()
        if not(initial_home_position):
            print("Failed to reach initial HOME position")
            return False

        opened = self.open_gripper()
        if not(opened):
            print("Failed to open gripper")
            return False

        object_coordinates = self.get_position(object_name)
        above_obj_coordinates = np.array(object_coordinates) + np.array([0, 0, 0.1])

        initial_movement = self.move_to(list(above_obj_coordinates))
        if not(initial_movement):
            print("Failed to make the initial movement to the object")
            return False

        grabbing_movement = self.move_to(list(object_coordinates))
        if not(grabbing_movement):
            print("Failed to make the final movement to the object")
            return False

        gripped = self.close_gripper()
        if not(gripped):
            print("Failed to grip object")
            return False

        final_movement = self.move_to(list(above_obj_coordinates))
        if not(final_movement):
            print("Failed to make the final movement away from the object")
            return False

        object_coordinates = self.get_position(object_name)
        gripper_coordinates = self.get_gripper_position()
        if not(abs(gripper_coordinates[2] - object_coordinates[2]) < 0.02):
            print("Object hasn't been lifted")
            return False

        self.gripper_object = object_name
        return True

    def place_on(self, object_name):
        """Places the object which is being held by the gripper (if no object
        is being held -> exception error) on an object with object name: 
        object_name. After doing so the gripper is raised 10 cm above the 
        object which it just released. 

        Returns True if succeeded, else False
        """
        if self.gripper_object is None:
            raise Exception("Gripper is holding no object")

        gripped_object = self.gripper_object

        target_object_bottom, target_object_top = p.getAABB(self.objects[object_name])
        target_object_middle = list((np.array(target_object_bottom)+np.array(target_object_top))/2)

        initial_coords = [
            (target_object_bottom[0] + target_object_top[0]) / 2,
            (target_object_bottom[1] + target_object_top[1]) / 2,
            target_object_top[2]
        ]
        initial_move = self.move_to(list(np.array(initial_coords) + np.array([0,0,0.1])))
        if not(initial_move):
            print("Failed to make the initial movement to the object")
            return False

        self.wait(0.2)

        gripper_object_bottom, gripper_object_top = p.getAABB(self.objects[self.gripper_object])
        gripper_object_middle = list((np.array(gripper_object_bottom)+np.array(gripper_object_top))/2)
        gripper_object_height = gripper_object_top[2] - gripper_object_bottom[2]
        gripper_position = self.get_gripper_position()
        shift = list(np.array(gripper_position) - np.array(gripper_object_middle))
                
        target_coords = [
            target_object_middle[0] + shift[0],
            target_object_middle[1] + shift[1], 
            target_object_top[2] + gripper_object_height / 2 + shift[2] + 0.002
        ]
        
        placing_move = self.move_to(target_coords)
        if not(placing_move):
            print("Failed to make the final movement to the object")
            return False

        opened = self.open_gripper()
        if not(opened):
            print("Failed to open gripper")
            return False

        final_move = self.move_to(list(np.array(target_coords)+np.array([0,0,0.1])))
        if not(final_move):
            print("Failed to make final movement away from target object")
            return False

        if not(is_on(self.objects, gripped_object, object_name)):
            print("The gripper object wasn't correctly stacked on the target object")
            self.gripper_object = None
            return False

        self.gripper_object = None
        return True

    def place_at(self, coordinates):
        """Places the object which is being held by the gripper (if no
        object is being held -> exception error) at the given coordinates.
        After releasing the object, the gripper is moved to 10 cm above the ground.
        Raises ValueError if target coordinates are closer than 0.3 m or further than
        0.7 m  from base and if x < 0.1.

        returns True if succeeded, else False
        """
        if self.gripper_object is None:
            raise Exception("Gripper is holding no object")

        initial_movement = self.move_to(list(np.array(coordinates) + np.array([0,0,0.1])))
        if not initial_movement:
            print(f"Failed to move to coordinates: {coordinates}")
            return False

        self.wait(0.2)
        
        gripper_object_bottom, gripper_object_top = p.getAABB(self.objects[self.gripper_object])
        gripper_object_middle = list((np.array(gripper_object_bottom)+np.array(gripper_object_top))/2)
        gripper_object_height = gripper_object_top[2] - gripper_object_bottom[2]
        gripper_position = self.get_gripper_position()
        shift = list(np.array(gripper_position) - np.array(gripper_object_middle))

        target_coords = [
            coordinates[0] + shift[0],
            coordinates[1] + shift[1], 
            coordinates[2] + gripper_object_height / 2 + shift[2] + 0.002
        ]

        placing_movement = self.move_to(target_coords)
        if not placing_movement:
            print("Failed to preform placing movement")
            return False

        opened = self.open_gripper()
        if not opened:
            print("Failed to release object")
            return False

        final_move = self.move_to(list(np.array(coordinates) + np.array([0,0,0.1])))
        if not final_move:
            print(f"Failed to move away from the dropped object at {coordinates}")
            return False
        
        self.gripper_object = None
        return True


    #------------------Help functions------------------

    def _step(self, n=1):
        for _ in range(n):
            p.stepSimulation()
            if self.realtime:
                time.sleep(1/240)
    
    def _move_to_point(self, coordinates, timeout=3.0, tolerance=0.005):
        """Moves the gripper of the robot directly to the coordinates
    
        Returns True if it succeeded, else False
        """
        jointpositions = p.calculateInverseKinematics(self.robot, TARGET_HAND, targetPosition=coordinates, targetOrientation = GRIPPER_DOWN)
        for arm in ARM_JOINTS:
            p.setJointMotorControl2(self.robot, arm, controlMode=p.POSITION_CONTROL, targetPosition=jointpositions[arm])
            
        distance = 1
        step = 0
        while distance > tolerance:
            gripper_position = self.get_gripper_position()
            distance = np.linalg.norm(np.array(coordinates)-np.array(gripper_position))
                
            step += 1
            if step % 24 == 0:
                jointpositions = p.calculateInverseKinematics(self.robot, TARGET_HAND, targetPosition=coordinates, targetOrientation = GRIPPER_DOWN)
                for arm in ARM_JOINTS:
                    p.setJointMotorControl2(self.robot, arm, controlMode=p.POSITION_CONTROL, targetPosition=jointpositions[arm])
            if step >= timeout*240:
                return False
            self._step()
    
        return True

    def _check_workspace(self, x, y):
        """Checks if x- and y-coordinates are within the workspace of the robot, if not it raises a ValueError"""
        distance_to_base = math.hypot(x,y)
        if x < 0 or distance_to_base < 0.3 or distance_to_base > 7:
            raise ValueError(f"Target ({x},{y}) is outside the safe workspace. Choose a point with x > 0.1 and a distance between 0.3 and 0.7m from the base")

