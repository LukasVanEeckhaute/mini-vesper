import math
import time

import numpy as np
import pybullet as p

from mini_vesper.world import HOME, ARM_JOINTS, FINGER_JOINTS, TARGET_HAND

GRIPPER_DOWN = p.getQuaternionFromEuler([math.pi, 0, 0])

class Robot:
    def __init__(self, robot, objects, max_velocity=1.0, friction=1.0, realtime=True):
        self.robot = robot 
        self.objects = objects
        self.realtime = realtime
        self.velocity = max_velocity

        for arm in ARM_JOINTS:
            p.changeDynamics(self.robot, arm, maxJointVelocity=max_velocity)
        
        for finger in FINGER_JOINTS:
            p.changeDynamics(self.robot, finger, maxJointVelocity=max_velocity, lateralFriction=friction)

        self.go_home()

    def _step(self, n=1):
        for _ in range(n):
            p.stepSimulation()
            if self.realtime:
                time.sleep(1/240)

    def wait(self, seconds):
        self._step(int(seconds*240))

    def get_gripper_position(self):
        """Returns coordinates of gripper in a list."""
        return list(p.getLinkState(self.robot, TARGET_HAND)[4])

    def get_position(self, object_name):
        """Returns base coordinates of object as a list"""
        pos, _ = p.getBasePositionAndOrientation(self.objects[object_name])
        return list(pos)

    def _move_to_point(self, coordinates, timeout=3.0, tolerance=0.005):
        """Moves the gripper of the robot to the coordinates directly (not necessarily in a straight line)

        Returns True if it succeeded, else False
        """
        jointpositions = p.calculateInverseKinematics(self.robot, TARGET_HAND, targetPosition=coordinates, targetOrientation = GRIPPER_DOWN)
        for id in range(7):
            p.setJointMotorControl2(self.robot, id, controlMode=p.POSITION_CONTROL, targetPosition=jointpositions[id])
        
        distance = 1
        step = 0
        while distance > tolerance:
            gripper_position = self.get_gripper_position()
            distance = np.linalg.norm(np.array(coordinates)-np.array(gripper_position))
            
            step += 1
            if step % 24 == 0:
                jointpositions = p.calculateInverseKinematics(self.robot, TARGET_HAND, targetPosition=coordinates, targetOrientation = GRIPPER_DOWN)
                for id in range(7):
                    p.setJointMotorControl2(self.robot, id, controlMode=p.POSITION_CONTROL, targetPosition=jointpositions[id])
            if step >= timeout*240:
                return False
            self._step()

        return True

    def move_to(self, coordinates, L=0.01, timeout=3.0, tolerance=0.005):
        """Moves the gripper of the robot to the coordinates [x,y,z] in movements of length L to move in a straight line.
        
        returns True if it succeeded, else False.
        """
        gripper_coordinates = self.get_gripper_position()
        n = math.floor(np.linalg.norm(np.array(coordinates)-np.array(gripper_coordinates))/L)
        if n == 0:
            self._move_to_point(coordinates)

        for j in range(1,n+1):
            gripper_coordinates = self.get_gripper_position()
            target = [0,0,0]
            for axis in [0,1,2]:
                target[axis] = gripper_coordinates[axis] + (coordinates[axis] - gripper_coordinates[axis]) / (n-(j-1))
            
            self._move_to_point(target, tolerance=L)

        return True



    def go_home(self, timeout=3.0, tolerance=0.005):
        """Moves the robot with all its joints to the HOME position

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
        """Fully opens the gripper.
        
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
                return True
            if all(abs(v) < 0.001 for v in velocity):
                return False
            self._step()
            t += 1/240

        return False

    def close_gripper(self, timeout=1.0, tolerance=0.005):
        """Closes the gripper until the fingers aren't moving.
        
        Returns True if fingers don't fully close and grip something, else False
        """
        for finger in FINGER_JOINTS:
            p.setJointMotorControl2(self.robot, finger, p.POSITION_CONTROL, targetPosition=0.0, force=5)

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
        """Grips an object and picks it up to HOME position

        Returns True if succeeded, else False
        """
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
        if not(abs(gripper_coordinates[2] - object_coordinates[2]) < 0.005):
            print("Object hasn't been lifted")
            return False

        return True

        
        


    
         
        


