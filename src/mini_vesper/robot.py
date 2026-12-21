import math
import time

import numpy as np
import pybullet as p

ARM_JOINTS = [0,1,2,3,4,5,6]
FINGER_JOINTS = [9,10]
TARGET_HAND = 11

GRIPPER_DOWN = p.getQuaternionFromEuler([math.pi, 0, 0])

class Robot:
    def __init__(self, robot, objects, realtime=True):
        self.robot = robot 
        self.objects = objects
        self.realtime = realtime

    def _step(self, n=1):
        for _ in range(n):
            p.stepSimulation()
            if self.realtime:
                time.sleep(1/240)

    def wait(self, seconds):
        self._step(int(seconds*240))

    def get_gripper_position(self):
        """Returns coordinates of gripper."""
        return p.getLinkState(self.robot, TARGET_HAND)[4]

    def get_position(self, object_name):
        """Returns base coordinates of object"""
        pos, _ = p.getBasePositionAndOrientation(self.objects[object_name])
        return pos

    def move_to(self, x, y, z, timeout=3.0, tolerance=0.005):
        """Moves the gripper of the robot to the coordinates (x,y,z).
        
        returns True if it succeeded, else False.
        """
        jointpositions = p.calculateInverseKinematics(self.robot, TARGET_HAND, targetPosition=[x,y,z], targetOrientation = GRIPPER_DOWN)
        for j in range(7):
            p.setJointMotorControl2(self.robot, j, controlMode=p.POSITION_CONTROL, targetPosition=jointpositions[j], maxVelocity = 1)
        
        distance = 1
        t = 0
        while distance > tolerance:
            gripper_position = self.get_gripper_position()
            distance = np.linalg.norm(np.array([x,y,z])-np.array(gripper_position))

            t+= 1/240
            if t % 1/24 == 0:
                jointpositions = p.calculateInverseKinematics(self.robot, TARGET_HAND, targetPosition=[x,y,z], targetOrientation = GRIPPER_DOWN)
                for j in range(7):
                    p.setJointMotorControl2(self.robot, j, controlMode=p.POSITION_CONTROL, targetPosition=jointpositions[j], maxVelocity = 1)


            if t >= timeout:
                return False
            self._step()

        return True

    def open_gripper(self, timeout = 1.0, tolerance=0.005):
        """Fully opens the gripper.
        
        Returns True if fingers fully extent, else False
        """
        for finger in FINGER_JOINTS:
            p.setJointMotorControl2(self.robot, finger, p.POSITION_CONTROL, targetPosition=0.04, force=20)

        self._step(10)
        t = 10/240
        while t < timeout:
            position = [p.getJointState(self.robot, f)[0] for f in FINGER_JOINTS]
            velocity = [p.getJointState(self.robot, f)[1] for f in FINGER_JOINTS]

            if all(p < tolerance for p in position):
                return True
            if all(abs(v) < 0.001 for v in velocity):
                return False
            self._step()
            t += 1/240

    def close_gripper(self, timeout=1.0, tolerance=0.005):
        """Closes the gripper until the fingers aren't moving.
        
        Returns True if fingers don't fully close and grip something, else False
        """
        for finger in FINGER_JOINTS:
            p.setJointMotorControl2(self.robot, finger, p.POSITION_CONTROL, targetPosition=0.0, force=20)

        self._step(10)
        t = 10/240
        while t < timeout:
            position = [p.getJointState(self.robot, f)[0] for f in FINGER_JOINTS]
            velocity = [p.getJointState(self.robot, f)[1] for f in FINGER_JOINTS]

            if all(p < tolerance for p in position):
                return False
            if all(abs(v) < 0.001 for v in velocity):
                return True
            self._step()
            t += 1/240
        return False
    
         
        


