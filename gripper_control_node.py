#!/usr/bin/env python3

import numpy as np
from enum import Enum, auto
import rclpy
from rclpy.node import Node

# Import message types
from sensor_msgs.msg import Range
from gripper_control.msg import GripperCommand #, AnyskinReading  # AnyskinReading may be custom, check if needed

# Import Anyskin library
try:
    from anyskin.sensor import AnySkinBase
except ImportError:
    exit(1)

class GripperState(Enum):
    WAITING_FOR_OBJECT = auto()
    GRASPING = auto()
    HOLDING = auto()
    ADJUSTING = auto()
    RELEASING = auto()

class GripperControlNode:
    # --- Constants ---
    # Thresholds from the requirements
    PROXIMITY_TRIGGER_DISTANCE_M = 0.15
    RELEASE_DISTANCE_M = 0.30
    CONTACT_THRESHOLD_BZ = -2000.0
    # 注意：你的需求是“Bz0均值达到2200时”。这通常意味着一个更强的负向力（例如-2200）。
    # 如果你的传感器Bz值确实是正数，请将下面的值改为 2200.0。
    ADJUST_THRESHOLD_BZ = -2200.0
    SLIP_UPPER_THRESHOLD_FACTOR = 2.0
    SLIP_LOWER_THRESHOLD_FACTOR = 0.5
    
    # Node configuration
    ROS_RATE_HZ = 20

    def __init__(self,anyskin_port='/dev/ttyACM0'):

        rospy.init_node('gripper_control_node')

        # --- State Machine ---
        self.state = GripperState.WAITING_FOR_OBJECT
        rospy.loginfo(f"Starting in state: {self.state.name}")

        # --- Sensor Data Storage ---
        self.anyskin_bx = None
        self.anyskin_by = None
        self.anyskin_bz = None
        self.tf02_distance = None
        self.x_ref = None
        self.y_ref = None

        # --- Hardware Initialization ---
        self._init_anyskin()

        # --- ROS Publishers and Subscribers ---
        self.gripper_cmd_pub = rospy.Publisher('/gripper_command', GripperCommand, queue_size=10)
        self.tf02_sub = rospy.Subscriber('/tf02/range', Range, self._tf02_callback)

    def _init_anyskin(self):


    def _tf02_callback(self, msg: Range):
        """Stores the latest distance from the TF02 sensor."""
        self.tf02_distance = msg.range


    def _read_anyskin_data(self):
        """Reads and processes a sample from the Anyskin sensor."""
        _, sample = self.sensor.get_sample()
        if sample is None:
            rospy.logwarn_throttle(5, "No data received from Anyskin sensor.")
            return False
        
        data = sample.reshape(-1, 4)
        self.anyskin_bx = data[:, 1]
        self.anyskin_by = data[:, 2]
        self.anyskin_bz = data[:, 3]
        return True

    def _send_gripper_command(self, command_str: str):
        """Publishes a command to the gripper."""
        cmd = GripperCommand()
        cmd.command = command_str
        self.gripper_cmd_pub.publish(cmd)
        rospy.loginfo(f"Sent command: '{command_str}'")

    def _change_state(self, new_state: GripperState):
        """Changes the state of the state machine and logs it."""
        if self.state != new_state:
            self.state = new_state
            rospy.loginfo(f"Transitioning to state: {self.state.name}")

    def run(self):
        """The main control loop running the state machine."""
        rate = rospy.Rate(self.ROS_RATE_HZ)
        while not rospy.is_shutdown():
            # Always read the latest sensor data
            anyskin_ok = self._read_anyskin_data()
            
            # --- State Machine Logic ---
            if self.state == GripperState.WAITING_FOR_OBJECT:
                if self.tf02_distance is not None and self.tf02_distance <= self.PROXIMITY_TRIGGER_DISTANCE_M:
                    self._send_gripper_command('start')
                    self._change_state(GripperState.GRASPING)

            elif self.state == GripperState.GRASPING:
                if anyskin_ok and np.mean(self.anyskin_bz) <= self.CONTACT_THRESHOLD_BZ:
                    self._send_gripper_command('stop')
                    self.x_ref = np.mean(self.anyskin_bx)
                    self.y_ref = np.mean(self.anyskin_by)
                    rospy.loginfo(f"Contact established. Baseline refs: x'={self.x_ref:.2f}, y'={self.y_ref:.2f}")
                    self._change_state(GripperState.HOLDING)

            elif self.state == GripperState.HOLDING:
                # Check for release condition first
                if self.tf02_distance is not None and self.tf02_distance >= self.RELEASE_DISTANCE_M:
                    self._send_gripper_command('release')
                    self._change_state(GripperState.RELEASING)
                    continue # Skip slip detection on this cycle

                # Check for slip condition
                if anyskin_ok and self.x_ref is not None:
                    is_slipping_x = np.any((self.anyskin_bx >= self.SLIP_UPPER_THRESHOLD_FACTOR * self.x_ref) | 
                                           (self.anyskin_bx <= self.SLIP_LOWER_THRESHOLD_FACTOR * self.x_ref))
                    is_slipping_y = np.any((self.anyskin_by >= self.SLIP_UPPER_THRESHOLD_FACTOR * self.y_ref) | 
                                           (self.anyskin_by <= self.SLIP_LOWER_THRESHOLD_FACTOR * self.y_ref))
                    
                    if is_slipping_x or is_slipping_y:
                        rospy.logwarn("Slip detected!")
                        self._send_gripper_command('adjust')
                        self._change_state(GripperState.ADJUSTING)

            elif self.state == GripperState.ADJUSTING:
                if anyskin_ok and np.mean(self.anyskin_bz) <= self.ADJUST_THRESHOLD_BZ:
                    rospy.loginfo("Grip re-established after adjustment.")
                    self._send_gripper_command('stop')
                    self._change_state(GripperState.HOLDING)

            elif self.state == GripperState.RELEASING:
                # After releasing, wait a moment then reset for the next cycle
                rospy.sleep(1.0) # Give the gripper time to open
                rospy.loginfo("Cycle complete. Resetting for next grasp.")
                self.x_ref = None
                self.y_ref = None
                self._change_state(GripperState.WAITING_FOR_OBJECT)

            rate.sleep()

if __name__ == '__main__':
    rclpy.init()
    node = GripperControlNode()
    rclpy.spin(node)
    rclpy.destroy_node()
    rclpy.shutdown()