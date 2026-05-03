#!/usr/bin/env python3

import time
 
import rclpy

from rclpy.node import Node

from pymycobot.mycobot import MyCobot
 
 
class MyCobotPickPlaceNode(Node):

    def __init__(self):

        super().__init__('mycobot_pick_place_node')
 
        # ---------------- Parameters ----------------

        self.declare_parameter('port', '/dev/ttyAMA0')

        self.declare_parameter('baud', 1000000)
 
        self.declare_parameter('speed', 40)

        self.declare_parameter('approach_offset', 80.0)

        self.declare_parameter('gripper_open', 100)

        self.declare_parameter('gripper_close', 30)

        self.declare_parameter('gripper_delay', 1.5)
 
        self.declare_parameter('rx', 180.0)

        self.declare_parameter('ry', 0.0)

        self.declare_parameter('rz', 0.0)
 
        self.declare_parameter('home_angles', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
 
        # pick target

        self.declare_parameter('brick_x', 180.0)

        self.declare_parameter('brick_y', 0.0)

        self.declare_parameter('brick_z', 50.0)
 
        # place target

        self.declare_parameter('bin_x', 150.0)

        self.declare_parameter('bin_y', -100.0)

        self.declare_parameter('bin_z', 60.0)
 
        self.port = self.get_parameter('port').value

        self.baud = self.get_parameter('baud').value
 
        self.SPEED = self.get_parameter('speed').value

        self.APPROACH_OFFSET = self.get_parameter('approach_offset').value

        self.GRIPPER_OPEN = self.get_parameter('gripper_open').value

        self.GRIPPER_CLOSE = self.get_parameter('gripper_close').value

        self.GRIPPER_DELAY = self.get_parameter('gripper_delay').value
 
        self.RX = self.get_parameter('rx').value

        self.RY = self.get_parameter('ry').value

        self.RZ = self.get_parameter('rz').value
 
        self.HOME_ANGLES = self.get_parameter('home_angles').value
 
        self.brick_x = self.get_parameter('brick_x').value

        self.brick_y = self.get_parameter('brick_y').value

        self.brick_z = self.get_parameter('brick_z').value
 
        self.bin_x = self.get_parameter('bin_x').value

        self.bin_y = self.get_parameter('bin_y').value

        self.bin_z = self.get_parameter('bin_z').value
 
        # ---------------- Connect ----------------

        self.get_logger().info(f'Connecting to MyCobot: {self.port}, baud={self.baud}')

        self.mc = MyCobot(self.port, self.baud)

        time.sleep(0.5)
 
        
        self.timer = self.create_timer(1.0, self.start_once)

        self.started = False
 
    def start_once(self):

        if self.started:

            return

        self.started = True

        self.timer.cancel()
 
        self.get_logger().info('Starting pick and place task...')

        try:

            self.pick_object(self.brick_x, self.brick_y, self.brick_z)

            self.release_object(self.bin_x, self.bin_y, self.bin_z)

            self.get_logger().info('Pick and place finished successfully.')

        except Exception as e:

            self.get_logger().error(f'Execution failed: {e}')
 
    def wait_for_move(self, timeout=8.0):

        time.sleep(0.5)

        start = time.time()

        while time.time() - start < timeout:

            try:

                if not self.mc.is_moving():

                    break

            except Exception as e:

                self.get_logger().warn(f'is_moving() failed: {e}')

                break

            time.sleep(0.1)
 
    def open_gripper(self):

        self.get_logger().info('Opening gripper')

        self.mc.set_gripper_value(self.GRIPPER_OPEN, self.SPEED)

        time.sleep(self.GRIPPER_DELAY)
 
    def close_gripper(self):

        self.get_logger().info('Closing gripper')

        self.mc.set_gripper_value(self.GRIPPER_CLOSE, self.SPEED)

        time.sleep(self.GRIPPER_DELAY)
 
    def go_home(self):

        self.get_logger().info('Returning to HOME')

        self.mc.send_angles(self.HOME_ANGLES, self.SPEED)

        self.wait_for_move()
 
    def pick_object(self, x, y, z):

        hover_z = z + self.APPROACH_OFFSET

        self.get_logger().info(f'Pick target: x={x}, y={y}, z={z}')
 
        self.open_gripper()
 
        self.get_logger().info(f'Move above target: z={hover_z}')

        self.mc.send_coords([x, y, hover_z, self.RX, self.RY, self.RZ], self.SPEED, 1)

        self.wait_for_move()
 
        self.get_logger().info(f'Descend to target: z={z}')

        self.mc.send_coords([x, y, z, self.RX, self.RY, self.RZ], self.SPEED, 1)

        self.wait_for_move()
 
        self.close_gripper()
 
        self.get_logger().info(f'Lift back to z={hover_z}')

        self.mc.send_coords([x, y, hover_z, self.RX, self.RY, self.RZ], self.SPEED, 1)

        self.wait_for_move()
 
        self.go_home()
 
    def release_object(self, x, y, z):

        hover_z = z + self.APPROACH_OFFSET

        self.get_logger().info(f'Release target: x={x}, y={y}, z={z}')
 
        self.get_logger().info(f'Move above bin: z={hover_z}')

        self.mc.send_coords([x, y, hover_z, self.RX, self.RY, self.RZ], self.SPEED, 1)

        self.wait_for_move()
 
        self.get_logger().info(f'Lower into bin: z={z}')

        self.mc.send_coords([x, y, z, self.RX, self.RY, self.RZ], self.SPEED, 1)

        self.wait_for_move()
 
        self.open_gripper()
 
        self.get_logger().info(f'Lift back to z={hover_z}')

        self.mc.send_coords([x, y, hover_z, self.RX, self.RY, self.RZ], self.SPEED, 1)

        self.wait_for_move()
 
        self.go_home()
 
 
def main(args=None):

    rclpy.init(args=args)

    node = MyCobotPickPlaceNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()
 
 
if __name__ == '__main__':

    main()
 