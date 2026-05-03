#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import String
from pymycobot.mycobot import MyCobot


class ArmNode(Node):

    def __init__(self):
        super().__init__('arm_node')

        # Parameters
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

        self.port           = self.get_parameter('port').value
        self.baud           = self.get_parameter('baud').value
        self.SPEED          = self.get_parameter('speed').value
        self.APPROACH_OFFSET= self.get_parameter('approach_offset').value
        self.GRIPPER_OPEN   = self.get_parameter('gripper_open').value
        self.GRIPPER_CLOSE  = self.get_parameter('gripper_close').value
        self.GRIPPER_DELAY  = self.get_parameter('gripper_delay').value
        self.RX             = self.get_parameter('rx').value
        self.RY             = self.get_parameter('ry').value
        self.RZ             = self.get_parameter('rz').value
        self.HOME_ANGLES    = list(self.get_parameter('home_angles').value)

        # State 
        # Prevents the arm from accepting a new command while it is busy
        self.arm_busy = False

        # Connect to arm 
        self.get_logger().info(f'Connecting to MyCobot on {self.port} at baud {self.baud}')
        self.mc = MyCobot(self.port, self.baud)
        time.sleep(0.5)
        self.get_logger().info('MyCobot connected.')

        # Subscribers 

        # Camera (or terminal demo) publishes brick coordinates here
        # Message type: geometry_msgs/Point  { x, y, z }
        self.brick_sub = self.create_subscription(
            msg_type = Point,
            topic='/brick_pose',
            callback=self.brick_pose_callback,
            qos_profile=10
        )

        # Camera (or terminal demo) publishes bin coordinates here
        # This is only expected AFTER arm_status = "PICK_COMPLETE"
        self.bin_sub = self.create_subscription(
            msg_type = Point,
            topic = '/bin_pose',
            callback = self.bin_pose_callback,
            qos_profile = 10
        )

        # Publishers 

        # Arm broadcasts its current status to the rest of the system
        # Messages published:
        #   "READY"         — node started, arm is idle
        #   "PICKING"       — arm is executing pick sequence
        #   "PICK_COMPLETE" — pick done, holding object, rover can now navigate to bin
        #   "DROPPING"      — arm is executing drop sequence
        #   "DROP_COMPLETE" — drop done, arm back at home, ready for next brick
        #   "ERROR"         — something went wrong
        self.status_pub = self.create_publisher(
            msg_type = String, 
            topic = '/arm_status',
            qos_profile = 10)

        # Small delay then publish READY so other nodes know arm is up
        self.create_timer(1.0, self.publish_ready)
        self._ready_published = False

        self.get_logger().info('Arm node ready. Listening on /brick_pose and /bin_pose')
        self.get_logger().info('Publishing status on /arm_status')


    #  PUBLISH READY (once on startup)                                    
    

    def publish_ready(self):
        if not self._ready_published:
            self._publish_status('READY')
            self._ready_published = True

    #  SUBSCRIBERS CALLBACKS                                              

    def brick_pose_callback(self, msg: Point):
        """
        Triggered when a brick coordinate is received on /brick_pose.
        Ignores the message if the arm is currently busy.
        """
        if self.arm_busy:
            self.get_logger().warn(
                'Received /brick_pose but arm is busy — ignoring. '
                'Wait for PICK_COMPLETE before sending again.'
            )
            return

        self.get_logger().info(
            f'Brick pose received → x:{msg.x:.1f}  y:{msg.y:.1f}  z:{msg.z:.1f}'
        )
        self.pick_object(msg.x, msg.y, msg.z)

    def bin_pose_callback(self, msg: Point):
        """
        Triggered when a bin coordinate is received on /bin_pose.
        Ignores the message if arm is not holding an object (not in PICK_COMPLETE state).
        """
        if self.arm_busy:
            self.get_logger().warn(
                'Received /bin_pose but arm is busy — ignoring.'
            )
            return

        if not hasattr(self, '_holding_object') or not self._holding_object:
            self.get_logger().warn(
                'Received /bin_pose but arm is not holding an object — ignoring. '
                'Pick a brick first.'
            )
            return

        self.get_logger().info(
            f'Bin pose received → x:{msg.x:.1f}  y:{msg.y:.1f}  z:{msg.z:.1f}'
        )
        self.release_object(msg.x, msg.y, msg.z)


    #  ARM SEQUENCES                                                      

    def pick_object(self, x, y, z):
        self.arm_busy = True
        self._holding_object = False
        hover_z = z + self.APPROACH_OFFSET

        self.get_logger().info(f'--- PICK SEQUENCE START → target: x={x} y={y} z={z} ---')
        self._publish_status('PICKING')

        try:
            # 1. Open gripper
            self.open_gripper()

            # 2. Move above target
            self.get_logger().info(f'[2] Moving above target (z={hover_z:.1f}mm)')
            self.mc.send_coords([x, y, hover_z, self.RX, self.RY, self.RZ], self.SPEED, 1)
            self.wait_for_move()

            # 3. Descend straight down
            self.get_logger().info(f'[3] Descending to target (z={z:.1f}mm)')
            self.mc.send_coords([x, y, z, self.RX, self.RY, self.RZ], self.SPEED, 1)
            self.wait_for_move()

            # 4. Grip
            self.close_gripper()

            # 5. Lift back up
            self.get_logger().info(f'[5] Lifting back up (z={hover_z:.1f}mm)')
            self.mc.send_coords([x, y, hover_z, self.RX, self.RY, self.RZ], self.SPEED, 1)
            self.wait_for_move()

            # 6. Return home
            self.go_home()

            self._holding_object = True
            self.arm_busy = False

            self.get_logger().info('--- PICK SEQUENCE COMPLETE ---')
            self._publish_status('PICK_COMPLETE')
            # LeoRover node will receive PICK_COMPLETE and begin navigating to bin

        except Exception as e:
            self.arm_busy = False
            self._holding_object = False
            self.get_logger().error(f'Pick sequence failed: {e}')
            self._publish_status('ERROR')

    def release_object(self, x, y, z):
        self.arm_busy = True
        hover_z = z + self.APPROACH_OFFSET

        self.get_logger().info(f'--- RELEASE SEQUENCE START → target: x={x} y={y} z={z} ---')
        self._publish_status('DROPPING')

        try:
            # 1. Move above bin
            self.get_logger().info(f'[1] Moving above bin (z={hover_z:.1f}mm)')
            self.mc.send_coords([x, y, hover_z, self.RX, self.RY, self.RZ], self.SPEED, 1)
            self.wait_for_move()

            # 2. Lower into bin
            self.get_logger().info(f'[2] Lowering into bin (z={z:.1f}mm)')
            self.mc.send_coords([x, y, z, self.RX, self.RY, self.RZ], self.SPEED, 1)
            self.wait_for_move()

            # 3. Release
            self.open_gripper()

            # 4. Lift back up
            self.get_logger().info(f'[4] Lifting back up (z={hover_z:.1f}mm)')
            self.mc.send_coords([x, y, hover_z, self.RX, self.RY, self.RZ], self.SPEED, 1)
            self.wait_for_move()

            # 5. Return home
            self.go_home()

            self._holding_object = False
            self.arm_busy = False

            self.get_logger().info('--- RELEASE SEQUENCE COMPLETE ---')
            self._publish_status('DROP_COMPLETE')
            # System can now look for the next brick

        except Exception as e:
            self.arm_busy = False
            self.get_logger().error(f'Release sequence failed: {e}')
            self._publish_status('ERROR')

    #  HELPERS                                                           

    def wait_for_move(self, timeout=8.0):
        time.sleep(0.5)
        start = time.time()
        while time.time() - start < timeout:
            try:
                if not self.mc.is_moving():
                    break
            except Exception as e:
                self.get_logger().warn(f'is_moving() check failed: {e}')
                break
            time.sleep(0.1)

    def open_gripper(self):
        self.get_logger().info('  → Opening gripper')
        self.mc.set_gripper_value(self.GRIPPER_OPEN, self.SPEED)
        time.sleep(self.GRIPPER_DELAY)

    def close_gripper(self):
        self.get_logger().info('  → Closing gripper')
        self.mc.set_gripper_value(self.GRIPPER_CLOSE, self.SPEED)
        time.sleep(self.GRIPPER_DELAY)

    def go_home(self):
        self.get_logger().info('  → Returning to HOME')
        self.mc.send_angles(self.HOME_ANGLES, self.SPEED)
        self.wait_for_move()

    def _publish_status(self, status: str):
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
        self.get_logger().info(f'[/arm_status] → {status}')


def main(args=None):

    try:
        rclpy.init(args=args)
        node = ArmNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as e:
        print(f'Arm node failed with error: {e}')

if __name__ == '__main__':
    main()
