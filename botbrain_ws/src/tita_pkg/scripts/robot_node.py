#!/usr/bin/env python3
"""
Unified Tita robot node.

Bridges the Tita's internal ROS 2 topics (prefixed with `tita_namespace`, the
robot's serial) and the BotBrain stack (unprefixed). Merges the former
tita_read.py (robot -> BotBrain) and tita_write.py (BotBrain -> robot) into the
single `robot_node` the state machine manages, matching go2/go2w/g1.

Two distinct prefixes are in play:
  - `tita_namespace`: the serial that prefixes the Tita's own topics.
  - `prefix`: prefixes TF frame names only (fleet namespacing, unused here).
"""
import rclpy
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn, State
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, Image, JointState, BatteryState
from tf2_ros import TransformBroadcaster
from tita_locomotion_interfaces.msg import LocomotionCmd
from bot_custom_interfaces.srv import Mode
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
import threading
import time


class RobotNode(LifecycleNode):
    def __init__(self):
        super().__init__('robot_node')
        self.prefix = ''
        self.tita_namespace = ''

        # --- write side (BotBrain -> Tita) ---
        self.cmd_vel_subscriber = None
        self.command_pub = None
        self.mode_service = None
        self.param_set_client = None
        self.param_setting_thread = None
        # cmd_vel watchdog: stops the base if cmd_vel_out goes silent while moving.
        # Replaces the former upstream zero-velocity heartbeat.
        self.watchdog_timer = None
        self.last_cmd_vel_time = None
        self._moving = False

        # --- read side (Tita -> BotBrain) ---
        self.odometry_subscriber = None
        self.joint_state_subscriber = None
        self.imu_subscriber = None
        self.point_cloud_subscriber = None
        self.camera_subscriber = None

        self.tf_broadcaster = None
        self.odom_pub = None
        self.imu_pub = None
        self.camera_pub = None
        self.pointcloud_pub = None
        self.joint_state_pub = None
        self.left_battery_state = None
        self.right_battery_state = None
        self.battery_state_pub = None
        self.battery_timer = None

        self.get_logger().info('Lifecycle node created, currently in Unconfigured state.')

    def on_configure(self, state):
        self.get_logger().info('on_configure() is called.')
        self.declare_parameter('prefix', '')
        self.declare_parameter('tita_namespace', '')
        self.prefix = self.get_parameter('prefix').value
        self.tita_namespace = self.get_parameter('tita_namespace').value

        # Build namespace prefix with proper slash handling
        namespace_prefix = f'/{self.tita_namespace}' if self.tita_namespace else ''

        # --- write side ---
        self.cmd_vel_subscriber = self.create_subscription(Twist, 'cmd_vel_out', self.cmd_vel_callback, 1)
        self.command_pub = self.create_lifecycle_publisher(LocomotionCmd, f'{namespace_prefix}/command/user/command', 1)
        self.mode_service = self.create_service(Mode, 'mode', self.mode_callback)
        self.param_set_client = self.create_client(SetParameters, f'{namespace_prefix}/active_command_node/set_parameters')

        # --- read side ---
        self.odometry_subscriber = self.create_subscription(Odometry, f'{namespace_prefix}/chassis/odometry', self.odometry_callback, 10)
        self.joint_state_subscriber = self.create_subscription(JointState, f'{namespace_prefix}/joint_states', self.joint_state_callback, 10)
        self.imu_subscriber = self.create_subscription(Imu, f'{namespace_prefix}/imu_sensor_broadcaster', self.imu_callback, 10)
        self.point_cloud_subscriber = self.create_subscription(PointCloud2, f'{namespace_prefix}/perception/camera/point_cloud', self.point_cloud_callback, 10)
        self.camera_subscriber = self.create_subscription(Image, f'{namespace_prefix}/perception/camera/image/raw', self.camera_callback, 10)
        self.left_battery_subscriber = self.create_subscription(BatteryState, f'{namespace_prefix}/system/battery/left', self.left_battery_callback, 10)
        self.right_battery_subscriber = self.create_subscription(BatteryState, f'{namespace_prefix}/system/battery/right', self.right_battery_callback, 10)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_lifecycle_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_lifecycle_publisher(Imu, 'imu/data', 10)
        self.camera_pub = self.create_lifecycle_publisher(Image, 'camera/image', 10)
        self.pointcloud_pub = self.create_lifecycle_publisher(PointCloud2, 'pointcloud', 10)
        self.joint_state_pub = self.create_lifecycle_publisher(JointState, 'joint_states', 10)
        self.battery_state_pub = self.create_lifecycle_publisher(BatteryState, 'battery', 10)

        self.get_logger().info('Node configured.')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        self.get_logger().info('on_activate() is called.')
        super().on_activate(state)

        # cmd_vel watchdog: brakes the base if cmd_vel_out goes silent while moving.
        self.last_cmd_vel_time = self.get_clock().now()
        self._moving = False
        self.watchdog_timer = self.create_timer(0.1, self._cmd_vel_watchdog)

        # Start parameter setting in background thread
        self.param_setting_thread = threading.Thread(target=self._set_use_sdk_parameter)
        self.param_setting_thread.daemon = True
        self.param_setting_thread.start()

        self.battery_timer = self.create_timer(1.0, self.battery_timer_callback)

        self.get_logger().info('Node activated.')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self.get_logger().info('on_deactivate() is called.')
        if self.watchdog_timer is not None:
            self.destroy_timer(self.watchdog_timer)
            self.watchdog_timer = None
        if self.battery_timer:
            self.destroy_timer(self.battery_timer)
            self.battery_timer = None
        super().on_deactivate(state)
        self.get_logger().info('Node deactivated.')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state):
        self.get_logger().info('on_cleanup() is called.')
        if self.watchdog_timer is not None:
            self.destroy_timer(self.watchdog_timer)
            self.watchdog_timer = None

        # --- write side ---
        self.destroy_subscription(self.cmd_vel_subscriber)
        self.destroy_publisher(self.command_pub)
        self.destroy_service(self.mode_service)

        # --- read side ---
        self.destroy_subscription(self.odometry_subscriber)
        self.destroy_subscription(self.joint_state_subscriber)
        self.destroy_subscription(self.imu_subscriber)
        self.destroy_subscription(self.point_cloud_subscriber)
        self.destroy_subscription(self.camera_subscriber)

        self.destroy_publisher(self.odom_pub)
        self.destroy_publisher(self.imu_pub)
        self.destroy_publisher(self.camera_pub)
        self.destroy_publisher(self.pointcloud_pub)
        self.destroy_publisher(self.joint_state_pub)
        self.destroy_publisher(self.battery_state_pub)

        self.get_logger().info('Node cleaned up.')
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self.get_logger().info('on_shutdown() is called.')
        return TransitionCallbackReturn.SUCCESS

    # ------------------------------------------------------------------
    # Write side (BotBrain -> Tita)
    # ------------------------------------------------------------------

    def _set_use_sdk_parameter(self):
        """Set use_sdk parameter to true with retry logic"""
        max_retries = 10
        retry_delay = 10.0  # seconds

        for attempt in range(max_retries):
            try:
                # Wait for the service to be available
                if not self.param_set_client.wait_for_service(timeout_sec=5.0):
                    self.get_logger().warn(f'Parameter service not available, attempt {attempt + 1}/{max_retries}')
                    time.sleep(retry_delay)
                    continue

                # Create parameter
                param = Parameter()
                param.name = 'use_sdk'
                param.value = ParameterValue()
                param.value.type = ParameterType.PARAMETER_BOOL
                param.value.bool_value = True

                # Create request
                request = SetParameters.Request()
                request.parameters = [param]

                # Call service
                future = self.param_set_client.call_async(request)

                # Wait for response with timeout
                start_time = time.time()
                while not future.done() and (time.time() - start_time) < 5.0:
                    time.sleep(0.1)

                if future.done():
                    response = future.result()
                    if response and len(response.results) > 0 and response.results[0].successful:
                        self.get_logger().info('Successfully set use_sdk parameter to true')
                        return
                    else:
                        reason = response.results[0].reason if response and len(response.results) > 0 else "Unknown error"
                        self.get_logger().warn(f'Failed to set parameter: {reason}, attempt {attempt + 1}/{max_retries}')
                else:
                    self.get_logger().warn(f'Service call timeout, attempt {attempt + 1}/{max_retries}')

            except Exception as e:
                self.get_logger().warn(f'Exception setting parameter: {str(e)}, attempt {attempt + 1}/{max_retries}')

            time.sleep(retry_delay)

        self.get_logger().error('Failed to set use_sdk parameter after all retry attempts')

    def cmd_vel_callback(self, msg):
        self.last_cmd_vel_time = self.get_clock().now()
        self._moving = (msg.linear.x != 0.0 or msg.linear.y != 0.0 or msg.angular.z != 0.0)
        cmd = LocomotionCmd()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.fsm_mode = 'balance'
        cmd.twist = msg
        self.command_pub.publish(cmd)

    def _cmd_vel_watchdog(self):
        # Stop the base once if commands stall while the last command was non-zero.
        if not self._moving or self.last_cmd_vel_time is None:
            return
        elapsed = (self.get_clock().now() - self.last_cmd_vel_time).nanoseconds / 1e9
        if elapsed > 0.3:
            self.get_logger().warn('cmd_vel_out silent for >0.3s while moving — stopping base')
            cmd = LocomotionCmd()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.fsm_mode = 'balance'
            cmd.twist = Twist()  # all-zeros
            self.command_pub.publish(cmd)
            self._moving = False  # fire once per idle episode

    def mode_callback(self, request, response):
        self.get_logger().info("Mode service called.")
        if request.mode == "stand_up":
            request.mode = "transform_up"
        if request.mode == "stand_down":
            request.mode = "transform_down"
        try:
            cmd = LocomotionCmd()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.fsm_mode = request.mode
            self.command_pub.publish(cmd)
            self.get_logger().info(f'Robot mode changed to: {cmd.fsm_mode}')

            response.success = True
            response.message = f'Successfully changed mode to {cmd.fsm_mode}'

        except Exception as e:
            self.get_logger().error(f'Failed to change mode: {str(e)}')
            response.success = False
            response.message = f'Failed to change mode: {str(e)}'

        return response

    # ------------------------------------------------------------------
    # Read side (Tita -> BotBrain)
    # ------------------------------------------------------------------

    def odometry_callback(self, msg):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = f'{self.prefix}odom'
        transform.child_frame_id = f'{self.prefix}base_link'
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation.x = msg.pose.pose.orientation.x
        transform.transform.rotation.y = msg.pose.pose.orientation.y
        transform.transform.rotation.z = msg.pose.pose.orientation.z
        transform.transform.rotation.w = msg.pose.pose.orientation.w
        self.tf_broadcaster.sendTransform(transform)

        odom = msg
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = f'{self.prefix}odom'
        odom.child_frame_id = f'{self.prefix}base_link'
        self.odom_pub.publish(odom)

    def imu_callback(self, msg):
        imu = msg
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = f'{self.prefix}imu_link'
        self.imu_pub.publish(imu)

    def camera_callback(self, msg):
        camera = msg
        camera.header.stamp = self.get_clock().now().to_msg()
        camera.header.frame_id = f'{self.prefix}right_camera'
        self.camera_pub.publish(camera)

    def point_cloud_callback(self, msg):
        lidar = msg
        lidar.header.stamp = self.get_clock().now().to_msg()
        lidar.header.frame_id = f'{self.prefix}left_camera'
        self.pointcloud_pub.publish(lidar)

    def joint_state_callback(self, msg):
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        joint_state_msg.name = [
            f'{self.prefix}joint_left_leg_1', f'{self.prefix}joint_left_leg_2',
            f'{self.prefix}joint_left_leg_3', f'{self.prefix}joint_left_leg_4',
            f'{self.prefix}joint_right_leg_1', f'{self.prefix}joint_right_leg_2',
            f'{self.prefix}joint_right_leg_3', f'{self.prefix}joint_right_leg_4'
        ]
        joint_state_msg.position = msg.position
        joint_state_msg.velocity = msg.velocity
        joint_state_msg.effort = msg.effort
        self.joint_state_pub.publish(joint_state_msg)

    def left_battery_callback(self, msg):
        self.left_battery_state = msg

    def right_battery_callback(self, msg):
        self.right_battery_state = msg

    def battery_timer_callback(self):
        if self.left_battery_state is not None and self.right_battery_state is not None:
            battery_msg = BatteryState()
            battery_msg.header.stamp = self.get_clock().now().to_msg()
            battery_msg.header.frame_id = f'{self.prefix}base_link'

            battery_msg.voltage = (self.left_battery_state.voltage + self.right_battery_state.voltage) / 2.0
            battery_msg.percentage = (self.left_battery_state.percentage + self.right_battery_state.percentage) / 2.0 / 100.0

            battery_msg.temperature = max(self.left_battery_state.temperature, self.right_battery_state.temperature)
            battery_msg.current = self.left_battery_state.current + self.right_battery_state.current
            battery_msg.charge = self.left_battery_state.charge + self.right_battery_state.charge
            battery_msg.capacity = self.left_battery_state.capacity + self.right_battery_state.capacity
            battery_msg.design_capacity = self.left_battery_state.design_capacity + self.right_battery_state.design_capacity

            if self.left_battery_state.power_supply_status == self.right_battery_state.power_supply_status:
                battery_msg.power_supply_status = self.left_battery_state.power_supply_status
            else:
                battery_msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN

            if self.left_battery_state.power_supply_health == self.right_battery_state.power_supply_health:
                battery_msg.power_supply_health = self.left_battery_state.power_supply_health
            else:
                battery_msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN

            battery_msg.power_supply_technology = self.left_battery_state.power_supply_technology
            battery_msg.present = self.left_battery_state.present and self.right_battery_state.present

            self.battery_state_pub.publish(battery_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RobotNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
