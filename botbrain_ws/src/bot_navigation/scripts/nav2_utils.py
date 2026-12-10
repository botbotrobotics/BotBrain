#!/usr/bin/env python3

import threading
import time

import rclpy
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_action_status_default
from std_srvs.srv import Trigger
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose, FollowWaypoints

TERMINAL_STATUSES = (
    GoalStatus.STATUS_SUCCEEDED,
    GoalStatus.STATUS_CANCELED,
    GoalStatus.STATUS_ABORTED,
)

# Max time to wait for a canceled goal to report a terminal status
# (FollowWaypoints can be inside the 1 s pause at a waypoint)
GOAL_FINISH_TIMEOUT_SEC = 2.0


class Nav2Utils(LifecycleNode):
    def __init__(self):
        super().__init__('nav2_utils')

        self._cancel_nav_client = None
        self._cancel_waypoints_client = None
        self._cancel_service = None
        self._nav_status_sub = None
        self._waypoints_status_sub = None
        self._callback_group = ReentrantCallbackGroup()

        # Latest status of each goal per action ({'nav'|'waypoints': {goal_id bytes: status}})
        self._goal_status = {'nav': {}, 'waypoints': {}}
        self._goal_status_cv = threading.Condition()

        self.get_logger().info('Nav2 Utils lifecycle node created')

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """
        Configuring state callback
        """
        self.get_logger().info('Configuring Nav2 Utils node')

        # Create service clients to cancel action goals
        self._cancel_nav_client = self.create_client(
            CancelGoal,
            '/navigate_to_pose/_action/cancel_goal',
            callback_group=self._callback_group
        )

        self._cancel_waypoints_client = self.create_client(
            CancelGoal,
            '/follow_waypoints/_action/cancel_goal',
            callback_group=self._callback_group
        )

        # Track goal status so the cancel only returns once the goals have actually finished
        self._nav_status_sub = self.create_subscription(
            GoalStatusArray,
            '/navigate_to_pose/_action/status',
            lambda msg: self._status_callback('nav', msg),
            qos_profile_action_status_default,
            callback_group=self._callback_group
        )

        self._waypoints_status_sub = self.create_subscription(
            GoalStatusArray,
            '/follow_waypoints/_action/status',
            lambda msg: self._status_callback('waypoints', msg),
            qos_profile_action_status_default,
            callback_group=self._callback_group
        )

        # Create service to cancel Nav2 goal
        self._cancel_service = self.create_service(
            Trigger,
            '/cancel_nav2_goal',
            self.cancel_goal_callback,
            callback_group=self._callback_group
        )

        self.get_logger().info('Nav2 Utils node configured')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """
        Activating state callback
        """
        self.get_logger().info('Activating Nav2 Utils node')
        self.get_logger().info('Service /cancel_nav2_goal is active and ready')
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """
        Deactivating state callback
        """
        self.get_logger().info('Deactivating Nav2 Utils node')
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        """
        Cleanup state callback
        """
        self.get_logger().info('Cleaning up Nav2 Utils node')

        if self._cancel_service:
            self.destroy_service(self._cancel_service)
            self._cancel_service = None

        if self._cancel_nav_client:
            self.destroy_client(self._cancel_nav_client)
            self._cancel_nav_client = None

        if self._cancel_waypoints_client:
            self.destroy_client(self._cancel_waypoints_client)
            self._cancel_waypoints_client = None

        if self._nav_status_sub:
            self.destroy_subscription(self._nav_status_sub)
            self._nav_status_sub = None

        if self._waypoints_status_sub:
            self.destroy_subscription(self._waypoints_status_sub)
            self._waypoints_status_sub = None

        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        """
        Shutdown state callback
        """
        self.get_logger().info('Shutting down Nav2 Utils node')
        return TransitionCallbackReturn.SUCCESS

    def _status_callback(self, action, msg):
        """
        Store the latest status of every goal of an action and wake up whoever is waiting on it
        """
        statuses = {bytes(s.goal_info.goal_id.uuid): s.status for s in msg.status_list}
        with self._goal_status_cv:
            self._goal_status[action] = statuses
            self._goal_status_cv.notify_all()

    def _running_goal_ids(self, action):
        """
        Goals of an action that have not reached a terminal status yet
        """
        with self._goal_status_cv:
            return [goal_id for goal_id, status in self._goal_status[action].items()
                    if status not in TERMINAL_STATUSES]

    def _wait_goals_finished(self, action, goal_ids, timeout):
        """
        Wait until every goal in goal_ids reports a terminal status (SUCCEEDED/CANCELED/ABORTED).
        Returns True if they all finished before the timeout
        """
        deadline = time.monotonic() + timeout
        with self._goal_status_cv:
            while True:
                statuses = self._goal_status[action]
                if all(statuses.get(goal_id) in TERMINAL_STATUSES for goal_id in goal_ids):
                    return True
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._goal_status_cv.wait(remaining)

    def _cancel_and_wait(self, client, action, name):
        """
        Cancel all goals of an action and wait for them to finish.
        Returns (goal_cancelled, finished)
        """
        if not client.service_is_ready():
            return False, True

        try:
            result = client.call(CancelGoal.Request())
        except Exception as e:
            self.get_logger().error(f'Error canceling {name} goal: {str(e)}')
            return False, True

        if not result or len(result.goals_canceling) == 0:
            return False, True

        goal_ids = [bytes(g.goal_id.uuid) for g in result.goals_canceling]
        start = time.monotonic()
        finished = self._wait_goals_finished(action, goal_ids, GOAL_FINISH_TIMEOUT_SEC)
        elapsed_ms = (time.monotonic() - start) * 1000.0

        if finished:
            self.get_logger().info(f'{name} goal cancelled (finished after {elapsed_ms:.0f} ms)')
        else:
            self.get_logger().warn(
                f'{name} goal cancel requested, but it did not finish within '
                f'{GOAL_FINISH_TIMEOUT_SEC:.1f} s')

        return True, finished

    def cancel_goal_callback(self, request, response):
        """
        Service callback to cancel the current Nav2 goal (both NavigateToPose and FollowWaypoints).
        Only responds after the cancelled goals have finished, so a new goal can be sent right away
        """
        # Cancel NavigateToPose first and wait for it to finish
        nav_cancelled, nav_finished = self._cancel_and_wait(
            self._cancel_nav_client, 'nav', 'NavigateToPose')

        # If a route is running, let FollowWaypoints end it by itself (stop_on_failure: true) instead
        # of cancelling it: it only ends after processing the cancelled waypoint's result. Cancelling
        # the route while that result is unprocessed leaves it queued, and it deadlocks the next
        # FollowWaypoints goal (Nav2 Humble waypoint_follower bug)
        route_ended_alone = False
        if nav_cancelled:
            route_ids = self._running_goal_ids('waypoints')
            if route_ids and self._wait_goals_finished('waypoints', route_ids, GOAL_FINISH_TIMEOUT_SEC):
                route_ended_alone = True
                self.get_logger().info('FollowWaypoints goal ended after its waypoint was cancelled')

        # Cancel FollowWaypoints directly only if it is still running: paused at a waypoint
        # (no waypoint active, so no result pending) or it did not end in time
        waypoints_cancelled, waypoints_finished = self._cancel_and_wait(
            self._cancel_waypoints_client, 'waypoints', 'FollowWaypoints')

        goal_cancelled = nav_cancelled or waypoints_cancelled or route_ended_alone

        # Build response
        if not (nav_finished and waypoints_finished):
            response.success = False
            response.message = 'Cancel requested, but the robot did not confirm the goal finished'
            self.get_logger().warn('Navigation goal cancel not confirmed')
        elif goal_cancelled:
            response.success = True
            response.message = 'Navigation goal cancelled'
            self.get_logger().info('Navigation goal cancelled successfully')
        else:
            response.success = True
            response.message = 'No active navigation goals to cancel'
            self.get_logger().info('No active navigation goals found')

        return response


def main(args=None):
    rclpy.init(args=args)

    nav2_utils_node = Nav2Utils()
    executor = MultiThreadedExecutor()
    executor.add_node(nav2_utils_node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        nav2_utils_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
