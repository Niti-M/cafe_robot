#!/usr/bin/env python3
"""
Butler Node — Scenario-driven implementation
============================================
Select scenario by publishing to /scenario topic.
Then send table order via /order topic.

Topics:
  /scenario       (Int32)  — 1 to 7
  /order          (String) — "1" or "1,2,3"
  /butler/confirm (String) — "kitchen" or "table1"
  /butler/cancel  (String) — "1","2","3" or "all"
  /butler/status  (String) — current state (read-only)

Scenario commands:
  Scenario 1 (single table, no confirmation):
    ros2 topic pub /scenario std_msgs/msg/Int32 "data: 1" --once
    ros2 topic pub /order std_msgs/msg/String "data: '1'" --once

  Scenario 2 (wait for confirm, timeout → home):
    ros2 topic pub /scenario std_msgs/msg/Int32 "data: 2" --once
    ros2 topic pub /order std_msgs/msg/String "data: '1'" --once
    # Do nothing — robot times out and returns home

  Scenario 3 (kitchen/table timeout handling):
    ros2 topic pub /scenario std_msgs/msg/Int32 "data: 3" --once
    ros2 topic pub /order std_msgs/msg/String "data: '1'" --once
    ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'kitchen'" --once
    # Do NOT confirm table → robot goes kitchen → home

  Scenario 4 (cancel mid-travel):
    ros2 topic pub /scenario std_msgs/msg/Int32 "data: 4" --once
    ros2 topic pub /order std_msgs/msg/String "data: '1'" --once
    ros2 topic pub /butler/cancel std_msgs/msg/String "data: '1'" --once

  Scenario 5 (multiple tables, all confirmed):
    ros2 topic pub /scenario std_msgs/msg/Int32 "data: 5" --once
    ros2 topic pub /order std_msgs/msg/String "data: '1,2,3'" --once

  Scenario 6 (multiple tables, some timeout):
    ros2 topic pub /scenario std_msgs/msg/Int32 "data: 6" --once
    ros2 topic pub /order std_msgs/msg/String "data: '1,2,3'" --once
    ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'kitchen'" --once
    ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'table2'" --once
    # table1 and table3 timeout → robot goes kitchen → home

  Scenario 7 (cancel a specific table):
    ros2 topic pub /scenario std_msgs/msg/Int32 "data: 7" --once
    ros2 topic pub /order std_msgs/msg/String "data: '1,2,3'" --once
    ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'kitchen'" --once
    ros2 topic pub /butler/cancel std_msgs/msg/String "data: '2'" --once
    ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'table1'" --once
    ros2 topic pub /butler/confirm std_msgs/msg/String "data: 'table3'" --once
"""

import math
import threading
import rclpy
from rclpy.node            import Node
from rclpy.action          import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors       import MultiThreadedExecutor
from action_msgs.msg       import GoalStatus
from nav2_msgs.action      import NavigateToPose
from geometry_msgs.msg     import PoseStamped
from std_msgs.msg          import String, Int32


# ── Scenario configurations ────────────────────────────────────────────────────
SCENARIO_INFO = {
    1: 'Single table, NO confirmation needed — fully automatic',
    2: 'Single table, wait for confirm — timeout → home',
    3: 'Single table, kitchen+table timeout handling',
    4: 'Single table, cancel mid-travel',
    5: 'Multiple tables, NO confirmation — fully automatic',
    6: 'Multiple tables, some tables may timeout → kitchen → home',
    7: 'Multiple tables, cancel a specific table → skip it',
}

# Scenarios that require NO human confirmation (auto-proceed)
NO_CONFIRM_SCENARIOS = {1, 5}


def make_pose(x: float, y: float, yaw: float = 0.0) -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id    = 'map'
    p.pose.position.x    = float(x)
    p.pose.position.y    = float(y)
    p.pose.position.z    = 0.0
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


class ButlerNode(Node):

    def __init__(self):
        super().__init__('butler_node')

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter('timeout_sec', 15.0)
        self.declare_parameter('waypoints.home',    [0.0, -4.0,  1.5708])
        self.declare_parameter('waypoints.kitchen', [0.0,  2.0,  1.5708])
        self.declare_parameter('waypoints.table1',  [-3.0, 0.5, -1.5708])
        self.declare_parameter('waypoints.table2',  [0.0,  0.5, -1.5708])
        self.declare_parameter('waypoints.table3',  [3.0,  0.5, -1.5708])

        self.timeout_sec = self.get_parameter('timeout_sec').value
        self.waypoints = {
            'home':    self.get_parameter('waypoints.home').value,
            'kitchen': self.get_parameter('waypoints.kitchen').value,
            'table1':  self.get_parameter('waypoints.table1').value,
            'table2':  self.get_parameter('waypoints.table2').value,
            'table3':  self.get_parameter('waypoints.table3').value,
        }

        # ── Callback groups ───────────────────────────────────────────────────
        self._nav_cb  = MutuallyExclusiveCallbackGroup()
        self._sub_cb  = MutuallyExclusiveCallbackGroup()

        # ── Nav2 action client ────────────────────────────────────────────────
        self._nav = ActionClient(
            self, NavigateToPose, 'navigate_to_pose',
            callback_group=self._nav_cb)

        # ── Publishers ────────────────────────────────────────────────────────
        self._status_pub = self.create_publisher(String, '/butler/status', 10)

        # ── Subscribers ───────────────────────────────────────────────────────
        self.create_subscription(
            Int32, '/scenario', self._on_scenario, 10,
            callback_group=self._sub_cb)
        self.create_subscription(
            String, '/order', self._on_order, 10,
            callback_group=self._sub_cb)
        self.create_subscription(
            String, '/butler/confirm', self._on_confirm, 10,
            callback_group=self._sub_cb)
        self.create_subscription(
            String, '/butler/cancel', self._on_cancel, 10,
            callback_group=self._sub_cb)

        # ── State ─────────────────────────────────────────────────────────────
        self._scenario   = None   # currently active scenario number
        self._busy       = False
        self._busy_lock  = threading.Lock()

        self._current_goal_handle = None
        self._goal_lock           = threading.Lock()

        self._confirmation_event    = threading.Event()
        self._expected_confirmation = ''
        self._canceled_tables       = set()
        self._cancel_all            = False

        # ── Startup ───────────────────────────────────────────────────────────
        self.get_logger().info('=' * 55)
        self.get_logger().info('Butler node ready — waiting for scenario')
        self.get_logger().info('Step 1: Set scenario:')
        self.get_logger().info(
            '  ros2 topic pub /scenario std_msgs/msg/Int32 "data: 1" --once')
        self.get_logger().info('Step 2: Send order:')
        self.get_logger().info(
            '  ros2 topic pub /order std_msgs/msg/String "data: \'1\'" --once')
        self.get_logger().info('=' * 55)

        self._nav.wait_for_server()
        self.get_logger().info('Nav2 ready!')
        self._publish_status('IDLE — set /scenario first')

    # ── Status ────────────────────────────────────────────────────────────────

    def _publish_status(self, msg: str):
        self.get_logger().info(f'[STATUS] {msg}')
        self._status_pub.publish(String(data=msg))

    # ── Scenario selection ────────────────────────────────────────────────────

    def _on_scenario(self, msg: Int32):
        n = msg.data
        if n not in SCENARIO_INFO:
            self.get_logger().error(
                f'Invalid scenario: {n}. Choose 1–7.')
            return

        with self._busy_lock:
            if self._busy:
                self.get_logger().warn(
                    'Robot is busy — finish current delivery first')
                return

        self._scenario = n
        info = SCENARIO_INFO[n]
        self.get_logger().info('=' * 55)
        self.get_logger().info(f'SCENARIO {n} selected: {info}')
        self.get_logger().info('Now send the order via /order topic')
        if n in [2, 3, 6]:
            self.get_logger().info(
                f'Timeout set to {self.timeout_sec}s per location')
        if n in NO_CONFIRM_SCENARIOS:
            self.get_logger().info('No confirmation required — fully automatic')
        self.get_logger().info('=' * 55)
        self._publish_status(f'SCENARIO {n} ready — send /order now')

    # ── Order callback ────────────────────────────────────────────────────────

    def _on_order(self, msg: String):
        if self._scenario is None:
            self.get_logger().error(
                'No scenario selected! Publish to /scenario first.')
            self._publish_status('ERROR — set /scenario first')
            return

        tables = []
        for t in msg.data.split(','):
            t = t.strip().lower()
            if t in ['1', '2', '3']:
                tables.append(f'table{t}')
            elif t in ['table1', 'table2', 'table3']:
                tables.append(t)

        if not tables:
            self.get_logger().error(f'Invalid order: {msg.data}')
            return

        with self._busy_lock:
            if self._busy:
                self.get_logger().warn('Robot busy — ignoring order')
                return
            self._busy = True

        scenario = self._scenario
        self._scenario = None   # reset so next scenario must be set explicitly

        threading.Thread(
            target=self._run_scenario,
            args=(scenario, tables),
            daemon=True,
        ).start()

    # ── Confirm / Cancel callbacks ────────────────────────────────────────────

    def _on_confirm(self, msg: String):
        data = msg.data.strip().lower()
        self.get_logger().info(f'Confirmation: "{data}"')
        if data == self._expected_confirmation or \
                self._expected_confirmation == 'any':
            self._confirmation_event.set()

    def _on_cancel(self, msg: String):
        data = msg.data.strip().lower()
        if data == 'all':
            self._cancel_all = True
            self._cancel_nav()
        elif data in ['1', '2', '3']:
            table = f'table{data}'
            self._canceled_tables.add(table)
            self.get_logger().info(f'Cancel for {table}')
            if self._expected_confirmation == table:
                self._cancel_nav()
        elif data in ['table1', 'table2', 'table3']:
            self._canceled_tables.add(data)
            self.get_logger().info(f'Cancel for {data}')
            if self._expected_confirmation == data:
                self._cancel_nav()

    def _cancel_nav(self):
        with self._goal_lock:
            if self._current_goal_handle:
                self._current_goal_handle.cancel_goal_async()

    # ── Scenario dispatcher ───────────────────────────────────────────────────

    def _run_scenario(self, scenario: int, tables: list):
        """Dispatch to the correct scenario logic."""
        self._canceled_tables.clear()
        self._cancel_all = False

        self.get_logger().info('=' * 55)
        self.get_logger().info(
            f'RUNNING SCENARIO {scenario}: {SCENARIO_INFO[scenario]}')
        self.get_logger().info(f'Tables: {tables}')
        self.get_logger().info('=' * 55)

        # Scenarios 1 & 5 — fully automatic (no confirmation)
        if scenario in {1, 5}:
            self._scenario_auto(tables)

        # Scenario 2 — single table, wait for confirm, timeout → home
        elif scenario == 2:
            self._scenario_with_confirm(tables, kitchen_required=True)

        # Scenario 3 — kitchen/table timeout edge cases
        elif scenario == 3:
            self._scenario_with_confirm(tables, kitchen_required=True)

        # Scenario 4 — cancellation mid-travel
        elif scenario == 4:
            self._scenario_with_confirm(tables, kitchen_required=True)

        # Scenario 6 — multi-table, some timeout
        elif scenario == 6:
            self._scenario_with_confirm(tables, kitchen_required=True)

        # Scenario 7 — multi-table, cancel specific table
        elif scenario == 7:
            self._scenario_with_confirm(tables, kitchen_required=True)

        self._finish()

    # ── Scenario 1 & 5: Fully automatic ──────────────────────────────────────

    def _scenario_auto(self, tables: list):
        """
        No confirmation needed.
        home → kitchen → table(s) → home
        """
        self._publish_status('AUTO: home → kitchen → tables → home')

        # Go to kitchen
        self._expected_confirmation = 'kitchen'
        if not self._go_to('kitchen'):
            self._go_to('home')
            return

        # Deliver to each table
        for table in tables:
            self._expected_confirmation = table
            if not self._go_to(table):
                self.get_logger().warn(f'Could not reach {table} — skipping')
                continue
            self._publish_status(f'Delivered to {table} ✓')

        # Return home directly
        self._go_to('home')
        self._publish_status('Delivery complete ✓')

    # ── Scenarios 2,3,4,6,7: With confirmation/timeout/cancel ────────────────

    def _scenario_with_confirm(self, tables: list, kitchen_required: bool):
        """
        Full delivery with confirmation waits, timeout handling,
        and cancellation support.
        """
        visited_any = False
        skipped_any = False

        # ── Step 1: Go to kitchen ─────────────────────────────────────────────
        self._expected_confirmation = 'kitchen'
        if not self._go_to('kitchen'):
            # Scenario 4: cancelled while going to kitchen → home
            self._publish_status('Cancelled/failed going to kitchen → home')
            self._go_to('home')
            return

        if self._cancel_all:
            self._go_to('home')
            return

        # ── Step 2: Wait for kitchen confirmation ─────────────────────────────
        self._confirmation_event.clear()
        self._publish_status(
            f'At kitchen — waiting for confirmation '
            f'(timeout: {self.timeout_sec}s)...')
        self.get_logger().info(
            '  → ros2 topic pub /butler/confirm std_msgs/msg/String '
            '"data: \'kitchen\'" --once')

        if not self._confirmation_event.wait(self.timeout_sec):
            # Scenario 2 & 3a: timeout at kitchen → home
            self._publish_status('Kitchen TIMEOUT → returning home')
            self._go_to('home')
            return

        self._publish_status('Kitchen confirmed ✓ → going to tables')

        # ── Step 3: Deliver to each table ─────────────────────────────────────
        for table in tables:

            if self._cancel_all:
                break

            # Scenario 7: table cancelled before arrival
            if table in self._canceled_tables:
                self._publish_status(f'Skipping {table} (cancelled)')
                skipped_any = True
                continue

            # Navigate to table
            self._expected_confirmation = table
            if not self._go_to(table):
                # Scenario 4: cancelled while going to table
                if self._cancel_all:
                    break
                self._publish_status(f'Cancelled/failed going to {table}')
                skipped_any = True
                continue

            # Wait for table confirmation
            self._confirmation_event.clear()
            self._publish_status(
                f'At {table} — waiting for confirmation '
                f'(timeout: {self.timeout_sec}s)...')
            self.get_logger().info(
                f'  → ros2 topic pub /butler/confirm std_msgs/msg/String '
                f'"data: \'{table}\'" --once')

            if not self._confirmation_event.wait(self.timeout_sec):
                # Scenario 3b & 6: timeout at table
                self._publish_status(f'{table} TIMEOUT → moving on')
                skipped_any = True
            else:
                self._publish_status(f'Delivered to {table} ✓')
                visited_any = True

        # ── Step 4: Return sequence ───────────────────────────────────────────
        self._expected_confirmation = 'returning'

        if self._cancel_all:
            self._publish_status('All cancelled → returning home')

        elif skipped_any:
            # Scenario 3b, 6, 7: some tables skipped → kitchen first
            self._publish_status(
                'Some tables skipped/timed out → kitchen → home')
            self._go_to('kitchen')

        # Scenario 1/5: all delivered → straight home (handled in _scenario_auto)
        # Scenario 2/3/4: reaches here only if delivered → straight home

        self._go_to('home')
        self._publish_status('Delivery complete ✓')

    # ── Navigation ────────────────────────────────────────────────────────────

    def _go_to(self, location: str) -> bool:
        if location not in self.waypoints:
            self.get_logger().error(f'Unknown location: {location}')
            return False

        x, y, yaw = self.waypoints[location]
        pose = make_pose(x, y, yaw)
        pose.header.stamp = self.get_clock().now().to_msg()

        self._publish_status(f'Navigating to {location}...')

        goal = NavigateToPose.Goal()
        goal.pose = pose

        done_event    = threading.Event()
        result_holder = [False]

        def goal_cb(future):
            handle = future.result()
            if not handle.accepted:
                self.get_logger().error(f'Goal to {location} REJECTED')
                done_event.set()
                return
            with self._goal_lock:
                self._current_goal_handle = handle
            handle.get_result_async().add_done_callback(result_cb)

        def result_cb(future):
            with self._goal_lock:
                self._current_goal_handle = None
            result = future.result()
            result_holder[0] = (
                result.status == GoalStatus.STATUS_SUCCEEDED)
            done_event.set()

        self._nav.send_goal_async(goal).add_done_callback(goal_cb)
        done_event.wait()

        if result_holder[0]:
            self.get_logger().info(f'✓ Reached {location}')
        else:
            self.get_logger().warn(f'✗ Failed to reach {location}')
        return result_holder[0]

    # ── Finish ────────────────────────────────────────────────────────────────

    def _finish(self):
        with self._busy_lock:
            self._busy = False
        self._publish_status('IDLE — set /scenario for next run')
        self.get_logger().info('=' * 55)
        self.get_logger().info('READY FOR NEXT SCENARIO')
        self.get_logger().info(
            'ros2 topic pub /scenario std_msgs/msg/Int32 "data: 1" --once')
        self.get_logger().info('=' * 55)


def main():
    rclpy.init()
    node = ButlerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()