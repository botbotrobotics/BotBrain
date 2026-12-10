# SPDX-License-Identifier: AGPL-3.0-only
# ---------------------------------------------------------------------------
# map_relay.py
# ---------------------------------------------------------------------------
#
# Republishes rtabmap's OccupancyGrid (in_topic, e.g. /rtabmap/map) onto the
# nav2 /map topic (out_topic) — used ONLY while mapping, so rtabmap is the sole
# /map publisher in that mode. During localization the relay is stopped and the
# static map_server owns /map instead.
#
# Latched (TRANSIENT_LOCAL) with the same QoS rtabmap uses, so a late-joining
# subscriber (e.g. the costmap static layer) still receives the last grid.
#
# Public API (MapRelay):
#   start()   — create the sub+pub and begin relaying (idempotent).
#   stop()    — tear down sub+pub (idempotent).
#   running   — bool, whether the relay is currently active.
# ---------------------------------------------------------------------------

from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy


class MapRelay:
    """Subscribe to rtabmap's grid and republish it onto /map, driven from `node`."""

    def __init__(self, node, in_topic='/rtabmap/map', out_topic='/map', callback_group=None):
        self._node = node
        self._log = node.get_logger()
        self._in_topic = in_topic
        self._out_topic = out_topic
        self._callback_group = callback_group
        self._pub = None
        self._sub = None

    @property
    def running(self) -> bool:
        return self._pub is not None

    def start(self) -> None:
        if self._pub is not None:
            return
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self._node.create_publisher(OccupancyGrid, self._out_topic, qos)
        self._sub = self._node.create_subscription(
            OccupancyGrid, self._in_topic, self._on_msg, qos,
            callback_group=self._callback_group)
        self._log.info(f"[map relay] {self._in_topic} -> {self._out_topic} started (mapping mode).")

    def _on_msg(self, msg: OccupancyGrid) -> None:
        if self._pub is not None:
            self._pub.publish(msg)

    def stop(self) -> None:
        if self._sub is not None:
            self._node.destroy_subscription(self._sub)
            self._sub = None
        if self._pub is not None:
            self._node.destroy_publisher(self._pub)
            self._pub = None
            self._log.info("[map relay] stopped.")
