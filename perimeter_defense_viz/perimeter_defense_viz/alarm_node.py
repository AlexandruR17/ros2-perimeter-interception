"""Base alarm for the operator: banners, pulsing markers and the beacons.

Inputs:
  /perimeter/alerts   (Alert)       HOSTILE_CONFIRMED from the IFF
  /threats/tracks     (TrackArray)  positions, hostile class, NEUTRALIZED state
  /perimeter/custody  (Custody)     ESCORTING / DETAINED by the escort

Outputs:
  /c2/alarm/active    (Bool, 2 Hz)  the alarm sounds; bridged to Gazebo
                                    (/fob3/alarm), where the beacons flash
  /c2/alarm/events    (String)      one JSON object per event, for the dashboard
                                    banner and siren: {"event": "HOSTILE" |
                                    "CAPTURED" | "CLEAR", "track": id,
                                    "x": .., "y": .., "text": ..}
  /c2/alarm/markers   (MarkerArray) RViz: a temporary banner above the base and a
                                    pulsing red ring on every loose hostile

The decision is in alarm.py (AlarmModel).
"""

from __future__ import annotations

import json
import math
from typing import Dict, List, Optional, Set, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from perimeter_defense_msgs.msg import Alert, Custody, Track, TrackArray
from perimeter_defense_viz.alarm import AlarmEvent, AlarmModel
from perimeter_defense_viz.markers import base_marker, circle, color, line_strip, point

XY = Tuple[float, float]


class AlarmNode(Node):
    def __init__(self) -> None:
        super().__init__('alarm')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('banner_time', 6.0)          # s a banner stays on the map
        self.declare_parameter('banner_position', [20.0, 30.0])   # m, above the north fence
        self.declare_parameter('banner_height', 2.2)        # m, text height
        self.declare_parameter('ring_radius', 2.0)          # m, pulsing ring around a hostile
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('linger', 30.0)              # s the alarm stays on after a hostile track is lost
        self.declare_parameter('same_distance', 6.0)        # m, new hostile track next to a lost one: same person
        g = lambda n: self.get_parameter(n).value   # noqa: E731
        self.frame = str(g('global_frame'))
        self.banner_time = float(g('banner_time'))
        self.banner_xy = tuple(float(v) for v in g('banner_position'))
        self.banner_h = float(g('banner_height'))
        self.ring_r = float(g('ring_radius'))

        self.model = AlarmModel(linger=float(g('linger')), same_distance=float(g('same_distance')))
        self.banner: Optional[Tuple[AlarmEvent, float]] = None
        self.positions: Dict[int, XY] = {}
        self.rings: Set[int] = set()            # ring markers drawn last time

        self.active_pub = self.create_publisher(Bool, '/c2/alarm/active', 10)
        self.event_pub = self.create_publisher(String, '/c2/alarm/events', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/c2/alarm/markers', 10)
        self.create_subscription(Alert, '/perimeter/alerts', self.on_alert, 20)
        self.create_subscription(TrackArray, '/threats/tracks', self.on_tracks, 10)
        self.create_subscription(Custody, '/perimeter/custody', self.on_custody, 20)
        self.create_timer(0.5, self.publish_active)
        self.create_timer(1.0 / float(g('rate')), self.publish_markers)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # -- inputs ---------------------------------------------------------------
    def on_alert(self, a: Alert) -> None:
        if a.type == Alert.TYPE_HOSTILE_CONFIRMED and a.track_id:
            self.emit(self.model.hostile(a.track_id, (a.position.x, a.position.y), self.now()))

    def on_tracks(self, msg: TrackArray) -> None:
        ids = set()
        now = self.now()
        for t in msg.tracks:
            ids.add(t.id)
            xy = (t.position.x, t.position.y)
            self.positions[t.id] = xy
            if t.state == Track.STATE_NEUTRALIZED:
                self.emit(self.model.in_custody(t.id, xy, now))
            elif t.classification == Track.CLASS_HOSTILE:
                self.emit(self.model.hostile(t.id, xy, now))
        for tid in list(self.model.loose):
            if tid not in ids:
                self.emit(self.model.gone(tid, now))
        self.positions = {k: v for k, v in self.positions.items() if k in ids}

    def on_custody(self, c: Custody) -> None:
        if c.state in (Custody.ESCORTING, Custody.DETAINED):
            self.emit(self.model.in_custody(c.track_id, (c.position.x, c.position.y), self.now()))

    # -- outputs --------------------------------------------------------------
    def emit(self, events: List[AlarmEvent]) -> None:
        for e in events:
            data = {'event': e.kind, 'track': e.track, 'text': e.text}
            if e.position is not None:
                data['x'], data['y'] = round(e.position[0], 2), round(e.position[1], 2)
            self.event_pub.publish(String(data=json.dumps(data)))
            self.banner = (e, self.now())
            if e.kind == 'HOSTILE':
                self.get_logger().warn(f'alarm: {e.text}')
            else:
                self.get_logger().info(f'alarm: {e.text}')
        if events:
            self.publish_active()

    def publish_active(self) -> None:
        events = self.model.tick(self.now())
        if events:
            self.emit(events)
            return                      # emit() published the new state
        self.active_pub.publish(Bool(data=self.model.active))

    def publish_markers(self) -> None:
        now = self.now()
        markers: List[Marker] = []
        # Temporary banner above the base.
        m = base_marker('alarm_banner', 0, Marker.TEXT_VIEW_FACING, self.frame)
        if self.banner is not None and now - self.banner[1] <= self.banner_time:
            e = self.banner[0]
            rgba = {'HOSTILE': (1.0, 0.15, 0.1, 1.0), 'CAPTURED': (0.3, 1.0, 0.4, 1.0)}.get(
                e.kind, (0.9, 0.9, 0.9, 1.0))
            if e.kind == 'HOSTILE':                       # blinks while it is shown
                rgba = rgba if int((now - self.banner[1]) * 2.5) % 2 == 0 else (1.0, 0.9, 0.2, 1.0)
            m.pose.position = point(self.banner_xy[0], self.banner_xy[1], 4.0)
            m.scale.z = self.banner_h
            m.color = color(rgba)
            m.text = e.text
        else:
            m.action = Marker.DELETE
        markers.append(m)
        # Pulsing ring on every loose hostile, while the alarm sounds.
        phase = 0.5 + 0.5 * math.sin(now * 2.0 * math.pi * 1.2)
        shown = set()
        for tid in self.model.loose:
            xy = self.positions.get(tid, self.model.loose[tid])
            r = self.ring_r * (0.7 + 0.5 * phase)
            ring = line_strip('alarm_ring', tid, circle(xy[0], xy[1], r, 48), (1.0, 0.1, 0.05, 0.4 + 0.6 * phase),
                              0.12 + 0.1 * phase, z=0.15, closed=True)
            ring.header.frame_id = self.frame
            markers.append(ring)
            shown.add(tid)
        for tid in self.rings - shown:
            d = base_marker('alarm_ring', tid, Marker.LINE_STRIP, self.frame)
            d.action = Marker.DELETE
            markers.append(d)
        self.rings = shown
        self.marker_pub.publish(MarkerArray(markers=markers))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AlarmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
