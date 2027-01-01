"""Interceptor allocation: assigns roles to the UGVs and sends them Nav2 goals.

The robot closest to the threat (driving distance) leaves its patrol and
investigates a fence or spot report alert (ALERT track, coarse position).
Once the lidar confirms the track, two modes, switchable at runtime
(parameter 'mode' or topic /c2/mode, current mode on /fleet/mode):
  predictive  INTERCEPT: drive to the interception point, the first point of
              the target's 6 s prediction the robot reaches no later than the
              target (driving distance around buildings at planning_speed,
              plus intercept_margin and turning time); close to the target
              it goes straight for it. An alert without lidar contact is
              investigated the same way, assuming the intruder walks from the
              alert position to the objective along the shortest path since
              the time of the alert.
  naive       FOLLOW: drive to the last measured position of the target
              (no prediction), the baseline of the evaluation.
A robot that reaches the
person (within neutralize_distance) captures him and HOLDs him for a moment.
Fully robotic base (escort_by: robot, default): the robot then ESCORTs him
to the detention building at walking pace, waiting when he falls behind,
stops next to the door, reports the custody (/perimeter/custody) and goes
back to patrol once he is inside (the lidar no longer sees him). With
soldiers (escort_by: soldier) the robot HOLDs until a soldier reports that
he took over.

Transport UGVs (M4, core/transport.py, parameter 'transports'). With a transport
available, the interceptor that captured a person HOLDs him; the nearest
transport is DISPATCHed (custody DISPATCHED), stops next to him on the side of
the detention building, takes him over (custody ESCORTING, the interceptor is
released at once), ESCORTs him to the detention building, then RETURNs to its
parking place (STANDBY). Without a transport, or if it does not arrive within
dispatch_timeout, the interceptor escorts him itself.

Multi-robot roles (M4, core/roles.py). Every period the robots that are not
holding or escorting a captured person get a role:
  ENGAGE  the behaviour above (INVESTIGATE / INTERCEPT / FOLLOW, and SEARCH
          for a LOST track: its predicted position search_lead s ahead);
  GUARD   wait on the shortest path from the most urgent threat to the
          objective, guard_distance before the objective;
  FLANK   wait just inside the breach the threat came in by (BLOCK when the
          threat is only an alert), to cut the retreat.
Predictive mode keeps one robot on GUARD while two robots are available,
assigns robots to the most urgent threats (time to the objective) with the
minimum total interception time, and gives the rest FLANK / BLOCK, with
hysteresis against role flapping: a change by a single robot needs a gain of
role_switch_abs, while two robots trading the threats they engage needs
role_switch_abs_swap, which is much larger because both of them drop the
approach they had already driven. Naive mode sends every robot after the
threat closest to it. A guard or flanker that comes within
neutralize_distance of a hostile person captures him.

Robots defend the inside of the base: people outside the fence are tracked
(situational awareness) but not engaged, a robot stops following a person
who leaves the base, and every goal is kept inside the fence, so robots
never drive out through a breach.

Engagement uses the IFF: a robot is sent to a lidar track only once the IFF
has found it HOSTILE (tracked for 2 s without a transponder), so own
personnel with transponders do not pull robots off their patrol. Fence and
spot report alerts are investigated at once, and a robot investigating an
alert takes over at once an unidentified lidar track that appears near the
alert or near itself (almost certainly the intruder; waiting 2 s for the IFF
would let him pass).

Robot positions come from the robots' own localization (TF), threats from
/threats/tracks; no ground truth is used.

The C2 can task the fleet on /c2/tasking: "ENGAGE <track> [ugv]" puts a track
first in the ranking and, when a UGV is named, gives that track to that UGV;
"CLEAR" hands the ranking back to this node. A fresh tasking is an order, so
it is not weighed against the role hysteresis. Everything else stays as it is:
the objective is guarded by the UGV that is left, the goals are planned and
resent here, and the contain behaviour does not change. Without any tasking
message the node ranks the threats itself, as before.

Engagement (parameter 'engagement'):
  capture  the behaviour above: the robot that reaches the person captures him.
  contain  (default, P1 mission) the robot never captures (core/contain.py).
           Close to a hostile intruder (approach_distance) it drives to the
           block point, block_standoff m in front of him on his way to the
           objective (never closer than min_distance) and, once there (within
           contact_distance, inside the block_cone_deg cone), WARNs him by
           loudspeaker (ROBOT_WARNING alert on /fleet/alerts every
           warn_period s), repositioning when he steps out of the cone. The
           warning waits until the UGV is in his way (core/contain.py,
           should_warn): warned from the flank he stops there, and between two
           buildings the UGV cannot walk around him afterwards. It speaks from
           the flank only when he would otherwise reach the objective first,
           within warn_lead s. When
           he complies (stopped, or walking away from the objective, for
           comply_time s) it keeps CONTACT. In both it asks for a soldier
           (PERSONNEL_REQUEST every personnel_period s). A soldier within 2 m
           reports custody ON_SCENE; the robot raises HANDOVER_READY and, once
           the operator confirms ("HANDOVER <id>" on /c2/ack, or at once with
           handover_confirm: auto), the track is handed over (neutralized) and
           the robot goes back to patrol.
           An engaged track that vanishes is SEARCHed at its last position for
           search_timeout s (a new track within reacquire_radius is the same
           intruder); then TRACK_LOST goes to the operator and one robot GUARDs
           the objective until "CLOSE <id>" on /c2/ack (or lost_guard_timeout).
           After nav_failures_max aborted Nav2 goals in a row, or when the
           intruder reaches the objective (OBJECTIVE_THREAT alert), the robot
           falls back to the guard point for fallback_time s, and another
           robot takes the engagement over if it can. A goal aborted within
           nav_abort_grace of being sent is not a navigation failure but the
           navigator letting go of the goal it was still running (the patrol
           goal of the robot being taken over), and is sent again at once.

Radio link: the robots' transponder fixes (/fleet/transponders) are the link
monitor (core/contain.LinkMonitor). A robot without fixes for link_lost s is
in SAFE state (it drives itself slowly to the nearest patrol point, see
link_monitor_node): no goals are sent to it, its last reported pose is kept,
it is left out of the allocation and LINK_LOST is raised; it
is back once fixes came for link_restore s. /fleet/heartbeat (2 Hz) is the
link seen from the robots.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, ColorRGBA, Header, String, UInt32
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from perimeter_defense.core.geodesic import GeodesicGrid
from perimeter_defense.core import roles
from perimeter_defense.core.contain import (ComplianceParams, ComplianceWatch, LinkMonitor, SearchMemory,
                                            block_point, heading_point, in_block_position,
                                            keep_distance, path_length, retreat_to, should_warn,
                                            walk_in_time, way_round)
from perimeter_defense.core.standstill import Standstill
from perimeter_defense.core.transport import choose_transport, pickup_point
from perimeter_defense.core.interception import Interception, intercept_point, resample_along
from perimeter_defense.escape import Escape
from perimeter_defense.ros_utils import lookup_pose2d, spin_node, to_sec
from perimeter_defense_msgs.msg import (Alert, Custody, PredictedPathArray, RoleAssignment, Track,
                                        TrackArray, Transponder)
from perimeter_defense_world.geometry import load_layout

XY = Tuple[float, float]
THREAT_STATES = (Track.STATE_ALERT, Track.STATE_TRACKED, Track.STATE_LOST)
MODES = ('predictive', 'naive')
ENGAGEMENTS = ('contain', 'capture')
ROLE_NAMES = {RoleAssignment.PATROL: 'PATROL', RoleAssignment.INTERCEPT: 'INTERCEPT',
              RoleAssignment.GUARD: 'GUARD', RoleAssignment.FLANK: 'FLANK',
              RoleAssignment.INVESTIGATE: 'INVESTIGATE', RoleAssignment.SEARCH: 'SEARCH',
              RoleAssignment.BLOCK: 'BLOCK', RoleAssignment.FOLLOW: 'FOLLOW',
              RoleAssignment.HOLD: 'HOLD', RoleAssignment.ESCORT: 'ESCORT',
              RoleAssignment.WARN: 'WARN', RoleAssignment.CONTACT: 'CONTACT',
              RoleAssignment.SAFE: 'SAFE'}
SEARCHING = 'SEARCH'      # task of a robot looking for a vanished track (contain mode)


@dataclass
class RobotState:
    name: str
    client: ActionClient
    patrol_pub: object
    speed_pub: object
    role: int = RoleAssignment.PATROL
    track_id: int = 0
    goal: Optional[XY] = None
    goal_time: float = -1e9
    goal_handle: object = None
    goal_seq: int = 0                # number of the last goal sent; older answers are ignored
    nav_dropped: int = 0             # goals refused with the robot still, see nav_abort_kind
    nav_dropped_at: float = -1e9     # when the last of them came back
    nav_stuck_pose: Optional[XY] = None   # where the robot was when the run of refusals began
    nav_quiet_until: float = -1e9    # no goal before this: Nav2 is given room to recover
    still: Optional[Standstill] = None    # told to drive and not driving, for how long
    escape: Optional[Escape] = None       # the move that frees it
    pose: Optional[Tuple[float, float, float]] = None
    hold_since: float = 0.0
    escort_phase: str = ''          # lead, handover
    phase_since: float = 0.0
    intercept: Optional[Interception] = None
    target_xy: Optional[XY] = None   # last known position of the robot's target
    task: str = ''                   # M4 role: ENGAGE, GUARD, FLANK, BLOCK ('' patrolling)
    ref_id: int = 0                  # threat a GUARD / FLANK / BLOCK robot is placed against
    eta: float = 0.0                 # s to the current goal
    vel: Tuple[float, float] = (0.0, 0.0)   # m/s, from successive poses
    pose_time: float = 0.0
    # contain mode (P1)
    nav_failures: int = 0            # aborted Nav2 goals in a row
    fallback_until: float = -1e9     # guards instead of engaging until then
    last_warn: float = -1e9
    slow: bool = False             # speed capped next to the intruder
    last_request: float = -1e9
    first_request: float = 0.0
    search_id: int = 0               # vanished track this robot is searching for
    link: Optional[LinkMonitor] = None
    safe: bool = False               # radio link lost


class InterceptorAllocatorNode(Node):
    def __init__(self) -> None:
        super().__init__('interceptor_allocator')
        self.declare_parameter('robots', ['lup1'])
        self.declare_parameter('transports', [''])          # transport UGVs ('' = none)
        self.declare_parameter('dispatch_timeout', 90.0)    # s for a transport to reach the detainee
        self.declare_parameter('handover_distance', 2.0)    # m, transport this close takes him over
        self.declare_parameter('pickup_standoff', 1.5)      # m from the detainee, detention side
        self.declare_parameter('mode', 'predictive')         # predictive or naive
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('period', 0.3)
        self.declare_parameter('neutralize_distance', 1.0)
        self.declare_parameter('resend_distance', 0.7)
        self.declare_parameter('resend_period', 0.6)
        self.declare_parameter('standoff', 0.5)
        self.declare_parameter('max_speed', 2.0)
        self.declare_parameter('hold_timeout', 120.0)
        self.declare_parameter('zones_file', '')
        self.declare_parameter('escort_by', 'robot')        # robot or soldier
        self.declare_parameter('hold_time', 2.0)            # s securing the person before the escort
        self.declare_parameter('escort_speed', 0.6)         # m/s, walking pace of the detainee
        self.declare_parameter('contact_speed', 0.8)        # m/s, speed cap next to the intruder (WARN/CONTACT)
        self.declare_parameter('escort_wait_distance', 3.0)  # m, robot waits when he falls behind
        self.declare_parameter('handover_timeout', 20.0)    # s at the door before giving up
        self.declare_parameter('inside_margin', 0.6)        # m beyond the fence still counted inside
        self.declare_parameter('goal_clearance', 0.8)       # m, goals kept this far inside the fence
        self.declare_parameter('planning_speed', 1.6)       # m/s, robot average speed for the ETA
        self.declare_parameter('intercept_margin', 0.3)     # s the robot must be early at the point
        self.declare_parameter('direct_distance', 2.0)      # m, closer than this: go for the target
        self.declare_parameter('robot_radius', 0.35)        # m, obstacle growth for driving distances
        self.declare_parameter('turn_rate', 1.2)            # rad/s, time to turn towards a point
        self.declare_parameter('assumed_speed', 1.3)        # m/s of an intruder only known from an alert
        self.declare_parameter('alert_horizon', 15.0)       # s of the assumed walk considered
        self.declare_parameter('alert_link_radius', 8.0)    # m, unknown track near an alert is the intruder
        self.declare_parameter('robot_link_radius', 4.0)    # m, or near the robot investigating the alert
        self.declare_parameter('own_robot_radius', 1.2)     # m, a track this close to an own robot ...
        self.declare_parameter('own_robot_speed_diff', 0.5)  # m/s ... and moving with it is that robot
        self.declare_parameter('guard_distance', 4.0)       # m before the objective on the threat's path
        self.declare_parameter('search_lead', 2.0)          # s ahead on the prediction of a LOST track
        self.declare_parameter('role_switch_abs', 1.0)      # s, hysteresis of the role assignment
        self.declare_parameter('role_switch_rel', 0.15)
        self.declare_parameter('role_switch_abs_swap', 8.0)  # s, hysteresis of a role trade
        self.declare_parameter('role_min_hold', 4.0)        # s, an engagement is kept at least this long
        self.declare_parameter('infeasible_penalty', 30.0)  # s added when a robot cannot intercept
        # contain mode (P1 mission)
        self.declare_parameter('engagement', 'contain')     # contain (never captures) or capture
        self.declare_parameter('approach_distance', 6.0)    # m, closer: drive to the block point
        self.declare_parameter('contact_distance', 3.0)     # m, in front of him within this: in contact
        self.declare_parameter('warn_distance', 4.5)        # m, the warning reaches him from this far
        self.declare_parameter('warn_lead', 2.0)            # s, warn from the flank only this close to losing him
        self.declare_parameter('goal_tolerance', 0.35)      # m, Nav2 xy_goal_tolerance: a shorter move is a no-op
        self.declare_parameter('min_distance', 1.5)         # m, never closer to the intruder
        self.declare_parameter('round_margin', 0.6)         # m beyond min_distance, the circle driven round him
        self.declare_parameter('block_standoff', 2.0)       # m in front of him on his way to the objective
        self.declare_parameter('block_cone_deg', 45.0)      # half angle of the blocking cone
        self.declare_parameter('stop_speed', 0.3)           # m/s, slower: he stopped
        self.declare_parameter('away_speed', 0.2)           # m/s away from the objective: he turned back
        self.declare_parameter('comply_time', 2.0)          # s of compliance before CONTACT
        self.declare_parameter('warn_period', 2.0)          # s between loudspeaker warnings
        self.declare_parameter('personnel_period', 5.0)     # s between personnel requests
        self.declare_parameter('personnel_timeout', 120.0)  # s without a soldier on scene: CRITICAL
        self.declare_parameter('handover_confirm', 'operator')  # operator (/c2/ack) or auto
        self.declare_parameter('search_timeout', 20.0)      # s searching a vanished track
        self.declare_parameter('reacquire_radius', 3.0)     # m, new track this close is the same intruder
        self.declare_parameter('lost_guard_timeout', 300.0)  # s guarding after TRACK_LOST without CLOSE
        self.declare_parameter('nav_failures_max', 2)       # aborted goals in a row before the fallback
        self.declare_parameter('nav_abort_grace', 0.5)      # s, an abort this soon is a preemption
        self.declare_parameter('nav_dropped_max', 8)        # refusals in a row, robot still, before it counts
        self.declare_parameter('nav_dropped_window', 2.0)   # s, longer apart and the run starts over
        self.declare_parameter('nav_stuck_m', 0.15)         # m, less than this since the goal is standing still
        self.declare_parameter('nav_retry_pause', 1.0)      # s without a goal, for Nav2 to recover
        self.declare_parameter('still_time', 1.5)           # s without moving or turning, goal far: move out
        self.declare_parameter('still_turn', 0.3)           # rad, turning more than this is not standing still
        self.declare_parameter('still_goal_distance', 0.6)  # m, a goal this close is as good as reached
        self.declare_parameter('escape_distance', 0.4)      # m, back (or forward) to get room to turn
        self.declare_parameter('escape_speed', 0.3)         # m/s
        self.declare_parameter('fallback_time', 10.0)       # s guarding after the fallback
        self.declare_parameter('objective_alert_distance', 2.0)  # m, intruder this close: OBJECTIVE_THREAT
        self.declare_parameter('link_lost', 3.0)            # s without fixes: link lost
        self.declare_parameter('link_restore', 5.0)         # s of fixes: link back
        self.declare_parameter('heartbeat_period', 0.5)     # s, /fleet/heartbeat

        self.frame: str = self.get_parameter('global_frame').value
        self.neutralize_d = float(self.get_parameter('neutralize_distance').value)
        self.resend_d = float(self.get_parameter('resend_distance').value)
        self.resend_t = float(self.get_parameter('resend_period').value)
        self.standoff = float(self.get_parameter('standoff').value)
        self.hold_timeout = float(self.get_parameter('hold_timeout').value)
        self.escort_by: str = self.get_parameter('escort_by').value
        self.hold_time = float(self.get_parameter('hold_time').value)
        self.escort_speed = float(self.get_parameter('escort_speed').value)
        self.contact_speed = float(self.get_parameter('contact_speed').value)
        self.escort_wait = float(self.get_parameter('escort_wait_distance').value)
        self.handover_timeout = float(self.get_parameter('handover_timeout').value)
        layout = load_layout(self.get_parameter('zones_file').value or None)
        self.robot_stop: Optional[XY] = layout.detention.robot_stop if layout.detention else None
        self.fence_min, self.fence_max = layout.fence_min, layout.fence_max
        self.inside_margin = float(self.get_parameter('inside_margin').value)
        self.goal_clearance = float(self.get_parameter('goal_clearance').value)
        self.planning_speed = float(self.get_parameter('planning_speed').value)
        self.intercept_margin = float(self.get_parameter('intercept_margin').value)
        self.direct_d = float(self.get_parameter('direct_distance').value)
        self.robot_radius = float(self.get_parameter('robot_radius').value)
        self.turn_rate = float(self.get_parameter('turn_rate').value)
        self.assumed_speed = float(self.get_parameter('assumed_speed').value)
        self.alert_horizon = float(self.get_parameter('alert_horizon').value)
        self.alert_link = float(self.get_parameter('alert_link_radius').value)
        self.robot_link = float(self.get_parameter('robot_link_radius').value)
        self.guard_d = float(self.get_parameter('guard_distance').value)
        self.own_robot_radius = float(self.get_parameter('own_robot_radius').value)
        self.own_robot_dv = float(self.get_parameter('own_robot_speed_diff').value)
        self.search_lead = float(self.get_parameter('search_lead').value)
        self.role_min_hold = float(self.get_parameter('role_min_hold').value)
        self.engage_hold_until = -math.inf
        self.role_params = roles.RoleParams(
            switch_abs=float(self.get_parameter('role_switch_abs').value),
            switch_rel=float(self.get_parameter('role_switch_rel').value),
            switch_abs_swap=float(self.get_parameter('role_switch_abs_swap').value),
            infeasible_penalty=float(self.get_parameter('infeasible_penalty').value))
        self.objective: XY = layout.objective_target
        self.objective_tree = None
        self.objective_field: Optional[np.ndarray] = None
        self.origins: Dict[int, XY] = {}      # first position of each track (where it came in)
        self.aliases: Dict[int, int] = {}     # alert id -> lidar track a robot took over for it
        self.mode = self.check_mode(self.get_parameter('mode').value)
        gp = lambda n: self.get_parameter(n).value      # noqa: E731
        self.engagement: str = str(gp('engagement')).strip().lower()
        if self.engagement not in ENGAGEMENTS:
            raise ValueError(f'engagement must be one of {ENGAGEMENTS}, not "{self.engagement}"')
        self.approach_d = float(gp('approach_distance'))
        self.contact_d = float(gp('contact_distance'))
        self.warn_d = float(gp('warn_distance'))
        self.warn_lead = float(gp('warn_lead'))
        self.goal_tol = float(gp('goal_tolerance'))
        self.stop_speed = float(gp('stop_speed'))
        self.min_d = float(gp('min_distance'))
        self.round_margin = float(self.get_parameter('round_margin').value)
        self.block_standoff = float(gp('block_standoff'))
        self.cone = float(gp('block_cone_deg'))
        self.warn_period = float(gp('warn_period'))
        self.personnel_period = float(gp('personnel_period'))
        self.personnel_timeout = float(gp('personnel_timeout'))
        self.auto_handover = str(gp('handover_confirm')).strip().lower() == 'auto'
        self.lost_guard_timeout = float(gp('lost_guard_timeout'))
        self.nav_failures_max = int(gp('nav_failures_max'))
        self.nav_abort_grace = float(gp('nav_abort_grace'))
        self.nav_dropped_max = int(gp('nav_dropped_max'))
        self.nav_dropped_window = float(gp('nav_dropped_window'))
        self.nav_stuck_m = float(gp('nav_stuck_m'))
        self.nav_retry_pause = float(gp('nav_retry_pause'))
        self.still_time = float(gp('still_time'))
        self.fallback_time = float(gp('fallback_time'))
        self.objective_alert_d = float(gp('objective_alert_distance'))
        self.compliance = ComplianceWatch(ComplianceParams(float(gp('stop_speed')), float(gp('away_speed')),
                                                           float(gp('comply_time'))))
        self.memory = SearchMemory(float(gp('search_timeout')), float(gp('reacquire_radius')))
        self.lost_guard: Dict[int, Tuple[XY, float]] = {}   # lost track -> (last position, since)
        self.handover_asked: Dict[int, float] = {}          # track -> time HANDOVER_READY was raised
        self.handover_ok: set = set()                       # tracks the operator confirmed
        self.tasking: Dict[int, str] = {}                   # C2 tasking: track -> UGV ('' = any)
        self.tasking_new = False                            # the tasking changed: no hysteresis this tick
        self.objective_alerted: set = set()
        self.alert_seq = 0
        self.grid: Optional[GeodesicGrid] = None
        self.fields: Dict[str, np.ndarray] = {}           # driving distances from each robot
        self.paths: Dict[int, Tuple[float, List[XY]]] = {}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.robots: Dict[str, RobotState] = {}
        self.homes: Dict[str, Tuple[XY, float]] = {}       # transport parking place and heading
        for r in self.get_parameter('robots').value:
            self.robots[r] = RobotState(
                name=r,
                client=ActionClient(self, NavigateToPose, f'/{r}/navigate_to_pose'),
                patrol_pub=self.create_publisher(Bool, f'/{r}/patrol_enable', 10),
                speed_pub=self.create_publisher(SpeedLimit, f'/{r}/speed_limit', 10),
                link=LinkMonitor(float(gp('link_lost')), float(gp('link_restore'))))
        self.transports: Dict[str, RobotState] = {}
        layout_routes = layout.patrol_routes
        for t in [t for t in self.get_parameter('transports').value if t]:
            self.transports[t] = RobotState(
                name=t, role=RoleAssignment.STANDBY,
                client=ActionClient(self, NavigateToPose, f'/{t}/navigate_to_pose'),
                patrol_pub=self.create_publisher(Bool, f'/{t}/patrol_enable', 10),
                speed_pub=self.create_publisher(SpeedLimit, f'/{t}/speed_limit', 10))
            route = layout_routes[t]
            self.homes[t] = (tuple(route[0]), math.atan2(route[1][1] - route[0][1], route[1][0] - route[0][0]))
        for r in (*self.robots.values(), *self.transports.values()):
            r.still = Standstill(self.nav_stuck_m, float(gp('still_turn')), float(gp('still_goal_distance')))
            r.escape = Escape(self, r.name, float(gp('escape_distance')), float(gp('escape_speed')))
        self.handovers: Dict[int, Tuple[str, str]] = {}    # track -> (transport, interceptor holding him)
        self.dispatch_timeout = float(self.get_parameter('dispatch_timeout').value)
        self.handover_d = float(self.get_parameter('handover_distance').value)
        self.pickup_standoff = float(self.get_parameter('pickup_standoff').value)
        self.tracks: Dict[int, Track] = {}
        self.custody: Dict[int, int] = {}
        self.custody_out: Dict[int, Custody] = {}     # reports of this node, repeated
        self.create_subscription(TrackArray, '/threats/tracks', self.on_tracks, 10)
        self.create_subscription(Custody, '/perimeter/custody', self.on_custody, 10)
        self.custody_pub = self.create_publisher(Custody, '/perimeter/custody', 10)
        self.create_timer(1.0, self.repeat_custody)
        self.neutralize_pub = self.create_publisher(UInt32, '/threats/neutralize', 10)
        self.role_pub = self.create_publisher(RoleAssignment, '/fleet/roles', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(PredictedPathArray, '/threats/predicted_paths', self.on_paths, 10)
        self.create_subscription(String, '/c2/mode', lambda m: self.set_mode(m.data, 'C2'), 10)
        self.mode_pub = self.create_publisher(String, '/fleet/mode', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/fleet/intercept_markers', 10)
        self.alert_pub = self.create_publisher(Alert, '/fleet/alerts', 10)
        self.heartbeat_pub = self.create_publisher(Header, '/fleet/heartbeat', 10)
        self.create_subscription(Transponder, '/fleet/transponders', self.on_transponder, 50)
        self.create_subscription(String, '/c2/ack', self.on_ack, 10)
        self.create_subscription(String, '/c2/tasking', self.on_tasking, 10)
        self.create_timer(float(gp('heartbeat_period')), self.heartbeat)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.create_timer(float(self.get_parameter('period').value), self.tick)
        self.mode_pub.publish(String(data=self.mode))
        self.get_logger().info(f'mode: {self.mode}, engagement: {self.engagement}')

    # -- mode ---------------------------------------------------------------
    @staticmethod
    def check_mode(mode: str) -> str:
        mode = 'naive' if mode == 'follow' else mode     # M2 name of the naive mode
        if mode not in MODES:
            raise ValueError(f'mode must be one of {MODES}, not "{mode}"')
        return mode

    def set_mode(self, mode: str, source: str) -> bool:
        try:
            mode = self.check_mode(mode.strip().lower())
        except ValueError as e:
            self.get_logger().error(str(e))
            return False
        if mode != self.mode:
            self.mode = mode
            for r in self.robots.values():
                r.goal = None                              # resend at once in the new mode
            self.get_logger().warn(f'mode -> {mode} ({source})')
        self.mode_pub.publish(String(data=self.mode))
        return True

    def on_parameters(self, params) -> SetParametersResult:
        for p in params:
            if p.name == 'mode' and not self.set_mode(str(p.value), 'parameter'):
                return SetParametersResult(successful=False, reason='mode: predictive or naive')
        return SetParametersResult(successful=True)

    # -- inputs -------------------------------------------------------------
    def on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        occupied = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width) > 50
        c = self.goal_clearance - self.robot_radius
        self.grid = GeodesicGrid(occupied, info.resolution, (info.origin.position.x, info.origin.position.y),
                                 inflation=self.robot_radius,
                                 bounds=((self.fence_min[0] + c, self.fence_min[1] + c),
                                         (self.fence_max[0] - c, self.fence_max[1] - c)))
        self.objective_tree = self.grid.path_tree(self.objective)
        if self.objective_tree is not None:
            self.objective_field = self.objective_tree[0].reshape(self.grid.rows, self.grid.cols)
        self.get_logger().info(f'driving distance grid {self.grid.cols}x{self.grid.rows} '
                               f'at {self.grid.res:.2f} m')

    def on_paths(self, msg: PredictedPathArray) -> None:
        self.paths = {int(p.track_id): (float(p.dt), [(q.x, q.y) for q in p.points]) for p in msg.paths}

    def driving_distance(self, r: RobotState, p: XY) -> float:
        field = self.fields.get(r.name)
        if self.grid is None or field is None:
            return math.dist(r.pose[:2], p)
        return self.grid.lookup(field, p)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_tracks(self, msg: TrackArray) -> None:
        self.tracks = {int(t.id): t for t in msg.tracks}
        for i, t in self.tracks.items():
            self.origins.setdefault(i, (t.position.x, t.position.y))
        for i in [i for i in self.origins if i not in self.tracks]:
            del self.origins[i]
        self.aliases = {a: b for a, b in self.aliases.items() if a in self.tracks and b in self.tracks}

    def on_custody(self, msg: Custody) -> None:
        self.custody[int(msg.track_id)] = int(msg.state)

    def on_transponder(self, msg: Transponder) -> None:
        for r in self.robots.values():
            if msg.id == callsign(r.name):
                r.link.on_fix(self.now_s())

    def heartbeat(self) -> None:
        h = Header(frame_id='c2')
        h.stamp = self.get_clock().now().to_msg()
        self.heartbeat_pub.publish(h)

    def on_ack(self, msg: String) -> None:
        """Operator decisions from the C2: 'HANDOVER <track>' confirms the hand-over
        to the soldier on scene, 'CLOSE <track>' closes a lost track (the guard
        goes back to patrol)."""
        words = msg.data.strip().upper().split()
        if len(words) != 2 or not words[1].lstrip('T').isdigit():
            self.get_logger().warn(f'/c2/ack: "{msg.data}" not understood (HANDOVER <id> or CLOSE <id>)')
            return
        verb, tid = words[0], int(words[1].lstrip('T'))
        if verb == 'HANDOVER':
            self.handover_ok.add(tid)
            self.get_logger().warn(f'operator confirmed the hand-over of T{tid}')
        elif verb == 'CLOSE':
            self.lost_guard.pop(tid, None)
            self.memory.entries.pop(tid, None)
            self.get_logger().warn(f'operator closed lost track T{tid}')

    def on_tasking(self, msg: String) -> None:
        """Tasking from the C2: 'ENGAGE <track> [ugv]' puts a track first and, when a UGV is
        named, gives it to that UGV; 'CLEAR' gives the ranking back to this node.

        The C2 (in P3, the mission) decides which incident is dealt with next and by whom;
        this node keeps doing the rest: the objective stays guarded with the UGV that is
        left, the goals are planned and resent, and the contain behaviour is unchanged."""
        words = msg.data.strip().split()
        if not words:
            return
        verb = words[0].upper()
        if verb == 'CLEAR':
            if self.tasking:
                self.get_logger().warn('C2 tasking cleared')
            self.tasking, self.tasking_new = {}, True
            return
        if verb != 'ENGAGE' or not (2 <= len(words) <= 3) or not words[1].lstrip('Tt').isdigit():
            self.get_logger().warn(f'/c2/tasking: "{msg.data}" not understood (ENGAGE <id> [ugv] or CLEAR)')
            return
        tid = int(words[1].lstrip('Tt'))
        robot = words[2] if len(words) == 3 else ''
        if robot and robot not in self.robots:
            self.get_logger().warn(f'/c2/tasking: unknown UGV "{robot}"')
            return
        if self.tasking != {tid: robot}:
            # Only a change is an order. The C2 repeats its order while the incident lasts,
            # and repeating it must not keep clearing the hysteresis tick after tick.
            self.get_logger().warn(f'C2 tasking: T{tid}' + (f' to {robot}' if robot else ''))
            self.tasking, self.tasking_new = {tid: robot}, True

    def raise_alert(self, kind: int, severity: int, r: Optional[RobotState], t: Optional[Track],
                    pos: Optional[XY], text: str, track_id: int = 0) -> None:
        self.alert_seq += 1
        a = Alert(id=self.alert_seq, type=kind, severity=severity,
                  source=f'ugv/{callsign(r.name)}' if r is not None else 'allocator',
                  track_id=int(t.id) if t is not None else track_id, text=text)
        a.header.stamp, a.header.frame_id = self.get_clock().now().to_msg(), self.frame
        if pos is not None:
            a.position.x, a.position.y = pos
        self.alert_pub.publish(a)

    def inside(self, x: float, y: float) -> bool:
        m = self.inside_margin
        return (self.fence_min[0] - m <= x <= self.fence_max[0] + m
                and self.fence_min[1] - m <= y <= self.fence_max[1] + m)

    def threats(self) -> List[Track]:
        """Tracks a robot should keep after: not friendly, not captured, inside the base."""
        return [t for t in self.tracks.values()
                if t.state in THREAT_STATES and t.classification != Track.CLASS_FRIEND
                and self.inside(t.position.x, t.position.y)]

    def clamp_inside(self, x: float, y: float) -> XY:
        c = self.goal_clearance
        return (min(max(x, self.fence_min[0] + c), self.fence_max[0] - c),
                min(max(y, self.fence_min[1] + c), self.fence_max[1] - c))

    @staticmethod
    def engageable(t: Track) -> bool:
        """A new robot is sent to an alert, or to a lidar track the IFF found hostile."""
        return t.state == Track.STATE_ALERT or t.classification == Track.CLASS_HOSTILE

    # -- main loop ----------------------------------------------------------
    def tick(self) -> None:
        self.update_links()
        for r in self.fleet():
            if r.safe:
                continue        # no radio: its last reported pose is kept
            pose = lookup_pose2d(self.tf_buffer, self.frame, f'{r.name}/base_link')
            now = self.now_s()
            if pose and r.pose and now > r.pose_time:
                dt = now - r.pose_time
                r.vel = ((pose[0] - r.pose[0]) / dt, (pose[1] - r.pose[1]) / dt)
            r.pose, r.pose_time = pose, now
            r.intercept = None
            if r.pose and self.grid is not None and r.name in self.robots:
                field = self.grid.distances_from(r.pose[:2])
                if field is not None:
                    self.fields[r.name] = field
        threats = self.threats()
        now = self.now_s()

        contain = self.engagement == 'contain'
        if contain:
            self.check_objective(threats)
            self.reacquire(threats)
        for r in self.robots.values():
            if r.safe:
                continue
            if r.search_id:
                self.step_search(r, now)
            elif r.role == RoleAssignment.HOLD:
                self.check_hold(r, now)
            elif r.role == RoleAssignment.ESCORT:
                self.check_escort(r, now)
            # Release robots whose target disappeared or turned out friendly,
            # unless the track only changed id (an alert took over the lidar track).
            elif r.track_id and r.track_id not in {t.id for t in threats}:
                if not self.relink(r, threats):
                    # Vanished (deleted by the tracker), not just turned friendly or left the base.
                    if contain and r.task == roles.ENGAGE and r.target_xy is not None \
                            and r.track_id not in self.tracks and self.custody.get(r.track_id) is None:
                        self.start_search(r, now)
                    else:
                        self.release(r)
        if contain:
            self.expire_searches(now)

        self.assign_roles(threats)
        for tr in self.transports.values():
            self.step_transport(tr, now)
        for r in self.fleet():
            self.publish_role(r)
        self.publish_markers()

    def fleet(self) -> List[RobotState]:
        return list(self.robots.values()) + list(self.transports.values())

    # -- contain mode (P1) ------------------------------------------------------
    def update_links(self) -> None:
        now = self.now_s()
        for r in self.robots.values():
            lost = r.link.update(now)
            if lost and not r.safe:
                r.safe = True
                self.cancel_goal(r)
                r.role, r.task, r.track_id, r.ref_id, r.search_id = RoleAssignment.SAFE, '', 0, 0, 0
                r.target_xy, r.intercept = None, None
                self.get_logger().error(f'{r.name}: radio link LOST, robot in safe state')
                self.raise_alert(Alert.TYPE_LINK_LOST, Alert.SEVERITY_CRITICAL, r, None,
                                 r.pose[:2] if r.pose else None,
                                 f'{callsign(r.name)}: radio link lost, safe state (slow, nearest patrol point)')
            elif not lost and r.safe:
                r.safe = False
                self.get_logger().warn(f'{r.name}: radio link restored')
                self.raise_alert(Alert.TYPE_LINK_LOST, Alert.SEVERITY_INFO, r, None,
                                 r.pose[:2] if r.pose else None, f'{callsign(r.name)}: radio link restored')
                self.release(r)

    def contain_path(self, t: Track) -> List[XY]:
        """The intruder's way to the objective (driving distances around buildings)."""
        p = (t.position.x, t.position.y)
        if self.grid is not None and self.objective_tree is not None:
            path = self.grid.path_to_goal(self.objective_tree, p)
            if len(path) >= 2:
                return [p] + list(path[1:])
        return [p, self.objective]

    def contain(self, r: RobotState, t: Track) -> bool:
        """Contain mode next to a confirmed intruder: block, warn, keep contact,
        hand over. Returns False while the robot is still approaching from afar."""
        me, him = r.pose[:2], (t.position.x, t.position.y)
        d = math.dist(me, him)
        in_contact = r.role in (RoleAssignment.WARN, RoleAssignment.CONTACT)
        if d > self.approach_d and not (in_contact and d <= self.warn_d + 1.5):
            return False
        now = self.now_s()
        path = self.contain_path(t)
        ahead = heading_point(path, self.contact_d)
        goal = self.clamp_inside(*keep_distance(block_point(path, self.block_standoff, self.min_d),
                                                him, self.min_d))
        positioned = in_block_position(me, him, ahead, self.contact_d, self.cone)
        in_front = in_block_position(me, him, ahead, self.warn_d, self.cone)
        complied = self.compliance.update(t.id, now, him, (t.velocity.x, t.velocity.y), self.objective)
        facing = math.atan2(him[1] - goal[1], him[0] - goal[0])
        r.eta = self.driving_distance(r, goal) / self.planning_speed
        if not positioned and self.grid is not None:
            goal = way_round(me, him, goal, self.min_d + 0.1, self.min_d + self.round_margin,
                             self.grid.is_free)
        if not (positioned or in_contact or d <= self.warn_d):
            # Within warn_distance the loudspeaker reaches him from any side: warn now and keep
            # driving to the block point. Warning only in the cone, or only at 3 m, let him walk
            # on during the detection-to-warning delay (about 1 s, closing at over 3 m/s) and
            # he ended up closer than min_d.
            self.set_role(r, RoleAssignment.INTERCEPT, t.id)
            self.send_goal(r, goal, facing)
            return True
        slow = d <= self.contact_d
        if slow != r.slow:
            # Within contact distance: slow down, no overshoot towards him; farther: full speed
            # to reposition in time.
            r.slow = slow
            r.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=self.contact_speed if slow else 0.0))
        cap = self.contact_speed if slow else 0.0
        self.set_role(r, RoleAssignment.CONTACT if complied else RoleAssignment.WARN, t.id)
        if d < self.min_d:
            # Too close: back off on the same bearing, never across his way, far enough
            # that the navigation really drives it there (core/contain.py, retreat_to).
            back = self.clamp_inside(*keep_distance(me, him, retreat_to(positioned, self.min_d,
                                                                       self.contact_d, self.goal_tol)))
            self.send_goal(r, back, math.atan2(him[1] - back[1], him[0] - back[0]), speed=cap)
        elif not positioned:
            # he stepped out of the cone: reposition
            self.send_goal(r, goal, facing, speed=cap)
        else:
            self.cancel_goal(r, keep_escape=True)   # in front of him: stay
            r.eta = 0.0
        his_speed = math.hypot(t.velocity.x, t.velocity.y)
        his_eta = path_length(path) / his_speed if his_speed > self.stop_speed else math.inf
        walk_in = walk_in_time(me, him, (t.velocity.x, t.velocity.y), self.min_d)
        speak = should_warn(in_front, walk_in, his_eta, r.eta, self.warn_lead)
        if r.role == RoleAssignment.WARN and speak and now - r.last_warn >= self.warn_period:
            r.last_warn = now
            self.raise_alert(Alert.TYPE_ROBOT_WARNING, Alert.SEVERITY_WARNING, r, t, him,
                             f'{callsign(r.name)}: STOP! Restricted military area. Stay where you are.')
        self.request_personnel(r, t, now)
        self.check_handover(r, t, now)
        return True

    def request_personnel(self, r: RobotState, t: Track, now: float) -> None:
        if self.custody.get(t.id) in (Custody.ON_SCENE, Custody.ESCORTING, Custody.DETAINED):
            return
        if now - r.last_request < self.personnel_period:
            return
        if r.last_request < 0.0 or now - r.last_request > 4.0 * self.personnel_period:
            r.first_request = now                   # a new request
        r.last_request = now
        late = now - r.first_request > self.personnel_timeout
        state = 'stopped, contact kept' if r.role == RoleAssignment.CONTACT else 'warned, not complying'
        self.raise_alert(Alert.TYPE_PERSONNEL_REQUEST,
                         Alert.SEVERITY_CRITICAL if late else Alert.SEVERITY_WARNING, r, t,
                         (t.position.x, t.position.y),
                         f'{callsign(r.name)}: personnel needed for T{t.id} ({state})'
                         + (f', nobody on scene after {now - r.first_request:.0f} s' if late else ''))

    def check_handover(self, r: RobotState, t: Track, now: float) -> None:
        """Soldier on scene: ask the operator, hand over once confirmed."""
        if self.custody.get(t.id) != Custody.ON_SCENE:
            return
        if t.id not in self.handover_asked or now - self.handover_asked[t.id] > 10.0:
            self.handover_asked[t.id] = now
            self.raise_alert(Alert.TYPE_HANDOVER_READY, Alert.SEVERITY_WARNING, r, t,
                             (t.position.x, t.position.y),
                             f'T{t.id}: soldier on scene next to {callsign(r.name)}, confirm the hand-over')
        if self.auto_handover or t.id in self.handover_ok:
            self.neutralize_pub.publish(UInt32(data=int(t.id)))
            self.get_logger().warn(f'{r.name}: T{t.id} handed over to the soldier on scene')
            self.handover_ok.discard(t.id)
            self.handover_asked.pop(t.id, None)
            self.compliance.forget(t.id)
            self.release(r)

    def check_objective(self, threats: List[Track]) -> None:
        """An intruder at the objective: CRITICAL alert, the engaged robots fall back."""
        for t in threats:
            if t.state != Track.STATE_TRACKED or t.id in self.objective_alerted:
                continue
            if math.dist((t.position.x, t.position.y), self.objective) <= self.objective_alert_d:
                self.objective_alerted.add(t.id)
                self.raise_alert(Alert.TYPE_OBJECTIVE_THREAT, Alert.SEVERITY_CRITICAL, None, t,
                                 (t.position.x, t.position.y), f'T{t.id} reached the objective')
                for r in self.robots.values():
                    if r.track_id == t.id and r.task == roles.ENGAGE:
                        self.fall_back(r, 'intruder at the objective')

    def fall_back(self, r: RobotState, why: str) -> None:
        r.fallback_until, r.nav_failures, r.goal = self.now_s() + self.fallback_time, 0, None
        self.get_logger().warn(f'{r.name}: fallback to the guard point ({why})')

    def start_search(self, r: RobotState, now: float) -> None:
        self.memory.remember(r.track_id, r.target_xy, now)
        r.search_id, r.track_id, r.task, r.goal = r.track_id, 0, SEARCHING, None
        self.set_role(r, RoleAssignment.SEARCH, r.search_id)
        self.raise_alert(Alert.TYPE_TRACK_LOST, Alert.SEVERITY_WARNING, r, None, r.target_xy,
                         f'T{r.search_id} lost by {callsign(r.name)}, searching the last position',
                         track_id=r.search_id)

    def step_search(self, r: RobotState, now: float) -> None:
        """Drive to the last known position (a little towards the objective)."""
        entry = self.memory.entries.get(r.search_id)
        if entry is None:
            r.search_id = 0
            return
        dx, dy = self.objective[0] - entry.position[0], self.objective[1] - entry.position[1]
        n = math.hypot(dx, dy) or 1.0
        lead = min(n, self.assumed_speed * self.search_lead)
        goal = self.clamp_inside(entry.position[0] + dx / n * lead, entry.position[1] + dy / n * lead)
        r.eta = self.driving_distance(r, goal) / self.planning_speed if r.pose else 0.0
        if r.pose:
            self.send_goal(r, goal, math.atan2(goal[1] - r.pose[1], goal[0] - r.pose[0]))

    def reacquire(self, threats: List[Track]) -> None:
        """A new track next to where a searched one vanished is the same intruder."""
        if not self.memory.entries:
            return
        taken = {r.track_id for r in self.robots.values() if r.track_id}
        for t in threats:
            if t.id in taken or t.state == Track.STATE_ALERT or \
                    any(self.near_own_robot(t, o) for o in self.robots.values()):
                continue
            old = self.memory.reacquire((t.position.x, t.position.y))
            if old is None:
                continue
            for r in self.robots.values():
                if r.search_id == old:
                    r.search_id, r.task, r.track_id, r.goal = 0, roles.ENGAGE, t.id, None
                    self.get_logger().warn(f'{r.name}: T{old} reacquired as T{t.id}')
            self.raise_alert(Alert.TYPE_TRACK_LOST, Alert.SEVERITY_INFO, None, t,
                             (t.position.x, t.position.y), f'T{old} reacquired as T{t.id}')

    def expire_searches(self, now: float) -> None:
        for e in self.memory.expired(now):
            self.lost_guard[e.track_id] = (e.position, now)
            self.raise_alert(Alert.TYPE_TRACK_LOST, Alert.SEVERITY_CRITICAL, None, None, e.position,
                             f'T{e.track_id}: search over ({self.memory.timeout:.0f} s), intruder not found; '
                             'objective guarded until the operator closes the alert', track_id=e.track_id)
            for r in self.robots.values():
                if r.search_id == e.track_id:
                    r.search_id = 0
                    self.release(r)
        for tid, (_, since) in list(self.lost_guard.items()):
            if now - since > self.lost_guard_timeout:
                del self.lost_guard[tid]

    def lost_guard_goal(self) -> Optional[Tuple[int, XY, XY]]:
        """(track, guard point, last position) of the most recent lost track (being
        searched, or given up and not closed by the operator yet), if any."""
        lost = dict(self.lost_guard)
        lost.update({e.track_id: (e.position, e.time) for e in self.memory.entries.values()})
        if not lost:
            return None
        tid, (pos, _) = max(lost.items(), key=lambda kv: kv[1][1])
        return tid, self.guard_point_xy(pos), pos

    # -- transport (M4) -------------------------------------------------------
    def dispatch_transport(self, r: RobotState, now: float) -> bool:
        """Send the nearest available transport to the person r holds."""
        t = self.tracks.get(r.track_id)
        avail = [tr.name for tr in self.transports.values()
                 if tr.pose and tr.role in (RoleAssignment.STANDBY, RoleAssignment.RETURN)]
        if t is None or not avail:
            return False
        p = (t.position.x, t.position.y)
        name = choose_transport(avail, lambda n: math.dist(self.transports[n].pose[:2], p))
        if name is None:
            return False
        tr = self.transports[name]
        tr.role, tr.track_id, tr.phase_since, tr.goal = RoleAssignment.DISPATCH, r.track_id, now, None
        self.handovers[r.track_id] = (name, r.name)
        self.report_custody(tr, Custody.DISPATCHED)
        self.get_logger().warn(f'{name}: DISPATCH to T{r.track_id} held by {r.name}')
        return True

    def step_transport(self, tr: RobotState, now: float) -> None:
        if not tr.pose:
            return
        if tr.role == RoleAssignment.DISPATCH:
            holder = self.robots.get(self.handovers.get(tr.track_id, ('', ''))[1])
            t = self.tracks.get(tr.track_id)
            if t is None or holder is None or now - tr.phase_since > self.dispatch_timeout:
                # Too late or the person is gone: the interceptor escorts him itself.
                self.get_logger().warn(f'{tr.name}: hand-over of T{tr.track_id} failed')
                self.handovers.pop(tr.track_id, None)
                if holder is not None and holder.role == RoleAssignment.HOLD and t is not None:
                    self.start_escort(holder, now)
                self.go_home(tr)
                return
            p = (t.position.x, t.position.y)
            if math.dist(tr.pose[:2], p) <= self.handover_d:
                self.cancel_goal(tr)
                tr.role, tr.escort_phase, tr.phase_since = RoleAssignment.ESCORT, 'lead', now
                self.report_custody(tr, Custody.ESCORTING)
                self.handovers.pop(tr.track_id, None)
                self.get_logger().warn(f'{tr.name}: took T{tr.track_id} over from {holder.name}, '
                                       'escorting him to the detention building')
                self.release(holder)
                return
            goal = self.clamp_inside(*pickup_point(p, self.robot_stop or p, self.pickup_standoff))
            self.send_goal(tr, goal, math.atan2(p[1] - goal[1], p[0] - goal[0]))
        elif tr.role == RoleAssignment.ESCORT:
            self.check_escort(tr, now)
        elif tr.role == RoleAssignment.RETURN:
            home, yaw = self.homes[tr.name]
            if math.dist(tr.pose[:2], home) < 0.6:
                self.cancel_goal(tr)
                tr.role = RoleAssignment.STANDBY
                self.get_logger().info(f'{tr.name}: parked, STANDBY')
            else:
                self.send_goal(tr, home, yaw)

    def go_home(self, tr: RobotState) -> None:
        self.cancel_goal(tr)
        tr.role, tr.track_id, tr.escort_phase, tr.target_xy = RoleAssignment.RETURN, 0, '', None
        tr.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=0.0))
        self.get_logger().info(f'{tr.name}: RETURN to the parking place')

    # -- roles (M4) -----------------------------------------------------------
    def assign_roles(self, threats: List[Track]) -> None:
        """Give every available robot a role and drive it accordingly."""
        free = [r for r in self.robots.values()
                if r.pose and not r.safe and not r.search_id
                and r.role not in (RoleAssignment.HOLD, RoleAssignment.ESCORT)]
        engaged = {r.track_id for r in free if r.task == roles.ENGAGE and r.track_id}
        # An alert whose intruder a robot already took over on the lidar is the same person.
        targets = [t for t in threats if (self.engageable(t) or t.id in engaged)
                   and self.aliases.get(t.id) not in engaged]
        self.tasking = {i: r for i, r in self.tasking.items() if i in self.tracks}
        infos = [roles.ThreatInfo(t.id, t.state != Track.STATE_ALERT, self.tasked_time(t)) for t in targets]
        lead = min(targets, key=self.tasked_time, default=None)
        guard_goal = self.guard_point(lead) if lead is not None else None
        by_id = {t.id: t for t in targets}
        table: Dict[Tuple[str, int], float] = {}

        def engage_time(name: str, tid: int) -> float:
            want = self.tasking.get(tid)
            if want:
                # The C2 named the UGV for this track: every other pairing is expensive.
                # Unless the intruder has walked into another UGV of the fleet -- the one
                # guarding the objective waits guard_distance before it, on the way he
                # walks, so a man who gets that far meets it. The place in front of him is
                # then taken, by a person and a robot, and the UGV the C2 named cannot hold
                # him any more: whoever holds him keeps him, and the named one takes the
                # objective.
                holder = self.holding(tid) or want
                return 0.0 if name == holder else 10.0 * self.role_params.infeasible_penalty
            if (name, tid) not in table:
                table[(name, tid)] = self.engage_time(self.robots[name], by_id[tid])
            return table[(name, tid)]

        def guard_time(name: str) -> float:
            return self.driving_distance(self.robots[name], guard_goal) / self.planning_speed

        previous = {r.name: (r.task, r.track_id if r.task == roles.ENGAGE else 0) for r in free if r.task}
        if self.tasking_new:
            # A fresh C2 tasking is an order, not a small improvement: it is not weighed
            # against the hysteresis that keeps the roles steady between two ticks.
            previous, self.tasking_new = None, False
            self.engage_hold_until = -math.inf
        params = self.role_params
        now = self.now_s()
        contact = any(r.task == roles.ENGAGE and r.role in (RoleAssignment.WARN, RoleAssignment.CONTACT)
                      for r in free)
        fell_back = any(now < r.fallback_until for r in free)
        if contact or (now < self.engage_hold_until and not fell_back):
            # A UGV already stands in front of its intruder (a swap would walk both across the
            # intruder's path), or the engagement was just given: keep the roles while they stay
            # valid. The ETA estimate flips near the feasibility limit; without this hold the
            # target bounced between two UGVs with similar ETAs and neither arrived.
            params = dataclasses.replace(params, switch_abs=float('inf'))
        plan = roles.allocate([r.name for r in free], infos, engage_time, guard_time,
                              self.mode, previous, params)

        busy = set(engaged)
        lost = self.lost_guard_goal() if not targets else None
        lost_guard = None
        if lost is not None and free:
            # Nobody to engage, a track was lost: the nearest robot (or the one already there) guards.
            lost_guard = min(free, key=lambda o: (o.task != roles.GUARD,
                                                  self.driving_distance(o, lost[1])))
        for r in free:
            task, tid = plan.get(r.name, ('', 0))
            if r is lost_guard:
                if r.task != roles.GUARD:
                    r.patrol_pub.publish(Bool(data=False))
                    self.get_logger().warn(f'{r.name}: GUARD the objective, T{lost[0]} lost')
                    r.goal = None
                r.task, r.track_id, r.ref_id, r.target_xy = roles.GUARD, 0, lost[0], None
                self.set_role(r, RoleAssignment.GUARD, lost[0])
                g, last = lost[1], lost[2]
                r.eta = self.driving_distance(r, g) / self.planning_speed
                self.send_goal(r, g, math.atan2(last[1] - g[1], last[0] - g[0]))
                continue
            if not task:
                if r.task:
                    self.release(r)
                continue
            if not r.task:
                r.patrol_pub.publish(Bool(data=False))
            if task != r.task or (task == roles.ENGAGE and tid != r.track_id):
                self.get_logger().warn(f'{r.name}: {task} T{tid or lead.id}')
                r.goal = None
                if task == roles.ENGAGE:
                    self.engage_hold_until = now + self.role_min_hold
            r.task = task
            if task == roles.ENGAGE:
                if tid != r.track_id:
                    busy.discard(r.track_id)
                r.track_id, r.ref_id = tid, 0
                busy.add(tid)
            else:
                busy.discard(r.track_id)
                r.track_id, r.ref_id, r.target_xy = 0, tid or lead.id, None
        for r in free:
            if r is lost_guard:
                continue
            if r.task == roles.ENGAGE:
                self.engage(r, busy)
            elif r.task == roles.GUARD:
                self.guard(r, guard_goal)
            elif r.task in (roles.FLANK, roles.BLOCK):
                self.flank(r)

    def tasked_time(self, t: Track) -> float:
        """Ranking of a threat: its time to the objective, far lower when the C2 tasked it."""
        v = self.time_to_objective(t)
        return v - 1e4 if int(t.id) in self.tasking else v

    def time_to_objective(self, t: Track) -> float:
        """Priority of a threat: time to walk to the objective, at least at assumed_speed."""
        p = (t.position.x, t.position.y)
        d = math.inf
        if self.grid is not None and self.objective_field is not None:
            d = self.grid.lookup(self.objective_field, p)
        if math.isinf(d):
            d = math.dist(p, self.objective)
        return d / max(math.hypot(t.velocity.x, t.velocity.y), self.assumed_speed)

    def engage_time(self, r: RobotState, t: Track) -> float:
        """Estimated time for a robot to intercept a threat, for the role assignment."""
        if self.now_s() < r.fallback_until:
            return 3.0 * self.role_params.infeasible_penalty    # fell back: let another robot engage
        res = self.plan_intercept(r, t) if self.mode == 'predictive' else None
        if res is not None:
            return res.eta + (0.0 if res.feasible else self.role_params.infeasible_penalty)
        return self.driving_distance(r, (t.position.x, t.position.y)) / self.planning_speed

    def guard_point(self, t: Track) -> XY:
        """On the shortest path from the threat to the objective, guard_distance before the objective."""
        return self.guard_point_xy((t.position.x, t.position.y))

    def guard_point_xy(self, p: XY) -> XY:
        if self.grid is None or self.objective_tree is None:
            return self.clamp_inside(*self.objective)
        path = self.grid.path_to_goal(self.objective_tree, p)
        if len(path) < 2:
            return self.clamp_inside(*self.objective)
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        return self.clamp_inside(*roles.point_along(path, max(0.0, length - self.guard_d)))

    def holding(self, tid: int) -> str:
        """The UGV that already stands in the intruder's way, if there is one."""
        for name in self.robots:
            if self.already_blocking(name, tid):
                return name
        return ''

    def already_blocking(self, name: str, tid: int) -> bool:
        """True when this robot already stands in the intruder's way: close enough, in
        the block cone in front of him, on the way he walks to the objective."""
        r, t = self.robots.get(name), self.tracks.get(tid)
        if r is None or t is None or not r.pose or t.state != Track.STATE_TRACKED:
            return False
        him = (t.position.x, t.position.y)
        ahead = heading_point(self.contain_path(t), self.contact_d)
        return in_block_position(r.pose[:2], him, ahead, self.contact_d, self.cone)

    def engage(self, r: RobotState, busy: set) -> None:
        t = self.tracks.get(r.track_id)
        if t is None:
            return
        if t.state == Track.STATE_ALERT:
            alert_id = t.id
            t = self.link_alert(r, t, busy)
            if t.id != alert_id:
                self.aliases[alert_id] = t.id
        r.target_xy = (t.position.x, t.position.y)
        if self.engagement == 'contain':
            if self.now_s() < r.fallback_until:
                self.set_role(r, RoleAssignment.GUARD, t.id)
                him = (t.position.x, t.position.y)
                self.hold_position(r, self.clamp_inside(*keep_distance(self.guard_point(t), him, self.min_d)), t)
                return
            if t.state == Track.STATE_TRACKED and t.classification == Track.CLASS_HOSTILE \
                    and self.contain(r, t):
                return
        elif self.try_neutralize(r, t):
            return
        if t.state == Track.STATE_ALERT:
            role = RoleAssignment.INVESTIGATE
        elif self.mode == 'naive':
            role = RoleAssignment.FOLLOW
        elif t.state == Track.STATE_LOST:
            role = RoleAssignment.SEARCH
        else:
            role = RoleAssignment.INTERCEPT
        self.set_role(r, role, t.id)
        if role == RoleAssignment.INTERCEPT:
            self.drive_to_intercept(r, t)
        elif role == RoleAssignment.INVESTIGATE and self.mode == 'predictive':
            self.investigate_predictive(r, t)
        elif role == RoleAssignment.SEARCH:
            self.search(r, t)
        else:
            self.drive_to_track(r, t)

    def guard(self, r: RobotState, goal: Optional[XY]) -> None:
        self.set_role(r, RoleAssignment.GUARD, r.ref_id)
        t = self.tracks.get(r.ref_id)
        if t is None or goal is None or self.capture_if_close(r, t):
            return
        self.hold_position(r, goal, t)

    def flank(self, r: RobotState) -> None:
        self.set_role(r, RoleAssignment.FLANK if r.task == roles.FLANK else RoleAssignment.BLOCK, r.ref_id)
        t = self.tracks.get(r.ref_id)
        if t is None or self.capture_if_close(r, t):
            return
        origin = self.origins.get(t.id, (t.position.x, t.position.y))
        self.hold_position(r, self.clamp_inside(*origin), t)

    def hold_position(self, r: RobotState, goal: XY, t: Track) -> None:
        """Drive to a waiting position, facing the threat."""
        r.eta = self.driving_distance(r, goal) / self.planning_speed
        self.send_goal(r, goal, math.atan2(t.position.y - goal[1], t.position.x - goal[0]))

    def capture_if_close(self, r: RobotState, t: Track) -> bool:
        """A guard or flanker captures a hostile person who comes within reach
        (capture engagement only: in contain mode nobody captures)."""
        if self.engagement != 'capture' or t.classification != Track.CLASS_HOSTILE:
            return False
        r.track_id = t.id
        if self.try_neutralize(r, t):
            return True
        r.track_id = 0
        return False

    def search(self, r: RobotState, t: Track) -> None:
        """LOST track: go where the prediction puts him search_lead s from now."""
        future = self.paths.get(int(t.id))
        if future is None or not future[1]:
            self.drive_to_track(r, t)
            return
        dt, points = future
        age = max(0.0, self.now_s() - to_sec(t.last_update))
        i = min(len(points) - 1, int(round((age + self.search_lead) / max(dt, 1e-3))))
        goal = self.clamp_inside(*points[i])
        r.eta = self.driving_distance(r, goal) / self.planning_speed
        self.send_goal(r, goal, math.atan2(goal[1] - r.pose[1], goal[0] - r.pose[0]))

    def set_role(self, r: RobotState, role: int, tid: int) -> None:
        if role != r.role:
            r.role = role
            self.get_logger().warn(f'{r.name}: {ROLE_NAMES[role]} track T{tid}')

    def relink(self, r: RobotState, threats: List[Track]) -> bool:
        if r.target_xy is None or r.role in (RoleAssignment.HOLD, RoleAssignment.ESCORT):
            return False
        taken = {o.track_id for o in self.robots.values() if o is not r}
        near = [t for t in threats if t.id not in taken and t.state != Track.STATE_ALERT
                and math.dist((t.position.x, t.position.y), r.target_xy) <= 1.5]
        if not near:
            return False
        r.track_id = min(near, key=lambda t: math.dist((t.position.x, t.position.y), r.target_xy)).id
        return True

    def near_own_robot(self, t: Track, me: RobotState) -> bool:
        """Blue force deconfliction: a track next to another own robot and moving with it is
        a lidar ghost of that robot, whatever the IFF says yet."""
        for o in self.fleet():
            if o is me or not o.pose:
                continue
            close = math.hypot(o.pose[0] - t.position.x, o.pose[1] - t.position.y) < self.own_robot_radius
            same_motion = math.hypot(t.velocity.x - o.vel[0], t.velocity.y - o.vel[1]) < self.own_robot_dv
            if close and same_motion:
                return True
        return False

    def link_alert(self, r: RobotState, alert: Track, busy: set) -> Track:
        """An unidentified lidar track near the alert (or near the robot investigating
        it) is taken over at once, before the IFF has decided."""
        ax, ay = alert.position.x, alert.position.y
        cands = [t for t in self.tracks.values()
                 if t.state == Track.STATE_TRACKED and t.classification == Track.CLASS_UNKNOWN
                 and t.id not in busy and self.inside(t.position.x, t.position.y)
                 and not self.near_own_robot(t, r)
                 and (math.hypot(t.position.x - ax, t.position.y - ay) <= self.alert_link
                      or math.hypot(t.position.x - r.pose[0], t.position.y - r.pose[1]) <= self.robot_link)]
        if not cands:
            return alert
        t = min(cands, key=lambda c: math.hypot(c.position.x - r.pose[0], c.position.y - r.pose[1]))
        self.get_logger().warn(f'{r.name}: alert T{alert.id} -> unidentified lidar track T{t.id}')
        r.track_id = t.id
        busy.add(t.id)
        return t

    def try_neutralize(self, r: RobotState, t: Track) -> bool:
        """A robot within neutralize_distance of a confirmed target captures him."""
        dist = math.hypot(r.pose[0] - t.position.x, r.pose[1] - t.position.y)
        if dist > self.neutralize_d or t.state != Track.STATE_TRACKED:
            return False
        if self.near_own_robot(t, r):
            self.get_logger().warn(f'{r.name}: T{t.id} is next to an own robot, not captured',
                                   throttle_duration_sec=2.0)
            return False
        self.neutralize_pub.publish(UInt32(data=int(t.id)))
        self.get_logger().warn(f'{r.name}: track T{t.id} NEUTRALIZED at {dist:.2f} m')
        self.cancel_goal(r)
        r.role, r.hold_since, r.task, r.ref_id = RoleAssignment.HOLD, self.now_s(), '', 0
        return True

    def drive_to_intercept(self, r: RobotState, t: Track) -> None:
        """Predictive mode: go where the target will be when the robot gets there."""
        if self.engagement == 'capture' and \
                math.hypot(r.pose[0] - t.position.x, r.pose[1] - t.position.y) < self.direct_d:
            self.drive_to_track(r, t)
            return
        self.go_intercept(r, t)

    def investigate_predictive(self, r: RobotState, t: Track) -> None:
        """Alert without lidar contact: cut off the assumed walk to the objective."""
        self.go_intercept(r, t)

    def target_points(self, t: Track) -> Optional[Tuple[float, List[XY]]]:
        """Future positions of a threat: its predicted path or, for an alert, the
        assumed walk from the alert to the objective since the time of the alert."""
        if t.state != Track.STATE_ALERT:
            return self.paths.get(int(t.id))
        if self.grid is None or self.objective_tree is None:
            return None
        age = max(0.0, self.now_s() - to_sec(t.last_update))
        route = self.grid.path_to_goal(self.objective_tree, (t.position.x, t.position.y))
        dt = 0.2
        points = resample_along(route, self.assumed_speed, dt, age, self.alert_horizon)
        return (dt, points) if points else None

    def plan_intercept(self, r: RobotState, t: Track) -> Optional[Interception]:
        future = self.target_points(t)
        if future is None or not future[1] or not r.pose:
            return None
        dt, points = future

        def cost(q: XY) -> float:
            # Driving distance plus the time to turn towards the point, as distance.
            turn = abs(math.remainder(math.atan2(q[1] - r.pose[1], q[0] - r.pose[0]) - r.pose[2], math.tau))
            return self.driving_distance(r, q) + turn / self.turn_rate * self.planning_speed

        return intercept_point(points, dt, cost, self.planning_speed, self.intercept_margin)

    def go_intercept(self, r: RobotState, t: Track) -> None:
        res = self.plan_intercept(r, t)
        if res is None:
            self.drive_to_track(r, t)
            return
        r.intercept = res
        gx, gy = self.clamp_inside(*res.point)
        self.send_goal(r, (gx, gy), math.atan2(t.position.y - gy, t.position.x - gx))

    def drive_to_track(self, r: RobotState, t: Track) -> None:
        """Naive mode (and alerts, and the last metres): go to the last measured position."""
        tx, ty = t.position.x, t.position.y
        dist = math.hypot(r.pose[0] - tx, r.pose[1] - ty)
        # Stop short of the person, who is an obstacle in the costmap
        # (in contain mode never closer than min_distance).
        standoff = self.standoff if self.engagement == 'capture' else self.min_d
        if dist > standoff:
            gx = tx + (r.pose[0] - tx) / dist * standoff
            gy = ty + (r.pose[1] - ty) / dist * standoff
        else:
            gx, gy = tx, ty
        gx, gy = self.clamp_inside(gx, gy)
        r.eta = self.driving_distance(r, (gx, gy)) / self.planning_speed
        self.send_goal(r, (gx, gy), math.atan2(ty - r.pose[1], tx - r.pose[0]))

    # -- Nav2 ---------------------------------------------------------------
    def send_goal(self, r: RobotState, goal: XY, yaw: float, speed: float = 0.0) -> None:
        now = self.now_s()
        if self.grid is not None:
            # Never ask for a place inside a building: keep_distance, pushing the goal away
            # from the intruder, and the fence clamp both know the fence, not the buildings
            # between the robot and him. Moved before the comparison below, so that the same
            # unreachable goal does not read as a new one on every tick.
            goal = self.grid.free_point(goal)
        if r.escape.busy:
            return
        if not r.safe and r.still.update(r.pose, goal, now) >= self.still_time:
            self.cancel_goal(r)
            if r.escape.start():
                self.get_logger().warn(f'{r.name}: standing still at {r.pose[0]:.2f}, {r.pose[1]:.2f} '
                                       f'with the goal at {goal[0]:.2f}, {goal[1]:.2f}: moving out')
                return
        if r.goal is not None:
            moved = math.hypot(goal[0] - r.goal[0], goal[1] - r.goal[1])
            if moved <= self.resend_d and now - r.goal_time < self.resend_t:
                return
        if r.safe or not r.client.server_is_ready() or now < r.nav_quiet_until:
            return
        # Lift the patrol speed cap (0 means no limit) or set the escort pace.
        r.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=float(speed)))
        r.slow = speed > 0.0
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = self.frame
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        r.goal, r.goal_time = goal, now
        r.goal_seq += 1
        seq = r.goal_seq
        future = r.client.send_goal_async(msg)
        future.add_done_callback(lambda f, rr=r, s=seq: self.on_goal_response(rr, s, f.result()))

    def on_goal_response(self, r: RobotState, seq: int, handle) -> None:
        if seq != r.goal_seq:
            return              # answer to a goal already replaced by a newer one
        r.goal_handle = handle
        if handle is not None and handle.accepted:
            handle.get_result_async().add_done_callback(
                lambda f, rr=r, s=seq: self.on_goal_result(rr, s, f.result()))

    def on_goal_result(self, r: RobotState, seq: int, result) -> None:
        """Counts aborted goals in a row; after nav_failures_max the engaged robot
        falls back. Two kinds of abort do not count: the answer to a goal this node
        has already replaced (compared by sequence number, not by handle: the handle
        of the newer goal arrives later than the result of the older one), and an
        abort within nav_abort_grace of sending, which is the navigator dropping the
        goal it was still running (the patrol goal of the robot being taken over)
        rather than a navigation failure. Such a goal is simply sent again."""
        if seq != r.goal_seq:
            return
        status = getattr(result, 'status', GoalStatus.STATUS_UNKNOWN)
        if status == GoalStatus.STATUS_SUCCEEDED:
            r.nav_failures = r.nav_dropped = 0
        elif status == GoalStatus.STATUS_ABORTED:
            now = self.now_s()
            waited = now - r.goal_time
            r.goal = None           # send it again (or the fallback goal)
            moved = (math.dist(r.pose[:2], r.nav_stuck_pose)
                     if r.pose and r.nav_stuck_pose else math.inf)
            streak = roles.stuck_streak(r.nav_dropped, now - r.nav_dropped_at,
                                        self.nav_dropped_window, moved, self.nav_stuck_m)
            r.nav_dropped, r.nav_dropped_at = streak, now
            if streak == 1:         # a new run: from here on, has it got anywhere?
                r.nav_stuck_pose = r.pose[:2] if r.pose else None
            if roles.nav_abort_kind(waited, self.nav_abort_grace,
                                    streak, self.nav_dropped_max) == roles.DROPPED:
                self.get_logger().warn(
                    f'{r.name}: Nav2 goal dropped {waited * 1e3:.0f} ms after it was sent '
                    f'(handover of the navigator), sending it again')
                return
            if streak > self.nav_dropped_max:
                # Standing still with every goal refused at once: stop sending for a
                # moment, so the navigator can run its own recovery instead of starting
                # over on every tick.
                r.nav_quiet_until = now + self.nav_retry_pause
                where = f' from {r.pose[0]:.2f}, {r.pose[1]:.2f}' if r.pose else ''
                self.get_logger().warn(f'{r.name}: {streak} goals refused without moving{where}')
            r.nav_failures += 1
            self.get_logger().warn(f'{r.name}: Nav2 goal aborted ({r.nav_failures} in a row)')
            if self.engagement == 'contain' and r.task == roles.ENGAGE and \
                    r.nav_failures >= self.nav_failures_max:
                self.fall_back(r, f'{r.nav_failures} Nav2 failures')

    def check_hold(self, r: RobotState, now: float) -> None:
        """Secure the captured person, then escort him (or wait for a soldier)."""
        if r.track_id not in self.tracks or now - r.hold_since > self.hold_timeout:
            self.release(r)
        elif self.escort_by == 'soldier':
            if self.custody.get(r.track_id) in (Custody.ESCORTING, Custody.DETAINED):
                self.get_logger().info(f'{r.name}: T{r.track_id} handed over to a soldier')
                self.release(r)
        elif r.track_id in self.handovers:
            pass        # a transport is on its way (step_transport releases r)
        elif now - r.hold_since >= self.hold_time and self.robot_stop is not None and r.pose:
            if not self.dispatch_transport(r, now):
                self.start_escort(r, now)

    def start_escort(self, r: RobotState, now: float) -> None:
        r.role, r.escort_phase, r.phase_since = RoleAssignment.ESCORT, 'lead', now
        self.report_custody(r, Custody.ESCORTING)
        self.get_logger().warn(f'{r.name}: escorting T{r.track_id} to the detention building')

    def check_escort(self, r: RobotState, now: float) -> None:
        """Lead the captured person to the detention building at walking pace."""
        t = self.tracks.get(r.track_id)
        if not r.pose:
            return
        at_door = math.dist(r.pose[:2], self.robot_stop) < 0.7
        if r.escort_phase == 'lead':
            if at_door:
                self.cancel_goal(r)
                r.escort_phase, r.phase_since = 'handover', now
                return
            if t is None:
                # Lost the detainee on the way: wait for the lidar to find him again.
                self.cancel_goal(r)
                if now - r.phase_since > self.handover_timeout:
                    self.get_logger().warn(f'{r.name}: lost T{r.track_id} during the escort')
                    self.finish_escort(r)
                return
            r.phase_since = now
            if math.hypot(t.position.x - r.pose[0], t.position.y - r.pose[1]) > self.escort_wait:
                self.cancel_goal(r)        # he fell behind: wait for him
                return
            sx, sy = self.robot_stop
            self.send_goal(r, self.robot_stop, math.atan2(sy - r.pose[1], sx - r.pose[0]),
                           speed=self.escort_speed)
            return
        # Handover at the door: done when he is inside (no longer seen).
        if t is None or t.state == Track.STATE_LOST or now - r.phase_since > self.handover_timeout:
            self.report_custody(r, Custody.DETAINED)
            self.get_logger().warn(f'{r.name}: T{r.track_id} detained')
            self.finish_escort(r)

    def finish_escort(self, r: RobotState) -> None:
        """After the escort an interceptor goes back to the defense, a transport parks."""
        if r.name in self.transports:
            self.go_home(r)
        else:
            self.release(r)

    def report_custody(self, r: RobotState, state: int) -> None:
        c = Custody(track_id=r.track_id, escort=callsign(r.name), state=state)
        c.header.stamp, c.header.frame_id = self.get_clock().now().to_msg(), self.frame
        if r.pose:
            c.position.x, c.position.y = r.pose[0], r.pose[1]
        self.custody_out[r.track_id] = c
        self.custody_pub.publish(c)

    def repeat_custody(self) -> None:
        # Repeated so late listeners (status board, dashboard) know the state.
        for c in self.custody_out.values():
            self.custody_pub.publish(c)

    def cancel_goal(self, r: RobotState, keep_escape: bool = False) -> None:
        """keep_escape: the robot stays where it is for now, but a move that frees it from a
        wall is finished. Beside a wall the block position came and went with the noise of
        the track, and each time the move was cut short and the count began again."""
        if r.goal_handle is not None and getattr(r.goal_handle, 'status', 0) not in (
                GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
            r.goal_handle.cancel_goal_async()
        if not keep_escape:
            r.escape.cancel()
            r.still.reset()
        # Newer number: the answer to the canceled goal is no longer this robot's.
        r.goal_seq += 1
        r.goal, r.goal_handle = None, None

    def release(self, r: RobotState) -> None:
        self.cancel_goal(r)
        r.role, r.track_id, r.escort_phase, r.target_xy = RoleAssignment.PATROL, 0, '', None
        r.task, r.ref_id, r.eta, r.search_id = '', 0, 0.0, 0
        r.last_request, r.nav_failures = -1e9, 0
        r.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=0.0))
        r.patrol_pub.publish(Bool(data=True))
        self.get_logger().info(f'{r.name}: back to PATROL')

    def publish_role(self, r: RobotState) -> None:
        msg = RoleAssignment()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.robot, msg.role, msg.track_id = r.name, r.role, r.track_id or r.ref_id
        if r.goal:
            msg.goal.x, msg.goal.y = r.goal
        if r.intercept is not None:
            msg.eta = float(r.intercept.eta)
        elif r.role != RoleAssignment.PATROL:
            msg.eta = float(r.eta)
        self.role_pub.publish(msg)

    def publish_markers(self) -> None:
        """Interception points in RViz: cross, line from the robot, ETA vs target time."""
        out: List[Marker] = [Marker(action=Marker.DELETEALL)]
        out[0].header.frame_id = self.frame
        for i, r in enumerate(self.robots.values()):
            if r.intercept is None or not r.pose:
                continue
            (x, y), res = r.intercept.point, r.intercept
            color = ColorRGBA(r=0.3, g=0.95, b=1.0, a=1.0) if res.feasible else ColorRGBA(r=1.0, g=0.6, b=0.2, a=1.0)
            cross = self._marker('intercept_point', i, Marker.LINE_LIST, color)
            cross.scale.x = 0.12
            cross.points = [Point(x=x - 0.6, y=y - 0.6, z=0.3), Point(x=x + 0.6, y=y + 0.6, z=0.3),
                            Point(x=x - 0.6, y=y + 0.6, z=0.3), Point(x=x + 0.6, y=y - 0.6, z=0.3)]
            line = self._marker('intercept_line', i, Marker.LINE_STRIP, color)
            line.scale.x = 0.05
            line.points = [Point(x=r.pose[0], y=r.pose[1], z=0.3), Point(x=x, y=y, z=0.3)]
            label = self._marker('intercept_label', i, Marker.TEXT_VIEW_FACING, color)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y + 1.0, 0.5
            label.scale.z = 0.6
            label.text = f'INT {callsign(r.name)}  ETA {res.eta:.1f}s / T {res.t:.1f}s'
            out += [cross, line, label]
        self.marker_pub.publish(MarkerArray(markers=out))

    def _marker(self, ns: str, mid: int, mtype: int, color: ColorRGBA) -> Marker:
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color = color
        return m


def callsign(robot: str) -> str:
    """lup2 -> LUP-2"""
    head = robot.rstrip('0123456789')
    return f'{head.upper()}-{robot[len(head):]}' if head != robot else robot.upper()


def main(args=None) -> None:
    spin_node(InterceptorAllocatorNode, args)


if __name__ == '__main__':
    main()
