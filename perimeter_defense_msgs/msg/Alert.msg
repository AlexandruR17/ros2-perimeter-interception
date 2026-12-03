uint8 TYPE_FENCE_BREACH = 0
uint8 TYPE_UNAUTHORIZED_ZONE = 1   # own personnel outside the authorized zones
uint8 TYPE_HOSTILE_CONFIRMED = 2
uint8 TYPE_OBJECTIVE_THREAT = 3
uint8 TYPE_TRACK_LOST = 4
uint8 TYPE_SPOT_REPORT = 5      # soldier sighting reported by radio (coarse position)
uint8 TYPE_PERSONNEL_REQUEST = 6   # a UGV in contact asks for a soldier (QRF) at the position
uint8 TYPE_ROBOT_WARNING = 7       # a UGV warns an intruder by loudspeaker (emulated)
uint8 TYPE_LINK_LOST = 8           # no radio fixes from a UGV: it went to its safe state
uint8 TYPE_HANDOVER_READY = 9      # soldier on scene: operator confirms the handover

uint8 SEVERITY_INFO = 0
uint8 SEVERITY_WARNING = 1
uint8 SEVERITY_CRITICAL = 2

std_msgs/Header header
uint32 id
uint8 type
uint8 severity
string source            # sensor or node that raised the alert
geometry_msgs/Point position
float64 uncertainty      # m, one sigma radius of the position
uint32 track_id          # 0 when not related to a track
string text
