"""SDF for the vehicles of the reinforcement team: the van and the two scouting robots.

They are real Gazebo models, not markers: a body with wheels, mass and inertia, driven
by the stock differential drive system of Gazebo on /model/<name>/cmd_vel and reporting
where they really are through the stock pose publisher. Both plugins are the ones the
UGVs of the base already use (perimeter_defense_description/urdf/lup_ugv.urdf.xacro), so
nothing new has to be built for them.

They are put in the world file before Gazebo starts, like the actors, for the same reason:
a model spawned while the rendering scene is still loading is not seen by the sensors.

What they are not: they carry no lidar and no Nav2. The two scouts drive the track around
the outside of the fence on the geometry of reinforcement.py, and the node steers them to
it; the van drives the road in and parks. That is the decision written down in section 2 of
the report, and the reason for it is that two more Nav2 stacks on the same machine would
slow the simulation the measurements depend on.
"""

from __future__ import annotations

from typing import List, Tuple

XY = Tuple[float, float]

# Visual meshes, installed by perimeter_defense_world (models/fob3_vehicles). They are
# the pickup and the pioneer3at of the Gazebo model database; see the THIRD_PARTY.md
# next to them for the attribution. Only the visuals come from there: the collisions,
# the masses and the drive parameters below are the project's own.
MESHES = 'model://fob3_vehicles/meshes'


def _box_inertia(mass: float, sx: float, sy: float, sz: float) -> str:
    """Inertia of a solid box, so that the physics engine has something sane to work with."""
    k = mass / 12.0
    return (f'<mass>{mass:.3f}</mass><inertia>'
            f'<ixx>{k * (sy * sy + sz * sz):.4f}</ixx><ixy>0</ixy><ixz>0</ixz>'
            f'<iyy>{k * (sx * sx + sz * sz):.4f}</iyy><iyz>0</iyz>'
            f'<izz>{k * (sx * sx + sy * sy):.4f}</izz></inertia>')


def _cyl_inertia(mass: float, r: float, h: float) -> str:
    ix = mass * (3.0 * r * r + h * h) / 12.0
    return (f'<mass>{mass:.3f}</mass><inertia>'
            f'<ixx>{ix:.4f}</ixx><ixy>0</ixy><ixz>0</ixz>'
            f'<iyy>{ix:.4f}</iyy><iyz>0</iyz><izz>{mass * r * r / 2.0:.4f}</izz></inertia>')


def _wheel(name: str, x: float, y: float, r: float, w: float, body: str,
           mass: float = 2.0, mesh: str = '') -> str:
    """One wheel, as its own link and a continuous joint on the body.

    mesh: a wheel mesh to draw in place of the cylinder (its axis is the mesh z axis,
    like the cylinder's, so the same link pose puts it on the axle). An empty mesh
    draws nothing: the van is one mesh that already has its wheels in it."""
    if mesh:
        visual = (f'<visual name="{name}_v"><geometry><mesh><uri>{mesh}</uri></mesh>'
                  f'</geometry></visual>')
    else:
        visual = ''
    return f"""
    <link name="{name}">
      <pose>{x:.3f} {y:.3f} {r:.3f} 1.5708 0 0</pose>
      <inertial>{_cyl_inertia(mass, r, w)}</inertial>
      <collision name="{name}_c"><geometry><cylinder><radius>{r:.3f}</radius>
        <length>{w:.3f}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      {visual}
    </link>
    <joint name="{name}_joint" type="revolute">
      <parent>{body}</parent><child>{name}</child>
      <axis><xyz expressed_in="__model__">0 1 0</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><friction>0.02</friction></dynamics></axis>
    </joint>"""


def _drive(name: str, wheels: List[str], separation: float, radius: float,
           max_v: float, max_w: float) -> str:
    left = ''.join(f'<left_joint>{w}_joint</left_joint>' for w in wheels if w.endswith('l'))
    right = ''.join(f'<right_joint>{w}_joint</right_joint>' for w in wheels if w.endswith('r'))
    return f"""
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      {left}{right}
      <wheel_separation>{separation:.3f}</wheel_separation>
      <wheel_radius>{radius:.3f}</wheel_radius>
      <max_linear_velocity>{max_v:.2f}</max_linear_velocity>
      <min_linear_velocity>-{max_v:.2f}</min_linear_velocity>
      <max_angular_velocity>{max_w:.2f}</max_angular_velocity>
      <min_angular_velocity>-{max_w:.2f}</min_angular_velocity>
      <topic>/model/{name}/cmd_vel</topic>
      <odom_topic>/model/{name}/odom</odom_topic>
      <tf_topic>/model/{name}/tf</tf_topic>
      <odom_publish_frequency>10</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_link_pose>false</publish_link_pose>
      <publish_nested_model_pose>false</publish_nested_model_pose>
      <publish_model_pose>true</publish_model_pose>
      <use_pose_vector_msg>false</use_pose_vector_msg>
      <update_frequency>20</update_frequency>
    </plugin>"""


def van_sdf(name: str, x: float, y: float, yaw: float = 0.0) -> str:
    """The intervention van: the pickup mesh of the Gazebo model database on four wheels.

    The mesh is 5.66 m long, 2.47 m wide and 1.86 m tall, it has its own wheels and it
    stands on the ground at its own origin, nose towards +y; the -pi/2 of the visual turns
    that nose towards +x, which is the direction the differential drive calls forward, and
    the 0.12 m shifts the body so that the model origin is in the middle of it. The wheel
    links keep the real axles (1.80 m apart, 0.38 m radius) so that the mesh stands at the
    right height and the vehicle cannot tip; they are collisions without a visual, because
    the wheels are drawn by the mesh."""
    r = 0.38                                   # tyre radius: the mesh rests on the ground with it
    wheels = ''.join(_wheel(f'{n}', px, py, r, 0.30, 'body', mass=25.0)
                     for n, px, py in (('fl', 1.80, 0.90), ('fr', 1.80, -0.90),
                                       ('rl', -1.80, 0.90), ('rr', -1.80, -0.90)))
    return f"""
  <model name="{name}">
    <pose>{x:.3f} {y:.3f} 0.0 0 0 {yaw:.4f}</pose>
    <link name="body">
      <!-- The centre of mass is kept low on purpose: this is a tall body and it must not tip. -->
      <inertial><pose>0 0 {r:.2f} 0 0 0</pose>{_box_inertia(900.0, 5.2, 1.95, 1.4)}</inertial>
      <collision name="body_c"><pose>0 0 1.05 0 0 0</pose>
        <geometry><box><size>5.2 1.95 1.4</size></box></geometry></collision>
      <visual name="shell"><pose>0.120 0 0 0 0 -1.5708</pose>
        <geometry><mesh><uri>{MESHES}/pickup.dae</uri></mesh></geometry></visual>
      <visual name="beacon"><pose>0.10 0 1.92 0 0 0</pose>
        <geometry><box><size>0.9 0.24 0.12</size></box></geometry>
        <material><ambient>0.7 0.05 0.05 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse>
          <emissive>0.6 0.03 0.03 1</emissive></material></visual>
    </link>{wheels}
    {_drive(name, ['fl', 'fr', 'rl', 'rr'], 1.80, r, 8.0, 1.6)}
  </model>"""


def scout_sdf(name: str, x: float, y: float, yaw: float = 0.0) -> str:
    """A scouting robot: the pioneer3at of the Gazebo model database with a sensor mast.

    Body, wheels, masses and inertias are the ones of that model (0.501 x 0.300 x 0.19 m
    body 0.06 m over the axles, four 0.110 m wheels 0.250 m apart along the vehicle and
    0.402 m across it), so the meshes fit the links at scale 1:1. The mast, the head and
    the lamp are the project's own: they mark the two vehicles as the scouts in the camera
    picture, and they are small enough not to change how the robot drives."""
    r = 0.110                                  # pioneer3at wheel radius
    deck = r + 0.06                            # the body sits 0.06 m over the axles
    mast = '0.15 0.16 0.18 1'
    wheels = ''.join(_wheel(f'{n}', px, py, r, 0.075, 'body', mass=1.5,
                            mesh=f'{MESHES}/pioneer_wheel.dae')
                     for n, px, py in (('fl', 0.125, 0.201), ('fr', 0.125, -0.201),
                                       ('rl', -0.125, 0.201), ('rr', -0.125, -0.201)))
    return f"""
  <model name="{name}">
    <pose>{x:.3f} {y:.3f} 0.0 0 0 {yaw:.4f}</pose>
    <link name="body">
      <inertial><pose>0 0 {deck:.3f} 0 0 0</pose>{_box_inertia(14.0, 0.501, 0.300, 0.19)}</inertial>
      <collision name="body_c"><pose>0 0 {deck:.3f} 0 0 0</pose>
        <geometry><box><size>0.501 0.300 0.19</size></box></geometry></collision>
      <visual name="shell"><pose>0 0 {deck:.3f} 0 0 0</pose>
        <geometry><mesh><uri>{MESHES}/pioneer_chassis.dae</uri></mesh></geometry></visual>
      <visual name="mast"><pose>-0.10 0 {deck + 0.245:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.030</radius><length>0.30</length></cylinder></geometry>
        <material><ambient>{mast}</ambient><diffuse>{mast}</diffuse></material></visual>
      <visual name="head"><pose>-0.10 0 {deck + 0.435:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.065</radius><length>0.08</length></cylinder></geometry>
        <material><ambient>{mast}</ambient><diffuse>{mast}</diffuse></material></visual>
      <visual name="light"><pose>0.24 0 {deck + 0.055:.3f} 0 0 0</pose>
        <geometry><box><size>0.05 0.20 0.06</size></box></geometry>
        <material><ambient>0.8 0.7 0.1 1</ambient><diffuse>1 0.85 0.2 1</diffuse>
          <emissive>0.5 0.42 0.05 1</emissive></material></visual>
    </link>{wheels}
    {_drive(name, ['fl', 'fr', 'rl', 'rr'], 0.402, r, 3.0, 2.5)}
  </model>"""


def vehicle_sdf(kind: str, name: str, x: float, y: float, yaw: float = 0.0) -> str:
    if kind == 'van':
        return van_sdf(name, x, y, yaw)
    if kind == 'scout':
        return scout_sdf(name, x, y, yaw)
    raise ValueError(f'unknown vehicle kind: {kind}')
