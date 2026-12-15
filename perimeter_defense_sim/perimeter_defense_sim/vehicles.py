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


def _wheel(name: str, x: float, y: float, r: float, w: float, body: str) -> str:
    """One wheel, as its own link and a continuous joint on the body."""
    return f"""
    <link name="{name}">
      <pose>{x:.3f} {y:.3f} {r:.3f} 1.5708 0 0</pose>
      <inertial>{_cyl_inertia(2.0, r, w)}</inertial>
      <collision name="{name}_c"><geometry><cylinder><radius>{r:.3f}</radius>
        <length>{w:.3f}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      <visual name="{name}_v"><geometry><cylinder><radius>{r:.3f}</radius>
        <length>{w:.3f}</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.06 1</ambient><diffuse>0.08 0.08 0.09 1</diffuse></material></visual>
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
    """The intervention van: a box body on four wheels, in the colours of the base."""
    r, body_h = 0.34, 0.95                     # wheel radius, height of the floor over the ground
    green, dark = '0.24 0.30 0.22 1', '0.12 0.14 0.12 1'
    glass = '0.35 0.45 0.52 1'
    wheels = ''.join(_wheel(f'{n}', px, py, r, 0.22, 'body')
                     for n, px, py in (('fl', 1.30, 0.78), ('fr', 1.30, -0.78),
                                       ('rl', -1.30, 0.78), ('rr', -1.30, -0.78)))
    return f"""
  <model name="{name}">
    <pose>{x:.3f} {y:.3f} 0.0 0 0 {yaw:.4f}</pose>
    <link name="body">
      <!-- The centre of mass is kept low on purpose: this is a tall box and it must not tip. -->
      <inertial><pose>0 0 {r:.2f} 0 0 0</pose>{_box_inertia(900.0, 4.9, 1.95, 1.0)}</inertial>
      <collision name="body_c"><pose>0 0 {body_h:.2f} 0 0 0</pose>
        <geometry><box><size>4.9 1.95 1.5</size></box></geometry></collision>
      <visual name="cargo"><pose>-0.75 0 {body_h + 0.25:.2f} 0 0 0</pose>
        <geometry><box><size>3.4 1.95 1.9</size></box></geometry>
        <material><ambient>{green}</ambient><diffuse>{green}</diffuse></material></visual>
      <visual name="cab"><pose>1.55 0 {body_h - 0.05:.2f} 0 0 0</pose>
        <geometry><box><size>1.5 1.9 1.25</size></box></geometry>
        <material><ambient>{green}</ambient><diffuse>{green}</diffuse></material></visual>
      <visual name="windscreen"><pose>2.22 0 {body_h + 0.22:.2f} 0 0 0</pose>
        <geometry><box><size>0.12 1.72 0.7</size></box></geometry>
        <material><ambient>{glass}</ambient><diffuse>{glass}</diffuse></material></visual>
      <visual name="bumper"><pose>2.35 0 {r + 0.12:.2f} 0 0 0</pose>
        <geometry><box><size>0.3 1.95 0.3</size></box></geometry>
        <material><ambient>{dark}</ambient><diffuse>{dark}</diffuse></material></visual>
      <visual name="beacon"><pose>1.3 0 {body_h + 0.62:.2f} 0 0 0</pose>
        <geometry><box><size>0.5 0.22 0.16</size></box></geometry>
        <material><ambient>0.7 0.05 0.05 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse>
          <emissive>0.6 0.03 0.03 1</emissive></material></visual>
    </link>{wheels}
    {_drive(name, ['fl', 'fr', 'rl', 'rr'], 1.56, r, 8.0, 1.6)}
  </model>"""


def scout_sdf(name: str, x: float, y: float, yaw: float = 0.0) -> str:
    """A scouting robot: a small four-wheeled rover with a sensor mast."""
    r = 0.14
    shell, mast = '0.78 0.66 0.16 1', '0.15 0.16 0.18 1'
    wheels = ''.join(_wheel(f'{n}', px, py, r, 0.09, 'body')
                     for n, px, py in (('fl', 0.22, 0.26), ('fr', 0.22, -0.26),
                                       ('rl', -0.22, 0.26), ('rr', -0.22, -0.26)))
    return f"""
  <model name="{name}">
    <pose>{x:.3f} {y:.3f} 0.0 0 0 {yaw:.4f}</pose>
    <link name="body">
      <inertial><pose>0 0 {r:.2f} 0 0 0</pose>{_box_inertia(28.0, 0.7, 0.5, 0.26)}</inertial>
      <collision name="body_c"><pose>0 0 {r + 0.13:.2f} 0 0 0</pose>
        <geometry><box><size>0.7 0.5 0.26</size></box></geometry></collision>
      <visual name="shell"><pose>0 0 {r + 0.13:.2f} 0 0 0</pose>
        <geometry><box><size>0.7 0.5 0.26</size></box></geometry>
        <material><ambient>{shell}</ambient><diffuse>{shell}</diffuse></material></visual>
      <visual name="mast"><pose>-0.1 0 {r + 0.42:.2f} 0 0 0</pose>
        <geometry><cylinder><radius>0.035</radius><length>0.32</length></cylinder></geometry>
        <material><ambient>{mast}</ambient><diffuse>{mast}</diffuse></material></visual>
      <visual name="head"><pose>-0.1 0 {r + 0.62:.2f} 0 0 0</pose>
        <geometry><cylinder><radius>0.075</radius><length>0.1</length></cylinder></geometry>
        <material><ambient>{mast}</ambient><diffuse>{mast}</diffuse></material></visual>
      <visual name="light"><pose>0.33 0 {r + 0.17:.2f} 0 0 0</pose>
        <geometry><box><size>0.06 0.3 0.08</size></box></geometry>
        <material><ambient>0.8 0.7 0.1 1</ambient><diffuse>1 0.85 0.2 1</diffuse>
          <emissive>0.5 0.42 0.05 1</emissive></material></visual>
    </link>{wheels}
    {_drive(name, ['fl', 'fr', 'rl', 'rr'], 0.52, r, 3.0, 2.5)}
  </model>"""


def vehicle_sdf(kind: str, name: str, x: float, y: float, yaw: float = 0.0) -> str:
    if kind == 'van':
        return van_sdf(name, x, y, yaw)
    if kind == 'scout':
        return scout_sdf(name, x, y, yaw)
    raise ValueError(f'unknown vehicle kind: {kind}')
