"""시연장과 터틀봇4 두 대를 SDF 로 만든다. 벽 자리는 도면(swat_sim/demo_site.py), 로봇 수치는 spec.py.

  ros2 run swat_gazebo make_world 나갈파일.sdf
"""
import math
import sys

from swat_sim import demo_site as D
from swat_sim.worlds import WORLDS

from . import spec as S

WALL_H = .40
HIDE_Z = -3.                # 사건 전에는 물건을 바닥 아래에 둔다
COLOR = dict(box='.55 .38 .2', bag='.15 .35 .75', bomb='.8 .1 .1', terrorist='.1 .1 .1', hostage='.95 .75 .2')
HIGH = dict(box=.25, bag=.24, bomb=.24, terrorist=.40, hostage=.40)


def _shape(kind, name, pose, geometry, color='.6 .6 .6', extra=''):
    look = f'<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>' if kind == 'visual' else ''
    return f'<{kind} name="{name}"><pose>{pose}</pose><geometry>{geometry}</geometry>{look}{extra}</{kind}>'


def box(x, y, z):
    return f'<box><size>{x:.4f} {y:.4f} {z:.4f}</size></box>'


def tube(r, h):
    return f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>'


def both(name, pose, geometry, color='.6 .6 .6', extra=''):
    return _shape('collision', name, pose, geometry, extra=extra) + _shape('visual', name, pose, geometry, color)


def walls():
    w, h = D.SIZE
    t = .012
    panels = list(D.PANELS.values()) + [(0., 0., w, 0.), (0., h, w, h), (0., 0., 0., h), (w, 0., w, h)]
    out = []
    for i, (a, b, c, d) in enumerate(panels):
        out.append(both(f'panel{i}', f'{(a + c) / 2} {(b + d) / 2} {WALL_H / 2} 0 0 0', box(abs(c - a) + t, abs(d - b) + t, WALL_H), '.85 .85 .82'))
    for n, (a, b, c, d) in D.BLOCKS.items():
        out.append(both(n, f'{(a + c) / 2} {(b + d) / 2} {WALL_H / 2} 0 0 0', box(c - a, d - b, WALL_H), '.7 .72 .75'))
    return f'<model name="walls"><static>true</static><link name="link">{"".join(out)}</link></model>'


def cylinder_inertia(m, r, h):
    a = m * (3 * r * r + h * h) / 12
    return f'<inertia><ixx>{a:.6f}</ixx><iyy>{a:.6f}</iyy><izz>{m * r * r / 2:.6f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>'


def robot(name, x, y, yaw, color):
    """TurtleBot 4. 앞바퀴(보조) 하나와 구동 바퀴 둘. 상판 기둥 네 개는 라이다에 그대로 보인다."""
    body = S.MASS - 2 * S.WHEEL_MASS
    friction = lambda mu: f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>'
    parts = both('body', '0 0 0.062 0 0 0', tube(S.RADIUS, .08), color)
    parts += both('shell', '0 0 0.115 0 0 0', tube(.12, .03), '.12 .12 .12')
    for i, (px, py) in enumerate(S.POSTS):
        parts += both(f'post{i}', f'{px} {py} 0.2325 0 0 0', tube(.006, .205), '.2 .2 .2')
    parts += both('plate', '-.02 0 0.34 0 0 0', tube(.13, .01), '.2 .2 .2')
    parts += both('camera', '-.06 0 0.245 0 0 0', box(.03, .10, .03), '.1 .1 .1')
    parts += _shape('visual', 'lidar_box', f'{S.LIDAR[0]} 0 0.155 0 0 0', tube(.045, .04), '.05 .05 .05')
    parts += both('caster', f'{S.CASTER_X} 0 0.01 0 0 0', '<sphere><radius>0.01</radius></sphere>', extra=friction(S.CASTER_MU))
    parts += both('rear_skid', '-.14 0 0.013 0 0 0', '<sphere><radius>0.01</radius></sphere>', extra=friction(S.CASTER_MU))      # 바닥에서 3 mm 떠 있다. 뒤로 기울 때만 닿는다
    lidar = f'''<sensor name="lidar" type="gpu_lidar"><pose>{S.LIDAR[0]} {S.LIDAR[1]} {S.LIDAR[2]} 0 0 {math.pi / 2}</pose>
      <topic>/gz/{name}/scan</topic><gz_frame_id>rplidar_link</gz_frame_id><update_rate>{S.LIDAR_HZ}</update_rate><always_on>true</always_on>
      <lidar><scan><horizontal><samples>{S.LIDAR_RAYS}</samples><resolution>1</resolution><min_angle>{-math.pi}</min_angle><max_angle>{math.pi - 2 * math.pi / S.LIDAR_RAYS}</max_angle></horizontal></scan>
      <range><min>{S.LIDAR_RANGE[0]}</min><max>{S.LIDAR_RANGE[1]}</max><resolution>0.01</resolution></range>
      <noise><type>gaussian</type><mean>0</mean><stddev>{S.LIDAR_NOISE}</stddev></noise></lidar></sensor>'''
    wheels = ''
    for side, s in (('left', 1), ('right', -1)):
        wheels += f'''<link name="{side}_wheel"><pose>0 {s * S.WHEEL_GAP / 2} {S.WHEEL_RADIUS} {-math.pi / 2} 0 0</pose>
          <inertial><mass>{S.WHEEL_MASS}</mass>{cylinder_inertia(S.WHEEL_MASS, S.WHEEL_RADIUS, S.WHEEL_WIDTH)}</inertial>
          {both('wheel', '0 0 0 0 0 0', tube(S.WHEEL_RADIUS, S.WHEEL_WIDTH), '.05 .05 .05', friction(S.WHEEL_MU))}</link>
          <joint name="{side}_joint" type="revolute"><parent>base_link</parent><child>{side}_wheel</child><axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>'''
    return f'''<model name="{name}"><pose>{x} {y} 0.001 0 0 {yaw}</pose>
      <link name="base_link"><inertial><pose>{S.COM[0]} {S.COM[1]} {S.COM[2]} 0 0 0</pose><mass>{body:.3f}</mass>{cylinder_inertia(body, .15, .14)}</inertial>{parts}{lidar}</link>{wheels}
      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_joint</left_joint><right_joint>right_joint</right_joint><wheel_separation>{S.WHEEL_GAP}</wheel_separation><wheel_radius>{S.WHEEL_RADIUS}</wheel_radius>
        <topic>/gz/{name}/cmd_vel</topic><odom_topic>/gz/{name}/odom</odom_topic><tf_topic>/gz/{name}/unused_tf</tf_topic><odom_publish_frequency>50</odom_publish_frequency></plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_topic>/gz/{name}/truth</odom_topic><tf_topic>/gz/{name}/unused_truth_tf</tf_topic><odom_publish_frequency>20</odom_publish_frequency><odom_frame>world</odom_frame><robot_base_frame>base_link</robot_base_frame></plugin></model>'''


def things():
    out = ''
    for label, x, y, s in D.TARGETS:
        h = HIGH[label]
        shape = tube(s / 2, h) if label in ('terrorist', 'hostage') else box(s, s, h)
        out += f'<model name="{label}"><static>true</static><pose>{x} {y} {HIDE_Z} 0 0 0</pose><link name="link">{both("shape", f"0 0 {h / 2} 0 0 0", shape, COLOR[label])}</link></model>'
    return out


def camera(size=(960, 660), hz=5.):
    """위에서 내려다보는 녹화용 카메라."""
    w, h = D.SIZE
    return f'''<model name="top_camera"><static>true</static><pose>{w / 2} {h / 2} 5.6 0 {math.pi / 2} {math.pi / 2}</pose><link name="link">
      <sensor name="top" type="camera"><topic>/gz/top</topic><update_rate>{hz}</update_rate><always_on>true</always_on>
      <camera><horizontal_fov>1.0</horizontal_fov><image><width>{size[0]}</width><height>{size[1]}</height></image><clip><near>.1</near><far>20</far></clip></camera></sensor></link></model>'''


def world(record=False, open_floor=False):
    """open_floor: 벽 없이 로봇만 넓은 바닥에 둔다(실측과 비교할 때)."""
    placed = ((0., 0., 0.), (0., 6., 0.)) if open_floor else WORLDS['demo'].placed
    robots = ''.join(robot(f'robot{i + 1}', *p, c) for i, (p, c) in enumerate(zip(placed, ('.12 .47 .71', '.88 .48 0'))))
    ground = f'<model name="ground"><static>true</static><link name="link">{both("floor", "0 0 0 0 0 0", "<plane><normal>0 0 1</normal><size>40 40</size></plane>", ".93 .92 .88", "<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>")}</link></model>'
    plugins = ''.join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}">{x}</plugin>' for f, n, x in (
        ('physics', 'Physics', ''), ('user-commands', 'UserCommands', ''), ('scene-broadcaster', 'SceneBroadcaster', ''),
        ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')))
    return f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="swat">
<physics name="step" type="dart"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
{plugins}
<gravity>0 0 -9.81</gravity>
<scene><ambient>.7 .7 .7 1</ambient><background>.95 .95 .95 1</background><shadows>false</shadows><grid>false</grid></scene>
<light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><diffuse>.7 .7 .7 1</diffuse><specular>.05 .05 .05 1</specular><direction>-.3 .2 -1</direction><cast_shadows>false</cast_shadows></light>
{ground}{'' if open_floor else walls() + things()}{robots}{camera() if record else ''}
</world></sdf>
'''


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'swat_demo.sdf'
    with open(out, 'w', encoding='utf-8') as f:
        f.write(world('--record' in sys.argv, '--open' in sys.argv))
    print(out)


if __name__ == '__main__':
    main()
