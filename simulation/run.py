"""Supervise one localhost-only Gym launch. All test controls use /jsnd_test0."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ackermann_msgs.msg import AckermannDriveStamped
from visualization_msgs.msg import Marker

ROOT = Path(__file__).resolve().parents[1]
DOMAIN = '84'
CLOCK = time.monotonic


def show_walls(node):
    """Render the occupied test0 cells without the indexed texture shader."""
    import numpy as np
    import yaml
    from PIL import Image
    from geometry_msgs.msg import Point
    from rclpy.qos import DurabilityPolicy, QoSProfile

    folder = ROOT / 'stack_master/maps/test0'
    config = yaml.safe_load((folder / 'test0.yaml').read_text())
    with Image.open(folder / config['image']) as image:
        grid = np.array(image.convert('L'))[::-1]
    y, x = np.nonzero(grid < 255 * (1 - config['occupied_thresh']))
    ox, oy, _ = config['origin']
    res = config['resolution']
    marker = Marker(type=Marker.CUBE_LIST)
    marker.header.frame_id = 'map'
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = res
    marker.scale.z = 0.015
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = .74, .83, .88, 1.
    marker.points = [Point(x=float(px), y=float(py), z=-.02)
                     for px, py in zip(ox+(x+.5)*res, oy+(y+.5)*res)]
    # A solid surface below the track lets RViz Publish Point pick free space.
    floor = Marker(type=Marker.CUBE, id=1)
    floor.header.frame_id = 'map'
    floor.pose.orientation.w = 1.
    floor.scale.x, floor.scale.y, floor.scale.z = grid.shape[1]*res, grid.shape[0]*res, .01
    floor.pose.position.x, floor.pose.position.y = ox+floor.scale.x/2, oy+floor.scale.y/2
    floor.pose.position.z = -.05
    floor.color.r, floor.color.g, floor.color.b, floor.color.a = .15, .18, .21, 1.
    qos = QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    surface = node.create_publisher(Marker, '/jsnd_test0/walls', qos)
    surface.publish(floor)
    surface.publish(marker)


def pitwall_config():
    # Reuse the team's panel, tools, display groups and saved views. Never rewrite
    # their vehicle config, or require the indexed Map shader on this GPU.
    import yaml
    config = yaml.safe_load((ROOT/'stack_master/config/pitwall.rviz').read_text())
    vm = config['Visualization Manager']
    vm['Global Options']['Frame Rate'] = 18
    overlay = yaml.safe_load((ROOT/'simulation/test0.rviz').read_text())['Visualization Manager']
    walls, *layers = overlay['Displays']
    walls['Topic']['Depth'] = 2
    vm['Displays'].insert(0, walls)
    for group in vm['Displays']:
        for layer in group.get('Displays', []):
            name = layer['Name']
            if name in ('Map', 'Map Carto', 'Lookahead point (L1)', 'Lookahead steering'):
                layer['Enabled'] = layer['Value'] = False
            if name == 'Global raceline':
                layer['Enabled'] = layer['Value'] = True
            for display in layer.get('Displays', []):
                if display['Class'].endswith('/RobotModel'):
                    topic = display['Description Topic']
                    topic['Durability Policy'] = 'Transient Local'
                    if topic['Value'] == '/robot_description':
                        topic['Value'] = '/ego_robot_description'
    for layer in layers:
        if layer['Name'] == 'MPC prediction':
            vm['Displays'].insert(1, layer)
    for tool in vm['Tools']:
        if tool['Class'].endswith('/SetInitialPose'):
            tool['Topic']['Value'] = '/sim/initialpose'
    vm['Views']['Current'].update(Angle=0., Scale=48., X=9.7, Y=3.6)
    config['Window Geometry'].update(Width=1650, Height=965, X=20, Y=20)
    target = ROOT/'.local-sim/test0-pitwall.rviz'
    target.write_text(yaml.safe_dump(config, sort_keys=False))
    return target


class Monitor:
    def __init__(self, node):
        self.ignore_until = self.neutral_until = 0.
        node.create_subscription(Bool, '/ego/use_keyboard', self.switch, 5)
        node.create_subscription(PoseWithCovarianceStamped, '/sim/initialpose', self.relocate, 5)
        self.last_s = None
        self.distance = self.max_v = self.v = self.d = self.command = 0.
        self.last_odom = self.last_plan = 0.
        self.diag = {}
        self.predictions = 0
        self.host = '-'
        self.track = json.loads((ROOT/'stack_master/maps/test0/global_waypoints.json').read_text())['global_traj_wpnts_iqp']['wpnts'][-1]['s_m']
        node.create_subscription(Odometry, '/car_state/odom_frenet', self.odom, 5)
        node.create_subscription(AckermannDriveStamped, '/jsnd_test0/plan', self.plan, 5)
        node.create_subscription(AckermannDriveStamped, '/jsnd_test0/drive',
                                 lambda msg: setattr(self,'command',msg.drive.speed), 5)
        self.joy = node.create_publisher(Joy, '/jsnd_test0/joy', 5)
        node.create_subscription(String, '/controller/mpc_diagnostics',
                                 lambda msg: setattr(self,'diag',json.loads(msg.data)), 5)
        node.create_subscription(String, '/simple_mux/active_host',
                                 lambda msg: setattr(self,'host',msg.data), 5)
        node.create_subscription(Marker, '/controller/mpc_predicted_path', self.prediction, 5)
        self.reset = node.create_client(Trigger, '/jsnd_test0/reset')

    def prediction(self, msg):
        if msg.points and msg.action == Marker.ADD:
            self.predictions += 1

    def switch(self, msg):
        # Release manual before asking the safety gate for a new auto edge.
        if not msg.data:
            self.neutral_until = CLOCK() + .25

    def relocate(self, msg):
        self.distance = 0.
        self.last_s = None
        self.ignore_until = CLOCK() + .25

    def odom(self, msg):
        p = msg.pose.pose.position
        self.last_odom = CLOCK()
        self.v, self.d = msg.twist.twist.linear.x, p.y
        self.max_v = max(self.max_v, self.v)
        if self.last_s is not None and CLOCK() >= self.ignore_until:
            self.distance += (p.x-self.last_s+self.track/2) % self.track - self.track/2
        self.last_s = p.x

    def plan(self, msg):
        self.last_plan = CLOCK()

    def button(self, active):
        self.joy.publish(Joy(axes=[0.]*6, buttons=[0,0,0,0,0,int(active),0,0]))


def stop(proc):
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def run(args):
    if (os.getenv('ROS_DOMAIN_ID') != DOMAIN or os.getenv('JSND_TEST0_RUN') != 'true'
            or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise SystemExit('Use ./run_sim.sh in the target workspace')
    if not args.headless and not os.getenv('DISPLAY'):
        raise SystemExit('No display. Run ./run_sim.sh --headless')
    os.environ['JSND_OPP_PREDICTION'] = 'false' if args.headless or args.light else 'true'
    os.environ['JSND_PITWALL'] = 'false' if args.headless else 'true'
    config = None if args.headless else (args.rviz_config or pitwall_config())
    rclpy.init(args=[])
    node = rclpy.create_node('test0_monitor')
    monitor = Monitor(node)
    if not args.headless:
        show_walls(node)
    path = ROOT/'.local-sim'
    graph = rviz = None
    (path/'last_run.json').unlink(missing_ok=True)
    start = CLOCK()
    last_print = last_joy = 0.
    approval = request = None
    next_request = 0.
    active = False
    try:
        # Refuse an already populated domain. Never operate a physical joystick or VESC.
        time.sleep(.65)
        if node.count_publishers('/vesc/odom') or node.count_publishers('/car_state/odom'):
            raise RuntimeError('ROS domain already in use')
        print('Starting local Gym, test0. Ctrl+C to stop. Log:', path/'launch.log', flush=True)
        with (path/'launch.log').open('w') as log:
            graph = subprocess.Popen(['ros2','launch',str(ROOT/'simulation/test0.launch.py')],
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.015)
            now = CLOCK()
            if graph.poll() is not None:
                raise RuntimeError('ROS launch exited. See .local-sim/launch.log')
            if rviz is not None and rviz.poll() is not None:
                return 2 if args.laps else int(rviz.returncode != 0)
            if not args.headless and rviz is None and now-start > 3:
                with (path/'rviz.log').open('w') as out:
                    rviz = subprocess.Popen(['rviz2','-d',str(config)],
                                            stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
            if now-start > args.timeout:
                print('Simulation timed out before completing the requested laps.')
                return 2
            if now-last_print > 2:
                print(f't={now-start:5.1f}s  lap={monitor.distance/monitor.track:.2f}  '
                      f'v={monitor.v:.2f} m/s  d={monitor.d:+.3f} m  cmd={monitor.command:.2f}  '
                      f'host={monitor.host}  {monitor.diag.get("status","")}', flush=True)
                last_print=now
            if now-last_joy < .04:
                continue
            last_joy = now
            if active and now-monitor.last_odom > 1:
                raise RuntimeError('Simulator stopped publishing odometry')
            if not active and now-start > 100:
                raise RuntimeError('Gym not ready. Check .local-sim/launch.log')
            if not active and now-monitor.last_odom < .5 and now-monitor.last_plan < .5:
                subscribers = node.get_subscriptions_info_by_topic('/jsnd_test0/drive')
                if {s.node_name for s in subscribers} != {'bridge','test0_monitor'}:
                    continue
                if node.count_subscribers('/vesc/ackermann_cmd') or node.count_publishers('/vesc/ackermann_cmd'):
                    raise RuntimeError('Unexpected hardware topic')
                if monitor.diag and monitor.reset.service_is_ready():
                    if request is None and approval is None and monitor.host == 'estop' and now >= next_request:
                        next_request = now + .5
                        request = monitor.reset.call_async(Trigger.Request())
                    elif request is not None and request.done():
                        reply = request.result()
                        request = None
                        if reply.success:
                            approval = now
                    if approval and now-approval > .35 and monitor.host == 'none':
                        active = True
            monitor.button(active and now >= monitor.neutral_until)
            if args.laps and monitor.distance >= args.laps*monitor.track:
                result = dict(controller='MPC', track_m=monitor.track,
                              distance_m=monitor.distance, max_vs_mps=monitor.max_v,
                              predicted_paths=monitor.predictions)
                print(json.dumps(result),flush=True)
                (path/'last_run.json').write_text(json.dumps(result,indent=2)+'\n')
                return 0
        return 0
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 0
    finally:
        if rclpy.ok():
            monitor.button(False)
        try:
            stop(graph)
        finally:
            stop(rviz)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--light', action='store_true',
                        help='keep Pitwall and virtual objects, skip GP opponent prediction')
    parser.add_argument('--rviz-config', type=Path, help='RViz layout saved with Save Config As')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--laps',type=int,default=0,help='number of full track lengths, 0 runs until stopped')
    parser.add_argument('--timeout',type=float,default=float('inf'),help='wall-clock timeout in seconds')
    parser.add_argument('--no-pp',action='store_true',help='legacy flag, PP recovery has been removed')
    opts=parser.parse_args()
    if opts.laps < 0 or opts.timeout <= 0:
        parser.error('Invalid lap count or timeout')
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    sys.exit(run(opts))
