"""Run the upstream ROS graph only in the isolated local test0 simulation."""
from pathlib import Path
import xml.etree.ElementTree as ET
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import SetRemap
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    if os.getenv('JSND_TEST0_RUN') != 'true' or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise RuntimeError('Start with ./run_sim.sh')
    race = Path(get_package_share_directory('stack_master')) / 'launch/race.launch.xml'
    interactive = os.getenv('JSND_PITWALL', 'false')
    args = dict(map='test0', sim='true', virtual=interactive,
                gp_predictor=os.getenv('JSND_OPP_PREDICTION', 'false'), launch_joy='false')
    args.update(mpc_monitor=interactive, safety_mode='true', safety_engage_hold='true')
    # Add display-run settings last in a private launch copy, never in vehicle files.
    root = Path(__file__).resolve().parents[1]
    graph = ET.parse(race)
    controller = graph.find("./node[@pkg='controller']")
    ET.SubElement(controller, 'param', {'from': str(root/'simulation/gym_mpc.yaml')})
    race = root/'.local-sim/test0.race.launch.xml'
    graph.write(race, encoding='utf-8', xml_declaration=True)
    topics = {'/joy': 'joy', '/joy_keyboard': 'keyboard', '/vesc/high_level/ackermann_cmd': 'plan',
              '/vesc/ackermann_cmd': 'drive', '/simple_mux/reset_estop': 'reset',
              '/simple_mux/estop': 'estop'}
    return LaunchDescription([
        *[SetRemap(src=src, dst='/jsnd_test0/'+name) for src,name in topics.items()],
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(race)), launch_arguments=args.items())
    ])
