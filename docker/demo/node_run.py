"""Run the authors' launch file without its RViz node and, if asked, call the README service example."""
import argparse
import json
import os
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

PKG = '/ws/src/heuristic_planners'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='mbzirc_challenge3')
    ap.add_argument('--algorithms', nargs='*', default=[])
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    tree = ET.parse(PKG + '/launch/planner.launch')
    root = tree.getroot()
    for node in list(root.findall('node')):
        if node.get('pkg') == 'rviz':
            root.remove(node)
    work = tempfile.mkdtemp()
    launch = os.path.join(work, 'planner_headless.launch')
    tree.write(launch)
    env = dict(os.environ, ROS_LOG_DIR=work, HOME=work)
    t0 = time.time()
    with open(os.path.join(args.out, 'node_%s.log' % args.map), 'w') as log:
        proc = subprocess.Popen(['roslaunch', launch, 'map_name:=' + args.map, 'save_data:=true', 'data_folder:=' + work],
                                env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            query(args, t0)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=60)


def query(args, t0):
    import rospy
    from geometry_msgs.msg import Point
    from heuristic_planners.srv import GetPath, GetPathRequest
    from visualization_msgs.msg import Marker
    rospy.init_node('demo_client', disable_signals=True)
    got = []
    rospy.Subscriber('/planner_ros_node/path_line_markers', Marker,
                     lambda m: got.append([[p.x, p.y, p.z] for p in m.points]) if m.points else None, queue_size=50)
    rospy.wait_for_service('/planner_ros_node/request_path', timeout=600)
    print('node ready after %.0f s (grid computed and saved)' % (time.time() - t0), flush=True)
    call = rospy.ServiceProxy('/planner_ros_node/request_path', GetPath)
    # The map arrives by topic after the service is up.
    rospy.sleep(5)
    res = []
    for name in args.algorithms:
        got.clear()
        req = GetPathRequest(start=Point(20, 20, 1), goal=Point(40, 40, 4))
        req.algorithm.data = name
        ans = call(req)
        rospy.sleep(1.0)
        res.append({'algorithm': name, 'path': got[-1] if got else [], 'length': ans.path_length.data,
                    'explored': ans.explored_nodes.data, 'ms': ans.time_spent.data,
                    'mean_dist': ans.mean_distance_to_obstacle.data})
        print('node %s: length %.2f m, explored %d, %.1f ms' % (name, ans.path_length.data, ans.explored_nodes.data,
                                                               ans.time_spent.data), flush=True)
    with open(os.path.join(args.out, 'node_%s.json' % args.map), 'w') as f:
        json.dump(res, f)


if __name__ == '__main__':
    main()
