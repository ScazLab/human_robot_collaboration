#!/usr/bin/env python
"""Drive the robot-less flatpack_furniture action provider through its ROS services.

Calls /action_provider/service_{left,right} (human_robot_collaboration_msgs/DoAction) the way an
external planner does: list the actions and objects of each arm, run the high-level actions of
the stool assembly (left: get/pass parts, hand_over; right: hold the central frame), and check
that an unknown action is rejected. Exit code 0 when every expectation holds.

Usage: call_actions.py <output json>
"""
import json
import sys
import time

import rospy
from human_robot_collaboration_msgs.srv import DoAction

# arm, action, objects, expected success (None = only report).
# flatpack_furniture.launch defines objects only for the left arm (the right arm only holds).
SEQUENCE = [
    ('left', 'list_actions', [], True),
    ('right', 'list_actions', [], True),
    ('left', 'list_objects', [], True),
    ('right', 'list_objects', [], True),
    ('left', 'get', [24], True),
    ('left', 'pass', [24], True),
    ('right', 'start_hold', [24], True),
    ('left', 'get', [17], True),
    ('left', 'pass', [17], True),
    ('right', 'end_hold', [24], True),
    ('left', 'release', [], True),
    ('left', 'home', [], True),
    ('right', 'home', [], True),
    ('left', 'fly_away', [], False),
    ('left', 'get', [99], None),
]


def main():
    rospy.init_node('call_actions')
    srv = {}
    for arm in ('left', 'right'):
        name = '/action_provider/service_' + arm
        rospy.wait_for_service(name, timeout=60)
        srv[arm] = rospy.ServiceProxy(name, DoAction)
    rows, ok = [], True
    for arm, action, objects, expected in SEQUENCE:
        t0 = time.time()
        res = srv[arm](action=action, objects=objects)
        dt = time.time() - t0
        good = expected is None or res.success == expected
        if action == 'list_actions' or (action == 'list_objects' and arm == 'left'):
            good = good and bool(res.response.strip())
        ok = ok and good
        rows.append({'arm': arm, 'action': action, 'objects': objects, 'success': res.success,
                     'response': res.response, 'seconds': round(dt, 2), 'as_expected': good})
        print('[actions] %-5s %-12s %-6s -> success=%-5s %5.2f s  %-40s %s'
              % (arm, action, objects, res.success, dt, res.response.strip()[:40],
                 '' if good else '<-- UNEXPECTED'))
    with open(sys.argv[1], 'w') as f:
        json.dump(rows, f, indent=1)
    print('[actions] %d calls, %s' % (len(rows), 'all as expected' if ok else 'UNEXPECTED results'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
