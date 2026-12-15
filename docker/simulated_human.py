#!/usr/bin/env python
"""Replication helper: a simulated human partner for scripts/icra_experiment (robot-less).

The real experiment used speech (ros_speech2text) or yes/no buttons for the human's answers.
This node reads the controller's log lines on /rosout_agg:
  - 'Asking: "<question>"'  -> the first time a question is asked, publishes a 'yes'
                               transcript on /speech_to_text/transcript after a short delay
                               (the human agrees / has finished); a question that was already
                               answered is not answered again (the controller observes 'none',
                               i.e. "question at wrong time", which the POMDP models);
  - 'Taking action: ...', 'Telling: ...', 'Waiting' -> recorded in the trace.
When the last subtask of the stool task ('snap' on 'top', or the robot asking whether the top
was snapped, or the human agreeing to snap the top) has been executed and the policy then only waits,
the task is complete: the trace and the completion time are written to <out>.json and the
node exits.
"""
from __future__ import print_function

import sys
import os
import tempfile
import json
import threading

import rospy
from rosgraph_msgs.msg import Log
from ros_speech2text.msg import transcript

CTRL = 'graph_policy_controller'
ANSWER_DELAY = 1.0   # [s] simulated human reaction time
N_WAIT_END = 3       # consecutive waits after the last subtask => task finished


class SimulatedHuman(object):

    def __init__(self, out):
        self.out = out
        self.trace = []
        self.t0 = None
        self.last_subtask_done = None
        self.waits_after_end = 0
        self.answered = set()
        self.done = threading.Event()
        self.pub = rospy.Publisher('/speech_to_text/transcript', transcript, queue_size=10)
        self.sub = rospy.Subscriber('/rosout_agg', Log, self.cb, queue_size=100)

    def answer(self, text):
        rospy.sleep(ANSWER_DELAY)
        m = transcript()
        m.transcript = text
        m.confidence = 1.0
        m.received_time = rospy.Time.now()
        self.pub.publish(m)
        print('[human] answered: {}'.format(text))
        sys.stdout.flush()

    def record(self, kind, text):
        t = rospy.Time.now().to_sec()
        if self.t0 is None:
            self.t0 = t
        self.trace.append({'t': round(t - self.t0, 2), 'kind': kind, 'text': text})
        print('[human] t={:7.2f}s {:8s} {}'.format(t - self.t0, kind, text))
        sys.stdout.flush()

    def cb(self, msg):
        if self.done.is_set() or not msg.name.endswith(CTRL):
            return
        text = msg.msg
        if text.startswith('Asking: '):
            q = text[8:]
            self.record('ask', q)
            if q in self.answered:
                print('[human] (already answered, staying silent)')
                return
            self.answered.add(q)
            if 'snapped the top' in q or 'snap the top' in q:
                self.last_subtask_done = True
            threading.Thread(target=self.answer, args=('yes',)).start()
        elif text.startswith('Telling: '):
            self.record('tell', text[9:])
        elif text.startswith('Taking action: '):
            self.record('physical', text[15:])
            if text.endswith('snap on top'):
                self.last_subtask_done = True
        elif text == 'Waiting':
            self.record('wait', '')
            if self.last_subtask_done:
                self.waits_after_end += 1
                if self.waits_after_end >= N_WAIT_END:
                    self.finish()
        elif text.startswith('Observed: '):
            self.trace.append({'t': self.trace[-1]['t'] if self.trace else 0.,
                               'kind': 'obs', 'text': text[10:]})

    def finish(self):
        # completion time = time of the first 'wait' after the last subtask
        waits = [e for e in self.trace if e['kind'] == 'wait']
        t_end = waits[-N_WAIT_END]['t'] if len(waits) >= N_WAIT_END else self.trace[-1]['t']
        res = {'completion_time_s': t_end,
               'n_physical': sum(e['kind'] == 'physical' for e in self.trace),
               'n_ask': sum(e['kind'] == 'ask' for e in self.trace),
               'n_tell': sum(e['kind'] == 'tell' for e in self.trace),
               'trace': self.trace}
        with open(self.out, 'w') as f:
            json.dump(res, f, indent=1)
        print('[human] task completed in {:.1f} s ({} physical actions, {} questions, {} '
              'announcements)'.format(t_end, res['n_physical'], res['n_ask'], res['n_tell']))
        sys.stdout.flush()
        self.done.set()


if __name__ == '__main__':
    rospy.init_node('simulated_human')
    h = SimulatedHuman(sys.argv[1] if len(sys.argv) > 1 else os.path.join(tempfile.gettempdir(), 'experiment.json'))
    while not rospy.is_shutdown() and not h.done.is_set():
        rospy.sleep(0.1)
