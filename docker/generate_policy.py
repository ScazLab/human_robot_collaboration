#!/usr/bin/env python
"""Replication helper: same as human_robot_collaboration/scripts/generate_pomdp, but without the
`no_answer=True` keyword, which HTMToPOMDP in ScazLab/task-models never accepted (TypeError).

Builds the stool HTM of [Roncone2017] (9 subtasks), converts it into a POMDP, solves it with
pomdp-solve (finite grid, 500 iterations) and stores pomdp.json and policy.json in <path>.
Prints the POMDP size (paper: 28 states, 37 actions) and the solve time (paper: < 10 s).
"""
from __future__ import print_function

import os
import sys
import time
import argparse

from task_models.task_to_pomdp import HTMToPOMDP
from task_models.stool_scenarios import (stool_task_sequential, T_WAIT, T_ASK,
                                         T_TELL, C_INTR)

parser = argparse.ArgumentParser()
parser.add_argument('path')
parser.add_argument('--end-reward', type=float, default=0.3)  # as in scripts/generate_pomdp
parser.add_argument('--seed', type=int, default=1)
args = parser.parse_args(sys.argv[1:])

h2p = HTMToPOMDP(T_WAIT, T_ASK, T_TELL, C_INTR, end_reward=args.end_reward, loop=False)
p = h2p.task_to_pomdp(stool_task_sequential)
print('[policy] POMDP: {} states, {} actions, {} observations'.format(
    len(p.states), len(p.actions), len(p.observations)))
print('[policy] observations: {}'.format(p.observations))
t0 = time.time()
gp = p.solve(method='grid', n_iterations=500, seed=args.seed)
dt = time.time() - t0
print('[policy] solved in {:.2f} s: policy graph with {} nodes'.format(dt, gp.n_nodes))
p.save_as_json(os.path.join(args.path, 'pomdp.json'))
gp.save_as_json(os.path.join(args.path, 'policy.json'))
with open(os.path.join(args.path, 'solve_time.txt'), 'w') as f:
    f.write('{:.3f}\n'.format(dt))
