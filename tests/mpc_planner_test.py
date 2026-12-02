import os
import numpy as np
import matplotlib.pyplot as plt

from path_planning.planner_node import GridMap, AStarPlanner, WaypointPruner
from path_planning.smoother_node import BSplineTrajectoryGenerator
from path_planning.plot_path import load_yaml_map
from control.mpc_controller import MPC, wrap
from mpc_map_test import RealisticRobot

HERE = os.path.dirname(os.path.abspath(__file__))
MAP = os.path.join(HERE, '..', 'src', 'robot_nav', 'maps', 'ongoing_arena_map.yaml')
START, GOAL = (0.0, 0.0), (2.71, -5.21)
START_HEADING_OFFSET = 0.0      # try np.pi*0.9 to test a start facing away
dt, N, v_ref = 0.1, 12, 0.5     # use the robot's real limits here
v_max, w_max = 0.6, 1.5

# --- planner pipeline (same as plot_path.py) ---
occ, meta = load_yaml_map(MAP)
gm = GridMap(occ, min_clearance=0.25, safety_dist=0.85)
sc, gc = gm.world_to_cell(*START), gm.world_to_cell(*GOAL)
if not gm.is_free(*sc): sc = gm.find_nearest_free(*sc, max_radius=120)
if not gm.is_free(*gc): gc = gm.find_nearest_free(*gc, max_radius=120)
raw = AStarPlanner(gm).plan(sc, gc)
pruned = WaypointPruner(gm).prune(raw)
pw = np.array([gm.cell_to_world(i, j) for i, j in pruned])
path = BSplineTrajectoryGenerator(degree=3, num_samples=200).generate(pw)

s = np.insert(np.cumsum(np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1]))), 0, 0.0)
th = np.unwrap(path[:, 2])

# --- controller and plant ---
Q, P, R = np.diag([1.0, 1.0, 0.2]), np.diag([5.0, 5.0, 1.0]), np.diag([2.0, 1.5])
mpc = MPC(N, dt, Q, R, P, v_max, w_max, W_c=2.0)
start = path[0].copy(); start[2] = wrap(start[2] + START_HEADING_OFFSET)
robot = RealisticRobot(start, dt)

true_hist, solve_times, fails, idx = [], [], 0, 0
for step in range(1500):
    x = robot.get_noisy_measurement()
    hi = min(len(path), idx + 60)
    idx += int(np.argmin(np.hypot(path[idx:hi, 0] - x[0], path[idx:hi, 1] - x[1])))
    sq = np.minimum(s[idx] + np.arange(N + 1) * v_ref * dt, s[-1])
    refs = np.column_stack([np.interp(sq, s, path[:, 0]),
                            np.interp(sq, s, path[:, 1]),
                            wrap(np.interp(sq, s, th))])
    u, st, ok = mpc.compute(x, refs)
    solve_times.append(st); fails += (not ok)
    true, _ = robot.step(u[0], u[1])
    true_hist.append(true)
    if np.hypot(*(true[:2] - path[-1, :2])) < 0.15:
        print(f'Goal reached in {step*dt:.1f} s'); break
else:
    print('Did NOT reach the goal')

T = np.array(true_hist)
cte = [np.min(np.hypot(path[:, 0] - p[0], path[:, 1] - p[1])) for p in T]
blocked = sum(not gm.is_free(*gm.world_to_cell(p[0], p[1])) for p in T)
print(f'cross-track: mean {np.mean(cte):.3f} m, max {np.max(cte):.3f} m')
print(f'solve time: mean {np.mean(solve_times)*1000:.1f} ms, worst {np.max(solve_times)*1000:.1f} ms (dt = {dt*1000:.0f} ms)')
print(f'SLSQP failures: {fails}/{len(solve_times)}   steps inside inflated obstacle zone: {blocked}')

ox, oy, res = meta['origin'][0], meta['origin'][1], meta['resolution']
plt.imshow(~gm.traversable.T, cmap='Greys', origin='lower', alpha=0.5,
           extent=[ox, ox + gm.W * res, oy, oy + gm.H * res])
plt.plot(path[:, 0], path[:, 1], 'r--', label='planner path')
plt.plot(T[:, 0], T[:, 1], 'b-', label='robot')
plt.axis('equal'); plt.legend(); plt.show()
