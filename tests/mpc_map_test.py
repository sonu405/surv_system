import numpy as np
from scipy.optimize import minimize
import matplotlib.pyplot as plt
import yaml
from PIL import Image
import time

def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi

# --- 1. YOUR UPDATED MPC CLASS ---
class MPC:
    def __init__(self, N, dt, Q, R, P, v_max, w_max, v_min=0.0, W_c=2.0):
        self.N, self.dt = N, dt
        self.Q, self.R, self.P = Q, R, P      
        self.v_max, self.w_max, self.v_min = v_max, w_max, v_min
        self.W_c = W_c  
        self._u0 = np.zeros(2 * N)
        self.bds = [(v_min, v_max), (-w_max, w_max)] * N

    def _predict(self, x0, U):
        X = np.zeros((self.N + 1, 3)); X[0] = x0
        for k in range(self.N):
            v, w = U[2*k], U[2*k+1]
            X[k+1, 0] = X[k, 0] + v * np.cos(X[k, 2]) * self.dt
            X[k+1, 1] = X[k, 1] + v * np.sin(X[k, 2]) * self.dt
            X[k+1, 2] = X[k, 2] + w * self.dt
        return X

    def _cost(self, U, x0, refs):
        X = self._predict(x0, U)
        J = 0.0
        for k in range(self.N):
            if k < self.N - 1:
                e = X[k+1] - refs[k+1]
                e[2] = wrap(e[2])
                J += e @ self.Q @ e
            u = U[2*k:2*k+2]
            v, w = u[0], u[1]
            J += u @ self.R @ u + self.W_c * (v * w)**2 
        e = X[self.N] - refs[self.N]; e[2] = wrap(e[2])
        return J + e @ self.P @ e

    def compute(self, state, ref):
        x0 = np.asarray(state[:3], float)
        ref = np.asarray(ref, float)
        if ref.ndim == 1:
            refs = np.tile(ref[:3], (self.N + 1, 1))
        else:
            refs = ref[:self.N + 1, :3]
            if len(refs) < self.N + 1:        
                pad = np.tile(refs[-1], (self.N + 1 - len(refs), 1))
                refs = np.vstack([refs, pad])

        lookahead_idx = min(5, len(refs) - 1)  
        target_theta = refs[lookahead_idx, 2]
        heading_error = wrap(target_theta - x0[2])
        
        dynamic_v_max = self.v_max * (1.0 - 0.6 * abs(heading_error) / np.pi)
        dynamic_v_max = max(self.v_min, dynamic_v_max)
        dynamic_bds = [(self.v_min, dynamic_v_max), (-self.w_max, self.w_max)] * self.N

        t_start = time.perf_counter()
        res = minimize(self._cost, self._u0, args=(x0, refs),
                       method='SLSQP', bounds=dynamic_bds,
                       options={'maxiter': 50, 'ftol': 1e-4})
        solve_time = time.perf_counter() - t_start
        
        U = res.x if res.success else self._u0   
        self._u0 = np.roll(U, -2)
        self._u0[-2:] = U[-2:]
        
        return np.array([np.clip(U[0], self.v_min, dynamic_v_max),
                         np.clip(U[1], -self.w_max, self.w_max)]), solve_time, res.success


# --- 2. REALISTIC ROBOT MODEL ---
class RealisticRobot:
    def __init__(self, start_state, dt, tau=0.2, max_accel_v=1.5, max_accel_w=2.0):
        self.state = np.array(start_state, dtype=float) 
        self.dt = dt
        self.tau = tau                  
        self.max_dv = max_accel_v * dt  
        self.max_dw = max_accel_w * dt  
        self.v_actual = 0.0
        self.w_actual = 0.0
        self.cmd_buffer = [(0.0, 0.0)]  

    def step(self, v_cmd, w_cmd):
        delayed_v, delayed_w = self.cmd_buffer.pop(0)
        self.cmd_buffer.append((v_cmd, w_cmd))
        alpha = self.dt / (self.tau + self.dt)
        v_target = self.v_actual + alpha * (delayed_v - self.v_actual)
        w_target = self.w_actual + alpha * (delayed_w - self.w_actual)
        self.v_actual = np.clip(v_target, self.v_actual - self.max_dv, self.v_actual + self.max_dv)
        self.w_actual = np.clip(w_target, self.w_actual - self.max_dw, self.w_actual + self.max_dw)
        self.state[0] += self.v_actual * np.cos(self.state[2]) * self.dt
        self.state[1] += self.v_actual * np.sin(self.state[2]) * self.dt
        self.state[2] = wrap(self.state[2] + self.w_actual * self.dt)
        return self.state.copy(), self.v_actual

    def get_noisy_measurement(self, std_pos=0.03, std_theta=0.01):
        noise = np.array([np.random.normal(0, std_pos),
                          np.random.normal(0, std_pos),
                          np.random.normal(0, std_theta)])
        meas = self.state + noise
        meas[2] = wrap(meas[2])
        return meas


# --- 3. ROS 2 MAP HANDLER ---
class ROSMap:
    def __init__(self, yaml_path, pgm_path):
        with open(yaml_path, 'r') as f:
            self.info = yaml.safe_load(f)
        self.res = self.info['resolution']
        self.origin = self.info['origin']
        
        img = Image.open(pgm_path)
        self.grid = np.array(img)
        self.h, self.w = self.grid.shape

    def plot(self, ax):
        x_min = self.origin[0]
        x_max = self.origin[0] + self.w * self.res
        y_min = self.origin[1]
        y_max = self.origin[1] + self.h * self.res
        ax.imshow(self.grid, cmap='gray', extent=[x_min, x_max, y_min, y_max], origin='upper')

def generate_raw_path(waypoints, step_size=0.05):
    """Simulates a raw A* path by generating straight lines between waypoints."""
    path = []
    for i in range(len(waypoints)-1):
        p1 = np.array(waypoints[i])
        p2 = np.array(waypoints[i+1])
        dist = np.linalg.norm(p2 - p1)
        num_points = max(1, int(dist / step_size))
        
        for j in range(num_points):
            pt = p1 + (p2 - p1) * (j / num_points)
            path.append(pt)
            
    path.append(np.array(waypoints[-1]))
    path_xy = np.array(path)
    
    dx = np.gradient(path_xy[:, 0])
    dy = np.gradient(path_xy[:, 1])
    theta = np.arctan2(dy, dx)
    
    return np.column_stack((path_xy, theta))


# --- 4. EXECUTION LOOP ---
def run_map_test():
    ros_map = ROSMap("ongoing_arena_map.yaml", "ongoing_arena_map.pgm")
    
    sparse_waypoints = [
        (0.0, 0.0),    
        (3.0, 1.0),    
        (4.0, 4.0),    
        (1.0, 5.0),    
        (-2.0, 2.0)    
    ]
    
    # Generate jagged, un-smoothed path
    path = generate_raw_path(sparse_waypoints)
    start_state = path[0]

    # MPC Tuning
    dt = 0.1
    N = 12
    v_ref = 1.0
    
    Q = np.diag([1.0, 1.0, 0.2])  
    P = np.diag([5.0, 5.0, 1.0])  
    R = np.diag([2.0, 1.5])      
    mpc = MPC(N, dt, Q, R, P, v_max=1.2, w_max=1.5, W_c=2.0)
    robot = RealisticRobot(start_state, dt)

    true_history = []
    meas_history = []
    worst_time = 0.0

    print("Starting raw path navigation test...")
    max_steps = 1000  # Increased to allow the robot to finish
    for step in range(max_steps):
        meas_state = robot.get_noisy_measurement()
        
        # --- NEW: DYNAMIC HORIZON EXTRACTION ---
        dists = np.linalg.norm(path[:, :2] - meas_state[:2], axis=1)
        nearest_idx = np.argmin(dists)
        
        horizon_refs = [path[nearest_idx]]
        current_idx = nearest_idx
        target_dist = v_ref * dt 
        
        while len(horizon_refs) <= N:
            accumulated_dist = 0.0
            # Step forward through points until we cover 'target_dist'
            while accumulated_dist < target_dist and current_idx < len(path) - 1:
                p1 = path[current_idx][:2]
                p2 = path[current_idx + 1][:2]
                accumulated_dist += np.linalg.norm(p2 - p1)
                current_idx += 1
            
            horizon_refs.append(path[current_idx])
            
            # Pad the end if we run out of path
            if current_idx >= len(path) - 1:
                while len(horizon_refs) <= N:
                    horizon_refs.append(path[-1])
                break
                
        horizon_refs = np.array(horizon_refs)
        # ----------------------------------------
        
        u, solve_time, success = mpc.compute(meas_state, horizon_refs)
        if solve_time > worst_time: worst_time = solve_time
        
        true_state, _ = robot.step(u[0], u[1])
        true_history.append(true_state)
        meas_history.append(meas_state)

        if nearest_idx >= len(path) - 2 and np.linalg.norm(true_state[:2] - path[-1][:2]) < 0.2:
            print(f"Goal reached in {step*dt:.1f}s.")
            break

    true_history = np.array(true_history)
    
    # Visualization
    fig, ax = plt.subplots(figsize=(10, 8))
    ros_map.plot(ax)
    
    ax.plot(path[:, 0], path[:, 1], 'r--', linewidth=2, label='Reference Path (Raw/Jagged)')
    ax.plot(true_history[:, 0], true_history[:, 1], 'b-', linewidth=2, label='Robot Trajectory')
    ax.plot(true_history[0, 0], true_history[0, 1], 'go', label='Start')
    ax.plot(path[-1, 0], path[-1, 1], 'rx', markersize=10, label='Goal')
    
    ax.set_title(f'MPC Raw Path Tracking (Worst solve time: {worst_time*1000:.1f}ms)')
    ax.set_xlabel('World X [m]')
    ax.set_ylabel('World Y [m]')
    ax.legend()
    plt.show()

if __name__ == "__main__":
    run_map_test()

