import time
import numpy as np
from scipy.optimize import minimize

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

    def _cost_and_gradient(self, U, x0, refs, reference_speed):
        states = self._predict(x0, U)
        errors = states[1:] - refs[1:]
        errors[:, 2] = wrap(errors[:, 2])
        state_weights = errors @ self.Q
        state_weights[-1] = errors[-1] @ self.P

        controls = U.reshape(self.N, 2)
        v, w = controls.T
        coupling = v * w
        velocity_error = controls.copy()
        velocity_error[:, 0] -= reference_speed
        cost = (np.sum(errors * state_weights)
                + np.sum((velocity_error @ self.R) * velocity_error)
                + self.W_c * (coupling @ coupling))

        state_gradient = errors @ (self.Q + self.Q.T)
        state_gradient[-1] = errors[-1] @ (self.P + self.P.T)
        gradient = velocity_error @ (self.R + self.R.T)
        gradient[:, 0] += 2.0 * self.W_c * coupling * w
        gradient[:, 1] += 2.0 * self.W_c * coupling * v

        # Accumulate the gradient backwards through the unicycle prediction.
        adjoint = np.zeros(3)
        cos_heading = np.cos(states[:-1, 2])
        sin_heading = np.sin(states[:-1, 2])
        for k in range(self.N - 1, -1, -1):
            adjoint += state_gradient[k]
            gradient[k, 0] += self.dt * (
                cos_heading[k] * adjoint[0] + sin_heading[k] * adjoint[1]
            )
            gradient[k, 1] += self.dt * adjoint[2]
            adjoint[2] += self.dt * v[k] * (
                -sin_heading[k] * adjoint[0] + cos_heading[k] * adjoint[1]
            )
        return cost, gradient.ravel()

    def compute(self, state, ref, *, speed_limit=None):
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
        
        ceiling = self.v_max if speed_limit is None else speed_limit
        dynamic_v_max = ceiling * (1.0 - 0.6 * abs(heading_error) / np.pi)
        dynamic_v_max = max(self.v_min, dynamic_v_max)
        dynamic_bds = [(self.v_min, dynamic_v_max), (-self.w_max, self.w_max)] * self.N

        # The distance between successive references sets the cruise,
        # cornering, and stopping speeds already selected by the follower.
        reference_speed = np.linalg.norm(np.diff(refs[:, :2], axis=0), axis=1) / self.dt
        alignment = max(0.0, np.cos(heading_error))
        reference_speed = np.minimum(reference_speed * alignment, dynamic_v_max)

        t_start = time.perf_counter()
        res = minimize(self._cost_and_gradient, self._u0, args=(x0, refs, reference_speed),
                       method='SLSQP', jac=True, bounds=dynamic_bds,
                       options={'maxiter': 50, 'ftol': 1e-4})
        solve_time = time.perf_counter() - t_start
        
        U = res.x if res.success else self._u0   
        self._u0 = np.roll(U, -2)
        self._u0[-2:] = U[-2:]
        
        return np.array([np.clip(U[0], self.v_min, dynamic_v_max),
                         np.clip(U[1], -self.w_max, self.w_max)]), solve_time, res.success


