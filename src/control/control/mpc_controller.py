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


