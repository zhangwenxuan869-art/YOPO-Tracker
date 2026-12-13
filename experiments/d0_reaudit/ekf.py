"""Independent, frozen-E0 replay estimator. Not the cooperative D3 estimator."""
from collections import deque
import numpy as np

class LegacyEKF:
    def __init__(self, dt=1/30):
        self.dt = dt
        self.x = np.zeros(6)
        self.Sigma = np.eye(6)*5
        self.anchor = np.zeros(3)
        self.blind_time = 0.0
        self.lost_time = float("inf")
        self.lost = True
        self.hits = deque(maxlen=6)

    def step(self, targets, cost, score):
        dt = self.dt
        A = np.eye(6); A[:3,3:] = np.eye(3)*dt
        B = np.vstack([np.eye(3)*dt*dt/2,np.eye(3)*dt])
        if self.blind_time < .5:
            self.x = A @ self.x
            self.Sigma = A @ self.Sigma @ A.T + B @ np.diag([16.,16.,8.]) @ B.T
        candidates = np.flatnonzero(score > .9)
        good = np.empty(0, dtype=int)
        updated = reinit = False
        if len(candidates):
            innovation = targets[:,candidates].T-self.x[:3]
            distances = np.linalg.norm(innovation, axis=1)
            gate = min(2+np.sqrt(np.trace(self.Sigma[:3,:3])/3)+6*self.blind_time,6)
            good = candidates[distances < gate]
            best = int(np.argmin(distances))
            if len(good):
                H = np.c_[np.eye(3), np.zeros((3,3))]
                K = self.Sigma @ H.T @ np.linalg.inv(H @ self.Sigma @ H.T + np.eye(3)*.02)
                self.x = self.x + K @ innovation[best]
                self.Sigma = self.Sigma-K @ H @ self.Sigma
                updated = True
            elif self.lost and np.linalg.norm(targets[:,candidates[best]]-self.anchor) < 10*self.lost_time+6:
                self.x = np.r_[targets[:,candidates[best]],np.zeros(3)]
                self.Sigma = np.eye(6)
                good = np.array([candidates[best]], dtype=int)
                reinit = True
        self.blind_time = 0.0 if updated or reinit else self.blind_time+dt
        if self.blind_time > .5:
            self.lost = True; self.hits.clear()
        elif self.lost:
            self.hits.append(updated)
            self.lost = sum(self.hits) < 4
        if updated and not self.lost:
            self.anchor = self.x[:3].copy(); self.lost_time = 0.0
        else:
            self.lost_time += dt
        if self.lost:
            good = np.empty(0,dtype=int)
        candidates = good if len(good) else np.flatnonzero(score <= .9)
        chosen = int(candidates[np.argmin(cost[candidates])]) if len(candidates) else int(np.argmin(cost))
        return chosen, int(len(good)>0)

    def compare(self, arrays, prefix):
        errors = {}
        for key in ("x","Sigma","anchor","blind_time"):
            errors[key] = float(np.max(np.abs(np.asarray(getattr(self,key))-arrays[prefix+key])))
        if bool(arrays[prefix+"lost"]) != self.lost or not np.array_equal(arrays[prefix+"hits"],self.hits):
            raise ValueError("E0 EKF discrete state differs")
        return max(errors.values())
