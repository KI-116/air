import numpy as np

class TrajectoryFollowingPDcontroller:
    def __init__(self, kp, kd) -> None:
        self.kp = kp
        self.kd = kd

    def setTrajectory(self, X, U, dt):
        self.X = np.array(X).squeeze()
        self.U = np.array(U).squeeze()
        self.dt = dt

    def get_control_output(self, x, t):
        idx = int(t/self.dt)
        x_plan = self.X[idx]
        u_plan = self.U[idx]

        e = x_plan - np.array(x).flatten()

        u = u_plan + \
            np.multiply(self.kp, e[0:3]) + \
            np.multiply(self.kd, e[3:6])
            # element-wise mutliplication of error & gain
        return u

class ReplayController:
    def __init__(self) -> None:
        pass

    def setTrajectory(self, X, U, dt):
        self.X = np.array(X).squeeze()
        self.U = np.array(U).squeeze()
        self.dt = dt

    def get_control_output(self, x, t):
        idx = int(t/self.dt)
        u_plan = self.U[idx]
        return u_plan

