import numpy as np
from copy import copy, deepcopy
import matplotlib.pyplot as plt
import matplotlib.patches as ptc
from matplotlib.collections import PatchCollection
from matplotlib.animation import FuncAnimation
import matplotlib.animation as mplanimation

class RocketPlant:
    def __init__(self):
        self.x = np.zeros((6,))  
        self.tau = np.zeros((3,))

    def setParams(self, mass = 250e3, L1 = 30, L2 = 20, r = 5, Fe_max = 6e6, Fs_max = 1e6, phi_max = np.pi/6):
        self.mass = mass
        self.L1 = L1
        self.L2 = L2
        self.r = r
        self.Fe_max = Fe_max
        self.Fs_max = Fs_max
        self.J = 1/12*self.mass*(3*self.r**2 + (self.L1*2)**2)
        self.phi_max = phi_max
        
    def setEnvironment(self, platform, g = 9.81):
        self.platform = platform # ends of the platform in x
        self.g = g

    def f(self, t, x, u):
        Fe = u[0]
        Fs = u[1]
        phi = u[2]

        accn_x = (Fs*np.cos(x[2]) + Fe*np.sin(phi + x[2]))/self.mass
        accn_y = (-Fs*np.sin(x[2]) + Fe*np.cos(phi + x[2]))/self.mass - self.g
        accn_theta = (Fe*self.L1*np.sin(phi) - Fs*self.L2)/self.J

        xdot = np.array([x[3], x[4], x[5], accn_x, accn_y, accn_theta])
        return xdot

    def runge_integrator(self, t, x, dt, u):
        
        k1 = self.f(t, x, u)
        k2 = self.f(t + 0.5*dt, x + 0.5*dt*k1, u)
        k3 = self.f(t + 0.5*dt, x + 0.5*dt*k2, u)
        k4 = self.f(t + dt, x + dt*k3, u)
        integ = (k1 + 2*(k2 + k3) + k4) / 6.0

        y_new = x + dt*integ

        return y_new

    def euler_integrator(self, t, x, dt, u):

        integ = self.f(t, x, u)
        x_new = x + dt*integ
        return x_new

    def step(self, u, dt, integrator="euler"):
        self.u = u
        tau = np.zeros((3,))
        tau[0] = np.clip(u[0], 0, self.Fe_max)
        tau[1] = np.clip(u[1], -self.Fs_max, self.Fs_max)
        tau[2] = np.clip(u[2], -self.phi_max, self.phi_max)
        self.tau = tau
        if integrator == "runge_kutta":
            self.x = self.runge_integrator(self.t, self.x, dt, tau)
        elif integrator == "euler":
            self.x = self.euler_integrator(self.t, self.x, dt, tau)
        self.t += dt
        # Store the time series output
        self.t_values.append(self.t)
        self.x_values.append(self.x.copy())
        self.tau_values.append(tau)

    def simulate(self, t0, x0, tf, dt, controller=None, integrator="euler"):

        self.t_values = [0.0]
        self.x_values = []
        self.tau_values = []

        while (self.t <= tf):
            if controller is not None:
                tau = controller.get_control_output(self.x, self.t)
            else:
                tau = np.zeros((3,))
            self.step(tau, dt, integrator=integrator)

        return self.t_values, self.x_values, self.tau_values

    def rotmat(self, ang):
        R = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
        return R

    def forward_kinematics(self, x, u):
        # Corners of the body of the rocket
        R_main = self.rotmat(x[2])
        R_thrust = self.rotmat(-u[2])
        
        corners = np.array([[self.r, self.L1], [-self.r, self.L1], [-self.r, -self.L1], [self.r, -self.L1]], dtype=float)

        for i in range(4):
            corners[i] = R_main @ corners[i]
            corners[i] = corners[i] + np.array(x[0:2])

        tip = np.array([[self.r, self.L1], [-self.r, self.L1], [0, self.L1 + 2*self.r]], dtype=float)

        for i in range(3):
            tip[i] = R_main @ tip[i]
            tip[i] = tip[i] + np.array(x[0:2])

        thruster_main = np.array([[0,0], [-2/3*self.r, -2*self.r], [2/3*self.r, -2*self.r]])
        
        flame_main = deepcopy(thruster_main)
        flame_main[0,1] = -2*self.r-self.L1*2*u[0]/self.Fe_max

        for i in range(3):
            thruster_main[i] = R_thrust @ thruster_main[i]
            thruster_main[i,1] = thruster_main[i,1] - self.L1 + self.r
            thruster_main[i] = R_main @ thruster_main[i]
            thruster_main[i] = thruster_main[i] + np.array(x[0:2])

        for i in range(3):
            flame_main[i] = R_thrust @ flame_main[i]
            flame_main[i,1] = flame_main[i,1] - self.L1 + self.r
            flame_main[i] = R_main @ flame_main[i]
            flame_main[i] = flame_main[i] + np.array(x[0:2])

        thruster_left = np.array([[-self.r, self.L2+self.r/2], [-1.5*self.r, self.L2+self.r/2], [-1.5*self.r, self.L2-self.r/2], [-self.r, self.L2-self.r/2]])
        thruster_right = np.array([[self.r, self.L2+self.r/2], [1.5*self.r, self.L2+self.r/2], [1.5*self.r, self.L2-self.r/2], [self.r, self.L2-self.r/2]])

        for i in range(4):
            thruster_left[i] = R_main @ thruster_left[i]
            thruster_left[i] = thruster_left[i] + np.array(x[0:2])
            thruster_right[i] = R_main @ thruster_right[i]
            thruster_right[i] = thruster_right[i] + np.array(x[0:2])

        if u[1] > 0:
            flame_side = np.array([[-1.5*self.r, self.L2+self.r/2], [-1.5*self.r, self.L2-self.r/2], [-1.5*self.r-self.L1*u[1]/self.Fs_max, self.L2]])
        else:
            flame_side = np.array([[1.5*self.r, self.L2+self.r/2], [1.5*self.r, self.L2-self.r/2], [1.5*self.r+self.L1*(-u[1])/self.Fs_max, self.L2]])

        for i in range(3):
            flame_side[i] = R_main @ flame_side[i]
            flame_side[i] = flame_side[i] + np.array(x[0:2])

        return corners, thruster_main, thruster_left, thruster_right, flame_main, flame_side, tip

    def set_state(self, t, x):
        self.t = t
        self.x = x

    def get_state(self):
        return self.t, self.x

    def getUmin(self):
        return [0.0, 
                -self.Fs_max, 
                -self.phi_max]

    def getUmax(self):
        return [self.Fe_max, 
                self.Fs_max, 
                self.phi_max]

    def simulate_and_animate(self, t0, x0, tf, dt, controller=None, integrator="euler", save_video=False):
        self.set_state(t0,x0)
        self.x0 = x0

        self.t_values = []
        self.x_values = []
        self.u_values = []
        self.tau_values = []
        fig = plt.figure(figsize=(8,8), dpi=60)
        self.animation_ax = plt.axes()
        self.animation_patches = []


        corners, thruster_main, thruster_left, thruster_right, flame_main, flame_side, tip = self.forward_kinematics(self.x, self.tau)

        patches = []

        patch_body = ptc.Polygon(corners, closed=True, fill=True, color="lightblue")
        patch_thruster_main = ptc.Polygon(thruster_main, closed=True, fill=True, color="black", zorder = 2)
        patch_thruster_left = ptc.Polygon(thruster_left, closed=True, fill=True, color="black")
        patch_thruster_right = ptc.Polygon(thruster_right, closed=True, fill=True, color="black")
        patch_flame_main = ptc.Polygon(flame_main, closed=True, fill=True, color="red")
        patch_flame_side = ptc.Polygon(flame_side, closed=True, fill=True, color="red")
        patch_tip = ptc.Polygon(tip, closed=True, fill=True, color="lightblue")

        patches.append(patch_body)
        patches.append(patch_thruster_main)
        patches.append(patch_thruster_left)
        patches.append(patch_thruster_right)
        patches.append(patch_flame_main)
        patches.append(patch_flame_side)
        patches.append(patch_tip)

        self.animation_patches.append(patch_body)
        self.animation_patches.append(patch_thruster_main)
        self.animation_patches.append(patch_thruster_left)
        self.animation_patches.append(patch_thruster_right)
        self.animation_patches.append(patch_flame_main)
        self.animation_patches.append(patch_flame_side)
        self.animation_patches.append(patch_tip)

        self.animation_ax.add_patch(patch_body)
        self.animation_ax.add_patch(patch_thruster_main)
        self.animation_ax.add_patch(patch_thruster_left)
        self.animation_ax.add_patch(patch_thruster_right)
        self.animation_ax.add_patch(patch_flame_main)
        self.animation_ax.add_patch(patch_flame_side)
        self.animation_ax.add_patch(patch_tip)

        patches_static = []

        landing_y = -self.L1 - self.r  # nozzle bottom when CoM is at goal z=0

        sea_dims = np.array([[2*min([x0[0]-self.L1, self.platform[0]-self.L1]), landing_y - 0.75*self.L1], [2*max([x0[0]+self.L1, self.platform[1]+self.L1]), landing_y - 0.75*self.L1], \
        [2*max([x0[0]+self.L1, self.platform[1]+self.L1]), landing_y - 1.5*self.L1], [2*min([x0[0]-self.L1, self.platform[0]-self.L1]), landing_y - 1.5*self.L1]])

        platform_dims = np.array([[self.platform[0], landing_y], [self.platform[1], landing_y], [self.platform[1], landing_y - 1.5*self.L1], [self.platform[0], landing_y - 1.5*self.L1]])

        patch_sea = ptc.Polygon(sea_dims, closed=True, fill=True, color="blue",  zorder = 0)
        patch_platform = ptc.Polygon(platform_dims, closed=True, fill=True, color="green")

        patches_static.append(patch_sea)
        patches_static.append(patch_platform)

        self.animation_ax.add_patch(patch_sea)
        self.animation_ax.add_patch(patch_platform)

        num_steps = int(tf / dt)
        par_dict = {}
        par_dict["dt"] = dt
        par_dict["controller"] = controller
        par_dict["integrator"] = integrator
        frames = num_steps*[par_dict]

        animation = FuncAnimation(fig, self._animation_step, frames=frames, init_func=self._animation_init, blit=True, repeat=False, interval=dt*1000)

        if save_video:
            Writer = mplanimation.writers['ffmpeg']
            writer = Writer(fps=60, bitrate=1800)
            animation.save('pendulum_swingup.mp4', writer=writer)
        
        plt.close(fig)
        return self.t_values, self.x_values, self.u_values, self.tau_values, animation # animation2

    def _animation_init(self):
        x0 = self.x0
        self.animation_ax.set_xlim(min([x0[0]-self.L1, self.platform[0]-self.L1]), max([x0[0]+self.L1, self.platform[1]+self.L1]))
        self.animation_ax.set_ylim(-self.L1 - self.r - 0.75*self.L1, x0[1]+self.L1 + 20)
        
        for ap in self.animation_patches:
            ap.set_xy(np.array([[],[]]).T)
            

        return self.animation_patches

    def animate_trajectory(self, t_values, x_values, tau_values=None, save_video=False):
        x0 = x_values[0]
        self.x0 = x0

        if tau_values is None:
            tau_values = [np.zeros(3) for _ in x_values]

        self._replay_x = x_values
        self._replay_tau = tau_values

        fig = plt.figure(figsize=(8, 8), dpi=60)
        self.animation_ax = plt.axes()
        self.animation_patches = []

        corners, thruster_main, thruster_left, thruster_right, flame_main, flame_side, tip = self.forward_kinematics(x0, tau_values[0])

        patch_body = ptc.Polygon(corners, closed=True, fill=True, color="lightblue")
        patch_thruster_main = ptc.Polygon(thruster_main, closed=True, fill=True, color="black", zorder=2)
        patch_thruster_left = ptc.Polygon(thruster_left, closed=True, fill=True, color="black")
        patch_thruster_right = ptc.Polygon(thruster_right, closed=True, fill=True, color="black")
        patch_flame_main = ptc.Polygon(flame_main, closed=True, fill=True, color="red")
        patch_flame_side = ptc.Polygon(flame_side, closed=True, fill=True, color="red")
        patch_tip = ptc.Polygon(tip, closed=True, fill=True, color="lightblue")

        for p in [patch_body, patch_thruster_main, patch_thruster_left, patch_thruster_right,
                  patch_flame_main, patch_flame_side, patch_tip]:
            self.animation_patches.append(p)
            self.animation_ax.add_patch(p)

        landing_y = -self.L1 - self.r

        sea_dims = np.array([
            [2*min([x0[0]-self.L1, self.platform[0]-self.L1]), landing_y - 0.75*self.L1],
            [2*max([x0[0]+self.L1, self.platform[1]+self.L1]), landing_y - 0.75*self.L1],
            [2*max([x0[0]+self.L1, self.platform[1]+self.L1]), landing_y - 1.5*self.L1],
            [2*min([x0[0]-self.L1, self.platform[0]-self.L1]), landing_y - 1.5*self.L1]
        ])
        platform_dims = np.array([
            [self.platform[0], landing_y], [self.platform[1], landing_y],
            [self.platform[1], landing_y - 1.5*self.L1], [self.platform[0], landing_y - 1.5*self.L1]
        ])

        self.animation_ax.add_patch(ptc.Polygon(sea_dims, closed=True, fill=True, color="blue", zorder=0))
        self.animation_ax.add_patch(ptc.Polygon(platform_dims, closed=True, fill=True, color="green"))

        dt = t_values[1] - t_values[0] if len(t_values) > 1 else 0.1

        animation = FuncAnimation(fig, self._replay_step, frames=range(len(x_values)),
                                  init_func=self._animation_init, blit=True, repeat=False,
                                  interval=dt * 1000)

        if save_video:
            Writer = mplanimation.writers['ffmpeg']
            writer = Writer(fps=60, bitrate=1800)
            animation.save('rocket_replay.mp4', writer=writer)

        plt.close(fig)
        return animation

    def _replay_step(self, frame):
        x = self._replay_x[frame]
        if self._replay_tau.shape[0] > frame:
            tau = self._replay_tau[frame] 
        else:
            tau = np.zeros(self._replay_tau.shape[1])

        corners, thruster_main, thruster_left, thruster_right, flame_main, flame_side, tip = self.forward_kinematics(x, tau)

        self.animation_patches[0].set_xy(corners)
        self.animation_patches[1].set_xy(thruster_main)
        self.animation_patches[2].set_xy(thruster_left)
        self.animation_patches[3].set_xy(thruster_right)
        self.animation_patches[4].set_xy(flame_main)
        self.animation_patches[5].set_xy(flame_side)
        self.animation_patches[6].set_xy(tip)

        return self.animation_patches

    def _animation_step(self, par_dict):
        dt = par_dict["dt"]
        controller = par_dict["controller"]
        integrator = par_dict["integrator"]

        if controller is not None:
            tau = controller.get_control_output(self.x, self.t)
        else:
            tau = np.zeros((3,))
            tau[0] = 3e6
            tau[1] = -5e5
            tau[2] = np.deg2rad(20)

        self.step(tau, dt, integrator=integrator)

        
        corners, thruster_main, thruster_left, thruster_right, flame_main, flame_side, tip = self.forward_kinematics(self.x, self.tau)

        self.animation_patches[0].set_xy(corners)
        self.animation_patches[1].set_xy(thruster_main)
        self.animation_patches[2].set_xy(thruster_left)
        self.animation_patches[3].set_xy(thruster_right)
        self.animation_patches[4].set_xy(flame_main)
        self.animation_patches[5].set_xy(flame_side)
        self.animation_patches[6].set_xy(tip)

        return self.animation_patches

def plot_timeseries(T, x, u=None, tau=None):
    plt.plot(T, np.asarray(x).T[0], label="x")
    plt.plot(T, np.asarray(x).T[1], label="z")
    plt.plot(T, np.asarray(x).T[2], label="theta")
    plt.plot(T, np.asarray(x).T[3], label="xdot")
    
    if u is not None:
        plt.plot(T, u, label="u_main")
        plt.plot(T, u, label="u_sides")
        plt.plot(T, u, label="phi")

    if tau is not None:
        plt.plot(T, tau, label="tau_main")
        plt.plot(T, tau, label="tau_sides")
        plt.plot(T, tau, label="phi")

    plt.legend(loc="best")
    plt.show()