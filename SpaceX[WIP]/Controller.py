import numpy as np
import ipyopt
import sympy as sp

class ControllerIPOpt:
    def __init__(self, N, hk):
        self.N = N # Nodes
        self.hk = hk # length of time interval between knots
        self.xv = sp.Matrix(sp.symbols(f'x:{6*N}'))
        self.uv = sp.Matrix(sp.symbols(f'u:{3*N}'))

        self.vec = sp.Matrix([self.xv, self.uv]) # vector of decision variables
        self.x_l = np.ones((self.vec.shape[0],))*(-np.inf)
        self.x_u = np.ones((self.vec.shape[0],))*(np.inf)
        self.g_l = []
        self.g_u = []
        self.g = []

    def setN(self, N):
        self.N = N

    def setx0(self, x0):
        self.x0 = x0

    def setGoal(self, goal):
        self.goal = goal

    def setParams(self, mass = 250e3, L1 = 30, L2 = 20, r = 5):
        self.mass = mass
        self.L1 = L1
        self.L2 = L2
        self.r = r
        self.J = 1/12*self.mass*(3*self.r**2 + (self.L1*2)**2)

    def setULimits(self, umin, umax):
        self.umin = umin
        self.umax = umax

        for i in range(self.N):
            self.x_l[6*self.N + i*3] = self.umin[0]
            self.x_u[6*self.N + i*3] = self.umax[0]
            self.x_l[6*self.N + i*3 + 1] = self.umin[1]
            self.x_u[6*self.N + i*3 + 1] = self.umax[1]
            self.x_l[6*self.N + i*3 + 2] = self.umin[2]
            self.x_u[6*self.N + i*3 + 2] = self.umax[2]

    def setXLimits(self, xmin, xmax):
        self.xmin = xmin
        self.xmax = xmax

        for i in range(self.N):
            self.x_l[6*i] = self.xmin[0]
            self.x_u[6*i] = self.xmax[0]
            self.x_l[6*i +1] = self.xmin[1]
            self.x_u[6*i +1] = self.xmax[1]
            self.x_l[6*i +2] = self.xmin[2]
            self.x_u[6*i +2] = self.xmax[2]
            self.x_l[6*i +3] = self.xmin[3]
            self.x_u[6*i +3] = self.xmax[3]
            self.x_l[6*i +4] = self.xmin[4]
            self.x_u[6*i +4] = self.xmax[4]
            self.x_l[6*i +5] = self.xmin[5]
            self.x_u[6*i +5] = self.xmax[5]

    def cost_function_debug(self, x, u, dt):
        '''
        This cost function is to be used to evaluate the cost of our trajectory in the simulation
        '''

        cost = (u[0]**2 + u[1]**2)/dt

        return cost

    def cost_function(self, x):
        # Here x is a vector containing all the states and control inputs so that [x1, x2, x3, ..., u0, u1, u2, ...]
        cost = 0.0

        for i in range(self.N):
            cost = cost + self.hk/2*(x[6*self.N + i*3]**2 + x[6*self.N + i*3 + 1]**2)

        return cost

    def systemDynamics(self, x, u):

        Fe = u[0]
        Fs = u[1]
        phi = u[2]

        accn_x = (Fs*np.cos(x[2]) + Fe*np.sin(phi + x[2]))/self.mass
        accn_y = (-Fs*np.sin(x[2]) + Fe*np.cos(phi + x[2]))/self.mass - self.g
        accn_theta = (Fe*self.L1*np.sin(phi) - Fs*self.L2)/self.J

        xdot = np.array([x[3], x[4], x[5], accn_x, accn_y, accn_theta])
        return xdot

        return xdot

    def generateCostFuncGradient(self):

        costfunc_sym = sp.Matrix([self.cost_function(self.vec)])

        costfunc_g_sym = costfunc_sym.jacobian(self.vec)

        print(costfunc_g_sym.shape)
        print(costfunc_g_sym)

        costfunc_g_f = sp.lambdify(([self.vec]), costfunc_g_sym, 'numpy')

        def costFuncGradient(out):

            out = costfunc_g_f(out)

            return out
        
        self.costFuncGradient = costFuncGradient

        '''
        def costFuncGradient(self, out):

            for i in range(self.N):
                out[6*i] = 0.0
                out[6*i+1] = 0.0
                out[6*i+2] = 0.0
                out[6*i+3] = 0.0
                out[6*i+4] = 0.0
                out[6*i+5] = 0.0

                out[6*self.N + i*3] = 
                out[6*self.N + i*3 + 1] = x[6*self.N + i*3 + 1]
                out[6*self.N + i*3 + 2] = 0.0


            return out
        '''

    def constraints(self,x):
        # First we write the collocation constraints

        # For the segment between x0 and x1

        x_0 = self.x0
        u_0 = x[6*self.N : 6*self.N + 3]
        xdot_0 = self.systemDynamics(x_0, u_0)

        x_1 = x[6:6*2]
        u_1 = x[6*self.N +3: 6*self.N + 6]
        xdot_1 = self.systemDynamics(x_1, u_1)

        self.g.append(0.5*self.hk*(xdot_k1 + xdot_k) - x_k1 + x_k)

        self.g_l.append([0.0]*6)
        self.g_u.append([0.0]*6)
        # HERE!!!

        # For the intermediate knots

        for i in range(1,self.N-1):
            x_k = x[6*i:6*(i+1)]
            u_k = x[6*self.N + 3*i:6*self.N + 3*(i+1)]
            x_k1 = x[6*(i+1):6*(i+2)]
            u_k1 = x[6*self.N + 3*(i+1):6*self.N + 3*(i+2)]

            xdot_k = self.systemDynamics(x_k, u_k)
            xdot_k1 = self.systemDynamics(x_k1, u_k1)

            self.g.append(0.5*self.hk*(xdot_k1 + xdot_k) - x_k1 + x_k)

            self.g_l.append([0.0]*6)
            self.g_u.append([0.0]*6)

        # Final position must be goal

        self.g.append(x[6*(self.N-1):6*self.N] - self.goal)

        self.g_l.append([0.0]*6)
        self.g_u.append([0.0]*6)

        return self.g

    def generateCostFuncGradient(self):

        costfunc_sym = sp.Matrix([self.cost_function(self.vec)])

        costfunc_g_sym = costfunc_sym.jacobian(self.vec)

        print(costfunc_g_sym.shape)
        print(costfunc_g_sym)

        costfunc_g_f = sp.lambdify(([self.vec]), costfunc_g_sym, 'numpy')

        def costFuncGradient(out):

            out = costfunc_g_f(out)

            return out
        
        self.costFuncGradient = costFuncGradient        