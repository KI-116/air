# Tutorial 8

- Direct Collocation with the AcroMonk
- Trajectory optimization of a landing rocket

# taskB

物理参数：
link1: 1.041 kg, 0.314 m
motor: 20 rads/s
link2: 1.041 kg, 0.314 m
distance:0.34 m
torque limit: 2.5 Nm
joint angle:[q1,q2]^T
x = [q,q_dot]^T

## 1
For the horizontal ladder, modify the program to get an optimal trajectory to go from Zero to Back bar (ZB) in a collision-free manner.  
对于水平梯，请修改程序，使其能够生成从 Zero 到 Back bar（ZB）的最优轨迹，并且整个过程无碰撞。

The bars are placed equidistant from each other and hence the task space coordinates of back bar are (y,z) = (−0.34,0.0) m.  
横杆之间等距放置，因此 Back bar 在任务空间中的坐标为 (y, z) = (−0.34, 0.0) 米。

Provide the time varying plots for state and control trajectories

## 4
为了实现连续的水平梯荡臂运动并且能够从失败中恢复或改变方向，我们可以将这些原子动作作为状态机中的**转换（Transitions）**或者执行时的**状态（States）**。这里的关键是引入中间的安全/稳定状态，以及依靠传感/估计来触发状态转移。

以下是一个设计建议：

### 1. 核心状态定义
机器人在移动过程中会在以下几种稳定或过渡状态间切换：
- **`Zero` 状态 (Z)**：机器人稳定悬挂在一根横杆上，无摆动或动能，准备出发或从失败中恢复完成后的安全状态。
- **`Swing_Forward` 状态**：正在执行向前的动态轨迹过程。
- **`Swing_Backward` 状态**：正在执行向后的动态轨迹过程。
- **`Front` 状态 (F)**：机器人已成功抓取前方横杆，并处于带有动能的过渡悬挂状态（非稳定静止），准备继续荡臂。
- **`Back` 状态 (B)**：机器人已成功抓取后方横杆，并处于带有动能的过渡悬挂状态（非稳定静止），准备继续荡臂。

### 2. 原子动作映射
- **ZF (Zero $\rightarrow$ Front)**：从静止启动，向前荡起并抓取下一根横杆。
- **ZB (Zero $\rightarrow$ Back)**：从静止启动，向后荡起并抓取上一根横杆。
- **FB (Front $\rightarrow$ Back)**：通常理解为在抓取前方横杆（成为新的 Pivot）后，释放原手，并利用剩余动能直接再次向前跨越。注意在相对坐标系下，原先的 "Front" 抓取后变成新的支点，此时我们要继续前进等价于相对于新支点做向前的跨越；如果这里的 FB 是指反向运动，则是利用身位势能荡回之前的横杆。在此假设：
  - **连续前进 (Continuous Forward)**: 依赖 `F -> 新的 F`（相当于代码中调整相对坐标轴后重复调用某类飞荡轨迹）。
  - **退回/继续后退 (Continuous Backward)**: 依赖 `B -> 新的 B` 或者类似动作。

*(注：根据你的题目定义，FB 可能是指从 Front 状态回到 Back，或者在连续移动时由于支点切换的前后关系，我们可以在这里直接将 ZF/ZB/BF/FB 作为基本路径基元)*。

### 3. 状态机流转逻辑

#### 前向连续遍历 (Forward Traversal)
- **启动**：处于 `Zero`。触发 **ZF** 动作。
- **连续荡臂**：到达前杆后，系统进入 `Front` 动态状态，检测抓取成功且动能充足。立即触发 **FF** (如果可用) 或通过相对坐标系平移继续触发下一次预先计算好的动能轨迹。
- **稳定与重置**：如果用户下达停止命令，机器人停止在当前杆并进行耗能摆动直至静止，重新进入 `Zero` 状态。

#### 后向连续遍历 (Backward Traversal)
- **启动**：处于 `Zero`。触发 **ZB** 动作。
- **连续荡臂**：到达后杆，系统进入 `Back` 动态状态。继续触发后续的后向飞荡动作。

#### 恢复与失败处理 (Failure Recovery)
如果机器人在飞荡过程中未成功抓取目标横杆（比如由于物理扰动）：
1. **脱靶检测 (Miss Detection)**：接触传感器或运动学状态估计判定未成功抓到横杆。
2. **回摆与耗能 (Pendulum Fallback)**：手臂放空，机器人由于重力绕当前抓握的横杆进行自然简谐摆动。
3. **控制器阻尼 (Damping Control)**：启动阻尼控制器（如果驱动器在被抓握的支点有关节，或者通过身姿变换消耗能量），使机器人静止下来垂落在当前横杆上。
4. **恢复到 `Zero`**：一旦检测到机器人动能接近零，状态机将状态重置为 `Zero`。
5. **重新规划**：根据此时机器人的绝对位置和目标位置，重新决定是发起 **ZF** 还是 **ZB** 尝试重新移动。

#### 方向修正 (Reversal)
如果机器人在到达 `Front` 时收到后退指令，或者由于动能不足不足以前进，可以触发 **FB** (Front to Back) 动作，利用重力势能顺势荡回上一个横杆并重新进入 `Zero` 或 `Back` 状态。
