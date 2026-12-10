# Robust Trajectory Tracking of a TurtleBot3 Burger

### Kanayama outer loop, fast nonsingular terminal sliding mode inner loop, and a disturbance observer extension

**Group 5A, robotics, 5th year. Real robot experiments, November to December 2026.**

> **Main reference.** H. Xie, J. Zheng, R. Chai and H. T. Nguyen, **"Robust tracking control of a differential drive wheeled mobile robot using fast nonsingular terminal sliding mode"**, *Computers & Electrical Engineering*, vol. 96, article 107488, 2021.

This README is our project report. It describes the method we implemented, the experiments we ran on a real TurtleBot3 Burger, the results, and the limits of what we can claim. The French lab notebook that records the day by day work is kept in [docs/LAB_NOTEBOOK_FR.md](docs/LAB_NOTEBOOK_FR.md).

## Contents

1. [Abstract](#1-abstract)
2. [Introduction](#2-introduction)
3. [Main reference and our contribution](#3-main-reference-and-our-contribution)
4. [System description](#4-system-description)
5. [Control design](#5-control-design)
6. [Experimental protocol](#6-experimental-protocol)
7. [Results](#7-results)
8. [Demonstration videos](#8-demonstration-videos)
9. [Discussion](#9-discussion)
10. [Conclusion](#10-conclusion)
11. [References](#11-references)
12. [Appendix A: reproducing the experiments](#appendix-a-reproducing-the-experiments)
13. [Appendix B: repository layout](#appendix-b-repository-layout)
14. [Appendix C: main parameters of the control node](#appendix-c-main-parameters-of-the-control-node)
15. [Appendix D: safety rules](#appendix-d-safety-rules)

## 1. Abstract

We study robust trajectory tracking for a differential drive robot subject to disturbances that the controller does not know in advance. Our controller has two levels. An outer kinematic loop, the law of Kanayama, turns the pose error into velocity commands. An inner loop makes the robot follow these velocities in spite of disturbances. For the inner loop we adapted the fast nonsingular terminal sliding mode (FNTSM) law of Xie et al. (2021) to a robot that is commanded in velocity rather than in voltage, and we added a disturbance observer, which is an extension that the article does not contain.

We tested three configurations on a real TurtleBot3 Burger running ROS 2 Humble: no inner loop, FNTSM, and FNTSM with the observer. The disturbances were software shocks on the angular velocity, a blower held by hand, foot pushes, and a start offset of 10 cm. With three repeated runs on the circle, the mean position error under repeated shocks falls from 20.7 mm without inner loop to 15.2 mm with FNTSM and 10.1 mm with FNTSM and the observer, and every one of the three paired comparisons goes in the same direction. A first campaign of 60 runs shows that the observer cancels the velocity deviation caused by a constant disturbance, which the sliding term only reduces by about 40 percent. The price of the observer is a more active command. Our position measure comes from the robot odometry, which understates the true error, so we base our conclusions on the ranking of the configurations and on the velocity deviation.

| Result | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Repeated shocks, circle, mean position error, 3 runs each | 20.7 mm | 15.2 mm | 10.1 mm |
| Constant gain loss of 20 percent on the angular axis, 5 runs each | 29.6 mm | 14.8 mm | 1.9 mm |
| Velocity deviation under that gain loss | -0.107 rad/s | -0.063 rad/s | -0.001 rad/s |

After a first demonstration, we repeated the experiments with a trajectory twice as large and with the robot starting 14 cm away from the reference in every case (sections 6.5 and 7.7). These are single runs. The mean position error under repeated shocks is 19.3, 15.4 and 10.0 mm on the circle, and 29.4, 22.5 and 15.3 mm on the figure-eight, for the three configurations in the same order, so the ranking is the same as before.

## 2. Introduction

A mobile robot that follows a path in a laboratory is easy to control. A robot that follows the same path while it is pushed, blown on, or started away from its path is a different problem, because the controller must reject disturbances that it cannot predict. Sliding mode control is a classical answer to this problem. The article that our supervisor assigned to us proposes a fast nonsingular terminal sliding mode law for the inner velocity loop of a differential drive robot, combined with the kinematic law of Kanayama for the outer loop.

Our goals were the following.

1. Reproduce the structure of the article on a real robot, not only in simulation.
2. Identify what must be changed when the robot is commanded in velocity, as the TurtleBot3 is, instead of in voltage.
3. Measure honestly what each building block brings, by comparing configurations in which blocks are added one at a time.
4. Test the controller against disturbances that are random, independent of the controller, and applied several times along one lap, as our supervisor required.

Our contributions are the following.

- A working implementation of the two loop structure on the real robot, with the same Python classes used on the robot and in the simulators.
- An adaptation of the FNTSM law to a first order plant with a delay, with the reasons for each change.
- A disturbance observer added to the inner loop, which is not part of the article, and an ablation that separates its effect from the effect of the sliding term.
- An experimental protocol with randomized order, a robot that is put back on its mark before every run, an automatic check of the radio link before each run, and a diagnostic of the instant at which the wheels start to move.
- A clear statement of the limits of our measurements.

## 3. Main reference and our contribution

The article by Xie et al. [1] considers a differential drive robot whose wheels are driven by voltages. It uses a two level structure: an outer kinematic loop that follows the law of Kanayama et al. [2], and an inner loop based on a fast nonsingular terminal sliding mode (FNTSM) surface. According to its abstract, the inner loop rejects disturbances such as an added load or a shock on the wheels, and converges in finite time. The article compares its inner loop with a nonsingular terminal sliding mode (NTSM) controller. The abstract does not mention a disturbance observer.

The table below shows what we kept, what we changed and what we added.

| Element | Article | Our work |
|-|-|-|
| Outer loop | Kanayama law | Kept, with other gains and a start phase that we describe in section 5.1 |
| Plant model | Second order, voltage input | First order with delay, velocity input, identified on the robot |
| FNTSM surface | $s=e+\lambda\,\mathrm{sig}(\dot e)^{\gamma}$ | Reduced to $s=e$, because the relative degree is one |
| Reaching law | Linear term and fractional power term | Kept |
| Disturbance observer | Not used | Added, as an extension |
| Comparison with NTSM | Central result of the article | Not implemented |
| Disturbances | Added load, square shock of 0.2 s | Software shocks, blower, foot pushes, start offset |

We state clearly that the observer is our addition and not the method of the article. We also state that we did not reproduce the comparison with the NTSM controller, which is the central result of the article.

## 4. System description

### 4.1 Robot and software

The robot is a TurtleBot3 Burger with a Raspberry Pi on board and a wheel separation $L=0.160$ m. We use ROS 2 Humble and the package `turtlebot3_node` 2.3.3. The controller reads the pose and the velocity from `/odom` at about 20 Hz and publishes `geometry_msgs/Twist` messages on `/cmd_vel` at 20 Hz. The control node runs on a laboratory PC that communicates with the robot over Wi-Fi, in a dedicated ROS domain (47), because the default domain is shared with other robots.

### 4.2 Kinematics

The robot is modelled as a unicycle with linear velocity $v$ and angular velocity $\omega$.

$$\dot x = v\cos\varphi,\qquad \dot y = v\sin\varphi,\qquad \dot\varphi=\omega \tag{1}$$

The wheel speeds follow from the two velocities. The wheels cannot exceed about 0.197 m/s, so the commands are limited to a margin below that value.

$$v_R = v+\omega\frac{L}{2},\qquad v_L = v-\omega\frac{L}{2},\qquad \lvert v\rvert+\lvert\omega\rvert\frac{L}{2}\le 0.20\ \text{m/s} \tag{2}$$

When the limit is reached, we scale $v$ and $\omega$ by the same factor, so that the curvature $\omega/v$ is preserved.

### 4.3 Identified actuator model

We identified the robot with step commands on each axis. Each axis behaves as a first order system with a delay, where $y$ is the measured velocity, $u$ the command and $d$ a disturbance expressed at the input.

$$\tau\,\dot y(t)=K\,u(t-t_d)-y(t)+d(t) \tag{3}$$

| Axis | Gain $K$ | Time constant $\tau$ | Equivalent delay $t_d+\tau$ |
|-|-|-|-|
| Linear | 0.997 | 0.06 s | about 165 ms |
| Angular | 0.947 | 0.09 s | about 130 ms |

Two properties of the real robot shaped our design. First, the velocity read from `/odom` is very noisy, with excursions of about 22 percent, so we filter it with a mean over three samples and we never differentiate it. Second, the robot truncates every command toward zero to a multiple of 0.01, for example 0.129 m/s becomes 0.12 m/s. We compensate this with a quantizer in the control chain, which removed a bias of 6 percent in the linear velocity.

### 4.4 Validation of the odometry

All our position errors come from the odometry, so we checked it on the ground. After three laps the odometry reported a closure gap of 23.9 mm, and we measured about 22 mm. On a straight line the odometry gave 0.593 m for a measured 0.596 m, a ratio of 1.005. The error measured in the odometry frame therefore matches reality to within 0.5 percent of scale. What we did not measure is the age of the pose in `/odom`. We assume 40 ms and we show the effect of 0 and 80 ms in section 7.

### 4.5 Simulator

We built a simulator of the identified robot and checked it on 5 step responses and on six real situations. The simulated mean error is within 1.5 mm of the real one in all six situations, but it is less reliable for error peaks. A digital twin runs the real control node on the identified model and was used to predict experiments before we ran them.

## 5. Control design

![Control chain](docs/figures/fig_control_chain.png)

### 5.1 Reference trajectories and outer loop

We use two reference trajectories. The circle has radius $R=0.30$ m and is driven at $v_{ref}=0.12$ m/s, which takes 15.7 s per lap. The figure-eight is a Gerono lemniscate with $a=0.4$ m and $W=0.2$ rad/s, which takes 31.4 s per pass. It is rotated so that it starts along the heading of the robot, and its path crosses itself once.

$$x_r=c_x+R\cos(a_0+\omega_0 t),\quad y_r=c_y+R\sin(a_0+\omega_0 t),\quad \omega_0=\frac{v_{ref}}{R} \tag{4}$$

$$x_r=a\sin(Wt),\quad y_r=\frac{a}{2}\sin(2Wt),\quad v_r=\sqrt{\dot x_r^2+\dot y_r^2},\quad \omega_r=\frac{\dot x_r\ddot y_r-\ddot x_r\dot y_r}{\dot x_r^2+\dot y_r^2} \tag{5}$$

Equation (4) is the circle and equation (5) the figure-eight before its rotation. We chose the speeds so that the outer wheel keeps a reserve below the limit of equation (2). With $v_{ref}=0.15$ m/s on the circle the reserve falls below 0.01 m/s and the error reaches 66 mm whatever the controller does.

![Reference trajectories](docs/figures/fig_trajectories.png)

Each run starts with the trajectory anchored on the pose of the robot, so we put the robot on its mark and start the run. The tracking error is expressed in the robot frame.

$$\begin{pmatrix}x_e\\y_e\\\varphi_e\end{pmatrix}=\begin{pmatrix}\cos\varphi&\sin\varphi&0\\-\sin\varphi&\cos\varphi&0\\0&0&1\end{pmatrix}\begin{pmatrix}x_r-x\\y_r-y\\\varphi_r-\varphi\end{pmatrix} \tag{6}$$

The outer loop is the law of Kanayama et al. [2], which corresponds to equations 49 and 53 of the main reference.

$$\boxed{\;v_d=k_x\,x_e+v_r\cos\varphi_e,\qquad \omega_d=\omega_r+v_r\left(k_y\,y_e+k_\varphi\sin\varphi_e\right)\;} \tag{7}$$

The article uses $k_x=1.7$, $k_y=1.7$ and $k_\varphi=1.5$. We use $k_x=1.7$ and raise the other two to $k_y=100$ and $k_\varphi=15$. The reason is the requirement that the robot must come back to its path between two disturbances. If the inner loop follows its commands perfectly, we can linearize the lateral error around $y_e=\varphi_e=0$ and obtain a second order system.

$$\ddot y_e+v_r k_\varphi\,\dot y_e+v_r^2k_y\,y_e=0 \tag{8}$$

At $v_r=0.12$ m/s, the original gains $k_y=30$ and $k_\varphi=6$ give poles at $-0.36\pm0.55j$, a time constant of 2.8 s, which is too slow when a shock arrives every 4 s. The gains $k_y=100$ and $k_\varphi=15$ give poles at $-0.90\pm0.79j$, a time constant of 1.1 s and a damping ratio of 0.75. On the real robot, the mean error under repeated shocks was 2.5 to 3.3 times lower with the higher gains (section 7.3).

### 5.2 Inner loop of the article

The article models each axis of the robot as a second order system driven by a voltage $u$, with mass $m$ and gains $\alpha$, $\beta$, $\zeta$, and defines the tracking error $e=v-v_d$.

$$m\ddot v=\alpha u-\beta\dot v-\zeta v+d,\qquad s=e+\lambda\,\mathrm{sig}(\dot e)^{\gamma},\quad 1<\gamma<2 \tag{9}$$

Here $\mathrm{sig}(x)^q=\lvert x\rvert^q\,\mathrm{sign}(x)$. The control is the sum of an equivalent term $u_{eq}$ that inverts the nominal model and a robust term $u_r$ with a linear part and a fractional power part.

$$u=u_{eq}+u_r,\qquad u_r=-m\left(k_1 s+k_2\,\mathrm{sig}(s)^{\rho}\right),\quad 0<\rho<1 \tag{10}$$

### 5.3 Our adaptation to a robot commanded in velocity

On the TurtleBot3 the command is a velocity, and the plant of equation (3) has relative degree one. The derivative $\dot e$ therefore contains the command $u$ itself, and the surface of equation (9) would create an algebraic loop. We reduce the order of the surface and keep the reaching law of the article.

$$s=e=y-v_d \tag{11}$$

$$u_{eq}=\frac{v_d+\tau\,\dot v_d}{K},\qquad u_r=-\frac{\tau}{K}\left(k_1\,e+k_2\,\mathrm{sig}_\delta(e)^{\rho}\right) \tag{12}$$

We use $\rho=0.8$, $k_1=5$ and $k_2=1.0$. The function $\mathrm{sig}_\delta$ replaces the power law by a straight line for $\lvert e\rvert<\delta$ with $\delta=0.01$, the quantization step, so that the command stays continuous. The derivative $\dot v_d$ comes from the outer loop and is low-pass filtered, with a time constant of 0.3 s for this term and 0.2 s for the correction. These two filters are our additions. Without them, the noise of the pose is amplified by the inner loop and the command becomes agitated, and with them the agitation of the angular command was divided by 2 in the nominal case and by 4.6 under a gain loss, with the same rejection.

With an exact model, the closed loop of equations (11) and (12) obeys the reaching law of the article, which converges in finite time.

$$\dot e=-k_1 e-k_2\,\mathrm{sig}(e)^{\rho} \tag{13}$$

On the real robot this property cannot be used. With a delay of 0.15 s and a command resolution of 0.01, the law behaves as a proportional correction of gain $\tau k_1$, between 0.3 and 0.45, which is below one. It rejects only a fraction of a constant disturbance.

$$\frac{e_{with}}{e_{without}}=\frac{1}{1+\tau\left(k_1+k_2\lvert e\rvert^{\rho-1}\right)} \tag{14}$$

Equation (14) predicts a ratio of 0.62 on the angular axis and 0.70 on the linear axis. We measured 0.61 and 0.67. This is the limit of our adaptation: it reduces the error under a lasting disturbance without cancelling it.

### 5.4 Disturbance observer

Because the sliding term acts as a proportional correction, it cannot cancel a constant disturbance. We therefore added a disturbance observer. The identified nominal model $P_n$ of equation (3) is driven by the command that the controller has itself sent, before any disturbance is added. The difference between the measured velocity and the model output, divided by the gain and filtered, estimates the disturbance equivalent at the input.

$$\hat y=P_n\,u_{sent},\qquad \hat d=\mathrm{sat}_{d_{max}}\!\left(Q(s)\,\frac{y-\hat y}{K}\right),\qquad Q(s)=\frac{1}{\tau_q s+1} \tag{15}$$

$$\boxed{\;u=u_{eq}+u_r-\hat d\;} \tag{16}$$

We use $\tau_q=0.3$ s. The estimate is bounded by $d_{max}=0.30$ rad/s on the angular axis and 0.06 m/s on the linear axis, and it is set to zero during the first 0.5 s after the start, while the model and the robot have not yet settled. In steady state the estimate equals the disturbance and the static error vanishes, which is an implicit integral action. The estimate cannot reject a disturbance shorter than its own reaction time, about $\tau_q$ plus the delay of the robot.

The node can run five variants, selected by the parameter `inner_loop`: none, `ff` (model inversion only), `fntsm`, `dob` (model inversion and observer) and `fntsm_dob`. In this report we use the three configurations that matter for the argument: no inner loop, FNTSM, and FNTSM with the observer. In simulation, the model inversion alone explains the gain in the nominal case, the sliding term rejects part of a lasting disturbance, and the observer cancels it.

### 5.5 Final command and equation index

After the inner loop the command is limited by equation (2) and quantized to multiples of 0.01, then published on `/cmd_vel`. The table recalls where each equation is implemented.

| Equation | Role | Implementation |
|-|-|-|
| (1), (2) | Unicycle, wheel limit | `Tracker._sat` in `tracking_core.py` |
| (3) | Identified plant | `robot_model_sim.py`, `AxisDOB` in `inner_loop.py` |
| (4), (5) | Reference trajectories | `Circle`, `Eight` in `tracking_core.py` |
| (6), (7) | Pose error and Kanayama law | `Tracker.kanayama` in `tracking_core.py` |
| (11), (12) | Adapted FNTSM inner loop | `AxisFNTSM.step` in `inner_loop.py` |
| (15), (16) | Observer and final command | `AxisDOB` and `InnerLoop` in `inner_loop.py` |
| (20) | Scale factor of the trajectories | `ECHELLE` in `run_campagne.sh`, `a`, `W` and `radius` of the node |

## 6. Experimental protocol

### 6.1 Configurations and disturbances

We compare three configurations: **no inner loop** (the outer loop alone), **FNTSM**, and **FNTSM with observer**. We apply five kinds of disturbance.

| Disturbance | Description | What the controller knows |
|-|-|-|
| None | Nominal tracking | Nothing to know |
| Software shocks | $+1.0$ rad/s added to the angular command for 1 s, every 4 s from 5 s. This gives 3 shocks on the circle and 7 on the figure-eight | The node injects them after the control law, so the control law never sees the schedule |
| Blower | A Makita blower held by hand, with gusts at free and irregular instants | Nothing. The node only opens a time window and applies nothing |
| Foot pushes | 4 to 6 pushes with the foot at free instants, never two within 2 s | Nothing. Same mechanism as the blower |
| Start offset | The robot starts 10 cm ahead and 10 cm to the left of the trajectory, about 14 cm away | Nothing. It must join the path |

Our supervisor asked that the disturbances be random, independent of the controller, and applied several times during one lap or one pass. The blower and the pushes satisfy this fully. The software shocks are regular in time, so an observer of the experiment could predict them, but the controller cannot, because they are added after the control law and the node does not use their schedule. We keep them because they are repeatable, which makes the comparison between configurations possible. Section 6.5 describes the second protocol, in which the start offset applies to every case and the trajectory is larger.

### 6.2 Procedure

Each run lasts one lap on the circle (15.7 s) or one pass on the figure-eight (31.4 s). Runs are grouped in blocks. In each block every configuration is run once, in random order, and the robot is put back on its mark before every run. Before each run the campaign script checks that `/odom` arrives at 18 Hz or more with no gap longer than 0.15 s. Since 8 December the control node also waits until `/cmd_vel` has a matched subscriber before it sends the first command. After each series we check the instant at which the wheels start to move. For the filmed demonstration runs we used a fixed order of the configurations, so that the clips follow a predictable sequence.

### 6.3 Metrics

All errors are computed from the position in `/odom`. We use two definitions, and we never mix them in a table or a figure.

The **point error** is the distance to the reference point at the same instant. It is the quantity used in the tables.

$$e_p(t)=\left\lVert\,\big(x(t),y(t)\big)-\big(x_r(t),y_r(t)\big)\right\rVert \tag{17}$$

The **curve error** is the distance to the reference curve, searched in a window of $\pm 3$ s around the current instant, so that the nearest point cannot jump to the other branch at the crossing of the figure-eight. It is the quantity used in the figures.

$$d_c(t)=\min_{|\theta-t|\le 3\,\mathrm{s}}\left\lVert\,\big(x(t),y(t)\big)-\big(x_r(\theta),y_r(\theta)\big)\right\rVert \tag{18}$$

We report means over the part of the run after 5 s, which is when disturbances start. We also report the **velocity deviation** caused by the disturbance, in rad/s for the angular axis and m/s for the linear axis. It does not depend on the age of the pose. The **agitation** of the command is the mean absolute change of the angular command from one step to the next.

$$a_w=\frac{1}{N}\sum_{k=1}^{N}\left\lvert\omega_{cmd}(k)-\omega_{cmd}(k-1)\right\rvert \tag{19}$$

The position in `/odom` is older than the real position, and we assume an age of 40 ms. We show the effect of 0 and 80 ms. If a conclusion changes with the assumed age, it is fragile, and only the velocity deviation is then reliable.

### 6.4 Statistics

We report the mean, the standard deviation and a 95 percent confidence interval of the mean (Student), and we compare configurations by paired differences within a block. With three or five blocks these intervals are wide, so we state the number of runs next to every result.

### 6.5 Second protocol, after the first demonstration

After the first demonstration, our supervisor asked for three changes. First, the robot must always start away from its reference trajectory, in every case. The start on the path stays as an additional case of our own. Second, the reference trajectory must be larger, because at the first size the correction of the error and the applied disturbance were hard to evaluate. We keep the first size as a comparison. Third, the plots must show the applied disturbance and the estimated disturbance at the same time, so that we can compare them qualitatively.

We apply a scale factor $s$ to both trajectories. The reference speed does not change, so a lap or a pass lasts $s$ times longer. The first size is $s=1$, and the second protocol uses $s=2$.

$$\boxed{\;R=0.30\,s,\qquad a=0.40\,s,\qquad W=\frac{0.20}{s}\;} \tag{20}$$

At $s=2$ the circle has a radius of 0.60 m and a lap lasts 31.4 s. The figure-eight has $a=0.80$ m and a pass lasts 62.8 s. The robot needs a free area of 1.8 m by 1.8 m on the circle and 2.0 m by 2.0 m on the figure-eight. The start offset of 10 cm ahead and 10 cm to the left, about 14 cm, lies outside the surface bounded by the trajectory for both shapes. We checked this numerically for $s$ equal to 1, 1.5, 2 and 3.

Each shape is run with four cases and the three configurations, one run each, which gives 12 runs per shape and 24 in total. The gains are $k_y=100$ and $k_\varphi=15$, as before.

| Case | Disturbance | Window of the measure |
|-|-|-|
| Start offset | None | From 8 s, after the robot has joined the path |
| Start offset and shocks | $+1.0$ rad/s on the angular command for 1 s every 4 s from 12 s. This gives 5 shocks on the circle and 13 on the figure-eight | From 12 s to the end |
| Start offset and pushes | Foot pushes at free instants, never two within 2 s, from 12 s to 4 s before the end | From 12 s to the end |
| Start offset and blower | Makita blower at 0.10 m, gusts of 0.5 to 2 s at free instants, same window as the pushes | From 12 s to the end |

The shocks start at 12 s so that the catch-up from the start offset is over when the first shock arrives. At the first size the three configurations joined the path in 2.5 to 3.2 s (section 7.6), and we did not measure the catch-up time at the larger size. The wheel limit of equation (2) scales both velocities, so a shock requested at $+1.0$ rad/s reaches the wheels with a smaller amplitude. We measure the velocity deviation to know what the robot really received.

## 7. Results

### 7.1 Effect of the inner loop on single runs

On a circle with a constant gain loss of 20 percent on the angular axis, the inner loop halves the error. The simulator had predicted 24.4 mm to 11.6 mm.

| Situation | No inner loop | Inner loop with filters | Variation | Simulation |
|-|-|-|-|-|
| Nominal | 5.7 mm | 1.8 mm | -68 % | 6.1 to 1.7 |
| Angular bias of +0.06 rad/s | 6.8 mm | 5.0 mm | -26 % | 7.2 to 4.4 |
| Angular shock of 0.3 rad/s for 0.6 s | 5.9 mm | 2.3 mm | -61 % | 6.4 to 2.3 |
| Linear gain $\times 0.8$ | 14.9 mm | 10.1 mm | -32 % | 14.5 to 9.9 |
| Angular gain $\times 0.8$ | 23.1 mm | 11.4 mm | -51 % | 24.5 to 11.8 |
| Figure-eight, nominal | 8.1 mm | 2.6 mm | -68 % | 8.5 to 2.5 |

These are single runs. Part of the gain in the nominal case, the shock case and the figure-eight is an artefact of the old pose, because the controller reduces the error that it sees and not the real error. The simulator gives a real error of 8.6 to 3.6 mm (-58 percent) on the figure-eight instead of the -68 percent read in the logs. A short shock of 0.6 s is not rejected: the velocity deviation during the shock falls by only 15 percent in simulation and is not reduced on the robot, because the shock is shorter than the reaction time of the loop. The lower position error in that case comes from the background effect of the loop and must not be presented as a rejection of the shock.

### 7.2 First campaign: 60 runs, lasting disturbances

We ran four cases and three configurations in 5 blocks, in random order, which makes 60 runs. The disturbances, applied in a window that starts at 10 s, were a bias of +0.06 rad/s on the angular command, a gain of 0.8 on the angular command and a gain of 0.8 on the linear command. Values are the mean and the half width of the 95 percent confidence interval, with $n=5$.

| Case | Configuration | Velocity deviation | Logged error (mm) |
|-|-|-|-|
| Nominal | No inner loop | none | 6.9 ± 1.9 |
| | FNTSM | none | 2.0 ± 0.9 |
| | FNTSM and observer | none | 1.8 ± 1.3 |
| Angular bias +0.06 rad/s | No inner loop | +0.060 ± 0.005 | 8.2 ± 1.5 |
| | FNTSM | +0.036 ± 0.001 | 8.1 ± 0.9 |
| | FNTSM and observer | +0.001 ± 0.002 | 2.0 ± 0.7 |
| Angular gain $\times 0.8$ | No inner loop | -0.107 ± 0.002 | 29.6 ± 2.2 |
| | FNTSM | -0.063 ± 0.002 | 14.8 ± 0.9 |
| | FNTSM and observer | -0.001 ± 0.002 | 1.9 ± 0.9 |
| Linear gain $\times 0.8$ | No inner loop | -0.029 ± 0.000 | 17.5 ± 0.4 |
| | FNTSM | -0.020 ± 0.000 | 13.0 ± 0.2 |
| | FNTSM and observer | -0.001 ± 0.000 | 2.0 ± 1.1 |

Four findings follow.

1. **The sliding term reduces the velocity deviation by about 40 percent.** The reduction is 41 percent for the angular gain, 31 percent for the linear gain and 40 percent for the bias, with a confidence interval that excludes zero in the three cases. In position the gain is clear for the two gain losses, but there is none for the constant bias (a difference of 0.0 ± 2.4 mm). A sliding term that acts as a proportional correction cannot reject a constant bias.
2. **The observer cancels the velocity deviation.** Compared with FNTSM, it removes 95 percent of the deviation for the bias, 98 percent for the angular gain and 97 percent for the linear gain, with 5 pairs out of 5 in the same direction. Its estimates match the measured deviations: -0.110 against -0.107 rad/s for the angular gain, and -0.030 against -0.029 m/s for the linear gain.
3. **The observer does not degrade the nominal case.** The difference in error is -0.1 ± 1.7 mm.
4. **The position error depends on the assumed age of the pose.** The ranking is robust for the angular gain and the bias. It is not robust in the nominal case, where the three configurations are equal at 80 ms, nor for the linear gain. Only the velocity deviation is independent of the age, and our conclusions rest on it.

The observer makes the command more active. The mean agitation of the angular command is 0.004 to 0.005 rad/s per step without inner loop, 0.007 to 0.009 with FNTSM, and 0.0098 to 0.0105 with FNTSM and observer.

Two runs of this campaign were removed and repeated. In two runs without inner loop, the robot had been lifted by hand during the campaign (stated by the team), and in one of them `/odom` froze for 28 s while the node kept sending commands. Both runs were removed for this documented cause and not for their result, and they were repeated. The original logs are kept. This incident led us to add a watchdog that stops the robot when `/odom` no longer changes for 1 s.

### 7.3 Repeated shocks and the outer loop gains

Our supervisor observed that the robot did not return to its path between two shocks, even with FNTSM. The linearization of equation (8) explains it: with $k_y=30$ and $k_\varphi=6$ the time constant of the outer loop is 2.8 s. Raising the gains to 100 and 15 gave the following mean errors on single runs, in millimetres.

| Run | Gains 30 and 6 | Gains 100 and 15 |
|-|-|-|
| Circle, no inner loop | 44.4 | 17.7 |
| Circle, FNTSM and observer | 21.0 | 8.2 |
| Figure-eight, FNTSM and observer | 37.1 | 11.2 |

The digital twin had predicted 19.2, 8.2 and 11.0 mm at the higher gains. We then counted the shocks after which the error returns below 10 mm and stays there until the next shock.

| Run | Gains 30 and 6 | Gains 100 and 15 |
|-|-|-|
| Circle, no inner loop | 0 of 10 | 10 of 10 |
| Circle, FNTSM and observer | 3 of 10 | 10 of 10, in 1.1 s |
| Figure-eight, no inner loop | 0 of 14 | 4 of 14 |
| Figure-eight, FNTSM and observer | 0 of 14 | 14 of 14, in 2.0 s |

The inner loop divides the peak by about two, and the outer loop gains decide the return. On the figure-eight, the higher gains alone are not enough without an inner loop (4 returns out of 14). Two 24 run campaigns with four configurations (no inner loop, FNTSM, observer alone, FNTSM and observer) at the higher gains gave the same ordering, with the combination best in every case.

| Mean logged error (mm) | No inner loop | FNTSM | Observer alone | FNTSM and observer |
|-|-|-|-|-|
| Circle, shocks of 1.0 rad/s | 19.4 | 14.2 | 12.2 | 9.3 |
| Circle, shocks of 0.6 rad/s | 11.8 | 9.8 | 7.0 | 4.2 |
| Figure-eight, shocks of 1.0 rad/s | 26.7 | 20.4 | 17.6 | 12.5 |
| Figure-eight, shocks of 0.6 rad/s | 16.9 | 11.1 | 8.4 | 5.0 |

### 7.4 Final demonstration: repeated shocks, one lap per run

For the final demonstration we ran one lap or one pass per run, with $k_y=100$ and $k_\varphi=15$. On the circle we ran three blocks of the three configurations under the shocks of 1.0 rad/s, which gives three runs per configuration.

| Circle, 3 shocks per run, 3 runs each | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Point error, mean ± CI (mm) | 20.7 ± 2.1 | 15.2 ± 0.3 | 10.1 ± 0.8 |
| Same, pose age of 40 ms (mm) | 21.3 | 16.7 | 11.8 |
| Same, pose age of 80 ms (mm) | 23.1 | 19.2 | 15.0 |
| Velocity deviation (rad/s) | +0.888 | +0.725 | +0.576 |
| Agitation of the angular command (rad/s per step) | 0.0288 | 0.0383 | 0.0544 |

The paired comparisons go in the same direction in 3 pairs out of 3, and the confidence interval excludes zero at the assumed age of 0 and 40 ms. At 80 ms the percentages are computed on the means.

| Paired variation of the point error | Age 0 ms | Age 40 ms | Age 80 ms |
|-|-|-|-|
| FNTSM against no inner loop | -26 % | -22 % | -17 % |
| FNTSM and observer against no inner loop | -51 % | -45 % | -35 % |
| FNTSM and observer against FNTSM | -34 % | -29 % | -22 % |

The ranking is the same for every assumed age.

On the figure-eight we ran one pass per configuration in six cases, which makes 18 runs. All 18 were valid, none had a late start of the wheels, and each shock run received its 7 shocks. These are single runs, so the tables below illustrate the behaviour and are not statistics. The first table gives the mean point error of equation (17) for an assumed pose age of 0, 40 and 80 ms. The errors are measured after the start transient: after 5 s for the shocks and the blower, after 8 s for the start offset alone, and from 12 s for the start offset with pushes or blower.

| Mean point error (mm), age 0 / 40 / 80 ms | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Nominal | 3.6 / 4.2 / 6.4 | 1.2 / 3.0 / 6.0 | 1.0 / 3.1 / 6.0 |
| Shocks | 27.2 / 27.3 / 27.7 | 21.3 / 21.4 / 22.1 | 13.2 / 13.6 / 14.8 |
| Start offset | 3.2 / 3.9 / 6.2 | 1.2 / 3.1 / 6.1 | 1.0 / 3.1 / 6.2 |
| Start offset and pushes | 8.3 / 8.5 / 10.0 | 5.8 / 6.5 / 8.6 | 2.6 / 4.1 / 6.9 |
| Blower | 5.4 / 5.8 / 7.6 | 4.7 / 5.8 / 8.2 | 1.5 / 3.3 / 6.1 |
| Start offset and blower | 10.8 / 11.2 / 12.6 | 8.3 / 9.2 / 11.0 | 1.7 / 3.3 / 6.3 |

Three observations follow. Under the shocks and the pushes the ranking is the same at every assumed age, with the observer first, and the velocity deviation confirms it: +0.847, +0.728 and +0.571 rad/s for the shocks, and -0.093, -0.046 and +0.008 rad/s for the pushes. Without disturbance, the nominal case and the start offset alone give equal errors at 80 ms (6.0 to 6.4 mm), so we draw no ranking from them. In the blower runs the observer run has the smallest error, but the estimated disturbance in those runs is small (a mean of +0.058 rad/s on the figure-eight and +0.023 rad/s with the start offset), and the force of the blower was not measured, so the three runs did not receive the same disturbance. For the same reason, FNTSM changes places with the configuration without inner loop at 80 ms in the blower case, and we do not rank the blower runs.

| Agitation of the angular command (rad/s per step) | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Nominal | 0.0081 | 0.0090 | 0.0113 |
| Shocks | 0.0229 | 0.0292 | 0.0436 |
| Start offset | 0.0093 | 0.0105 | 0.0128 |
| Start offset and pushes | 0.0160 | 0.0205 | 0.0288 |
| Blower | 0.0138 | 0.0141 | 0.0259 |
| Start offset and blower | 0.0116 | 0.0197 | 0.0200 |

The observer has the highest agitation in every case, or the same as FNTSM in the last row, and it is 1.4 to 1.9 times that of the configuration without inner loop. The figures below use the curve error of equation (18) and show one run per configuration.

![Circle, software shocks](docs/demo/fig_demo_cercle_chocs_fort_en.png)

On the circle, the curve error after 5 s has a mean and a maximum of 19.2 and 45.1 mm without inner loop, 14.5 and 32.5 mm with FNTSM, and 8.6 and 21.7 mm with FNTSM and observer.

![Figure-eight, software shocks](docs/demo/fig_demo_huit_chocs_fort_en.png)

On the figure-eight, the same measure gives means and maxima of 25.1 and 49.0 mm, 20.3 and 36.5 mm, and 12.7 and 25.3 mm. The inner loops reduce the peak after each shock, and the observer gives the smallest peaks.

### 7.5 What the observer sees, and its limit

![Observer estimate on the circle](docs/demo/fig_demo_cercle_chocs_fort_observateur_en.png)

The observer follows each shock, but its estimate saturates at 0.30 rad/s while the shock is 1.0 rad/s. The estimate therefore covers at most 30 percent of the shocks we apply, and the improvement we measure is obtained with a saturated estimate. We did not test a higher bound. The figure also shows the estimate returning towards zero between shocks, which is the behaviour expected from the filter of equation (15).

Section 7.7 shows, at the larger size, the applied disturbance and the estimate on the same plot.

### 7.6 Blower, foot pushes and start offset

**Start offset with foot pushes.** We ran 30 runs on the figure-eight, with a start offset of 10 cm (5 blocks, two cases, three configurations). In the first single runs without pushes, the three configurations joined the path in 2.5 to 3.2 s. During the push window, from 12 s to 28 s, the results are the following.

| Mean over 5 blocks | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Mean error in the push window, without pushes (mm) | 2.9 | 0.8 | 0.5 |
| Mean error in the push window, with pushes (mm) | 4.3 | 2.6 | 1.8 |
| Maximum error in the push window, with pushes (mm) | 12.8 | 8.3 | 6.7 |
| Pushes after which the error returns below 10 mm | 20 of 23 | 23 of 23 | 28 of 28 |

We can state that FNTSM with observer is better than no inner loop (4 blocks out of 5, even though it received the largest dose of pushes). We cannot state that it is better than FNTSM alone (3 blocks out of 5), and the advantage of FNTSM over no inner loop is of the order of the difference that already exists without pushes. Pushes by hand are not repeatable, which limits what this series can prove.

**Blower.** On the circle, gusts at free instants gave means and maxima of the curve error of 7.5 and 21.9 mm without inner loop, 5.1 and 10.5 mm with FNTSM, and 3.0 and 8.2 mm with FNTSM and observer. These are single runs with 3, 4 and 3 gusts, and the force of the blower was not measured, so they illustrate the behaviour and do not rank the configurations. On the figure-eight with a start offset, the blower runs gave mean errors of 10.8, 8.3 and 1.7 mm. The observer run felt little of the blower, so the three runs did not receive the same disturbance and we do not rank them.

![Start offset and blower, observer estimate](docs/demo/fig_demo_huit_loin10_souffle_observateur_en.png)

### 7.7 Second protocol: larger trajectory, start always away from the reference

We ran the second protocol of section 6.5 on 10 December, at $s=2$, with 12 runs on the circle and 12 on the figure-eight. The analysis read all 24 runs. Each cell is a single run, so the tables describe what we observed and are not statistics. In the push runs on the figure-eight, the operator counted 15 pushes without inner loop and 13 with each of the two other configurations. In the blower runs on the figure-eight the operator counted 7 gusts in each run, and the blower was at 0.10 m.

The first table gives the mean point error of equation (17) for an assumed pose age of 0, 40 and 80 ms.

| Mean point error (mm), age 0 / 40 / 80 ms | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, start offset | 1.4 / 4.5 / 9.3 | 0.9 / 4.8 / 9.6 | 0.9 / 4.9 / 9.7 |
| Circle, start offset and shocks | 19.3 / 20.0 / 22.1 | 15.4 / 16.4 / 18.9 | 10.0 / 11.6 / 14.7 |
| Circle, start offset and pushes | 2.5 / 5.0 / 9.5 | 5.0 / 7.1 / 11.0 | 4.2 / 6.4 / 10.5 |
| Circle, start offset and blower | 2.3 / 5.3 / 9.8 | 1.3 / 4.9 / 9.6 | 2.2 / 5.0 / 9.6 |
| Figure-eight, start offset | 1.5 / 3.0 / 5.8 | 0.8 / 2.9 / 5.9 | 0.7 / 3.0 / 6.0 |
| Figure-eight, start offset and shocks | 29.4 / 29.4 / 29.9 | 22.5 / 22.7 / 23.5 | 15.3 / 15.7 / 16.7 |
| Figure-eight, start offset and pushes | 6.0 / 7.0 / 9.0 | 4.5 / 5.8 / 8.1 | 3.4 / 4.8 / 7.2 |
| Figure-eight, start offset and blower | 3.6 / 4.7 / 7.2 | 2.9 / 4.2 / 6.9 | 1.9 / 3.2 / 6.2 |

**Start offset alone.** Once the robot has joined the path, the three configurations give the same error within the measurement. At 40 ms the values lie between 4.5 and 4.9 mm on the circle and between 2.9 and 3.0 mm on the figure-eight. We draw no ranking from this case.

**Repeated shocks.** The ranking is the one of section 7.4 on both shapes and for every assumed age: FNTSM and observer first, FNTSM second, no inner loop last. The variations below are computed on the means of single runs.

| Variation of the point error under shocks | Circle, age 0 / 40 / 80 ms | Figure-eight, age 0 / 40 / 80 ms |
|-|-|-|
| FNTSM against no inner loop | -20 % / -18 % / -14 % | -23 % / -23 % / -21 % |
| FNTSM and observer against no inner loop | -48 % / -42 % / -33 % | -48 % / -47 % / -44 % |
| FNTSM and observer against FNTSM | -35 % / -29 % / -22 % | -32 % / -31 % / -29 % |

On the circle, the errors at the larger size and at age 0 (19.3, 15.4 and 10.0 mm) are close to those of section 7.4 at the first size (20.7, 15.2 and 10.1 mm). The two series are not identical, because the shocks now start at 12 s instead of 5 s and the lap has 5 shocks instead of 3, so we do not compare them further.

**Applied and estimated disturbance.** The velocity deviation is the mean of the measured angular velocity minus the velocity requested by the outer loop, taken over the instants of the shocks, after subtracting its mean value between 2 s and 12 s. The last line gives the mean estimate of the observer over the same instants.

| Over the instants of the shocks (rad/s) | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, velocity deviation | +0.919 | +0.768 | +0.644 |
| Figure-eight, velocity deviation | +0.856 | +0.719 | +0.601 |
| Circle, estimate of the observer | no observer | no observer | +0.187 |
| Figure-eight, estimate of the observer | no observer | no observer | +0.203 |

The requested shock is $+1.0$ rad/s and the deviation without inner loop is $+0.92$ and $+0.86$ rad/s, which is the part of the shock that passes the wheel limit. The mean estimate is $+0.19$ and $+0.20$ rad/s, which is about one fifth to one quarter of that deviation. This is consistent with the cap of 0.30 rad/s and with the time the estimate needs to rise during each shock of 1 s. The figures below draw the applied disturbance (the difference between the command sent and the command computed, in black), the requested level (dashed), the estimate used by the node (green) and the same estimate before the cap (dashed green), in the same unit.

![Circle, start offset and shocks](docs/demo_v2/fig_v2_cercle_loin10_chocs_en.png)

![Circle, applied and estimated disturbance](docs/demo_v2/fig_v2_cercle_loin10_chocs_observateur_en.png)

![Figure-eight, start offset and shocks](docs/demo_v2/fig_v2_huit_loin10_chocs_en.png)

![Figure-eight, applied and estimated disturbance](docs/demo_v2/fig_v2_huit_loin10_chocs_observateur_en.png)

**Pushes and blower.** The mean velocity deviation over the window is small for the pushes (between -0.030 and +0.047 rad/s) and for the blower (between -0.002 and +0.041 rad/s), and the mean estimate of the observer is between -0.014 and +0.028 rad/s. A push lasts a fraction of a second, so the mean over a window of 15 to 47 s is close to zero. The position errors do not give the same order on the two shapes. For the pushes, from the smallest error to the largest, the order is no inner loop, observer, FNTSM on the circle, and observer, FNTSM, no inner loop on the figure-eight. The force of the foot and of the blower is not measured and differs between runs. We therefore rank neither of these two cases.

**Cost of the observer.** The agitation of the angular command is the highest with the observer in all eight rows of the table below. It is 2.0 and 2.3 times that of the configuration without inner loop under the shocks, and up to 6.1 times under the pushes on the circle. The agitation is computed over the whole run, so it includes the catch-up from the start offset.

| Agitation of the angular command (rad/s per step) | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, start offset | 0.0053 | 0.0096 | 0.0201 |
| Circle, start offset and shocks | 0.0251 | 0.0375 | 0.0574 |
| Circle, start offset and pushes | 0.0079 | 0.0316 | 0.0482 |
| Circle, start offset and blower | 0.0064 | 0.0109 | 0.0227 |
| Figure-eight, start offset | 0.0031 | 0.0056 | 0.0083 |
| Figure-eight, start offset and shocks | 0.0227 | 0.0270 | 0.0465 |
| Figure-eight, start offset and pushes | 0.0071 | 0.0158 | 0.0329 |
| Figure-eight, start offset and blower | 0.0036 | 0.0062 | 0.0132 |

The odometric closing gap, which is the distance between the start and the stop position, is 158 to 177 mm in all 24 runs. This is expected, because the robot ends near the start point of the reference, which is 14 cm from the place where the robot started. We do not use this measure.

## 8. Demonstration videos

We filmed the runs with a phone, and we recorded the RViz screen, where the blue band is the reference trajectory and the red trace is the path of the robot. Each clip shows one run, with 6 s before the start and 3 s after the end. The clips are cut automatically from the start time of the phone recordings and the date of the logs, with an accuracy of about 3 s.

### 8.1 Animated previews

The animations below play by themselves in the page. Each case is seen by the phone (real robot, first row) and by the RViz screen (second row), without the inner loop on the left and with FNTSM and the observer on the right. The two views come from different recorders and may be shifted by about one second. The animations are reduced to 400 pixels wide and 6 images per second, and the full clips are linked in section 8.2.

**Circle without disturbance.** The robot follows the circle of radius 0.30 m and no disturbance is applied. The real robot clip without inner loop is pending, we still have to film it.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | pending | ![Real robot, circle without disturbance, FNTSM and observer](docs/gifs/cercle_nominal_fntsm_dob_phone.gif) |
| RViz | ![RViz, circle without disturbance, without inner loop](docs/gifs/cercle_nominal_sans_rviz.gif) | ![RViz, circle without disturbance, FNTSM and observer](docs/gifs/cercle_nominal_fntsm_dob_rviz.gif) |

**Figure-eight without disturbance.** The robot follows the figure-eight and no disturbance is applied.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | ![Real robot, figure-eight without disturbance, without inner loop](docs/gifs/huit_nominal_sans_phone.gif) | ![Real robot, figure-eight without disturbance, FNTSM and observer](docs/gifs/huit_nominal_fntsm_dob_phone.gif) |
| RViz | ![RViz, figure-eight without disturbance, without inner loop](docs/gifs/huit_nominal_sans_rviz.gif) | ![RViz, figure-eight without disturbance, FNTSM and observer](docs/gifs/huit_nominal_fntsm_dob_rviz.gif) |

**Figure-eight with shocks.** The software shock of 1.0 rad/s is applied for 1 s every 4 s.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | ![Real robot, figure-eight with shocks, without inner loop](docs/gifs/huit_chocs_fort_sans_phone.gif) | ![Real robot, figure-eight with shocks, FNTSM and observer](docs/gifs/huit_chocs_fort_fntsm_dob_phone.gif) |
| RViz | ![RViz, figure-eight with shocks, without inner loop](docs/gifs/huit_chocs_fort_sans_rviz.gif) | ![RViz, figure-eight with shocks, FNTSM and observer](docs/gifs/huit_chocs_fort_fntsm_dob_rviz.gif) |

**Figure-eight with start offset.** The robot starts about 14 cm away from the reference and no other disturbance is applied.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | ![Real robot, figure-eight with start offset, without inner loop](docs/gifs/huit_loin10_sans_phone.gif) | ![Real robot, figure-eight with start offset, FNTSM and observer](docs/gifs/huit_loin10_fntsm_dob_phone.gif) |
| RViz | ![RViz, figure-eight with start offset, without inner loop](docs/gifs/huit_loin10_sans_rviz.gif) | ![RViz, figure-eight with start offset, FNTSM and observer](docs/gifs/huit_loin10_fntsm_dob_rviz.gif) |

In the RViz view without inner loop, the recording started less than one second before the run, so this animation has almost no lead-in.

**Figure-eight with start offset and pushes.** The robot starts about 14 cm away from the reference and we push it with the foot during the pass.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | ![Real robot, figure-eight with start offset and pushes, without inner loop](docs/gifs/huit_loin10_pousse_sans_phone.gif) | ![Real robot, figure-eight with start offset and pushes, FNTSM and observer](docs/gifs/huit_loin10_pousse_fntsm_dob_phone.gif) |
| RViz | ![RViz, figure-eight with start offset and pushes, without inner loop](docs/gifs/huit_loin10_pousse_sans_rviz.gif) | ![RViz, figure-eight with start offset and pushes, FNTSM and observer](docs/gifs/huit_loin10_pousse_fntsm_dob_rviz.gif) |

### 8.2 All clips

Each cell of the table links to the phone clip and to the RViz clip of the same run. The word pending marks a run that we have not filmed yet.

| Trajectory and disturbance | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, nominal | phone pending, [RViz](docs/videos/rviz/video_cercle_nominal_sans.mp4) | [phone](docs/videos/video_cercle_nominal_fntsm.mp4), [RViz](docs/videos/rviz/video_cercle_nominal_fntsm.mp4) | [phone](docs/videos/video_cercle_nominal_fntsm_dob.mp4), [RViz](docs/videos/rviz/video_cercle_nominal_fntsm_dob.mp4) |
| Circle, shocks | pending | [phone](docs/videos/video_cercle_chocs_fort_fntsm.mp4), [RViz](docs/videos/rviz/video_cercle_chocs_fort_fntsm.mp4) | pending |
| Circle, blower | [phone](docs/videos/video_cercle_souffle_libre_sans.mp4), [RViz](docs/videos/rviz/video_cercle_souffle_libre_sans.mp4) | [phone](docs/videos/video_cercle_souffle_libre_fntsm.mp4), [RViz](docs/videos/rviz/video_cercle_souffle_libre_fntsm.mp4) | [phone](docs/videos/video_cercle_souffle_libre_fntsm_dob.mp4), [RViz](docs/videos/rviz/video_cercle_souffle_libre_fntsm_dob.mp4) |
| Figure-eight, nominal | [phone](docs/videos/video_huit_nominal_sans.mp4), [RViz](docs/videos/rviz/video_huit_nominal_sans.mp4) | [phone](docs/videos/video_huit_nominal_fntsm.mp4), [RViz](docs/videos/rviz/video_huit_nominal_fntsm.mp4) | [phone](docs/videos/video_huit_nominal_fntsm_dob.mp4), [RViz](docs/videos/rviz/video_huit_nominal_fntsm_dob.mp4) |
| Figure-eight, shocks | [phone](docs/videos/video_huit_chocs_fort_sans.mp4), [RViz](docs/videos/rviz/video_huit_chocs_fort_sans.mp4) | [phone](docs/videos/video_huit_chocs_fort_fntsm.mp4), [RViz](docs/videos/rviz/video_huit_chocs_fort_fntsm.mp4) | [phone](docs/videos/video_huit_chocs_fort_fntsm_dob.mp4), [RViz](docs/videos/rviz/video_huit_chocs_fort_fntsm_dob.mp4) |
| Figure-eight, start offset | [phone](docs/videos/video_huit_loin10_sans.mp4), [RViz](docs/videos/rviz/video_huit_loin10_sans.mp4) | [phone](docs/videos/video_huit_loin10_fntsm.mp4), [RViz](docs/videos/rviz/video_huit_loin10_fntsm.mp4) | [phone](docs/videos/video_huit_loin10_fntsm_dob.mp4), [RViz](docs/videos/rviz/video_huit_loin10_fntsm_dob.mp4) |
| Figure-eight, start offset and pushes | [phone](docs/videos/video_huit_loin10_pousse_sans.mp4), [RViz](docs/videos/rviz/video_huit_loin10_pousse_sans.mp4) | [phone](docs/videos/video_huit_loin10_pousse_fntsm.mp4), [RViz](docs/videos/rviz/video_huit_loin10_pousse_fntsm.mp4) | [phone](docs/videos/video_huit_loin10_pousse_fntsm_dob.mp4), [RViz](docs/videos/rviz/video_huit_loin10_pousse_fntsm_dob.mp4) |
| Figure-eight, blower | [phone](docs/videos/video_huit_souffle_libre_sans.mp4), [RViz](docs/videos/rviz/video_huit_souffle_libre_sans.mp4) | [phone](docs/videos/video_huit_souffle_libre_fntsm.mp4), [RViz](docs/videos/rviz/video_huit_souffle_libre_fntsm.mp4) | [phone](docs/videos/video_huit_souffle_libre_fntsm_dob.mp4), [RViz](docs/videos/rviz/video_huit_souffle_libre_fntsm_dob.mp4) |
| Figure-eight, start offset and blower | [phone](docs/videos/video_huit_loin10_souffle_sans.mp4), [RViz](docs/videos/rviz/video_huit_loin10_souffle_sans.mp4) | [phone](docs/videos/video_huit_loin10_souffle_fntsm.mp4), [RViz](docs/videos/rviz/video_huit_loin10_souffle_fntsm.mp4) | [phone](docs/videos/video_huit_loin10_souffle_fntsm_dob.mp4), [RViz](docs/videos/rviz/video_huit_loin10_souffle_fntsm_dob.mp4) |

The RViz clips have the same file names as the phone clips and are stored in the folder [docs/videos/rviz](docs/videos/rviz/). They show the reference band and the red trace of the robot while it drives, so they are the best place to compare the path with the reference.

### 8.3 Clips of the second protocol

These clips show the runs of section 7.7, at size 2, with the start offset in every case. For now the table links the RViz clips, and the word pending marks the phone clips that we have not added yet.

| Trajectory and disturbance, size 2 | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, start offset | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_sans.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_fntsm.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_fntsm_dob.mp4) |
| Circle, start offset and shocks | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_sans.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_fntsm.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_fntsm_dob.mp4) |
| Circle, start offset and pushes | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_sans.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_fntsm.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_fntsm_dob.mp4) |
| Circle, start offset and blower | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_sans.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_fntsm.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_fntsm_dob.mp4) |
| Figure-eight, start offset | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_sans.mp4) | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_fntsm.mp4) | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_fntsm_dob.mp4) |
| Figure-eight, start offset and shocks | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_sans.mp4) | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_fntsm.mp4) | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_fntsm_dob.mp4) |
| Figure-eight, start offset and pushes | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_sans.mp4) | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_fntsm.mp4) | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_fntsm_dob.mp4) |
| Figure-eight, start offset and blower | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_sans.mp4) | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_fntsm.mp4) | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_fntsm_dob.mp4) |

Twenty of the 24 RViz clips were cut from the screen recording made during the runs. Four clips of the figure-eight are replays of the logs of the real runs, drawn by the same RViz scene: the three runs with the start offset alone, and the run with the start offset and shocks without inner loop. For these four runs the screen recording of the real run was missing or started after the beginning of the run. A replay shows the recorded positions of the real robot and sends nothing to it. The clip of the run with the start offset alone, without inner loop, has a longer lead-in because we started the recording early.

## 9. Discussion

**What each block brings.** The model inversion explains the gain in the nominal case. The sliding term reduces by about 40 percent the velocity deviation caused by a lasting disturbance and does not cancel it, as equation (14) predicts. The observer cancels this deviation, and it is the block that matters most under repeated shocks. Under shocks shorter than its reaction time, no configuration rejects the shock itself, and what we measure is a faster return to the path.

**What it costs.** The observer makes the command more active, with an agitation almost twice that of the configuration without inner loop under shocks of 1.0 rad/s. This is a real cost for the actuators and for the noise, and it is the reason why we chose filters with time constants of 0.2 s and 0.3 s. In the second protocol, with the catch-up from the start offset included, the agitation with the observer is 2.0 to 6.1 times that without inner loop (section 7.7).

**Limits of our measurements.**

- *Odometry.* The position comes from `/odom`, which understates the real error, and the age of the pose is assumed and not measured. The ranking of the configurations under shocks does not change between 0 and 80 ms, but the differences between configurations in the nominal case, of 1 to 4 mm, are at the level of the measurement and must not be interpreted.
- *Number of runs.* The only paired comparison of the final demonstration is the shock series on the circle, with 3 runs per configuration. The other final runs, including the 24 runs of the second protocol, are single observations. The larger series (the 60 runs of the first campaign, the two campaigns of 24 runs, and the 30 runs with the start offset) were run with their own protocols, and some of them with several laps.
- *Software shocks.* They fall at regular instants, which an observer of the experiment can predict, although the controller cannot. The blower and the pushes satisfy the requirement of random instants, but their force is not measured and not repeatable, so they illustrate the behaviour and do not rank the configurations.
- *Observer bound.* Its estimate is capped at 0.30 rad/s for shocks of 1.0 rad/s. In the second protocol the mean estimate over the shocks is 0.19 and 0.20 rad/s, while the velocity deviation without inner loop is 0.92 and 0.86 rad/s, so the applied and the estimated disturbance do not have the same amplitude. We did not test a higher cap, and the choice belongs to the supervisor, because a higher cap makes the command more active.
- *Start of the wheels.* The wheels start to move 0.2 to 0.6 s after the first command. In two runs on the circle the robot stayed still for about 1 s, and these runs were repeated. We could not establish the cause. We added a wait for a matched subscriber on `/cmd_vel` on 8 December, which the earliest runs did not have, but we do not know whether it explains the delay.
- *One robot, one floor, one session.* We make no claim about other robots or other floors.
- *Comparison with NTSM.* This central result of the article is not reproduced.
- *Points of the article to verify.* In our reading of the article, the sign of the exponent of $\lambda$ in its equation 21 and the sign in the NTSM surface of its equation 48 should be checked before we cite them.

## 10. Conclusion

We implemented on a real TurtleBot3 Burger the two level controller of Xie et al. (2021), adapted its inner loop to a robot commanded in velocity, and extended it with a disturbance observer. The model of the robot explained why the sliding term acts as a proportional correction and rejects about 40 percent of a lasting disturbance, and why an observer was needed to cancel it. Under repeated shocks on the circle, the mean error falls from 20.7 mm to 15.2 mm with FNTSM and to 10.1 mm with FNTSM and observer, with the same ordering on the figure-eight and for every assumed age of the pose. These gains come at the price of a more active command, and they are measured on the odometry, which understates the real error. With a trajectory twice as large and a start 14 cm from the path, the ranking under shocks is unchanged on both shapes (19.3, 15.4 and 10.0 mm on the circle, 29.4, 22.5 and 15.3 mm on the figure-eight, single runs), while the pushes and the blower do not give a consistent ranking.

Three directions would strengthen the work: measuring the real position with an external camera, which would remove the dependence on the age of the pose; repeating the figure-eight and the blower series with enough blocks to compare the configurations statistically; and implementing the NTSM controller of the article, to compare it with the FNTSM law.

## 11. References

1. **H. Xie, J. Zheng, R. Chai and H. T. Nguyen, "Robust tracking control of a differential drive wheeled mobile robot using fast nonsingular terminal sliding mode", *Computers & Electrical Engineering*, vol. 96, article 107488, 2021.** Main reference.
2. Y. Kanayama, Y. Kimura, F. Miyazaki and T. Noguchi, "A stable tracking control method for an autonomous mobile robot", *Proceedings of the IEEE International Conference on Robotics and Automation*, 1990.
3. ROBOTIS, TurtleBot3 documentation, ROS 2 Humble.

## Appendix A: reproducing the experiments

All commands run from the scripts folder, in a terminal where the ROS domain is set by `source ~/projet_fntsm/env.sh`. The robot is started in its own terminal.

```bash
cd ~/projet_fntsm/src/tb3_fntsm/scripts
source raccourcis.sh && controle        # checks domain 47, no stray node, no publisher on /cmd_vel
```

Circle, repeated shocks, 3 blocks (the statistic of section 7.4):

```bash
ENTREE=1 KY=100 KPHI=15 FORME=cercle TOURS=1 CASES="chocs_fort" CONFIGS="sans fntsm fntsm_dob" \
bash run_campagne.sh 3 chocs_cercle
python3 diag_bosse.py chocs_cercle          # checks the start of the wheels
python3 analyse_campagne.py chocs_cercle    # tables of sections 7.2 and 7.4
python3 analyse_campagne.py demo_huit        # tables of the figure-eight runs, section 7.4
```

Figure-eight, start offset with pushes, 5 blocks (section 7.6):

```bash
VIZ=1 KY=100 KPHI=15 FORME=huit TOURS=1 CASES="loin10 loin10_pousse" bash run_campagne.sh 5 campagne_loin
python3 analyse_depart.py --dossier campagne_loin
```

Figures and videos:

```bash
python3 figures_presentation.py --dossier demo_cercle demo_huit --serie campagne_loin \
    --langues en --source reel --sortie figures_presentation
python3 make_report_figures.py
python3 decouper_videos.py --films ~/Videos/Screencasts/video_reel --dossiers demo_cercle demo_huit \
    --sortie ~/Videos/Screencasts/essais
python3 decouper_videos.py --films ~/Videos/Screencasts/screen_viz --dossiers demo_cercle demo_huit \
    --sortie ~/Videos/Screencasts/essais_rviz --fps 15 --crf 28
```

The RViz recordings must keep their `.webm` originals next to the `.mp4` files, because the date of the `.webm` gives the end of the recording. The table of section 8 can be written automatically. It holds a phone link and an RViz link for each clip that exists and the word pending for the others.

```bash
python3 decouper_videos.py --films ~/Videos/Screencasts/video_reel --dossiers demo_cercle demo_huit \
    --sortie ~/Videos/Screencasts/essais --rviz ~/Videos/Screencasts/essais_rviz \
    --dry --tableau videos_table.md
```

The animated previews of section 8.1 are made from the clips once they are copied into the repository.

```bash
python3 tb3_fntsm/scripts/clips_to_gifs.py --videos docs/videos --sortie docs/gifs
```

The blower cases (`souffle_libre`, `loin10_souffle`) need the distance of the nozzle in the variable `DIST`, in metres, and must never be run closer than 1.5 m.

### Second protocol: larger trajectory, start always far from the reference

After the demonstration, the supervisor asked for three changes. The robot must always start away from its reference trajectory, the reference trajectory must be larger so that the correction of the error and the applied disturbance can be judged, and the figures must show the applied disturbance together with the estimated one. The variable `ECHELLE` scales the trajectory (radius 0.3 m times `ECHELLE` for the circle, half-width 0.4 m times `ECHELLE` for the figure-eight, same reference speed, hence a lap that lasts `ECHELLE` times longer). The previous size is `ECHELLE=1`, and its results stay in the report as the comparison case. One folder holds one size, and the script writes it in `echelle.txt`.

The start offset (10 cm ahead and 10 cm to the left, about 14 cm, outside the surface bounded by the trajectory) now exists for the circle as well, and the new case `loin10_chocs` applies the repeated shocks of section 7.4 after the robot has caught up with its reference (+1.0 rad/s during 1 s every 4 s from t = 12 s). The script prints the free area that the chosen size requires, and the node limits any start offset to 0.4 m and 45 degrees as a safety measure.

```bash
# T1: RViz with the matching arena and camera distance
python3 rviz_suivi.py --echelle 2
# T2: circle, then figure-eight, one lap per run, size 2
ORDRE_FIXE=1 ENTREE=1 VIZ=1 ECHELLE=2 KY=100 KPHI=15 FORME=cercle TOURS=1 \
CASES="loin10 loin10_chocs loin10_pousse" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 1 v2_cercle
ORDRE_FIXE=1 ENTREE=1 VIZ=1 ECHELLE=2 KY=100 KPHI=15 FORME=huit TOURS=1 \
CASES="loin10 loin10_chocs loin10_pousse" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 1 v2_huit
python3 analyse_campagne.py v2_cercle
python3 analyse_campagne.py v2_huit
python3 figures_presentation.py --dossier v2_cercle v2_huit --langues fr en --source reel \
    --sortie figures_presentation_v2
```

In the observer figure, the applied disturbance (the difference between the command sent and the command computed) is drawn in black, the requested level as a dashed line, the estimate that the node uses in green, and the same estimate before its cap of 0.30 rad/s as a dashed green line. The wheel limit scales both velocities, so an applied shock stays below the requested 1.0 rad/s, and the capped estimate cannot reach it. The two curves can therefore coincide in shape and timing, not in amplitude.

## Appendix B: repository layout

```
src/
├── README.md                  this report
├── docs/
│   ├── LAB_NOTEBOOK_FR.md     French lab notebook, day by day
│   ├── figures/               figures of the method
│   ├── demo/                  figures of the final demonstration
│   ├── videos/                clips of the runs (phone) and, in rviz/, the RViz clips
│   └── gifs/                  animated previews shown in section 8
└── tb3_fntsm/scripts/
    ├── tracking_core.py       trajectories, Kanayama law, limits, quantizer, perturbations (no ROS)
    ├── inner_loop.py          adapted FNTSM, observer, inner loop (no ROS)
    ├── tracking_node.py       ROS 2 node: reads /odom, publishes /cmd_vel, writes the log
    ├── run_campagne.sh        campaigns with random order, resume, link check
    ├── analyse_campagne.py    statistics, paired comparisons, sensitivity to the pose age
    ├── analyse_depart.py      start offset series
    ├── figures_presentation.py  figures, in French and English
    ├── make_report_figures.py control chain and trajectories figures
    ├── decouper_videos.py     one clip per run from the phone and RViz recordings
    ├── clips_to_gifs.py       animated previews for the README from the clips
    ├── diag_bosse.py, diag_chocs.py  start of the wheels, instants of the shocks
    ├── jumeau.py              digital twin of the robot
    └── rviz_suivi.py          RViz display of the real robot, reference and trace
```

The code that decides the command is plain Python in `tracking_core.py` and `inner_loop.py`. The ROS node and the simulators call the same classes, so what we test in simulation is exactly what runs on the robot.

## Appendix C: main parameters of the control node

Decimal numbers must be written with a point, for example `rate:=20.0`, because ROS refuses an integer for a decimal parameter.

| Parameter | Value used | Role |
|-|-|-|
| `traj` | `circle` or `eight` | Reference trajectory |
| `radius`, `v_ref` | 0.30, 0.12 | Circle |
| `a`, `W` | 0.4, 0.2 | Figure-eight |
| `anchor` | `robot` | The trajectory starts at the pose of the robot |
| `kx`, `ky`, `kphi` | 1.7, 100, 15 | Kanayama gains |
| `inner_loop` | `none`, `fntsm`, `fntsm_dob` | Configuration |
| `k1`, `k2` | 5.0, 1.0 | Gains of the reaching law |
| `corr_tau`, `dvd_tau` | 0.2, 0.3 | Filters of the inner loop, in seconds |
| `dob_tau`, `dob_hold` | 0.3, 0.5 | Observer filter and start delay, in seconds |
| `quant_mode` | `sd` | Compensation of the truncation to 0.01 |
| `rate` | 20.0 | Control rate in Hz |
| `odom_timeout` | 1.0 | Watchdog on `/odom`, in seconds |

## Appendix D: safety rules

- The area around the robot is free (1 m by 1 m for the circle, 1.2 m by 1.2 m for the figure-eight) and nobody stands in it, except for the pushes and the blower, which follow their own rules.
- One hand stays ready to press Ctrl+C in the terminal of the node, which then sends zero velocity and stops.
- The watchdog stops the robot if `/odom` does not change for 1 s during tracking.
- Disturbances injected by software are bounded in the node.
- No simulated robot is ever started in the domain 47, because it would command the real robot through `/cmd_vel`. The RViz display and the visualization options publish no command.
- The blower is never used closer than 1.5 m.
- Nothing outside the project folder is modified.
