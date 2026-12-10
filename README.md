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

After a first demonstration, our supervisor asked for a second protocol, which is now our main one: a trajectory twice as large and a robot that always starts 14 cm away from its reference (sections 6.5, 7.7 and 7.8). The start on the trajectory of the first protocol is our own addition. We keep it as a controlled condition and as the comparison size. In the second protocol every cell is the mean of two runs.

| Second protocol, size 2, start away from the reference, repeated shocks, 2 runs each | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, mean point error | 19.7 mm | 15.2 mm | 9.9 mm |
| Figure-eight, mean point error | 29.5 mm | 22.5 mm | 15.0 mm |
| Circle, velocity deviation during the shocks | +0.940 rad/s | +0.768 rad/s | +0.636 rad/s |

The ranking is the one of the first protocol, on both shapes. From the start away from the reference, the three configurations join the path in 2.5 to 3.5 s on average, and the inner loops are not faster than the configuration without inner loop. The size of the trajectory does not change the correction. A shock moves the robot by 40 to 45 mm at both sizes, the inner loops lower this peak by similar proportions at both sizes, and on the circle the error is back under 10 mm after about 3 s without the observer and about 2 s with it, at both sizes. What the larger trajectory brings is legibility: the same correction covers one tenth of the lap instead of one fifth, and a run holds 5 or 13 shocks instead of 3 or 7 (section 7.8).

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
- A second protocol requested by our supervisor, with a trajectory twice as large and a start always away from the reference, and a comparison of the two sizes. The start on the trajectory of the first protocol is our own addition and stays in the report as a controlled condition.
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
| (21) | Length of path covered by a correction | `analyse_taille.py` |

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

Each run lasts one lap on the circle (15.7 s) or one pass on the figure-eight (31.4 s). Runs are grouped in blocks. In each block of the first protocol every configuration is run once, in random order, and the robot is put back on its mark before every run. At the larger size of the second protocol a run lasts 31.4 s on the circle and 62.8 s on the figure-eight. The order of the runs is then fixed, with the cases in the order of the table of section 6.5 and the configurations in the order no inner loop, FNTSM, FNTSM and observer, so that the filmed runs follow a predictable sequence. A fixed order does not average out a drift during the session, which we list among the limits in section 9. Before each run the campaign script checks that `/odom` arrives at 18 Hz or more with no gap longer than 0.15 s. Since 8 December the control node also waits until `/cmd_vel` has a matched subscriber before it sends the first command. After each series we check the instant at which the wheels start to move. For the filmed demonstration runs we used a fixed order of the configurations, so that the clips follow a predictable sequence.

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

### 6.5 Second protocol, after the first demonstration (main protocol)

After the first demonstration, our supervisor made remarks that changed the protocol. The table recalls each remark, what we did and where the result is.

| Remark of the supervisor | What we did | Where |
|-|-|-|
| The robot must always start far from its reference trajectory | Every case of the second protocol starts 14 cm from the reference, on the circle as well as on the figure-eight | 6.5, 7.7, 8.1 |
| The reference trajectory must be larger, because at the first size the correction of the error and the applied disturbance were hard to evaluate | Scale factor $s=2$ in equation (20). The first size stays as a comparison | 6.5, 7.8 |
| The plots must show the applied disturbance and the estimated disturbance together | Each observer figure draws both on the same axes, in rad/s | 7.7 |
| Thinner lines | The lines of the figures and of RViz are thinner | 8 |
| Our addition: the start on the trajectory | The first protocol, where the robot starts on the path, is kept as a controlled condition and as the comparison size | 7.1 to 7.6, 7.8, 8.3 |

**Why we keep the start on the trajectory.** It is our own addition and not a request of the supervisor. A start on the path lets the disturbance act on a robot that is already tracking, without the catch-up transient. It is the condition in which the first demonstration and the repeated shocks of section 7.4 were recorded, so it is also the only comparison size we have. The second protocol answers the remark of the supervisor, since the start away from the path is the harder and more realistic case.

We apply a scale factor $s$ to both trajectories. The reference speed does not change, so a lap or a pass lasts $s$ times longer. The first size is $s=1$, and the second protocol uses $s=2$.

$$\boxed{\;R=0.30\,s,\qquad a=0.40\,s,\qquad W=\frac{0.20}{s}\;} \tag{20}$$

At $s=2$ the circle has a radius of 0.60 m and a lap lasts 31.4 s. The figure-eight has $a=0.80$ m and a pass lasts 62.8 s. The robot needs a free area of 1.8 m by 1.8 m on the circle and 2.0 m by 2.0 m on the figure-eight. The start offset of 10 cm ahead and 10 cm to the left, about 14 cm, lies outside the surface bounded by the trajectory for both shapes. We checked this numerically for $s$ equal to 1, 1.5, 2 and 3.

Each shape is run with four cases and the three configurations in two blocks, which gives 24 runs per shape and 48 in total. Block 1 was recorded on the RViz screen only. Block 2 was filmed with a phone and recorded on the RViz screen. The gains are $k_y=100$ and $k_\varphi=15$, as before.

| Case | Disturbance | Window of the measure |
|-|-|-|
| Start offset | None | From 8 s, after the robot has joined the path |
| Start offset and shocks | $+1.0$ rad/s on the angular command for 1 s every 4 s from 12 s. This gives 5 shocks on the circle and 13 on the figure-eight | From 12 s to the end |
| Start offset and pushes | Foot pushes at free instants, never two within 2 s, from 12 s to 4 s before the end | From 12 s to the end |
| Start offset and blower | Makita blower at 0.10 m, gusts of 0.5 to 2 s at free instants, same window as the pushes | From 12 s to the end |

The shocks start at 12 s so that the catch-up from the start offset is over when the first shock arrives. At the first size the three configurations joined the path in 2.5 to 3.2 s (section 7.6), and section 7.7 shows the catch-up at the larger size. The wheel limit of equation (2) scales both velocities, so a shock requested at $+1.0$ rad/s reaches the wheels with a smaller amplitude. We measure the velocity deviation to know what the robot really received.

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

We ran the second protocol of section 6.5 on 10 December, at $s=2$, in two blocks of 12 runs on the circle and 12 runs on the figure-eight, which makes 48 runs. The analysis read all of them. Each cell of the tables below is the mean of two runs, one per block. With two runs the 95 percent interval of a paired difference rests on one degree of freedom and is very wide, so we quote it with care and we count in how many of the two pairs a configuration is better. The operator counted the pushes and the gusts of the blower in every run. The counts are stored in `poussees.csv` of each folder, and the table gives the ones that we have in hand.

| Operator count, in the order no inner loop, FNTSM, FNTSM and observer | Block 1 | Block 2 |
|-|-|-|
| Figure-eight, pushes | 15, 13, 13 | 12, 11, 13 |
| Figure-eight, gusts of the blower | 7, 7, 7 | 7, 7, 6 |
| Circle, pushes | see `poussees.csv` | 8, 7, 9 |
| Circle, gusts of the blower | see `poussees.csv` | 5, 4, 3 |

**Joining the path from a start away from the reference.** In every case the robot starts about 14 cm from its reference, outside the surface bounded by the trajectory. The two figures below show the case without disturbance in block 2. The left panel gives the point error during the first 12 s. A marker shows the instant after which the error stays under 10 mm for 1 s, and the legend gives this time for each configuration. The right panel shows the first 6 s of the path of the robot, in the frame of the robot at its start, against the reference.

![Circle, joining the path from the start offset](docs/demo_v2/fig_v2_cercle_depart_en.png)

![Figure-eight, joining the path from the start offset](docs/demo_v2/fig_v2_huit_depart_en.png)

The table gives the time that the robot needs to join the path. It is the instant after which the point error stays under 10 mm for 1 s. The robot starts 141 mm from its reference in every run. The first 12 s of a run are the same in the four cases, because the disturbances start at 12 s, so each cell below holds 8 runs (four cases, two blocks). The script `temps_rattrapage.py` computes it.

| Time to join the path (s), mean and range, 8 runs per cell | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle | 2.83 (2.75 to 2.90) | 3.25 (2.80 to 4.05) | 3.53 (2.90 to 4.20) |
| Figure-eight | 2.51 (2.30 to 3.20) | 2.82 (2.70 to 3.25) | 3.19 (2.85 to 4.40) |

The configuration without inner loop joins the path first. FNTSM is slower by 0.3 to 0.4 s and FNTSM with observer by about 0.7 s, on both shapes. The inner loops therefore do not speed up the catch-up from a start away from the path, and the difference is larger than the one that we saw at the first size, where the three configurations joined it in 2.5 to 3.2 s (section 7.6). We did not study the cause. The observer has a start delay of 0.5 s and a filter of 0.3 s (Appendix C), which could play a role, and we have not tested it. The largest error before the catch-up is 155 to 164 mm in 40 of the 48 runs. It is above the initial 141 mm because the reference moves ahead at 0.12 m/s while the robot starts. In 8 runs it is larger, from 181 to 205 mm, and the catch-up is later (3.2 to 4.4 s). Seven of these 8 runs have an inner loop, and a late start of the wheels (section 9) could explain them. We did not check these runs with `diag_bosse.py`.

The next table gives the mean point error of equation (17) for an assumed pose age of 0, 40 and 80 ms.

| Mean point error (mm), age 0 / 40 / 80 ms, 2 runs | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, start offset | 2.4 / 4.7 / 9.4 | 2.1 / 4.8 / 9.6 | 0.9 / 4.8 / 9.6 |
| Circle, start offset and shocks | 19.7 / 20.3 / 22.3 | 15.2 / 16.3 / 18.8 | 9.9 / 11.6 / 14.7 |
| Circle, start offset and pushes | 7.5 / 9.3 / 13.0 | 5.5 / 7.7 / 11.6 | 4.9 / 7.1 / 11.0 |
| Circle, start offset and blower | 5.8 / 8.0 / 11.9 | 5.5 / 8.0 / 12.0 | 2.0 / 4.5 / 9.2 |
| Figure-eight, start offset | 1.8 / 3.2 / 5.9 | 1.7 / 3.8 / 6.6 | 1.4 / 3.5 / 6.5 |
| Figure-eight, start offset and shocks | 29.5 / 29.5 / 30.0 | 22.5 / 22.7 / 23.5 | 15.0 / 15.4 / 16.4 |
| Figure-eight, start offset and pushes | 7.5 / 8.3 / 10.2 | 7.3 / 8.3 / 10.2 | 3.4 / 4.8 / 7.3 |
| Figure-eight, start offset and blower | 4.0 / 5.0 / 7.3 | 2.9 / 4.3 / 7.0 | 1.5 / 3.2 / 6.2 |

**Start offset alone.** Once the robot has joined the path, the three configurations give the same error within the measurement. At 40 ms the means lie between 4.7 and 4.8 mm on the circle and between 3.2 and 3.8 mm on the figure-eight. The logged errors, which are at age 0, lie between 0.7 and 3.4 mm and change from one block to the other as much as from one configuration to the other. We draw no ranking from this case. The inner loop matters when a disturbance acts after the catch-up.

**Repeated shocks.** The ranking is the one of section 7.4 on both shapes and for every assumed age: FNTSM and observer first, FNTSM second, no inner loop last. The variations below are computed on the means of two runs.

| Variation of the point error under shocks | Circle, age 0 / 40 / 80 ms | Figure-eight, age 0 / 40 / 80 ms |
|-|-|-|
| FNTSM against no inner loop | -23 % / -20 % / -16 % | -24 % / -23 % / -22 % |
| FNTSM and observer against no inner loop | -50 % / -43 % / -34 % | -49 % / -48 % / -45 % |
| FNTSM and observer against FNTSM | -35 % / -29 % / -22 % | -33 % / -32 % / -30 % |

The paired differences go the same way in the two blocks for every comparison. The half-width of the 95 percent interval is given after the sign.

| Paired difference of the point error under shocks (mm), age 0 / 40 ms | Circle | Figure-eight |
|-|-|-|
| FNTSM minus no inner loop | -4.5 ± 7.3 / -4.0 ± 4.6 | -6.9 ± 1.0 / -6.8 ± 1.0 |
| FNTSM and observer minus no inner loop | -9.8 ± 5.8 / -8.7 ± 3.8 | -14.5 ± 5.3 / -14.1 ± 4.8 |
| FNTSM and observer minus FNTSM | -5.3 ± 1.4 / -4.8 ± 0.8 | -7.5 ± 4.3 / -7.4 ± 3.8 |

The interval excludes zero in five of the six rows, and the exception is FNTSM against no inner loop on the circle. This evidence rests on two pairs. On the circle, the errors at the larger size and at age 0 (19.7, 15.2 and 9.9 mm) are close to those of section 7.4 at the first size (20.7, 15.2 and 10.1 mm). The two series are not identical, because the shocks now start at 12 s instead of 5 s and the lap has 5 shocks instead of 3. Section 7.8 compares the two sizes shock by shock.

**Applied and estimated disturbance.** The velocity deviation is the mean of the measured angular velocity minus the velocity requested by the outer loop, taken over the instants of the shocks, after subtracting its mean value between 2 s and 12 s. The last two lines give the mean estimate of the observer over the same instants.

| Over the instants of the shocks (rad/s), 2 runs | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, velocity deviation | +0.940 | +0.768 | +0.636 |
| Figure-eight, velocity deviation | +0.885 | +0.720 | +0.582 |
| Circle, estimate of the observer | no observer | no observer | +0.201 |
| Figure-eight, estimate of the observer | no observer | no observer | +0.214 |

The requested shock is $+1.0$ rad/s and the deviation without inner loop is $+0.94$ and $+0.89$ rad/s, which is the part of the shock that passes the wheel limit. The mean estimate is $+0.20$ and $+0.21$ rad/s, which is 21 and 24 percent of that deviation. This is consistent with the cap of 0.30 rad/s and with the time the estimate needs to rise during each shock of 1 s. The estimate and the applied disturbance therefore do not have the same amplitude, and we compare them qualitatively, as asked. The figures below draw, in the same unit, the applied disturbance (the difference between the command sent and the command computed, in black), the requested level (dashed), the estimate used by the node (green) and the same estimate before the cap (dashed green). They show block 2.

![Circle, start offset and shocks](docs/demo_v2/fig_v2_cercle_loin10_chocs_en.png)

![Circle, applied and estimated disturbance](docs/demo_v2/fig_v2_cercle_loin10_chocs_observateur_en.png)

![Figure-eight, start offset and shocks](docs/demo_v2/fig_v2_huit_loin10_chocs_en.png)

![Figure-eight, applied and estimated disturbance](docs/demo_v2/fig_v2_huit_loin10_chocs_observateur_en.png)

The same plots exist for the pushes. They show what the observer feels when the disturbance is a foot and not a software shock.

![Circle, start offset and pushes, applied and estimated disturbance](docs/demo_v2/fig_v2_cercle_loin10_pousse_observateur_en.png)

![Figure-eight, start offset and pushes, applied and estimated disturbance](docs/demo_v2/fig_v2_huit_loin10_pousse_observateur_en.png)

**Pushes and blower.** The mean velocity deviation over the window is small for the pushes (from -0.023 to +0.100 rad/s) and for the blower (from -0.006 to +0.076 rad/s). The largest values belong to the circle without inner loop, and the two blocks differ a lot there (+0.008 and +0.192 rad/s for the pushes). The mean estimate of the observer is between +0.007 and +0.035 rad/s. A push lasts a fraction of a second, so the mean over a window of 15 to 47 s is close to zero. On the figure-eight the blower produced no measurable velocity deviation (between -0.006 and +0.006 rad/s), and its position errors at 40 ms (5.0, 4.3 and 3.2 mm) are close to those of the start offset alone (3.2, 3.8 and 3.5 mm). The blower at 0.10 m therefore hardly disturbed the robot, and the blower runs say little about the rejection of disturbances.

In the four cases with pushes or blower, FNTSM and observer has the lowest mean error at the three assumed ages. Against no inner loop it is better in both blocks in three of the four cases, and in one block out of two for the pushes on the circle. No interval excludes zero. The force of the foot and of the blower is not measured and differs from run to run. We therefore see a direction that agrees with the shocks, and we rank none of these two cases.

**Cost of the observer.** The agitation of the angular command is the highest with the observer in all eight rows of the table below, with a tie with FNTSM in the first row of the circle. It is 1.9 times that of the configuration without inner loop under the shocks on both shapes, and 1.6 to 4.1 times over all rows. The agitation is computed over the whole run, so it includes the catch-up from the start offset.

| Agitation of the angular command (rad/s per step), 2 runs | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, start offset | 0.0099 | 0.0158 | 0.0159 |
| Circle, start offset and shocks | 0.0289 | 0.0354 | 0.0537 |
| Circle, start offset and pushes | 0.0166 | 0.0321 | 0.0524 |
| Circle, start offset and blower | 0.0109 | 0.0181 | 0.0204 |
| Figure-eight, start offset | 0.0032 | 0.0061 | 0.0098 |
| Figure-eight, start offset and shocks | 0.0226 | 0.0262 | 0.0439 |
| Figure-eight, start offset and pushes | 0.0081 | 0.0180 | 0.0329 |
| Figure-eight, start offset and blower | 0.0055 | 0.0071 | 0.0126 |

The odometric closing gap, which is the distance between the start and the stop position, is 151 to 177 mm in all 48 runs. This is expected, because the robot ends near the start point of the reference, which is 14 cm from the place where the robot started. We do not use this measure.

### 7.8 Effect of the trajectory size on the correction under shocks

Our supervisor said that at the first size we could hardly judge the correction of the error or the applied disturbance. To see whether the size changes the correction itself, we compare the same repeated shocks at the two sizes. Size 1 is the final demonstration of section 7.4, where the robot starts on the trajectory, with one run per configuration and the first shock at 5 s. Size 2 is the main protocol of section 7.7, where the robot starts away from the trajectory, with two runs per configuration and the first shock at 12 s, after the catch-up. The shock is the same, $+1.0$ rad/s for 1 s every 4 s, and the reference speed is the same, 0.12 m/s.

For every shock, on the curve error of equation (18), the script `analyse_taille.py` measures three quantities. The **peak** is the largest error in the 4 s that follow the start of the shock. The **residual** is the mean error during the second before the next shock. The **return time** is the time from the start of the shock to the first instant after the peak at which the error is back under 10 mm, and it is counted only if this happens before the next shock. A shock whose 4 s window is cut short by more than 1 s by the end of the run is left out. This leaves 2 shocks on the small circle, 6 on the small figure-eight, 10 on the large circle and 24 on the large figure-eight.

| Peak of the curve error after a shock, mean (standard deviation over the shocks), mm | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, size 1 (2 shocks) | 45.1 (0.1) | 31.9 (0.7) | 21.5 (0.2) |
| Circle, size 2 (10 shocks) | 43.6 (0.7) | 32.2 (0.7) | 24.8 (0.7) |
| Figure-eight, size 1 (6 shocks) | 39.8 (3.4) | 30.0 (3.3) | 21.1 (2.4) |
| Figure-eight, size 2 (24 shocks) | 43.0 (2.8) | 32.1 (2.5) | 23.4 (2.1) |

| Mean residual error one second before the next shock, mm | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, size 1 | 2.1 | 1.8 | 0.6 |
| Circle, size 2 | 2.8 | 3.6 | 1.4 |
| Figure-eight, size 1 | 15.1 | 12.5 | 6.6 |
| Figure-eight, size 2 | 21.7 | 16.9 | 10.2 |

| Return under 10 mm, time in s (share of the shocks that return) | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, size 1 | 2.90 (100 %) | 2.88 (100 %) | 2.05 (100 %) |
| Circle, size 2 | 2.98 (100 %) | 2.95 (100 %) | 2.35 (100 %) |
| Figure-eight, size 1 | 3.50 (33 %) | 3.58 (33 %) | 3.26 (100 %) |
| Figure-eight, size 2 | 3.30 (17 %) | 3.26 (17 %) | 3.31 (67 %) |

![Mean curve error after a shock, for the two sizes](docs/demo_v2/fig_taille_en.png)

The figure shows the curve error against the time since the start of the shock, averaged over all shocks and all runs, with solid lines for size 2 and dashed lines for size 1, one panel per shape.

**The peak does not depend on the size.** A shock of the same amplitude moves the robot by 40 to 45 mm without inner loop at both sizes, and the inner loops lower this peak by the same proportion. FNTSM lowers it by 29 and 26 percent on the circle (sizes 1 and 2) and by 25 and 25 percent on the figure-eight. FNTSM and observer lowers it by 52 and 43 percent on the circle and by 47 and 46 percent on the figure-eight. This is what we expect, since the correction law is local and the speed is the same, and it means that the size does not make the controller correct better or worse.

**On the circle the recovery lasts the same time.** The error is back under 10 mm after 2.9 to 3.0 s without the observer and after 2.1 to 2.4 s with it, at both sizes, and every shock returns. The observer shortens the return by 29 percent at size 1 and 21 percent at size 2.

**On the figure-eight a shock every 4 s leaves no time to return.** At size 2, 17 percent of the shocks return under 10 mm without the observer, and 67 percent with it. The return time is then not a good measure, and we use the residual error. One second before the next shock, the error is still 38 to 42 percent of the peak at size 1 without the observer and 31 percent with it. At size 2 these shares are 50 to 53 percent and 44 percent. The observer halves the residual at both sizes, by 56 percent at size 1 and 53 percent at size 2. We did not establish why the residual is higher at the larger size, and we do not offer an explanation that we have not tested.

**What the size changes is what we can see.** The correction takes about 3 s, during which the robot covers the length of path given by equation (21), at the reference speed $v_{ref}=0.12$ m/s.

$$\boxed{\;\ell_{ret}=v_{ref}\,t_{ret},\qquad \rho=\frac{\ell_{ret}}{2\pi R}\;} \tag{21}$$

With $t_{ret}=3$ s, $\ell_{ret}=0.36$ m. This is $\rho=19$ percent of the circumference at $R=0.30$ m and $\rho=10$ percent at $R=0.60$ m. On the small circle a correction occupies a fifth of the lap and the next shock arrives before the robot is back on the path. On the large circle it is a local event on a tenth of the lap, which is easier to see on the video and on the plots. The peak of 45 mm is 15 percent of the small radius and 7.5 percent of the large one, so the large trajectory stays recognizable while the robot is disturbed. A lap is also twice as long, so the run holds 5 shocks on the circle and 13 on the figure-eight instead of 3 and 7. The price is a free area of 1.8 m by 1.8 m and 2.0 m by 2.0 m, and runs that last 31.4 s and 62.8 s.

**Limits of this comparison.** The size 1 values rest on one run per configuration, with 2 shocks on the circle and 6 on the figure-eight. The two sizes also differ by the start condition and by the instant of the first shock, but all the quantities are measured in windows after the robot has joined the path. We tested two sizes only. We expect the peak to stay of the same order at other sizes as long as the speed and the shock are unchanged, and we have not tested it. The measures come from the odometry.

## 8. Demonstration videos

We filmed the runs with a phone, and we recorded the RViz screen, where the blue band is the reference trajectory and the red trace is the path of the robot. Each clip shows one run, with 6 s before the start and 3 s after the end. The clips are cut automatically from the start time of the phone recordings and the date of the logs, with an accuracy of about 3 s. This section follows the remarks of our supervisor. Section 8.1 shows the main protocol, in which the trajectory is twice as large and the robot always starts away from it. Section 8.3 shows our addition, the first protocol, in which the robot starts on the trajectory.

### 8.1 Main protocol: start away from the trajectory, size 2

In each animation the robot starts about 14 cm from the blue band. Watch the red trace leave the start point and merge into the band. In the cases with a disturbance, watch how far the trace is pushed away from the band and how it comes back. The configuration without inner loop is on the left and FNTSM with observer on the right. The first row is the real robot seen by the phone, and the second row is the RViz screen. The two views come from different recorders and may be shifted by about one second. The animations are reduced to 320 pixels wide and 5 images per second, and the full clips are linked in section 8.2. The word pending marks a clip that does not exist, and the note incomplete marks a phone film that started after the approach.

<!-- gifs-v2:begin -->
**Circle, start away from the path, no disturbance.** The robot starts 14 cm from the blue band and joins it.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | ![Real robot, circle, start offset, Without inner loop](docs/gifs/cercle_x2_loin10_sans_02_phone.gif) | ![Real robot, circle, start offset, FNTSM and observer](docs/gifs/cercle_x2_loin10_fntsm_dob_02_phone.gif) |
| RViz | ![RViz, circle, start offset, Without inner loop](docs/gifs/cercle_x2_loin10_sans_02_rviz.gif) | ![RViz, circle, start offset, FNTSM and observer](docs/gifs/cercle_x2_loin10_fntsm_dob_02_rviz.gif) |

**Circle, start away from the path, repeated shocks.** After it has joined the path, the robot receives a shock of +1.0 rad/s for 1 s every 4 s from 12 s.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | ![Real robot, circle, start offset and shocks, Without inner loop](docs/gifs/cercle_x2_loin10_chocs_sans_02_phone.gif) | pending |
| RViz | ![RViz, circle, start offset and shocks, Without inner loop](docs/gifs/cercle_x2_loin10_chocs_sans_02_rviz.gif) | ![RViz, circle, start offset and shocks, FNTSM and observer](docs/gifs/cercle_x2_loin10_chocs_fntsm_dob_02_rviz.gif) |

**Figure-eight, start away from the path, no disturbance.** The robot starts 14 cm from the blue band and joins it.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | pending | incomplete, the film starts 16 s late |
| RViz | ![RViz, figure-eight, start offset, Without inner loop](docs/gifs/huit_x2_loin10_sans_02_rviz.gif) | ![RViz, figure-eight, start offset, FNTSM and observer](docs/gifs/huit_x2_loin10_fntsm_dob_02_rviz.gif) |

**Figure-eight, start away from the path, repeated shocks.** The shocks start at 12 s, so the robot receives 13 of them during the pass.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | ![Real robot, figure-eight, start offset and shocks, Without inner loop](docs/gifs/huit_x2_loin10_chocs_sans_02_phone.gif) | incomplete, the film starts 15 s late |
| RViz | ![RViz, figure-eight, start offset and shocks, Without inner loop](docs/gifs/huit_x2_loin10_chocs_sans_02_rviz.gif) | ![RViz, figure-eight, start offset and shocks, FNTSM and observer](docs/gifs/huit_x2_loin10_chocs_fntsm_dob_02_rviz.gif) |

**Figure-eight, start away from the path, foot pushes.** The operator pushes the robot with the foot at free instants, from 12 s to 4 s before the end.

| | Without inner loop | FNTSM and observer |
|-|-|-|
| Real robot | ![Real robot, figure-eight, start offset and pushes, Without inner loop](docs/gifs/huit_x2_loin10_pousse_sans_02_phone.gif) | ![Real robot, figure-eight, start offset and pushes, FNTSM and observer](docs/gifs/huit_x2_loin10_pousse_fntsm_dob_02_phone.gif) |
| RViz | ![RViz, figure-eight, start offset and pushes, Without inner loop](docs/gifs/huit_x2_loin10_pousse_sans_02_rviz.gif) | ![RViz, figure-eight, start offset and pushes, FNTSM and observer](docs/gifs/huit_x2_loin10_pousse_fntsm_dob_02_rviz.gif) |
<!-- gifs-v2:end -->

### 8.2 All clips of the main protocol

Each cell links the phone clip and the RViz clip of the same run, for block 2, the block that we filmed with the phone. The word pending marks a clip that does not exist, for example when the phone was not recording during that run.

<!-- clips-v2:begin -->
| Trajectory and disturbance, size 2 | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, start offset | [phone](docs/videos/video_cercle_x2_loin10_sans_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_sans_02.mp4) | [phone](docs/videos/video_cercle_x2_loin10_fntsm_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_fntsm_02.mp4) | [phone](docs/videos/video_cercle_x2_loin10_fntsm_dob_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_fntsm_dob_02.mp4) |
| Circle, start offset and shocks | [phone](docs/videos/video_cercle_x2_loin10_chocs_sans_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_sans_02.mp4) | [phone](docs/videos/video_cercle_x2_loin10_chocs_fntsm_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_fntsm_02.mp4) | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_fntsm_dob_02.mp4) |
| Circle, start offset and pushes | phone pending, [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_sans_02.mp4) | [phone](docs/videos/video_cercle_x2_loin10_pousse_fntsm_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_fntsm_02.mp4) | [phone](docs/videos/video_cercle_x2_loin10_pousse_fntsm_dob_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_fntsm_dob_02.mp4) |
| Circle, start offset and blower | [phone](docs/videos/video_cercle_x2_loin10_souffle_sans_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_sans_02.mp4) | [phone](docs/videos/video_cercle_x2_loin10_souffle_fntsm_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_fntsm_02.mp4) | [phone](docs/videos/video_cercle_x2_loin10_souffle_fntsm_dob_02.mp4), [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_fntsm_dob_02.mp4) |
| Figure-eight, start offset | phone pending, [RViz](docs/videos/rviz/video_huit_x2_loin10_sans_02.mp4) | [phone](docs/videos/video_huit_x2_loin10_fntsm_02.mp4) (first 15 s missing), [RViz](docs/videos/rviz/video_huit_x2_loin10_fntsm_02.mp4) | [phone](docs/videos/video_huit_x2_loin10_fntsm_dob_02.mp4) (first 16 s missing), [RViz](docs/videos/rviz/video_huit_x2_loin10_fntsm_dob_02.mp4) |
| Figure-eight, start offset and shocks | [phone](docs/videos/video_huit_x2_loin10_chocs_sans_02.mp4), [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_sans_02.mp4) | [phone](docs/videos/video_huit_x2_loin10_chocs_fntsm_02.mp4) (last 3 s missing), [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_fntsm_02.mp4) | [phone](docs/videos/video_huit_x2_loin10_chocs_fntsm_dob_02.mp4) (first 15 s missing), [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_fntsm_dob_02.mp4) |
| Figure-eight, start offset and pushes | [phone](docs/videos/video_huit_x2_loin10_pousse_sans_02.mp4) (last 12 s missing), [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_sans_02.mp4) | [phone](docs/videos/video_huit_x2_loin10_pousse_fntsm_02.mp4) (last 7 s missing), [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_fntsm_02.mp4) | [phone](docs/videos/video_huit_x2_loin10_pousse_fntsm_dob_02.mp4), [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_fntsm_dob_02.mp4) |
| Figure-eight, start offset and blower | [phone](docs/videos/video_huit_x2_loin10_souffle_sans_02.mp4) (last 5 s missing), [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_sans_02.mp4) | [phone](docs/videos/video_huit_x2_loin10_souffle_fntsm_02.mp4), [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_fntsm_02.mp4) | [phone](docs/videos/video_huit_x2_loin10_souffle_fntsm_dob_02.mp4), [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_fntsm_dob_02.mp4) |
<!-- clips-v2:end -->

Four points help to read these clips.

- Several phone clips of the figure-eight are incomplete, and the table gives between brackets the number of seconds that is missing. Three of them start 15 or 16 s after the beginning of the run, so they miss the approach from the start offset. Three stop 5 to 12 s before the end of the run and one stops 3 s before. For these runs the RViz clip shows the whole run, and an animated preview of a phone clip that misses the approach is replaced by a note. Three runs have no phone clip at all: the circle with shocks and FNTSM and observer, the circle with pushes and no inner loop, and the figure-eight with the start offset and no inner loop.
- The file names carry the size and the block, for example `video_huit_x2_loin10_chocs_fntsm_dob_02.mp4`, where `x2` is the size and `02` is the block.
- The foot pushes and the blower act at free instants chosen by the operator, so two clips of the same case do not show the disturbance at the same moment.
- The blower clips show a disturbance that the robot hardly felt (section 7.7).

The RViz clips of block 1, recorded without the phone, are kept with the suffix `01`.

<details>
<summary>RViz clips of block 1 (24 clips)</summary>

| Trajectory and disturbance, size 2, block 1 | No inner loop | FNTSM | FNTSM and observer |
|-|-|-|-|
| Circle, start offset | [RViz](docs/videos/rviz/video_cercle_x2_loin10_sans_01.mp4) | [RViz](docs/videos/rviz/video_cercle_x2_loin10_fntsm_01.mp4) | [RViz](docs/videos/rviz/video_cercle_x2_loin10_fntsm_dob_01.mp4) |
| Circle, start offset and shocks | [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_sans_01.mp4) | [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_fntsm_01.mp4) | [RViz](docs/videos/rviz/video_cercle_x2_loin10_chocs_fntsm_dob_01.mp4) |
| Circle, start offset and pushes | [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_sans_01.mp4) | [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_fntsm_01.mp4) | [RViz](docs/videos/rviz/video_cercle_x2_loin10_pousse_fntsm_dob_01.mp4) |
| Circle, start offset and blower | [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_sans_01.mp4) | [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_fntsm_01.mp4) | [RViz](docs/videos/rviz/video_cercle_x2_loin10_souffle_fntsm_dob_01.mp4) |
| Figure-eight, start offset | [RViz](docs/videos/rviz/video_huit_x2_loin10_sans_01.mp4) | [RViz](docs/videos/rviz/video_huit_x2_loin10_fntsm_01.mp4) | [RViz](docs/videos/rviz/video_huit_x2_loin10_fntsm_dob_01.mp4) |
| Figure-eight, start offset and shocks | [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_sans_01.mp4) | [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_fntsm_01.mp4) | [RViz](docs/videos/rviz/video_huit_x2_loin10_chocs_fntsm_dob_01.mp4) |
| Figure-eight, start offset and pushes | [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_sans_01.mp4) | [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_fntsm_01.mp4) | [RViz](docs/videos/rviz/video_huit_x2_loin10_pousse_fntsm_dob_01.mp4) |
| Figure-eight, start offset and blower | [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_sans_01.mp4) | [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_fntsm_01.mp4) | [RViz](docs/videos/rviz/video_huit_x2_loin10_souffle_fntsm_dob_01.mp4) |

Twenty of these 24 RViz clips were cut from the screen recording made during the runs. Four clips of the figure-eight are replays of the logs of the real runs, drawn by the same RViz scene: the three runs with the start offset alone, and the run with the start offset and shocks without inner loop. For these four runs the screen recording of the real run was missing or started after the beginning of the run. A replay shows the recorded positions of the real robot and sends nothing to it. The clip of the run with the start offset alone, without inner loop, has a longer lead-in because we started the recording early.

</details>

### 8.3 Our addition: start on the trajectory, size 1

In the first protocol the robot starts on the trajectory, which is our own addition to the protocol of the supervisor. It lets the disturbance act on a robot that is already tracking. The previews below are animations that play by themselves in the page. The cases with a start offset of the first protocol are shown last.

Each case is seen by the phone (real robot, first row) and by the RViz screen (second row), without the inner loop on the left and with FNTSM and the observer on the right. The two views come from different recorders and may be shifted by about one second. The animations are reduced to 400 pixels wide and 6 images per second, and the full clips are linked in section 8.4.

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

### 8.4 All clips of the first protocol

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

## 9. Discussion

**What each block brings.** The model inversion explains the gain in the nominal case. The sliding term reduces by about 40 percent the velocity deviation caused by a lasting disturbance and does not cancel it, as equation (14) predicts. The observer cancels this deviation, and it is the block that matters most under repeated shocks. Under shocks shorter than its reaction time, no configuration rejects the shock itself, and what we measure is a faster return to the path.

**What it costs.** The observer makes the command more active, with an agitation almost twice that of the configuration without inner loop under shocks of 1.0 rad/s. This is a real cost for the actuators and for the noise, and it is the reason why we chose filters with time constants of 0.2 s and 0.3 s. In the second protocol, with the catch-up from the start offset included, the agitation with the observer is 1.6 to 4.1 times that without inner loop (section 7.7).

**Start away from the reference, and size of the trajectory.** Starting 14 cm from the path does not separate the configurations by itself. Once the robot has joined the path, the three configurations give the same error within the measurement (section 7.7). The inner loops do not speed up the catch-up either: the configuration without inner loop joins the path first, and the observer is the slowest by about 0.7 s. The inner loop matters when a disturbance acts after the catch-up, and the second protocol applies it at that moment on purpose. The size of the trajectory does not change how well the controller corrects. The peak after a shock, the share of it that each block removes, and the return time on the circle are the same at both sizes (section 7.8). The larger trajectory is more informative for the reader, because a correction covers a tenth of the lap instead of a fifth, and a run holds more shocks. The start on the trajectory, which is our addition, stays useful as the condition in which the disturbance acts alone.

**Limits of our measurements.**

- *Odometry.* The position comes from `/odom`, which understates the real error, and the age of the pose is assumed and not measured. The ranking of the configurations under shocks does not change between 0 and 80 ms, but the differences between configurations in the nominal case, of 1 to 4 mm, are at the level of the measurement and must not be interpreted.
- *Number of runs.* The only paired comparison of the final demonstration is the shock series on the circle, with 3 runs per configuration. The other final runs are single observations. The 48 runs of the second protocol are two runs per cell, so the intervals rest on one degree of freedom, and the comparison of the two sizes rests on one run per configuration at the first size. The larger series (the 60 runs of the first campaign, the two campaigns of 24 runs, and the 30 runs with the start offset) were run with their own protocols, and some of them with several laps.
- *Software shocks.* They fall at regular instants, which an observer of the experiment can predict, although the controller cannot. The blower and the pushes satisfy the requirement of random instants, but their force is not measured and not repeatable, so they illustrate the behaviour and do not rank the configurations.
- *Fixed order.* In the second protocol the runs follow a fixed order, so a drift during the session, for example of the battery, of the floor or of the motors, is not spread over the configurations. The two blocks were recorded in the morning and in the evening of 10 December. Under the shocks they agree within 1 mm for every cell (for example 19.3 and 20.0 mm without inner loop on the circle), which makes a large drift unlikely, but we did not test for it.
- *Blower distance.* In the second protocol the nozzle of the blower was held at 0.10 m from the robot, after we had seen no effect at 1.5 m. The velocity deviation shows that it still hardly disturbed the robot, so the blower runs do not test the rejection of disturbances (section 7.7).
- *Phone films.* In seven runs of the figure-eight the phone film lacks 3 to 16 s of the run, at its start or at its end, and two runs of the circle and one of the figure-eight have no phone film (section 8.2). All 24 RViz clips of block 2 are complete, except for one run of the circle that lacks 1 s at its end.
- *Observer bound.* Its estimate is capped at 0.30 rad/s for shocks of 1.0 rad/s. In the second protocol the mean estimate over the shocks is 0.20 and 0.21 rad/s, while the velocity deviation without inner loop is 0.94 and 0.89 rad/s, so the applied and the estimated disturbance do not have the same amplitude. We did not test a higher cap, and the choice belongs to the supervisor, because a higher cap makes the command more active.
- *Start of the wheels.* The wheels start to move 0.2 to 0.6 s after the first command. In two runs on the circle the robot stayed still for about 1 s, and these runs were repeated. We could not establish the cause. In the second protocol, 8 runs show a peak error above 180 mm before the catch-up, against 155 to 164 mm in the 40 other runs, and a later catch-up. A late start of the wheels would explain this, but we did not check these runs with `diag_bosse.py`. We added a wait for a matched subscriber on `/cmd_vel` on 8 December, which the earliest runs did not have, but we do not know whether it explains the delay.
- *One robot, one floor, one session.* We make no claim about other robots or other floors.
- *Comparison with NTSM.* This central result of the article is not reproduced.
- *Points of the article to verify.* In our reading of the article, the sign of the exponent of $\lambda$ in its equation 21 and the sign in the NTSM surface of its equation 48 should be checked before we cite them.

## 10. Conclusion

We implemented on a real TurtleBot3 Burger the two level controller of Xie et al. (2021), adapted its inner loop to a robot commanded in velocity, and extended it with a disturbance observer. The model of the robot explained why the sliding term acts as a proportional correction and rejects about 40 percent of a lasting disturbance, and why an observer was needed to cancel it. Under repeated shocks on the circle, the mean error falls from 20.7 mm to 15.2 mm with FNTSM and to 10.1 mm with FNTSM and observer, with the same ordering on the figure-eight and for every assumed age of the pose. These gains come at the price of a more active command, and they are measured on the odometry, which understates the real error. With a trajectory twice as large and a start 14 cm from the path, which is the protocol that our supervisor asked for, the ranking under shocks is unchanged on both shapes (19.7, 15.2 and 9.9 mm on the circle, 29.5, 22.5 and 15.0 mm on the figure-eight, two runs per cell). The peak of the error after a shock and the time to recover on the circle are the same at both sizes, so the size of the trajectory changes what we can see and not how well the controller corrects. From a start away from the path, the inner loops do not speed up the catch-up, which takes 2.5 to 3.5 s on average, and their advantage appears when a disturbance acts after it. The pushes and the blower, whose force we could not control, point in the same direction without proving it.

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

The blower cases (`souffle_libre`, `loin10_souffle`) need the distance of the nozzle in the variable `DIST`, in metres, and must be run at the distance that is written in `souffleur_distance.txt` of the folder (section 6.5 and Appendix D).

### Second protocol: larger trajectory, start always far from the reference

After the demonstration, the supervisor asked for three changes. The robot must always start away from its reference trajectory, the reference trajectory must be larger so that the correction of the error and the applied disturbance can be judged, and the figures must show the applied disturbance together with the estimated one. The variable `ECHELLE` scales the trajectory (radius 0.3 m times `ECHELLE` for the circle, half-width 0.4 m times `ECHELLE` for the figure-eight, same reference speed, hence a lap that lasts `ECHELLE` times longer). The previous size is `ECHELLE=1`, and its results stay in the report as the comparison case. One folder holds one size, and the script writes it in `echelle.txt`.

The start offset (10 cm ahead and 10 cm to the left, about 14 cm, outside the surface bounded by the trajectory) now exists for the circle as well, and the new case `loin10_chocs` applies the repeated shocks of section 7.4 after the robot has caught up with its reference (+1.0 rad/s during 1 s every 4 s from t = 12 s). The script prints the free area that the chosen size requires, and the node limits any start offset to 0.4 m and 45 degrees as a safety measure.

```bash
# T1: RViz with the matching arena and camera distance
python3 rviz_suivi.py --echelle 2
# T2: circle, then figure-eight, one lap per run, size 2, four cases and three configurations (12 runs per block).
# DIST is the distance of the nozzle in metres. The same command with 2 in place of 1 adds block 2 and skips the runs already done.
DIST=0.10 ORDRE_FIXE=1 ENTREE=1 VIZ=1 ECHELLE=2 KY=100 KPHI=15 FORME=cercle TOURS=1 \
CASES="loin10 loin10_chocs loin10_pousse loin10_souffle" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 1 v2_cercle
DIST=0.10 ORDRE_FIXE=1 ENTREE=1 VIZ=1 ECHELLE=2 KY=100 KPHI=15 FORME=huit TOURS=1 \
CASES="loin10 loin10_chocs loin10_pousse loin10_souffle" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 1 v2_huit
```

Analysis and figures of the second protocol:

```bash
python3 analyse_campagne.py v2_cercle
python3 analyse_campagne.py v2_huit
python3 temps_rattrapage.py v2_cercle v2_huit --csv rattrapage_v2.csv      # time to join the path from the start offset
python3 analyse_taille.py --petit demo_cercle demo_huit --grand v2_cercle v2_huit --sortie figures_taille
python3 figures_presentation.py --dossier v2_cercle v2_huit --langues fr en --source reel --bloc 2 \
    --sortie figures_presentation_v2
cp figures_presentation_v2/fig_v2_*_en.png figures_taille/fig_taille_en.png ../../docs/demo_v2/
```

The option `--bloc 2` makes the figures of one run show block 2, the block that we filmed, and the summary figure keeps all the blocks. In the observer figure, the applied disturbance (the difference between the command sent and the command computed) is drawn in black, the requested level as a dashed line, the estimate that the node uses in green, and the same estimate before its cap of 0.30 rad/s as a dashed green line. The wheel limit scales both velocities, so an applied shock stays below the requested 1.0 rad/s, and the capped estimate cannot reach it. The two curves can therefore coincide in shape and timing, not in amplitude.

Videos of the second protocol. The screen recordings are `.webm` files, which we convert to `.mp4` while keeping their dates, because the date of the `.webm` gives the end of the recording. The cutting script finds the position of every run in the films from the start time in the name of each phone film and from the date of each log, and `--dry` prints this plan without writing anything. A run marked as incomplete has a part outside the film, and the plan says how many seconds are missing.

```bash
V=~/Videos/Screencasts/new_loin10
for f in $V/{cercle,huit}/screen_rviz/*.webm; do
  ffmpeg -nostdin -y -loglevel error -i "$f" -vf "scale=trunc(iw/2)*2:trunc(ih/2)*2" -c:v libx264 -crf 23 \
      -preset veryfast -pix_fmt yuv420p -an "${f%.webm}.mp4" && touch -r "$f" "${f%.webm}.mp4"
done
python3 decouper_videos.py --films $V/cercle/tel_video --dossiers v2_cercle --sortie ~/Videos/Screencasts/essais_tel_v2 --dry
python3 decouper_videos.py --films $V/cercle/screen_rviz --dossiers v2_cercle --sortie ~/Videos/Screencasts/essais_rviz_v2b --fps 15 --crf 28 --dry
# the same commands without --dry cut the clips, and the same with huit/tel_tel, huit/screen_rviz and v2_huit for the figure-eight
cd ~/projet_fntsm/src
cp ~/Videos/Screencasts/essais_tel_v2/*_02.mp4 docs/videos/
cp ~/Videos/Screencasts/essais_rviz_v2b/*_02.mp4 docs/videos/rviz/
python3 tb3_fntsm/scripts/clips_to_gifs.py --largeur 320 --fps 5 --couleurs 64 --essais cercle_x2_loin10_sans_02 \
    cercle_x2_loin10_fntsm_dob_02 cercle_x2_loin10_chocs_sans_02 cercle_x2_loin10_chocs_fntsm_dob_02 \
    huit_x2_loin10_sans_02 huit_x2_loin10_fntsm_dob_02 huit_x2_loin10_chocs_sans_02 huit_x2_loin10_chocs_fntsm_dob_02 \
    huit_x2_loin10_pousse_sans_02 huit_x2_loin10_pousse_fntsm_dob_02
python3 tb3_fntsm/scripts/tableau_clips.py --readme README.md --bloc 2      # rewrites the tables of section 8.1 and 8.2
```

The script `tableau_clips.py` writes a link only for a file that exists and the word pending for the others, between the markers `gifs-v2` and `clips-v2` of the README. The replay of a recorded run in RViz, for a run without screen recording, is done with `rviz_suivi.py --rejouer LOG.csv --campagne cas:cfg:forme --echelle 2 --attendre`, and the option `--attendre` starts the replay when we press Enter, so that the recording can be started first.

## Appendix B: repository layout

```
src/
├── README.md                  this report
├── docs/
│   ├── LAB_NOTEBOOK_FR.md     French lab notebook, day by day
│   ├── figures/               figures of the method
│   ├── demo/                  figures of the final demonstration
│   ├── demo_v2/               figures of the second protocol and of the size comparison
│   ├── videos/                clips of the runs (phone) and, in rviz/, the RViz clips
│   └── gifs/                  animated previews shown in section 8
└── tb3_fntsm/scripts/
    ├── tracking_core.py       trajectories, Kanayama law, limits, quantizer, perturbations (no ROS)
    ├── inner_loop.py          adapted FNTSM, observer, inner loop (no ROS)
    ├── tracking_node.py       ROS 2 node: reads /odom, publishes /cmd_vel, writes the log
    ├── run_campagne.sh        campaigns with random order, resume, link check
    ├── analyse_campagne.py    statistics, paired comparisons, sensitivity to the pose age
    ├── analyse_depart.py      start offset series
    ├── analyse_taille.py      effect of the trajectory size on the correction after a shock
    ├── temps_rattrapage.py    time to join the path from the start offset
    ├── tableau_clips.py       writes the video tables of section 8 from the files that exist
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

- The area around the robot is free (1 m by 1 m for the circle and 1.2 m by 1.2 m for the figure-eight at the first size, 1.8 m by 1.8 m and 2.0 m by 2.0 m at the second size) and nobody stands in it, except for the pushes and the blower, which follow their own rules.
- One hand stays ready to press Ctrl+C in the terminal of the node, which then sends zero velocity and stops.
- The watchdog stops the robot if `/odom` does not change for 1 s during tracking.
- Disturbances injected by software are bounded in the node.
- No simulated robot is ever started in the domain 47, because it would command the real robot through `/cmd_vel`. The RViz display and the visualization options publish no command.
- The blower rule needs a decision of our supervisor. The rule that we first wrote was a distance of at least 1.5 m. We saw no effect on the robot at that distance, so the runs of the second protocol held the nozzle at 0.10 m. This distance is recorded in `souffleur_distance.txt` of each folder, and it has to be confirmed before any further use.
- Nothing outside the project folder is modified.
