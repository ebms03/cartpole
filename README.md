# Cartpole

Uses energy shaping with a centering term to swing up from a dead hang and switches to 4 state LQR for balancing once it's upright.

https://github.com/user-attachments/assets/55624acb-7370-46c0-8f9e-ee86604b804c

The LQR seeks the center pretty aggressively, where it has a better chance to respond to disturbances.

Both swing-up and balancing uses the control boundary function $h(x, \dot{x}) = x_{\text{lim}}^2 - x^2 - \left(\frac{\dot{x}}{\omega}\right)^2$.

For the swing-up poriton, ${\omega}$ is tuned to not dissipate too much energy by sudden braking while still protecting the cart from crashing into the edges.

During balancing, ${\omega}$ is chosen to give the LQR as much freedom as possible before braking hard near the limits. This lets it balance the pole freely around the center, and lets the pendulum fall whenever disturbances are too large in stead of letting the cart hit the edge. When the pendulum falls, the controller goes back to energy shaping, letting the LQR catch the pendulum once it comes back up.

The controller has no friction model and the cart can only move < 7cm from the starting point in either direction. The centering term in the swingup control law and the cbf also makes energy pumping less efficient. Increasing $K_e$ worked poorly; the cbf forces more unwanted acceleration at the edges, leading to more dissipation. The pole needed ~18% more energy than the energy shaping provided. Simply increasing the target energy by 18% lets it reach the handover threshold.

State estimation uses a model assisted Alpha-Beta filter. The Alpha-Beta poles are critically damped, and prediction is aided by pendulum dynamics $\ddot{\theta}=\frac{g sin\left({\theta}\right) - u cos\left(\theta\right)}{l}$ to practically eliminate phase lag in $\dot{\theta}$ estimate.

$\dot{\theta}$ during swing-up, compared to zero-phase filter on $\theta$:

![theta_dot during swingup](./images/theta_dot.png)

### Logging

Control logic runs on `Core 0` while logging is handled on `Core 1`.

Generic `log::` calls are formatted on `Core 0` into a `LineBuffer` and then sent to `Core 1` (currently fine, they happen outside control loop). State samples and control mode changes are more frequent and happen inside the control loop, so raw structs are sent to `Core 1` and they are formatted into a `LineBuffer` there. The `LineBuffers` are stashed into a `BatchBuffer` to reduce USB overhead further.
