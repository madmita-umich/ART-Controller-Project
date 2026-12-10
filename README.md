# ART-Controller-Project

ME568 (Vehicle Control Systems) — Active Rear Toe (ART) control for understeer regulation.
Feedforward-augmented, gain-scheduled PI controller tracking a target lateral acceleration
surface, evaluated on a 7-DOF vehicle model with Pacejka tires.

## Layout

| File | Purpose |
|---|---|
| `get_art_params.m` | Single source of vehicle, tire and actuator parameters (incl. per-axle cornering stiffness and passive `Kus`) |
| `vehicle_7dof.m` | 7-DOF plant (Vx, Vy, r, 4 wheel spins) + global X, Y, psi; SAE axes |
| `pacejka_tire.m` | Magic Formula tire, load sensitivity, cosine combined slip; per-wheel mu supported (used by the vehicle model) |
| `pacejka96_simple_tire.m` | Standalone Pacejka '96 tire with hardcoded coefficients, only for the tire-curve plot |
| `simulate_actuator.m` | 2nd-order rear-toe actuator with delay, rate and position limits (batch or single-step) |
| `ackermann_rear_splitter.m` | Central rear-toe command -> left/right rear wheel angles (geometric, valid for both turn directions) |
| `kus_des_schedule.m` | Speed-dependent target understeer gradient: -1.0 deg/g below 10 m/s (agility), 2.5 deg/g above 25 m/s (stability), cosine blend |
| `generate_ay_des_surface.m` | Target a_y(Vx, delta_f) table using `kus_des_schedule`, capped at mu*g |
| `lookup_ay_des.m` | Clamped lookup into the target surface |
| `art_controller.m` | FF + gain-scheduled PI(D) tracking the reference model + back-calculation anti-windup + grip-limit fade; optional `Kp_override`/`Ki_override`/`Td_override` for tuning |
| `speed_controller.m` | PI + resistive-force feedforward on front-wheel torque; holds Vx constant in every test |
| `reference_model.m` | Model-following target: linear single-track model with the desired gradient Kus_des(Vx); its steady state equals the lookup surface. Tracked by the controller and used by the sine-steer evaluation |
| `sine_steer_sim.m` | Core constant-speed sinusoidal steer simulation; returns gain/phase of a_y vs a_y,ref, RMS error, actuator usage |
| `sine_tuning_cost.m` | Weighted multi-frequency sine-steer cost used by the tuning script |
| `pure_pursuit_driver.m` | Closed-loop path-following driver |
| `generate_iso3888_1_path.m` | ISO 3888-1 double lane change reference path + cone lane geometry (used by the DLC test) |
| `generate_iso3888_2_path.m` | ISO 3888-2 obstacle-avoidance path (shorter, beyond the grip limit at 80 km/h; not used by default) |

## Test scripts

| Script | Test |
|---|---|
| `test_actuator_and_splitter.m` | Actuator step response, Ackermann splitter sweep |
| `plot_reference_and_tire_curves.m` | Target surface, Pacejka '96 combined-slip curves |
| `test_step_steer_ff_vs_pi.m` | Step steer: passive vs baseline PI vs feedforward-only |
| `test_step_steer_full_vs_pi.m` | Step steer: baseline PI vs full controller |
| `test_double_lane_change.m` | ISO 3888-1 double lane change at 80 km/h, with cone-lane hit check |
| `test_jturn.m` | J-turn limit handling at 80 km/h |
| `test_split_mu.m` | Step steer on split-mu (0.9 / 0.3) |
| `check_plant_openloop.m` | Open-loop integrated plant check with ode45 (no speed controller) |
| `test_sine_steer.m` | Sinusoidal steer frequency sweep (gain/phase of a_y vs target): passive vs baseline PI vs full |
| `tune_pi_gains_sine.m` | Tuning at each schedule speed on sinusoidal steer: 9x9 loop-gain grid (Kp*G, Ki*G), fminsearch refinement, then a Td sweep for the D term; prints the gain tables, saves `tuned_gains.mat` |

Controller ablation flags: `FF_on`, `GS_on`, `AW_on`, optional `FB_on` (0 = pure feedforward) and
optional `D_on` (filtered derivative on the measured a_y, Kd = Kp*Td; default 0 = PI).

All closed-loop test scripts hold the entry speed with `speed_controller` (front-wheel torque).

## Tuning workflow

1. Run `tune_pi_gains_sine.m` (FF off, fixed trial gains, sinusoidal steer at 0.25-1 Hz with
   low frequencies weighted more, target a_y amplitude 4 m/s^2, error measured against the
   reference model; grid search + refinement per schedule speed).
2. Paste the printed `Kp_table` / `Ki_table` into `art_controller.m`.
3. Check with `test_sine_steer.m`, then run the evaluation tests (step steer, DLC, J-turn, split-mu).
