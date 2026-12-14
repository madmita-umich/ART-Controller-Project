# ART controller (Code_ades): feedback on a_y,des

Feedforward + gain-scheduled PI control of active rear toe (ART). The
feedforward and the feedback both use the steady-state target a_y,des
(feedback error e = a_y,des - a_y). The earlier model-following version is in
../Code (backup in ../Code_backup_2026-12-11).

## Workflow

1. tune_gains.m          Tunes all feedback controllers with one cost and one
                         search method, at 10/20/30/40 m/s:
                           P  (FF off)  -> Kp_P
                           PI (FF off)  -> Kp_PI,   Ki_PI
                           PI (FF on)   -> Kp_FFPI, Ki_FFPI
                         -> tuned_gains.mat (read by art_controller.m).
                         tune_gains({'P'}) re-tunes only the ones listed.
2. run_ablation_study.m  Ablation P -> PI -> PI+GS -> PI+GS+FF (+ passive,
                         FF only) on the ISO 3888-1 DLC, a J-turn and three
                         step steers (10/25/35 m/s), all scored against
                         a_y,des. Each rung uses the gains
                         tuned for its own configuration.
                         -> printed tables, ablation_study_results.mat,
                         ablation_study_1..5.png

## Files

Vehicle and environment
- get_art_params.m          all vehicle, tire and actuator parameters
- vehicle_7dof.m            7-DOF vehicle model (Vx, Vy, r, 4 wheel spins + X, Y, psi)
- pacejka_tire.m            Pacejka tire model with combined slip
- simulate_actuator.m       rear-toe actuator (2nd order, delay, rate/position limits)
- ackermann_rear_splitter.m central rear angle -> left/right rear wheel angles
- speed_controller.m        holds the test speed (front-wheel drive torque)
- pure_pursuit_driver.m     path-following driver for the DLC
- generate_iso3888_1_path.m ISO 3888-1 double lane change path and cone lanes

Target and controller
- kus_des_schedule.m        speed-dependent target understeer gradient
- generate_ay_des_surface.m target a_y,des(Vx, delta_f) lookup surface
- lookup_ay_des.m           bilinear lookup of a_y,des
- art_controller.m          feedforward + gain-scheduled P/PI, anti-windup,
                            grip-limit fade, straight-line reset

Tuning and evaluation
- sine_steer_sim.m          sinusoidal-steer test
- step_hold_sim.m           step steer and hold test
- sine_tuning_cost.m        sine-steer part of the cost
- combined_tuning_cost.m    sine + step-and-hold cost used by tune_gains.m
- ablation_sim.m            one closed-loop run + metrics (incl. achieved
                            understeer gradient for the step tests)

## Results
- tuned_gains.mat           gain tables (also holds the two original tuning
                            runs as src_combined and src_ablation)
- ablation_study_results.mat, ablation_study_1..5.png
