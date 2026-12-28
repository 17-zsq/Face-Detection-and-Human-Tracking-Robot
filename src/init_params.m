function params = init_params()
%INIT_PARAMS Centralized parameters for Face Detection and Human Tracking Robot.
%   Maps pure-simulation parameters to the two-board Project #214 architecture:
%     - Perception Node: PolarFire SoC Video Kit (virtual camera + YOLO/face)
%     - Control Node:    ATSAME70-XULT (tracking controller + safety supervisor)
%
%   Returns struct `params` and assigns it to the base workspace so Simulink
%   models can reference it cleanly.

    %% Simulation timing
    params.sim.dt       = 0.02;     % Control loop sample time [s] (50 Hz)
    params.sim.T_end    = 25.0;     % Total simulation duration [s]

    %% Robot physical parameters (differential drive)
    params.robot.x0     = 0.0;      % Initial X position [m]
    params.robot.y0     = 0.0;      % Initial Y position [m]
    params.robot.theta0 = 0.0;      % Initial heading [rad]
    params.robot.L      = 0.30;     % Wheelbase [m]
    params.robot.r      = 0.05;     % Wheel radius [m]
    params.robot.v_max  = 1.20;     % Max forward speed [m/s]
    params.robot.v_min  = 0.00;     % Min linear speed [m/s] (no reverse in baseline)
    params.robot.w_max  = 1.80;     % Max angular speed [rad/s]

    %% Virtual camera / vision sensor (maps to PolarFire SoC perception output)
    params.cam.fov_deg       = 60.0;                % Horizontal FOV [deg]
    params.cam.fov_rad       = deg2rad(60.0);       % Horizontal FOV [rad]
    params.cam.range_min     = 0.40;                % Minimum valid detection range [m]
    params.cam.range_max     = 8.00;                % Maximum valid detection range [m]
    params.cam.img_width     = 640;                 % Virtual frame width [px]
    params.cam.img_height    = 480;                 % Virtual frame height [px]
    params.cam.range_noise_std   = 0.03;            % Range estimation noise [m]
    params.cam.bearing_noise_std = deg2rad(1.0);    % Bearing noise [rad]

    %% Tracking controller parameters (maps to ATSAME70-XULT MCU)
    params.ctrl.d_ref        = 1.50;    % Desired following distance [m]
    params.ctrl.d_deadband   = 0.05;    % Distance deadband around d_ref [m]
    params.ctrl.Kp_v         = 0.90;    % Proportional gain for linear speed
    params.ctrl.Kp_w         = 2.20;    % Proportional gain for angular speed
    params.ctrl.search_w     = 0.35;    % Slow search angular velocity when target lost [rad/s]
    params.ctrl.enable_search = 1;      % 1 = slow search when lost, 0 = stop in place

    %% Human target trajectory parameters
    params.human.x0          = 3.0;     % Initial human X [m]
    params.human.y0          = 0.4;     % Initial human Y [m]
    params.human.speed_x     = 0.45;    % Mean forward walking speed [m/s]
    params.human.sway_amp    = 0.90;    % Lateral S-curve amplitude [m]
    params.human.sway_freq   = 0.25;    % Lateral oscillation frequency [rad/s]
    params.human.stop_time   = 18.0;    % Human stops walking after this time [s]

    %% Simulated occlusion window (for robustness testing)
    params.occ.enabled       = 1;       % 1 = enable brief occlusion
    params.occ.t_start       = 10.0;    % Occlusion start [s]
    params.occ.t_end         = 11.5;    % Occlusion end [s]

    %% Safety thresholds
    params.safety.d_min_warn = 0.80;    % Warning threshold [m]
    params.safety.d_min_stop = 0.50;    % Hard stop threshold [m]

    %% Push to base workspace
    assignin('base', 'params', params);
end
