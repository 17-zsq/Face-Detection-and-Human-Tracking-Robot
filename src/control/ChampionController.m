classdef ChampionController < handle
    %CHAMPIONCONTROLLER Shared ATSAME70-side tracker used by MATLAB and Simulink.
    %   4-state polar KF + 6-state supervisor + PI/PD/FF + APF + speed-dependent brake.

    properties
        kf
        sup
        dt = 0.02
        d_ref = 1.50
        fov_rad = deg2rad(60.0)
        v_max = 1.25
        w_max = 1.85
        a_max = 1.80
        alpha_max = 4.00
        tau_total = 0.0541
        d_personal = 0.55
        robot_radius = 0.16
        int_ed = 0.0
        prev_eu = 0.0
        v_prev = 0.0
        w_prev = 0.0
    end

    methods
        function obj = ChampionController(dt)
            if nargin >= 1
                obj.dt = dt;
            end
            obj.kf = TargetKalmanFilter(obj.dt);
            obj.sup = TrackingSupervisor(obj.dt);
            obj.sup.d_safe_stop = 0.72;
        end

        function reset(obj)
            obj.kf.reset();
            obj.sup.reset();
            obj.int_ed = 0.0;
            obj.prev_eu = 0.0;
            obj.v_prev = 0.0;
            obj.w_prev = 0.0;
        end

        function [v_cmd, w_cmd, st, est_d, est_psi] = step(obj, detected, zr, zb, xr, yr, th, obstacles)
            if nargin < 8
                obstacles = [];
            end

            obj.kf.predict(obj.v_prev, obj.w_prev);
            if detected
                obj.kf.update(zr, zb);
            end

            est_d = obj.kf.x(1);
            est_dd = obj.kf.x(2);
            est_psi = obj.kf.x(3);

            % Speed-dependent brake gate: stop before entering the personal zone.
            v_pos = max(0.0, obj.v_prev);
            d_brake = obj.d_personal + v_pos * obj.tau_total + (v_pos^2) / (2.0 * obj.a_max) + 0.06;
            d_gate = max(obj.sup.d_safe_stop, d_brake);
            if obj.kf.initialized && est_d <= d_gate
                obj.sup.state = 5;
                st = 5;
                sweepW = 0.0;
            else
                [st, sweepW] = obj.sup.step(detected, est_d, est_psi, obj.kf.initialized);
            end

            v_cmd = 0.0;
            w_cmd = 0.0;
            switch st
                case {0, 4}
                    v_cmd = 0.0;
                    w_cmd = sweepW;
                case 5
                    v_cmd = -0.22;
                    w_cmd = 0.0;
                case {1, 2, 3}
                    ed = est_d - obj.d_ref;
                    if sign(ed) ~= sign(obj.int_ed) && abs(obj.int_ed) > 0.05
                        obj.int_ed = obj.int_ed * 0.50;
                    end
                    if abs(ed) < 0.04
                        obj.int_ed = obj.int_ed * 0.85;
                    else
                        obj.int_ed = max(-0.8, min(0.8, obj.int_ed + ed * obj.dt));
                    end
                    v_ff = max(0.0, min(0.75, est_dd + obj.v_prev * cos(est_psi)));
                    v_cmd = 1.25 * ed + 0.55 * obj.int_ed + 0.55 * v_ff;
                    if st == 2 && abs(ed) < 0.03
                        v_cmd = 0.25 * v_ff;
                    end
                    eu = est_psi / (obj.fov_rad / 2);
                    d_eu = (eu - obj.prev_eu) / obj.dt;
                    obj.prev_eu = eu;
                    w_cmd = 2.40 * eu + 0.12 * d_eu;
                    if v_cmd > 0
                        v_cmd = v_cmd * max(0.28, 1.0 - 0.55 * min(1.0, abs(eu)));
                    end
                    % Cap closing speed from remaining stopping distance.
                    if est_d < 1.20 && v_cmd > 0
                        v_allow = max(0.0, 1.55 * (est_d - 0.68));
                        v_cmd = min(v_cmd, v_allow);
                    end
                    % Coasting range estimates can drift high; never charge ahead.
                    if st == 3 && v_cmd > 0.35
                        v_cmd = 0.35;
                    end
            end

            if ~isempty(obstacles)
                for oi = 1:size(obstacles, 1)
                    ox = obstacles(oi, 1);
                    oy = obstacles(oi, 2);
                    orad = obstacles(oi, 3) + obj.robot_radius;
                    clr_now = hypot(xr - ox, yr - oy) - orad;
                    d_infl = 1.05;
                    if clr_now < d_infl
                        ang_to_obs = atan2(oy - yr, ox - xr);
                        rel_to_obs = atan2(sin(ang_to_obs - th), cos(ang_to_obs - th));
                        if abs(rel_to_obs) < deg2rad(78)
                            steer_sign = -1.0;
                            if rel_to_obs < 0
                                steer_sign = 1.0;
                            end
                            ratio = max(0.0, (d_infl - clr_now) / d_infl);
                            rep_w = steer_sign * (1.7 * ratio + 2.4 * ratio^2);
                            goal_w_scale = max(0.30, min(1.0, clr_now / 0.55));
                            w_cmd = goal_w_scale * w_cmd + rep_w;
                            if abs(rel_to_obs) < deg2rad(40)
                                v_cmd = min(v_cmd, max(0.18, 1.05 * max(clr_now, 0.0)));
                            end
                            if clr_now < 0.12
                                v_cmd = min(v_cmd, 0.05);
                            end
                        end
                    end
                end
            end

            v_cmd = max(-0.35, min(obj.v_max, v_cmd));
            w_cmd = max(-obj.w_max, min(obj.w_max, w_cmd));
            v_cmd = max(obj.v_prev - obj.a_max * obj.dt, min(obj.v_prev + obj.a_max * obj.dt, v_cmd));
            w_cmd = max(obj.w_prev - obj.alpha_max * obj.dt, min(obj.w_prev + obj.alpha_max * obj.dt, w_cmd));
            obj.v_prev = v_cmd;
            obj.w_prev = w_cmd;
        end
    end
end
