classdef TrackingSupervisor < handle
    %TRACKINGSUPERVISOR Explicit supervisory state machine (Stateflow mirror).
    %   States:
    %     0 = SEARCH         (initial scan before first lock)
    %     1 = TRACK_FACE     (active closed-loop face/human tracking)
    %     2 = HOLD_DISTANCE  (inside deadband around d_ref, stabilize heading)
    %     3 = LOST_COASTING  (brief occlusion: coast using KF prediction)
    %     4 = LOST_SWEEP     (extended loss: oscillating sweep toward last bearing)
    %     5 = SAFE_STOP      (emergency anti-collision brake)

    properties
        state = 0
        lost_timer = 0.0
        sweep_phase = 0.0
        last_bearing_sign = 1.0
        coast_timeout = 2.6     % [s] Keep coasting on KF prediction during occlusions
        d_ref = 1.50
        d_deadband = 0.05
        d_safe_stop = 0.72
        dt = 0.02
    end

    methods
        function obj = TrackingSupervisor(dt)
            if nargin >= 1
                obj.dt = dt;
            end
            obj.reset();
        end

        function reset(obj)
            obj.state = 0;
            obj.lost_timer = 0.0;
            obj.sweep_phase = 0.0;
            obj.last_bearing_sign = 1.0;
        end

        function [stateOut, sweepW] = step(obj, detected, estRange, estBearing, kfInitialized)
            sweepW = 0.0;

            % Highest priority: safety anti-collision stop
            if kfInitialized && estRange <= obj.d_safe_stop
                obj.state = 5;
                stateOut = obj.state;
                return;
            end

            if detected
                obj.lost_timer = 0.0;
                obj.sweep_phase = 0.0;
                if abs(estBearing) > deg2rad(1.5)
                    obj.last_bearing_sign = sign(estBearing);
                end
                if abs(estRange - obj.d_ref) <= obj.d_deadband
                    obj.state = 2; % HOLD_DISTANCE
                else
                    obj.state = 1; % TRACK_FACE
                end
            else
                if ~kfInitialized
                    obj.state = 0; % SEARCH
                    obj.sweep_phase = obj.sweep_phase + obj.dt;
                    sweepW = 0.55 * sin(0.8 * obj.sweep_phase);
                else
                    obj.lost_timer = obj.lost_timer + obj.dt;
                    if obj.lost_timer <= obj.coast_timeout
                        obj.state = 3; % LOST_COASTING (use KF predicted pose)
                    else
                        obj.state = 4; % LOST_SWEEP (oscillating search)
                        obj.sweep_phase = obj.sweep_phase + obj.dt;
                        sweepW = obj.last_bearing_sign * 0.65 * sin(1.1 * obj.sweep_phase);
                    end
                end
            end
            stateOut = obj.state;
        end
    end
end
