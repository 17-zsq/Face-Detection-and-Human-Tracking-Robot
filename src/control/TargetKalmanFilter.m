classdef TargetKalmanFilter < handle
    %TARGETKALMANFILTER Lightweight 4-state Kalman filter for embedded tracking.
    %   Estimates target relative polar state [range; range_rate; bearing; bearing_rate]
    %   using a constant-velocity model suitable for ATSAME70-XULT deployment.
    %   Provides both measurement denoising and occlusion coasting prediction.

    properties
        x   % State vector [d; d_dot; psi; psi_dot]
        P   % 4x4 state covariance
        Q   % Process noise covariance
        R   % Measurement noise covariance
        initialized = false
        dt  = 0.02
    end

    methods
        function obj = TargetKalmanFilter(dt)
            if nargin >= 1
                obj.dt = dt;
            end
            obj.reset();
        end

        function reset(obj)
            obj.x = zeros(4, 1);
            obj.P = diag([0.5, 0.5, 0.2, 0.3]);
            obj.Q = diag([0.002, 0.04, 0.001, 0.03]);
            obj.R = diag([0.025^2, deg2rad(1.2)^2]);
            obj.initialized = false;
        end

        function predict(obj, robot_v, robot_w)
            % Predict next relative state compensating for robot ego-motion.
            if ~obj.initialized
                return;
            end
            d   = obj.x(1);
            dd  = obj.x(2);
            psi = obj.x(3);
            psid = obj.x(4);

            dt_ = obj.dt;
            F = [1, dt_, 0,   0;
                 0, 1,   0,   0;
                 0, 0,   1, dt_;
                 0, 0,   0,   1];

            % Linearized ego-motion coupling: moving forward reduces range along cos(psi)
            ego_u = [-robot_v * cos(psi) * dt_;
                      0;
                     -robot_w * dt_;
                      0];

            obj.x = F * obj.x + ego_u;
            obj.x(1) = max(0.1, obj.x(1));
            obj.x(3) = atan2(sin(obj.x(3)), cos(obj.x(3)));
            obj.P = F * obj.P * F' + obj.Q;
        end

        function update(obj, z_range, z_bearing)
            % Update with valid vision measurement [range_m, bearing_rad].
            if ~obj.initialized
                obj.x = [z_range; 0.0; z_bearing; 0.0];
                obj.P = diag([0.08, 0.25, 0.04, 0.20]);
                obj.initialized = true;
                return;
            end
            H = [1, 0, 0, 0;
                 0, 0, 1, 0];
            z = [z_range; z_bearing];
            y = z - H * obj.x;
            y(2) = atan2(sin(y(2)), cos(y(2)));

            S = H * obj.P * H' + obj.R;
            K = (obj.P * H') / S;

            obj.x = obj.x + K * y;
            obj.x(1) = max(0.1, obj.x(1));
            obj.x(3) = atan2(sin(obj.x(3)), cos(obj.x(3)));
            I4 = eye(4);
            obj.P = (I4 - K * H) * obj.P;
        end
    end
end
