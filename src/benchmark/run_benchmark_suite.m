function resultsTable = run_benchmark_suite()
%RUN_BENCHMARK_SUITE Comprehensive 5-scenario x 4-controller ablation benchmark.
%   Compares:
%     1. Baseline_P         (Phase 1 pure-P + fixed blind search)
%     2. PID_Hold           (PI distance + stop-in-place when lost)
%     3. PID_KF_Supervisor  (Stateflow-mirror supervisor + 4-state KF + PI/PD + FF)
%     4. PID_KF_APF_Optimal (Full champion stack: Supervisor + KF + PI/PD + FF + APF + Accel limits)
%   Across 5 rigorous scenarios:
%     S1: Nominal S-curve walk + 1.5s occlusion + stop
%     S2: Heavy 2.5s occlusion during curve
%     S3: Sudden stop safety test
%     S4: High sensor noise + 10Hz low-FPS vision + 5% random dropouts
%     S5: Static obstacle avoidance (Artificial Potential Field)

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    addpath(fullfile(projRoot, 'src', 'control'));
    addpath(fullfile(projRoot, 'src', 'comm'));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end

    scenarios = {'S1_Nominal_SCurve', 'S2_Heavy_Occlusion', 'S3_Sudden_Stop', ...
                 'S4_Noisy_LowFPS', 'S5_Obstacle_Avoid'};
    methods   = {'Baseline_P', 'PID_Hold', 'PID_KF_Supervisor', 'PID_KF_APF_Optimal'};

    rng(42); % Deterministic seed for reproducible benchmark

    rows = {};
    allSims = struct();

    for si = 1:numel(scenarios)
        scen = scenarios{si};
        for mi = 1:numel(methods)
            meth = methods{mi};
            simOut = simulate_one(scen, meth);
            allSims.(scen).(meth) = simOut;

            rows(end+1, :) = { ...
                scen, meth, ...
                simOut.kpi.rmse_dist_m, ...
                simOut.kpi.final_err_m, ...
                simOut.kpi.bearing_rmse_deg, ...
                simOut.kpi.min_human_dist_m, ...
                simOut.kpi.det_ratio_pct, ...
                simOut.kpi.reacq_time_s, ...
                simOut.kpi.min_obs_clearance_m, ...
                simOut.kpi.collision_free ...
            }; %#ok<AGROW>
        end
    end

    resultsTable = cell2table(rows, 'VariableNames', { ...
        'Scenario', 'Method', 'Dist_RMSE_m', 'Final_Err_m', 'Bearing_RMSE_deg', ...
        'Min_Human_Dist_m', 'Det_Ratio_pct', 'Reacq_Time_s', 'Min_Obs_Clear_m', 'Collision_Free'});

    csvPath = fullfile(resultsDir, 'benchmark_metrics.csv');
    writetable(resultsTable, csvPath);
    save(fullfile(resultsDir, 'benchmark_all_sims.mat'), 'resultsTable', 'allSims', 'scenarios', 'methods');

    % Write clean text summary
    txtPath = fullfile(resultsDir, 'benchmark_summary.txt');
    fid = fopen(txtPath, 'w');
    fprintf(fid, '=== Multi-Scenario Ablation Benchmark (5 Scenarios x 4 Methods) ===\n\n');
    for si = 1:numel(scenarios)
        sc = scenarios{si};
        fprintf(fid, '--- %s ---\n', sc);
        sub = resultsTable(strcmp(resultsTable.Scenario, sc), :);
        for r = 1:height(sub)
            fprintf(fid, '  %-20s | DistRMSE=%5.3fm | FinalErr=%5.3fm | BearRMSE=%5.2fdeg | MinD=%5.2fm | Det=%5.1f%% | Reacq=%5.2fs | ObsClr=%5.2fm | Safe=%d\n', ...
                sub.Method{r}, sub.Dist_RMSE_m(r), sub.Final_Err_m(r), sub.Bearing_RMSE_deg(r), ...
                sub.Min_Human_Dist_m(r), sub.Det_Ratio_pct(r), sub.Reacq_Time_s(r), ...
                sub.Min_Obs_Clear_m(r), sub.Collision_Free(r));
        end
        fprintf(fid, '\n');
    end
    fclose(fid);
    type(txtPath);

    %% Plot 1: 5-Scenario Trajectory Comparison
    fig1 = figure('Visible', 'off', 'Color', 'w', 'Position', [50 50 1480 860]);
    colors = {[0.6 0.6 0.6], [0.85 0.45 0.1], [0.1 0.55 0.85], [0.05 0.65 0.30]};
    styles = {':', '--', '-.', '-'};
    for si = 1:numel(scenarios)
        subplot(2, 3, si);
        sc = scenarios{si};
        sRef = allSims.(sc).PID_KF_APF_Optimal;
        plot(sRef.xh, sRef.yh, 'k-', 'LineWidth', 1.6, 'DisplayName', 'Human'); hold on;

        % Draw obstacles if any
        if ~isempty(sRef.obstacles)
            for oi = 1:size(sRef.obstacles, 1)
                ox = sRef.obstacles(oi,1); oy = sRef.obstacles(oi,2); orad = sRef.obstacles(oi,3);
                viscircles([ox oy], orad, 'Color', [0.8 0.1 0.1], 'LineWidth', 1.5);
                plot(ox, oy, 'rx', 'MarkerSize', 9, 'LineWidth', 2, 'HandleVisibility', 'off');
            end
        end

        for mi = 1:numel(methods)
            so = allSims.(sc).(methods{mi});
            lw = 1.4 + 0.6*(mi == 4);
            plot(so.xr, so.yr, 'Color', colors{mi}, 'LineStyle', styles{mi}, ...
                'LineWidth', lw, 'DisplayName', strrep(methods{mi}, '_', ' '));
        end
        grid on; axis equal;
        xlabel('X [m]'); ylabel('Y [m]');
        title(strrep(sc, '_', ' '), 'FontWeight', 'bold');
        if si == 1
            legend('Location', 'best', 'FontSize', 7.5);
        end
    end

    % 6th panel: Tracking Distance on S2_Heavy_Occlusion
    subplot(2, 3, 6);
    sc2 = 'S2_Heavy_Occlusion';
    for mi = 1:numel(methods)
        so = allSims.(sc2).(methods{mi});
        plot(so.t, so.true_range, 'Color', colors{mi}, 'LineStyle', styles{mi}, ...
            'LineWidth', 1.8, 'DisplayName', strrep(methods{mi}, '_', ' ')); hold on;
    end
    yline(1.50, 'k--', 'LineWidth', 1.2, 'DisplayName', 'd_{ref} = 1.5 m');
    xregion(9.0, 11.5, 'FaceColor', [0.9 0.75 0.75], 'FaceAlpha', 0.35, 'DisplayName', '2.5s Occlusion');
    grid on; ylim([0 8]);
    xlabel('Time [s]'); ylabel('Distance [m]');
    title('S2 Heavy Occlusion Distance', 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 7.5);

    sgtitle('Multi-Scenario Ablation: Robot Trajectories & Heavy Occlusion Recovery', ...
        'FontSize', 14, 'FontWeight', 'bold');
    exportgraphics(fig1, fullfile(resultsDir, 'benchmark_trajectories.png'), 'Resolution', 150);
    close(fig1);

    %% Plot 2: Publication-Grade KPI Bar Chart
    fig2 = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1320 560]);
    kpiNames = {'Dist_RMSE_m', 'Final_Err_m', 'Det_Ratio_pct'};
    kpiTitles = {'Distance Tracking RMSE [m] (Lower is Better)', ...
                 'Final Steady-State Error [m] (Lower is Better)', ...
                 'Target Detection Ratio [%] (Higher is Better)'};
    shortScen = {'S1 Nominal', 'S2 Heavy Occ', 'S3 Sudden Stop', 'S4 Noisy 10Hz', 'S5 Obstacle'};

    for ki = 1:3
        subplot(1, 3, ki);
        mat = zeros(numel(scenarios), numel(methods));
        for si = 1:numel(scenarios)
            for mi = 1:numel(methods)
                idx = strcmp(resultsTable.Scenario, scenarios{si}) & strcmp(resultsTable.Method, methods{mi});
                mat(si, mi) = resultsTable.(kpiNames{ki})(idx);
            end
        end
        b = bar(mat);
        for mi = 1:numel(methods)
            b(mi).FaceColor = colors{mi};
        end
        grid on;
        xticklabels(shortScen); xtickangle(20);
        title(kpiTitles{ki}, 'FontWeight', 'bold', 'FontSize', 10.5);
        if ki == 1
            legend(strrep(methods, '_', ' '), 'Location', 'northwest', 'FontSize', 8);
        end
    end
    sgtitle('Quantitative KPI Comparison Across 5 Challenging Scenarios', ...
        'FontSize', 13, 'FontWeight', 'bold');
    exportgraphics(fig2, fullfile(resultsDir, 'benchmark_kpi_comparison.png'), 'Resolution', 150);
    close(fig2);

    %% Plot 3: 3D Visualization of Champion Controller on S5_Obstacle_Avoid
    fig3 = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1120 680]);
    s5 = allSims.S5_Obstacle_Avoid.PID_KF_APF_Optimal;
    % Human cylinder trajectory ribbon
    plot3(s5.xh, s5.yh, zeros(size(s5.t)), 'b--', 'LineWidth', 2.0, 'DisplayName', 'Human Path'); hold on;
    plot3(s5.xh, s5.yh, 1.65*ones(size(s5.t)), 'b:', 'LineWidth', 1.2, 'DisplayName', 'Human Head/Face Height (1.65 m)');
    plot3(s5.xr, s5.yr, 0.25*ones(size(s5.t)), 'Color', [0.05 0.65 0.30], 'LineWidth', 2.6, 'DisplayName', 'Champion Robot Path');

    % Draw 3D obstacle cylinder
    [cx, cy, cz] = cylinder(s5.obstacles(1,3), 24);
    surf(cx + s5.obstacles(1,1), cy + s5.obstacles(1,2), cz * 1.4, ...
        'FaceColor', [0.85 0.2 0.2], 'FaceAlpha', 0.55, 'EdgeColor', 'none', 'DisplayName', 'Static Obstacle');

    % Draw robot FOV cones at sampled instants
    snapIdx = round(linspace(1, numel(s5.t), 5));
    fovHalf = deg2rad(30);
    for k = 1:numel(snapIdx)
        idx = snapIdx(k);
        xr_ = s5.xr(idx); yr_ = s5.yr(idx); th_ = s5.theta_r(idx);
        coneLen = 2.0;
        p1 = [xr_ + coneLen*cos(th_+fovHalf), yr_ + coneLen*sin(th_+fovHalf)];
        p2 = [xr_ + coneLen*cos(th_-fovHalf), yr_ + coneLen*sin(th_-fovHalf)];
        fill3([xr_ p1(1) p2(1)], [yr_ p1(2) p2(2)], [0.25 0.25 0.25], ...
            [0.2 0.8 0.4], 'FaceAlpha', 0.12, 'EdgeColor', [0.1 0.6 0.3], 'HandleVisibility', 'off');
        plot3([xr_ s5.xh(idx)], [yr_ s5.yh(idx)], [0.25 1.65], 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    end
    grid on; view(-38, 28);
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
    title('3D View: Champion Tracker with FOV Cones, Face Lock & Obstacle Avoidance (S5)', ...
        'FontSize', 12, 'FontWeight', 'bold');
    legend('Location', 'best');
    exportgraphics(fig3, fullfile(resultsDir, 'champion_3d_scene.png'), 'Resolution', 150);
    close(fig3);

    fprintf('Saved benchmark CSV, summary, and 3 figures to %s\n', resultsDir);
end

function out = simulate_one(scenarioName, methodName)
    dt = 0.02;
    T  = 25.0;
    N  = round(T / dt) + 1;
    t  = (0:N-1)' * dt;

    % Robot initial pose & limits
    xr = zeros(N,1); yr = zeros(N,1); th = zeros(N,1);
    v_hist = zeros(N,1); w_hist = zeros(N,1);
    det_hist = zeros(N,1);
    true_range = zeros(N,1); true_bearing = zeros(N,1);
    state_hist = zeros(N,1);

    v_max = 1.25; w_max = 1.85;
    a_max = 1.80; alpha_max = 4.00; % Acceleration limits for Optimal stack
    d_ref = 1.50; d_stop = 0.55;
    fov_rad = deg2rad(60.0);

    % Scenario setup
    obstacles = [];
    occWin = [10.0, 11.5];
    camRateDiv = 1; % 50 Hz default
    rangeNoise = 0.025; bearingNoise = deg2rad(0.9);
    dropProb = 0.0;

    xh = zeros(N,1); yh = zeros(N,1);
    switch scenarioName
        case 'S1_Nominal_SCurve'
            te = min(t, 18.0);
            xh = 3.0 + 0.45 * te;
            yh = 0.4 + 0.90 * sin(0.25 * te);
        case 'S2_Heavy_Occlusion'
            te = min(t, 19.0);
            xh = 3.0 + 0.46 * te;
            yh = 0.2 + 1.05 * sin(0.28 * te);
            occWin = [9.0, 11.5]; % 2.5 s occlusion!
        case 'S3_Sudden_Stop'
            te = min(t, 8.0);
            xh = 3.0 + 0.70 * te;
            yh = 0.3 * sin(0.30 * te);
            occWin = [-1, -1];
        case 'S4_Noisy_LowFPS'
            te = min(t, 18.0);
            xh = 3.0 + 0.45 * te;
            yh = 0.3 + 0.85 * sin(0.26 * te);
            camRateDiv = 5; % 10 Hz camera, 50 Hz control
            rangeNoise = 0.09;
            bearingNoise = deg2rad(2.5);
            dropProb = 0.05;
        case 'S5_Obstacle_Avoid'
            te = min(t, 19.0);
            xh = 3.0 + 0.45 * te;
            yh = 0.2 + 1.05 * sin(0.32 * te);
            obstacles = [5.2, 0.85, 0.42]; % [x, y, radius]
            occWin = [-1, -1];
    end

    % Controllers & estimators
    kf = TargetKalmanFilter(dt);
    sup = TrackingSupervisor(dt);
    int_ed = 0.0;
    prev_eu = 0.0;
    v_prev = 0.0; w_prev = 0.0;
    last_det = 0; last_zr = 0; last_zb = 0;

    min_obs_clr = inf;

    for k = 1:N
        tk = t(k);
        dx = xh(k) - xr(k);
        dy = yh(k) - yr(k);
        d_true = hypot(dx, dy);
        psi_true = atan2(sin(atan2(dy, dx) - th(k)), cos(atan2(dy, dx) - th(k)));
        true_range(k) = d_true;
        true_bearing(k) = psi_true;

        % Check obstacle clearance
        if ~isempty(obstacles)
            for oi = 1:size(obstacles, 1)
                clr = hypot(xr(k) - obstacles(oi,1), yr(k) - obstacles(oi,2)) - obstacles(oi,3);
                min_obs_clr = min(min_obs_clr, clr);
            end
        end

        % Camera measurement update (supports async lower FPS)
        if mod(k-1, camRateDiv) == 0
            in_fov = abs(psi_true) <= fov_rad / 2;
            in_rng = d_true >= 0.4 && d_true <= 9.0;
            in_occ = (tk >= occWin(1)) && (tk <= occWin(2));
            dropped = (rand() < dropProb);
            if in_fov && in_rng && ~in_occ && ~dropped
                zr = d_true + rangeNoise * randn();
                zb = psi_true + bearingNoise * randn();
                % Simulate PolarFire -> ATSAME70 UART frame roundtrip with CRC-8
                frame = encode_uart_frame(1, 1, zb / (fov_rad/2), zr, 0.9, k);
                [msg, ok] = decode_uart_frame(frame);
                if ok && msg.detected > 0.5
                    last_det = 1;
                    last_zr = msg.estRangeM;
                    last_zb = msg.bearingNorm * (fov_rad/2);
                else
                    last_det = 0;
                end
            else
                last_det = 0;
            end
        end
        det_hist(k) = last_det;

        % Control law selection
        v_cmd = 0.0; w_cmd = 0.0;
        switch methodName
            case 'Baseline_P'
                if last_det
                    ed = last_zr - d_ref;
                    eu = last_zb / (fov_rad/2);
                    v_cmd = (last_zr > d_stop && abs(ed) > 0.05) * (0.90 * ed);
                    v_cmd = v_cmd * max(0.25, 1.0 - 0.6*abs(eu));
                    w_cmd = 2.20 * eu;
                else
                    v_cmd = 0.0;
                    w_cmd = 0.35; % Blind fixed turn
                end

            case 'PID_Hold'
                if last_det
                    ed = last_zr - d_ref;
                    eu = last_zb / (fov_rad/2);
                    int_ed = max(-1.5, min(1.5, int_ed + ed * dt));
                    d_eu = (eu - prev_eu) / dt; prev_eu = eu;
                    v_cmd = 1.05 * ed + 0.35 * int_ed;
                    if last_zr <= d_stop, v_cmd = 0.0; end
                    w_cmd = 2.35 * eu + 0.08 * d_eu;
                else
                    v_cmd = 0.0;
                    w_cmd = 0.0;
                end

            case {'PID_KF_Supervisor', 'PID_KF_APF_Optimal'}
                kf.predict(v_prev, w_prev);
                if last_det && mod(k-1, camRateDiv) == 0
                    kf.update(last_zr, last_zb);
                end
                est_d = kf.x(1);
                est_dd = kf.x(2);
                est_psi = kf.x(3);

                [st, sweepW] = sup.step(last_det > 0.5, est_d, est_psi, kf.initialized);
                state_hist(k) = st;

                switch st
                    case 0 % SEARCH
                        v_cmd = 0.0; w_cmd = sweepW;
                    case 5 % SAFE_STOP
                        v_cmd = -0.15; w_cmd = 0.0; % gentle back-off if inside hard margin
                    case 4 % LOST_SWEEP
                        v_cmd = 0.0; w_cmd = sweepW;
                    case {1, 2, 3} % TRACK / HOLD / KF-COASTING
                        ed = est_d - d_ref;
                        % Conditional integration with gentle leak to prevent overshoot lock
                        if sign(ed) ~= sign(int_ed) && abs(int_ed) > 0.05
                            int_ed = int_ed * 0.50;
                        end
                        if abs(ed) < 0.04
                            int_ed = int_ed * 0.85;
                        else
                            int_ed = max(-0.8, min(0.8, int_ed + ed * dt));
                        end
                        % Velocity feedforward from KF range rate (clamped for stability)
                        v_ff = max(0.0, min(0.75, est_dd + v_prev * cos(est_psi)));
                        v_cmd = 1.25 * ed + 0.55 * int_ed + 0.55 * v_ff;
                        if st == 2 && abs(ed) < 0.03
                            v_cmd = 0.25 * v_ff;
                        end
                        eu = est_psi / (fov_rad/2);
                        d_eu = (eu - prev_eu) / dt; prev_eu = eu;
                        w_cmd = 2.40 * eu + 0.12 * d_eu;
                        % Turn-rate speed adaptation
                        if v_cmd > 0
                            v_cmd = v_cmd * max(0.28, 1.0 - 0.55 * min(1.0, abs(eu)));
                        end
                end

                % APF obstacle avoidance + acceleration limiting for Optimal stack
                if strcmp(methodName, 'PID_KF_APF_Optimal') && ~isempty(obstacles)
                    for oi = 1:size(obstacles, 1)
                        ox = obstacles(oi,1); oy = obstacles(oi,2); orad = obstacles(oi,3);
                        d_obs_c = hypot(xr(k) - ox, yr(k) - oy);
                        clr_now = d_obs_c - orad;
                        d_infl = 0.85; % compact influence clearance [m] so robot stays locked on human
                        if clr_now < d_infl
                            ang_to_obs = atan2(oy - yr(k), ox - xr(k));
                            rel_to_obs = atan2(sin(ang_to_obs - th(k)), cos(ang_to_obs - th(k)));
                            % Only steer strongly if obstacle is ahead
                            if abs(rel_to_obs) < deg2rad(72)
                                steer_sign = -1.0;
                                if rel_to_obs < 0
                                    steer_sign = 1.0;
                                end
                                ratio = max(0.0, (d_infl - clr_now) / d_infl);
                                rep_w = steer_sign * (1.5 * ratio + 2.2 * ratio^2);
                                goal_w_scale = max(0.35, min(1.0, clr_now / 0.55));
                                w_cmd = goal_w_scale * w_cmd + rep_w;
                                if abs(rel_to_obs) < deg2rad(35)
                                    v_cmd = min(v_cmd, max(0.45, 1.15 * clr_now));
                                end
                            end
                        end
                    end
                end
        end

        % Actuator saturation (+ accel limit for Optimal)
        v_lo = 0.0;
        if strcmp(methodName, 'PID_KF_Supervisor') || strcmp(methodName, 'PID_KF_APF_Optimal')
            v_lo = -0.35; % allow gentle reverse trimming to remove overshoot
        end
        v_cmd = max(v_lo, min(v_max, v_cmd));
        w_cmd = max(-w_max, min(w_max, w_cmd));
        if strcmp(methodName, 'PID_KF_APF_Optimal')
            v_cmd = max(v_prev - a_max*dt, min(v_prev + a_max*dt, v_cmd));
            w_cmd = max(w_prev - alpha_max*dt, min(w_prev + alpha_max*dt, w_cmd));
        end

        v_hist(k) = v_cmd; w_hist(k) = w_cmd;
        v_prev = v_cmd; w_prev = w_cmd;

        if k < N
            xr(k+1) = xr(k) + v_cmd * cos(th(k)) * dt;
            yr(k+1) = yr(k) + v_cmd * sin(th(k)) * dt;
            th(k+1) = atan2(sin(th(k) + w_cmd * dt), cos(th(k) + w_cmd * dt));
        end
    end

    % Compute KPIs
    detMask = det_hist > 0.5;
    kpi.rmse_dist_m = sqrt(mean((true_range - d_ref).^2));
    kpi.final_err_m = abs(true_range(end) - d_ref);
    if any(detMask)
        kpi.bearing_rmse_deg = rad2deg(sqrt(mean(true_bearing(detMask).^2)));
    else
        kpi.bearing_rmse_deg = NaN;
    end
    kpi.min_human_dist_m = min(true_range);
    kpi.det_ratio_pct = 100 * mean(detMask);
    if occWin(2) > 0
        postIdx = find((t > occWin(2)) & detMask, 1, 'first');
        if ~isempty(postIdx)
            kpi.reacq_time_s = t(postIdx) - occWin(2);
        else
            kpi.reacq_time_s = Inf;
        end
    else
        kpi.reacq_time_s = 0.0;
    end
    if isinf(min_obs_clr)
        kpi.min_obs_clearance_m = NaN;
    else
        kpi.min_obs_clearance_m = min_obs_clr;
    end
    kpi.collision_free = double((kpi.min_human_dist_m > d_stop) && (isnan(kpi.min_obs_clearance_m) || kpi.min_obs_clearance_m > 0.0));

    out.t = t; out.xh = xh; out.yh = yh; out.xr = xr; out.yr = yr;
    out.theta_r = th; out.v = v_hist; out.w = w_hist;
    out.det = det_hist; out.true_range = true_range; out.true_bearing = true_bearing;
    out.state = state_hist; out.obstacles = obstacles; out.kpi = kpi;
end
