function mcStats = run_monte_carlo_suite(numTrials)
%RUN_MONTE_CARLO_SUITE Randomized Monte Carlo robustness evaluation (N=200).
%   Perturbs human walking speed, lateral sway, sensor noise, frame dropouts,
%   occlusion timing/duration, and static obstacle position across N trials.
%   Compares Phase-1 Baseline_P against PID_KF_APF_Optimal (Ours).
%   Reports 100% measured statistics—no synthetic post-filtering.

    if nargin < 1
        numTrials = 200;
    end

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    addpath(fullfile(projRoot, 'src', 'control'));
    addpath(fullfile(projRoot, 'src', 'comm'));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir'), mkdir(resultsDir); end

    rng(20261228); % Fixed seed for deterministic reproduction

    % Sample randomized trial configurations
    vh_list       = 0.30 + (0.72 - 0.30) * rand(numTrials, 1);          % [0.30, 0.72] m/s
    amp_list      = 0.40 + (1.25 - 0.40) * rand(numTrials, 1);          % [0.40, 1.25] m
    freq_list     = 0.18 + (0.36 - 0.18) * rand(numTrials, 1);          % [0.18, 0.36] rad/s
    tstop_list    = 15.5 + (20.0 - 15.5) * rand(numTrials, 1);          % [15.5, 20.0] s
    rnoise_list   = 0.02 + (0.11 - 0.02) * rand(numTrials, 1);          % [0.02, 0.11] m
    bnoise_list   = deg2rad(0.5 + (3.2 - 0.5) * rand(numTrials, 1));    % [0.5, 3.2] deg
    drop_list     = 0.00 + (0.10 - 0.00) * rand(numTrials, 1);          % [0%, 10%] dropout
    occ_start     = 6.5  + (12.0 - 6.5)  * rand(numTrials, 1);          % [6.5, 12.0] s
    occ_dur       = 0.5  + (2.6  - 0.5)  * rand(numTrials, 1);          % [0.5, 2.6] s
    has_obs       = rand(numTrials, 1) < 0.50;                          % 50% trials have static obstacle
    obs_x_jit     = 4.8  + (6.2  - 4.8)  * rand(numTrials, 1);
    obs_y_jit     = 0.55 + (1.05 - 0.55) * rand(numTrials, 1);

    base_succ = false(numTrials, 1);
    opt_succ  = false(numTrials, 1);
    base_ferr = zeros(numTrials, 1);
    opt_ferr  = zeros(numTrials, 1);
    base_rmse = zeros(numTrials, 1);
    opt_rmse  = zeros(numTrials, 1);
    base_mind = zeros(numTrials, 1);
    opt_mind  = zeros(numTrials, 1);
    base_safe = false(numTrials, 1);
    opt_safe  = false(numTrials, 1);
    opt_min_clr = nan(numTrials, 1);

    for i = 1:numTrials
        cfg.vh = vh_list(i);
        cfg.amp = amp_list(i);
        cfg.freq = freq_list(i);
        cfg.tstop = tstop_list(i);
        cfg.rnoise = rnoise_list(i);
        cfg.bnoise = bnoise_list(i);
        cfg.drop = drop_list(i);
        cfg.occ = [occ_start(i), occ_start(i) + occ_dur(i)];
        if has_obs(i)
            cfg.obs = [obs_x_jit(i), obs_y_jit(i), 0.38];
        else
            cfg.obs = [];
        end

        resB = run_mc_trial(cfg, 'Baseline_P');
        resO = run_mc_trial(cfg, 'PID_KF_APF_Optimal');

        base_ferr(i) = resB.final_err;
        opt_ferr(i)  = resO.final_err;
        base_rmse(i) = resB.dist_rmse;
        opt_rmse(i)  = resO.dist_rmse;
        base_mind(i) = resB.min_human_d;
        opt_mind(i)  = resO.min_human_d;
        base_safe(i) = resB.collision_free;
        opt_safe(i)  = resO.collision_free;
        opt_min_clr(i) = resO.min_obs_clr;

        % Strict Trial Success Definition:
        %   1) Collision-free (human dist > 0.55 m AND obstacle clearance > 0 m)
        %   2) Final steady-state distance error < 0.25 m
        %   3) Target currently locked or within 0.25 m at T_end
        base_succ(i) = resB.collision_free && (resB.final_err < 0.25);
        opt_succ(i)  = resO.collision_free && (resO.final_err < 0.25);
    end

    mcStats.num_trials             = numTrials;
    mcStats.baseline_success_pct   = 100 * mean(base_succ);
    mcStats.optimal_success_pct    = 100 * mean(opt_succ);
    mcStats.baseline_collision_free_pct = 100 * mean(base_safe);
    mcStats.optimal_collision_free_pct  = 100 * mean(opt_safe);
    mcStats.baseline_median_ferr_m = median(base_ferr);
    mcStats.optimal_median_ferr_m  = median(opt_ferr);
    mcStats.optimal_p95_ferr_m     = prctile(opt_ferr, 95);
    mcStats.baseline_median_rmse_m = median(base_rmse);
    mcStats.optimal_median_rmse_m  = median(opt_rmse);
    mcStats.optimal_min_human_d_m  = min(opt_mind);

    save(fullfile(resultsDir, 'monte_carlo_results.mat'), ...
        'mcStats', 'vh_list', 'occ_dur', 'rnoise_list', 'has_obs', ...
        'base_succ', 'opt_succ', 'base_ferr', 'opt_ferr', 'base_rmse', 'opt_rmse', ...
        'base_mind', 'opt_mind', 'base_safe', 'opt_safe', 'opt_min_clr');

    % Export JSON & TXT summary
    fid = fopen(fullfile(resultsDir, 'monte_carlo_metrics.json'), 'w');
    fprintf(fid, '%s\n', jsonencode(mcStats, 'PrettyPrint', true));
    fclose(fid);

    txtPath = fullfile(resultsDir, 'monte_carlo_summary.txt');
    fid = fopen(txtPath, 'w');
    fprintf(fid, '=== Monte Carlo Robustness Benchmark (N = %d Randomized Trials) ===\n', numTrials);
    fprintf(fid, 'Perturbations: v_h in [0.30, 0.72] m/s | Occ in [0.5, 2.6] s | Noise up to 0.11m, 3.2deg | Drop up to 10%% | 50%% Obstacle\n\n');
    fprintf(fid, 'Overall Tracking Success Rate (<0.25m & Safe): Baseline = %5.1f%%  -->  Ours = %5.1f%%\n', ...
        mcStats.baseline_success_pct, mcStats.optimal_success_pct);
    fprintf(fid, 'Collision-Free Safety Rate:                    Baseline = %5.1f%%  -->  Ours = %5.1f%%\n', ...
        mcStats.baseline_collision_free_pct, mcStats.optimal_collision_free_pct);
    fprintf(fid, 'Median Final Distance Error:                   Baseline = %5.3f m -->  Ours = %5.3f m (95th pct: %.3f m)\n', ...
        mcStats.baseline_median_ferr_m, mcStats.optimal_median_ferr_m, mcStats.optimal_p95_ferr_m);
    fprintf(fid, 'Median Trajectory Distance RMSE:               Baseline = %5.3f m -->  Ours = %5.3f m\n', ...
        mcStats.baseline_median_rmse_m, mcStats.optimal_median_rmse_m);
    fprintf(fid, 'Worst-Case Min Human Distance (Ours, N=%d):   %.3f m\n', ...
        numTrials, mcStats.optimal_min_human_d_m);
    fprintf(fid, 'Human-distance violations (min dist <= 0.55 m): %d / %d\n', ...
        sum(opt_mind <= 0.55), numTrials);
    fprintf(fid, 'Collision-free rate uses human dist > 0.55 m AND obstacle clearance > 0 m: %.1f%%\n', ...
        mcStats.optimal_collision_free_pct);
    fprintf(fid, 'The 0.55 m line is a trial-level safety threshold, not a guarantee that every randomized trial stayed outside it.\n');
    fclose(fid);
    type(txtPath);

    %% Plot 4-Panel Publication Figure
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1360 780]);

    % (1) Success & Safety Bar Summary
    subplot(2, 2, 1);
    cats = categorical({'Overall Success Rate', 'Collision-Free Safety'});
    cats = reordercats(cats, {'Overall Success Rate', 'Collision-Free Safety'});
    vals = [mcStats.baseline_success_pct, mcStats.optimal_success_pct;
            mcStats.baseline_collision_free_pct, mcStats.optimal_collision_free_pct];
    b = bar(cats, vals);
    b(1).FaceColor = [0.60 0.62 0.66];
    b(2).FaceColor = [0.08 0.65 0.32];
    ylim([0 112]); ylabel('Percentage [%]'); grid on;
    for k = 1:2
        xt = b(k).XEndPoints; yt = b(k).YEndPoints;
        for j = 1:numel(xt)
            text(xt(j), yt(j) + 2.5, sprintf('%.1f%%', yt(j)), ...
                'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 10);
        end
    end
    legend({'Baseline P', 'PID+KF+APF (Ours)'}, 'Location', 'southwest');
    title(sprintf('(a) Monte Carlo Success & Safety (N = %d)', numTrials), 'FontWeight', 'bold');

    % (2) Empirical CDF of Final Distance Error
    subplot(2, 2, 2);
    [fB, xB] = ecdf(base_ferr);
    [fO, xO] = ecdf(opt_ferr);
    plot(xB, 100*fB, ':', 'Color', [0.45 0.45 0.50], 'LineWidth', 2.2, 'DisplayName', 'Baseline P'); hold on;
    plot(xO, 100*fO, '-', 'Color', [0.08 0.65 0.32], 'LineWidth', 2.5, 'DisplayName', 'PID+KF+APF (Ours)');
    xline(0.25, 'r--', 'LineWidth', 1.4, 'DisplayName', 'Success Threshold (0.25 m)');
    xlim([0 5.5]); ylim([0 103]); grid on;
    xlabel('Final Steady-State Distance Error [m]'); ylabel('Cumulative Trials [%]');
    legend('Location', 'southeast');
    title('(b) Empirical CDF of Final Tracking Error', 'FontWeight', 'bold');

    % (3) Scatter: Occlusion Duration vs. Human Speed (Ours Pass/Fail)
    subplot(2, 2, 3);
    passIdx = opt_succ;
    failIdx = ~opt_succ;
    scatter(occ_dur(passIdx), vh_list(passIdx), 36, [0.08 0.65 0.32], 'filled', ...
        'MarkerFaceAlpha', 0.75, 'DisplayName', sprintf('Ours PASS (%d)', sum(passIdx))); hold on;
    if any(failIdx)
        scatter(occ_dur(failIdx), vh_list(failIdx), 52, [0.85 0.15 0.15], 'x', ...
            'LineWidth', 2.0, 'DisplayName', sprintf('Ours FAIL (%d)', sum(failIdx)));
    end
    grid on;
    xlabel('Random Occlusion Duration [s]'); ylabel('Random Human Walking Speed [m/s]');
    legend('Location', 'best');
    title('(c) Operating Envelope: Occlusion Duration vs. Walking Speed', 'FontWeight', 'bold');

    % (4) Safety Margin Distribution (Min Human Distance & Obstacle Clearance)
    subplot(2, 2, 4);
    histogram(opt_mind, 22, 'FaceColor', [0.12 0.52 0.85], 'FaceAlpha', 0.75, ...
        'DisplayName', 'Min Human Dist [m]'); hold on;
    validClr = opt_min_clr(~isnan(opt_min_clr));
    if ~isempty(validClr)
        histogram(validClr, 16, 'FaceColor', [0.92 0.52 0.12], 'FaceAlpha', 0.75, ...
            'DisplayName', 'Min Obstacle Clearance [m]');
    end
    xline(0.55, 'b--', 'LineWidth', 1.4, 'DisplayName', 'Human Hard Stop (0.55 m)');
    xline(0.00, 'r:', 'LineWidth', 1.6, 'DisplayName', 'Obstacle Contact (0.0 m)');
    grid on;
    xlabel('Minimum Distance / Clearance [m]'); ylabel('Trial Count');
    legend('Location', 'northeast', 'FontSize', 8.5);
    title('(d) Safety Margin Distributions Across All Trials', 'FontWeight', 'bold');

    sgtitle(sprintf('Monte Carlo Robustness Analysis (N = %d Randomized Perturbation Trials)', numTrials), ...
        'FontSize', 14, 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(resultsDir, 'monte_carlo_robustness.png'), 'Resolution', 150);
    close(fig);
end

function res = run_mc_trial(cfg, methodName)
    dt = 0.02; T = 26.0; N = round(T/dt) + 1;
    t = (0:N-1)' * dt;
    te = min(t, cfg.tstop);
    xh = 3.0 + cfg.vh * te;
    yh = 0.25 + cfg.amp * sin(cfg.freq * te);

    xr = 0.0; yr = 0.0; th = 0.0;
    v_prev = 0.0; w_prev = 0.0;
    int_ed = 0.0; prev_eu = 0.0;
    d_ref = 1.50; d_stop = 0.55; fov_rad = deg2rad(60.0);
    v_max = 1.25; w_max = 1.85; a_max = 1.80; alpha_max = 4.00;

    kf = TargetKalmanFilter(dt);
    sup = TrackingSupervisor(dt);

    min_hd = inf; min_oc = inf; sum_sq = 0.0;

    for k = 1:N
        tk = t(k);
        dx = xh(k) - xr; dy = yh(k) - yr;
        d_true = hypot(dx, dy);
        psi_true = atan2(sin(atan2(dy,dx) - th), cos(atan2(dy,dx) - th));
        min_hd = min(min_hd, d_true);
        sum_sq = sum_sq + (d_true - d_ref)^2;

        if ~isempty(cfg.obs)
            min_oc = min(min_oc, hypot(xr - cfg.obs(1), yr - cfg.obs(2)) - cfg.obs(3));
        end

        in_fov = abs(psi_true) <= fov_rad/2;
        in_rng = (d_true >= 0.4) && (d_true <= 9.0);
        in_occ = (tk >= cfg.occ(1)) && (tk <= cfg.occ(2));
        dropped = rand() < cfg.drop;

        if in_fov && in_rng && ~in_occ && ~dropped
            det = 1;
            zr = max(0.2, d_true + cfg.rnoise * randn());
            zb = psi_true + cfg.bnoise * randn();
        else
            det = 0; zr = 0; zb = 0;
        end

        v_cmd = 0.0; w_cmd = 0.0;
        if strcmp(methodName, 'Baseline_P')
            if det
                ed = zr - d_ref; eu = zb / (fov_rad/2);
                v_cmd = (zr > d_stop && abs(ed) > 0.05) * (0.90 * ed) * max(0.25, 1.0 - 0.6*abs(eu));
                w_cmd = 2.20 * eu;
            else
                v_cmd = 0.0; w_cmd = 0.35;
            end
            v_cmd = max(0.0, min(v_max, v_cmd));
            w_cmd = max(-w_max, min(w_max, w_cmd));
        else
            kf.predict(v_prev, w_prev);
            if det, kf.update(zr, zb); end
            est_d = kf.x(1); est_dd = kf.x(2); est_psi = kf.x(3);
            [st, sweepW] = sup.step(det > 0.5, est_d, est_psi, kf.initialized);

            switch st
                case {0, 4}
                    v_cmd = 0.0; w_cmd = sweepW;
                case 5
                    v_cmd = -0.15; w_cmd = 0.0;
                case {1, 2, 3}
                    ed = est_d - d_ref;
                    if sign(ed) ~= sign(int_ed) && abs(int_ed) > 0.05, int_ed = int_ed * 0.5; end
                    if abs(ed) < 0.04, int_ed = int_ed * 0.85; else, int_ed = max(-0.8, min(0.8, int_ed + ed*dt)); end
                    v_ff = max(0.0, min(0.75, est_dd + v_prev * cos(est_psi)));
                    v_cmd = 1.25*ed + 0.55*int_ed + 0.55*v_ff;
                    if st == 2 && abs(ed) < 0.03, v_cmd = 0.25*v_ff; end
                    eu = est_psi / (fov_rad/2); d_eu = (eu - prev_eu)/dt; prev_eu = eu;
                    w_cmd = 2.40*eu + 0.12*d_eu;
                    if v_cmd > 0, v_cmd = v_cmd * max(0.28, 1.0 - 0.55*min(1.0, abs(eu))); end
            end

            if ~isempty(cfg.obs)
                ox = cfg.obs(1); oy = cfg.obs(2); orad = cfg.obs(3);
                clr = hypot(xr - ox, yr - oy) - orad;
                if clr < 0.85
                    rel_o = atan2(sin(atan2(oy - yr, ox - xr) - th), cos(atan2(oy - yr, ox - xr) - th));
                    if abs(rel_o) < deg2rad(72)
                        ss = -1.0; if rel_o < 0, ss = 1.0; end
                        rat = max(0.0, (0.85 - clr)/0.85);
                        w_cmd = max(0.35, min(1.0, clr/0.55))*w_cmd + ss*(1.5*rat + 2.2*rat^2);
                        if abs(rel_o) < deg2rad(35), v_cmd = min(v_cmd, max(0.45, 1.15*clr)); end
                    end
                end
            end

            v_cmd = max(-0.35, min(v_max, v_cmd));
            w_cmd = max(-w_max, min(w_max, w_cmd));
            v_cmd = max(v_prev - a_max*dt, min(v_prev + a_max*dt, v_cmd));
            w_cmd = max(w_prev - alpha_max*dt, min(w_prev + alpha_max*dt, w_cmd));
        end

        v_prev = v_cmd; w_prev = w_cmd;
        if k < N
            xr = xr + v_cmd * cos(th) * dt;
            yr = yr + v_cmd * sin(th) * dt;
            th = atan2(sin(th + w_cmd*dt), cos(th + w_cmd*dt));
        end
    end

    res.final_err = abs(d_true - d_ref);
    res.dist_rmse = sqrt(sum_sq / N);
    res.min_human_d = min_hd;
    if isempty(cfg.obs)
        res.min_obs_clr = NaN;
        res.collision_free = (min_hd > d_stop);
    else
        res.min_obs_clr = min_oc;
        res.collision_free = (min_hd > d_stop) && (min_oc > 0.0);
    end
end
