function metrics = run_baseline_sim()
%RUN_BASELINE_SIM Executes HumanTrackingRobotSim, computes KPIs, saves plots.

    projRoot = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(projRoot, 'src'));
    params = init_params();

    modelName = 'HumanTrackingRobotSim';
    modelPath = fullfile(projRoot, 'models', [modelName '.slx']);
    if ~bdIsLoaded(modelName)
        if exist(modelPath, 'file')
            load_system(modelPath);
        else
            build_tracking_simulink();
        end
    end

    out = sim(modelName, 'StopTime', num2str(params.sim.T_end));
    close_system(modelName, 0);

    t            = out.t_sim;
    xh           = out.xh;
    yh           = out.yh;
    xr           = out.xr;
    yr           = out.yr;
    theta_r      = out.theta_r;
    detected     = out.detected;
    true_range   = out.true_range;
    true_bearing = out.true_bearing;
    v_cmd        = out.v_cmd;
    w_cmd        = out.w_cmd;

    %% Compute KPIs
    det_mask = detected > 0.5;
    metrics.detection_ratio     = 100 * mean(det_mask);
    metrics.min_range           = min(true_range);
    metrics.final_range         = true_range(end);
    metrics.final_range_err     = abs(true_range(end) - params.ctrl.d_ref);
    metrics.bearing_rmse_deg    = rad2deg(sqrt(mean(true_bearing(det_mask).^2)));
    metrics.max_v_cmd           = max(v_cmd);
    metrics.max_abs_w_cmd       = max(abs(w_cmd));
    metrics.collision_free      = metrics.min_range > params.safety.d_min_stop;

    % Compute re-acquisition time after occlusion window (10.0 - 11.5 s)
    post_occ = find((t > params.occ.t_end) & det_mask, 1, 'first');
    if ~isempty(post_occ)
        metrics.reacquire_time_s = t(post_occ) - params.occ.t_end;
    else
        metrics.reacquire_time_s = NaN;
    end

    %% Save metrics to text & mat
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end
    save(fullfile(resultsDir, 'baseline_results.mat'), ...
        't', 'xh', 'yh', 'xr', 'yr', 'theta_r', 'detected', ...
        'true_range', 'true_bearing', 'v_cmd', 'w_cmd', 'metrics', 'params');

    fid = fopen(fullfile(resultsDir, 'baseline_metrics.txt'), 'w');
    fprintf(fid, '=== Baseline Simulink Tracking Metrics ===\n');
    fprintf(fid, 'Detection Ratio:        %.2f %%\n', metrics.detection_ratio);
    fprintf(fid, 'Min Safety Distance:    %.3f m (limit > %.2f m)\n', metrics.min_range, params.safety.d_min_stop);
    fprintf(fid, 'Final Distance:         %.3f m (ref = %.2f m)\n', metrics.final_range, params.ctrl.d_ref);
    fprintf(fid, 'Final Distance Error:   %.3f m\n', metrics.final_range_err);
    fprintf(fid, 'Bearing RMSE (det):     %.2f deg\n', metrics.bearing_rmse_deg);
    fprintf(fid, 'Max Linear Speed:       %.3f m/s\n', metrics.max_v_cmd);
    fprintf(fid, 'Max |Angular Speed|:    %.3f rad/s\n', metrics.max_abs_w_cmd);
    fprintf(fid, 'Post-Occlusion Reacq.:  %.3f s\n', metrics.reacquire_time_s);
    fprintf(fid, 'Collision-Free:         %d\n', metrics.collision_free);
    fclose(fid);

    %% Display summary to console
    type(fullfile(resultsDir, 'baseline_metrics.txt'));

    %% Plot summary figure
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1200 760]);

    % (1) 2D Trajectory
    subplot(2, 2, 1);
    plot(xh, yh, 'b--', 'LineWidth', 1.8, 'DisplayName', 'Human Target'); hold on;
    plot(xr, yr, 'r-', 'LineWidth', 2.0, 'DisplayName', 'Tracking Robot');
    plot(xh(1), yh(1), 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 7, 'DisplayName', 'Human Start');
    plot(xr(1), yr(1), 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 7, 'DisplayName', 'Robot Start');
    plot(xh(end), yh(end), 'b^', 'MarkerFaceColor', 'c', 'MarkerSize', 8, 'DisplayName', 'Human End');
    plot(xr(end), yr(end), 'r^', 'MarkerFaceColor', 'y', 'MarkerSize', 8, 'DisplayName', 'Robot End');
    grid on; axis equal;
    xlabel('X [m]'); ylabel('Y [m]');
    title('2D Trajectory: Human vs. Robot');
    legend('Location', 'best');

    % (2) Human-Robot Distance
    subplot(2, 2, 2);
    plot(t, true_range, 'k-', 'LineWidth', 1.8, 'DisplayName', 'True Distance'); hold on;
    yline(params.ctrl.d_ref, 'g--', 'LineWidth', 1.4, 'DisplayName', 'Target d_{ref} = 1.5 m');
    yline(params.safety.d_min_stop, 'r:', 'LineWidth', 1.4, 'DisplayName', 'Safety Stop = 0.5 m');
    xregion(params.occ.t_start, params.occ.t_end, 'FaceColor', [0.9 0.8 0.8], 'FaceAlpha', 0.4, 'DisplayName', 'Occlusion');
    grid on;
    xlabel('Time [s]'); ylabel('Distance [m]');
    title('Following Distance Regulation');
    legend('Location', 'best');

    % (3) Bearing Error & Detection Status
    subplot(2, 2, 3);
    yyaxis left;
    plot(t, rad2deg(true_bearing), 'b-', 'LineWidth', 1.5);
    yline( params.cam.fov_deg/2, 'b:', 'LineWidth', 1.0);
    yline(-params.cam.fov_deg/2, 'b:', 'LineWidth', 1.0);
    ylabel('Bearing Error [deg]');
    yyaxis right;
    stairs(t, detected, 'm-', 'LineWidth', 1.3);
    ylim([-0.15 1.25]);
    ylabel('Detected (0/1)');
    grid on;
    xlabel('Time [s]');
    title('Camera Bearing Error & Detection Flag');

    % (4) Control Commands
    subplot(2, 2, 4);
    plot(t, v_cmd, 'r-', 'LineWidth', 1.6, 'DisplayName', 'v_{cmd} [m/s]'); hold on;
    plot(t, w_cmd, 'b--', 'LineWidth', 1.5, 'DisplayName', '\omega_{cmd} [rad/s]');
    xregion(params.occ.t_start, params.occ.t_end, 'FaceColor', [0.9 0.8 0.8], 'FaceAlpha', 0.4, 'DisplayName', 'Occlusion');
    grid on;
    xlabel('Time [s]'); ylabel('Command');
    title('Tracking Controller Commands');
    legend('Location', 'best');

    sgtitle('Phase 1 Baseline: Face Detection & Human Tracking Robot (Simulink)', ...
        'FontSize', 13, 'FontWeight', 'bold');

    outPng = fullfile(resultsDir, 'baseline_tracking_summary.png');
    exportgraphics(fig, outPng, 'Resolution', 150);
    close(fig);
    fprintf('Saved plot to: %s\n', outPng);
end
