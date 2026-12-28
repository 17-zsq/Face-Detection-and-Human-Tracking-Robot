function stats = run_closed_loop_video_tracking()
%RUN_CLOSED_LOOP_VIDEO_TRACKING Real-video detections driving the tracking controller.
%   Uses visionface.avi Cascade+KLT measurements as the PolarFire perception
%   output, packs them into CRC-8 UART frames, and closes the loop through the
%   ATSAME70 champion controller. The robot starts farther than d_ref so the
%   Project #214 requirement "approach and stop at a predefined distance" is
%   exercised on real video measurements.

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    addpath(fullfile(projRoot, 'src', 'comm'));
    addpath(fullfile(projRoot, 'src', 'control'));
    addpath(fullfile(projRoot, 'src', 'vision'));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end

    faceMat = fullfile(resultsDir, 'face_video_pipeline_results.mat');
    if exist(faceMat, 'file') ~= 2
        run_face_video_pipeline();
    end
    S = load(faceMat, 'stats', 'bearingHist', 'rangeHist', 'modeHist');

    n = S.stats.frames_total;
    dt = 1 / 15; % visionface.avi is 15 FPS
    d_ref = 1.50;
    fov_rad = deg2rad(60.0);

    % The camera is mounted on the robot. Video range/bearing are measured at
    % the initial pose; subsequent robot motion updates the true range.
    firstValid = find(isfinite(S.rangeHist), 1, 'first');
    d0 = S.rangeHist(firstValid);
    xr = 0.0; yr = 0.0; th = 0.0;
    xh = d0; yh = 0.0;

    ctrl = ChampionController(dt);
    t = ((0:n-1)') * dt;
    range_true = zeros(n, 1);
    range_est = nan(n, 1);
    v_hist = zeros(n, 1);
    w_hist = zeros(n, 1);
    state_hist = zeros(n, 1);
    det_hist = zeros(n, 1);
    crc_hist = zeros(n, 1);

    for k = 1:n
        detected = isfinite(S.rangeHist(k));
        bearingNorm = 0.0;
        estRange = 0.0;
        if detected
            bearingNorm = S.bearingHist(k);
            estRange = S.rangeHist(k);
        end
        frame = encode_uart_frame(detected, detected, bearingNorm, estRange, 0.90, k);
        [msg, crcOk] = decode_uart_frame(frame);
        crc_hist(k) = crcOk;
        det = crcOk && msg.detected > 0.5;
        zr = 0.0; zb = 0.0;
        d_true_now = hypot(xh - xr, yh - yr);
        if det
            % Keep the real-video jitter, but shift range/bearing by robot motion.
            zr = max(0.20, d_true_now + (msg.estRangeM - d0));
            zb = msg.bearingNorm * (fov_rad / 2) - th;
            zb = atan2(sin(zb), cos(zb));
        end

        [v_cmd, w_cmd, st] = ctrl.step(det, zr, zb, xr, yr, th, []);
        v_hist(k) = v_cmd;
        w_hist(k) = w_cmd;
        state_hist(k) = st;
        det_hist(k) = det;
        range_est(k) = estRange;

        xr = xr + v_cmd * cos(th) * dt;
        yr = yr + v_cmd * sin(th) * dt;
        th = atan2(sin(th + w_cmd * dt), cos(th + w_cmd * dt));
        range_true(k) = hypot(xh - xr, yh - yr);
    end

    stats.video_file = 'visionface.avi';
    stats.frames_total = n;
    stats.d_ref_m = d_ref;
    stats.initial_true_range_m = range_true(1);
    stats.final_true_range_m = range_true(end);
    stats.final_err_m = abs(range_true(end) - d_ref);
    stats.min_human_dist_m = min(range_true);
    stats.det_ratio_pct = 100 * mean(det_hist);
    stats.uart_crc_pass_pct = 100 * mean(crc_hist);
    stats.mean_abs_range_err_m = mean(abs(range_true - d_ref));
    stats.hold_ratio_pct = 100 * mean(abs(range_true - d_ref) < 0.25);

    save(fullfile(resultsDir, 'closed_loop_video_results.mat'), ...
        'stats', 't', 'range_true', 'range_est', 'v_hist', 'w_hist', 'state_hist', 'det_hist');
    fid = fopen(fullfile(resultsDir, 'closed_loop_video_metrics.json'), 'w');
    fprintf(fid, '%s\n', jsonencode(stats, 'PrettyPrint', true));
    fclose(fid);

    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1280 720]);
    subplot(2, 2, 1);
    plot(t, range_true, 'Color', [0.08 0.55 0.28], 'LineWidth', 2.2); hold on;
    plot(t, range_est, ':', 'Color', [0.15 0.40 0.80], 'LineWidth', 1.6);
    yline(d_ref, 'k--', 'LineWidth', 1.3);
    grid on; xlabel('Time [s]'); ylabel('Range [m]');
    legend({'True robot-human range', 'Vision estimate', 'd_{ref}=1.50 m'}, 'Location', 'best');
    title('(a) Closed-Loop Range from Real Face Video', 'FontWeight', 'bold');

    subplot(2, 2, 2);
    plot(t, v_hist, 'LineWidth', 1.8); hold on;
    plot(t, w_hist, 'LineWidth', 1.6);
    grid on; xlabel('Time [s]'); ylabel('Command');
    legend({'v [m/s]', '\omega [rad/s]'}, 'Location', 'best');
    title('(b) Controller Commands', 'FontWeight', 'bold');

    subplot(2, 2, 3);
    stairs(t, state_hist, 'LineWidth', 1.8);
    ylim([-0.2 5.4]); grid on;
    xlabel('Time [s]'); ylabel('Supervisor state');
    title('(c) 6-State Supervisor Timeline', 'FontWeight', 'bold');

    subplot(2, 2, 4);
    plot(t, abs(range_true - d_ref), 'Color', [0.80 0.25 0.15], 'LineWidth', 2.0);
    yline(0.25, 'k--');
    grid on; xlabel('Time [s]'); ylabel('|d - d_{ref}| [m]');
    title(sprintf('(d) Distance Error  |  final = %.3f m', stats.final_err_m), 'FontWeight', 'bold');

    sgtitle(sprintf(['Real-Video Closed Loop (visionface.avi)  |  det %.1f%%  |  ' ...
        'CRC %.0f%%  |  final err %.3f m'], stats.det_ratio_pct, stats.uart_crc_pass_pct, stats.final_err_m), ...
        'FontSize', 13, 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(resultsDir, 'closed_loop_video_tracking.png'), 'Resolution', 150);
    close(fig);

    txtPath = fullfile(resultsDir, 'closed_loop_video_summary.txt');
    fid = fopen(txtPath, 'w');
    fprintf(fid, '=== Real-Video Closed-Loop Tracking (visionface.avi) ===\n');
    fprintf(fid, 'Initial true range : %.3f m\n', stats.initial_true_range_m);
    fprintf(fid, 'Final true range   : %.3f m (ref %.2f m)\n', stats.final_true_range_m, d_ref);
    fprintf(fid, 'Final distance err : %.3f m\n', stats.final_err_m);
    fprintf(fid, 'Min human distance : %.3f m\n', stats.min_human_dist_m);
    fprintf(fid, 'Detection ratio    : %.1f %%\n', stats.det_ratio_pct);
    fprintf(fid, 'UART CRC pass      : %.1f %%\n', stats.uart_crc_pass_pct);
    fprintf(fid, 'Hold ratio |e|<0.25: %.1f %%\n', stats.hold_ratio_pct);
    fclose(fid);
    type(txtPath);
end
