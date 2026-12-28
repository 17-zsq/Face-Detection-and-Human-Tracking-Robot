function summary = run_verification_suite()
%RUN_VERIFICATION_SUITE Automated acceptance test suite for all project KPIs.
%   Checks UART CRC-8 integrity, vision pipelines, and champion controller KPIs
%   across all 5 benchmark scenarios. Writes PASS/FAIL report to results/.

    projRoot = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(projRoot, 'src', 'comm'));
    resultsDir = fullfile(projRoot, 'results');

    checks = {};
    addCheck = @(name, passed, valStr, reqStr) ...
        setfield(struct('name', name, 'passed', logical(passed), 'val', valStr, 'req', reqStr), 'name', name); %#ok<SFLD>

    % Test 1: UART frame encode/decode roundtrip + bit-flip CRC rejection
    f_ok = encode_uart_frame(1, 1, -0.3456, 2.137, 0.92, 42);
    [m_ok, v_ok] = decode_uart_frame(f_ok);
    f_bad = f_ok; f_bad(6) = bitxor(f_bad(6), uint8(16)); % flip 1 bit
    [~, v_bad] = decode_uart_frame(f_bad);
    t1 = v_ok && ~v_bad && (abs(m_ok.estRangeM - 2.137) < 0.002) && (abs(m_ok.bearingNorm + 0.3456) < 0.001);
    checks{end+1} = addCheck('UART CRC-8 Roundtrip & Fault Rejection', t1, ...
        sprintf('valid=%d, bad_rejected=%d, range=%.3fm', v_ok, ~v_bad, m_ok.estRangeM), 'valid=1, bad_rejected=1');

    % Test 2: Real video face tracking pipeline
    faceMat = fullfile(resultsDir, 'face_video_pipeline_results.mat');
    if exist(faceMat, 'file')
        S = load(faceMat, 'stats');
        t2 = (S.stats.tracking_rate >= 95.0) && (S.stats.uart_crc_pass == 100.0);
        checks{end+1} = addCheck('Face Video KLT Tracking Rate', t2, ...
            sprintf('%.1f%% @ %.1f FPS', S.stats.tracking_rate, S.stats.processing_fps), '>= 95.0%, CRC 100%');
    end

    % Test 3-7: Champion controller KPIs across 5 benchmark scenarios
    bmMat = fullfile(resultsDir, 'benchmark_all_sims.mat');
    if exist(bmMat, 'file')
        B = load(bmMat, 'resultsTable');
        T = B.resultsTable;
        opt = T(strcmp(T.Method, 'PID_KF_APF_Optimal'), :);

        % Nominal S1
        r1 = opt(strcmp(opt.Scenario, 'S1_Nominal_SCurve'), :);
        checks{end+1} = addCheck('S1 Nominal Final Distance Error', r1.Final_Err_m < 0.15, ...
            sprintf('%.3f m', r1.Final_Err_m), '< 0.15 m');
        checks{end+1} = addCheck('S1 Nominal Post-Occlusion Reacq', r1.Reacq_Time_s < 1.0, ...
            sprintf('%.2f s', r1.Reacq_Time_s), '< 1.0 s');

        % Heavy Occlusion S2
        r2 = opt(strcmp(opt.Scenario, 'S2_Heavy_Occlusion'), :);
        checks{end+1} = addCheck('S2 Heavy Occlusion (2.5s) Recovery', isfinite(r2.Reacq_Time_s) && r2.Reacq_Time_s < 1.5, ...
            sprintf('%.2f s (Det=%.1f%%)', r2.Reacq_Time_s, r2.Det_Ratio_pct), '< 1.5 s');

        % Sudden Stop S3
        r3 = opt(strcmp(opt.Scenario, 'S3_Sudden_Stop'), :);
        checks{end+1} = addCheck('S3 Sudden Stop Anti-Collision', r3.Min_Human_Dist_m > 0.55, ...
            sprintf('min dist = %.2f m', r3.Min_Human_Dist_m), '> 0.55 m');

        % Noisy Low-FPS S4
        r4 = opt(strcmp(opt.Scenario, 'S4_Noisy_LowFPS'), :);
        checks{end+1} = addCheck('S4 Low-FPS (10Hz) Noisy Bearing RMSE', r4.Bearing_RMSE_deg < 8.0, ...
            sprintf('%.2f deg', r4.Bearing_RMSE_deg), '< 8.0 deg');

        % Obstacle Avoidance S5
        r5 = opt(strcmp(opt.Scenario, 'S5_Obstacle_Avoid'), :);
        checks{end+1} = addCheck('S5 Static Obstacle Clearance', r5.Min_Obs_Clear_m > 0.05, ...
            sprintf('%.3f m', r5.Min_Obs_Clear_m), '> 0.05 m');
        checks{end+1} = addCheck('S5 Post-Avoidance Tracking Error', r5.Final_Err_m < 0.15, ...
            sprintf('%.3f m (Det=%.1f%%)', r5.Final_Err_m, r5.Det_Ratio_pct), '< 0.15 m');
    end

    % Print & save summary
    nPass = sum(cellfun(@(c) c.passed, checks));
    nTotal = numel(checks);
    summary.passed = nPass;
    summary.total = nTotal;
    summary.all_pass = (nPass == nTotal);

    rptPath = fullfile(resultsDir, 'verification_report.txt');
    fid = fopen(rptPath, 'w');
    fprintf(fid, '=== Automated Verification Suite: %d / %d PASSED ===\n\n', nPass, nTotal);
    for i = 1:nTotal
        c = checks{i};
        tag = 'FAIL';
        if c.passed, tag = 'PASS'; end
        fprintf(fid, '[%s] %-42s | Actual: %-26s | Req: %s\n', tag, c.name, c.val, c.req);
    end
    fclose(fid);
    type(rptPath);
end
