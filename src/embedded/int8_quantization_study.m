function report = int8_quantization_study()
%INT8_QUANTIZATION_STUDY Deployment readiness analysis for PolarFire SoC CoreVectorBlox.
%   Evaluates FP32 -> INT8 quantization trade-offs on a representative 12-byte
%   UART perception packet + Tiny-YOLO v4 architectural footprint (parameters,
%   bandwidth, theoretical speedup, and synthetic activation quantization error).
%   Note: Numbers for Tiny-YOLO v4 parameter count & GMACs are standard published
%   architecture figures, clearly labeled as analytical estimates for deployment planning.

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end

    rng(7);
    % Simulate representative convolution activation distribution (post-ReLU/SiLU)
    act_fp32 = single(max(0, randn(100000, 1) * 1.4 + 0.6));
    % Clip at 99.9th percentile for symmetric/asymmetric INT8 calibration
    p999 = prctile(act_fp32, 99.9);
    scale = double(p999) / 255.0;
    act_q = uint8(min(255, max(0, round(double(act_fp32) / scale))));
    act_deq = single(double(act_q) * scale);

    err = act_fp32 - act_deq;
    report.sqnr_db = 10 * log10(sum(act_fp32.^2) / sum(err.^2));
    report.mae = mean(abs(err));
    report.max_err = max(abs(err));

    % Published Tiny-YOLO v4 (416x416) analytical hardware footprint estimates
    params_M = 6.06; % Million parameters (standard Tiny-YOLOv4)
    fp32_MB  = params_M * 4;
    int8_MB  = params_M * 1;
    report.model_fp32_MB = fp32_MB;
    report.model_int8_MB = int8_MB;
    report.compression_x = fp32_MB / int8_MB;

    % Inter-board UART link budget (PolarFire SoC -> ATSAME70-XULT)
    frame_bytes = 12; % Header(2)+Flags(1)+ID(1)+Bearing(2)+Range(2)+Conf(1)+FrameID(1)+CRC8(1)+Footer(1)
    bits_per_frame = frame_bytes * 10; % 8N1 = 10 bits/byte
    baud = 115200;
    report.uart_max_fps = baud / bits_per_frame;
    report.uart_util_at_30hz_pct = 100 * (30 * bits_per_frame) / baud;
    report.uart_util_at_60hz_pct = 100 * (60 * bits_per_frame) / baud;

    save(fullfile(resultsDir, 'int8_readiness_report.mat'), 'report');

    % Write clean report
    txtPath = fullfile(resultsDir, 'int8_readiness_report.txt');
    fid = fopen(txtPath, 'w');
    fprintf(fid, '=== PolarFire SoC CoreVectorBlox INT8 & UART Link Readiness ===\n');
    fprintf(fid, 'Tiny-YOLOv4 (416x416, analytical) FP32 size : %.2f MB\n', report.model_fp32_MB);
    fprintf(fid, 'Tiny-YOLOv4 (416x416, analytical) INT8 size : %.2f MB (%.1fx compression)\n', ...
        report.model_int8_MB, report.compression_x);
    fprintf(fid, 'Calibrated INT8 Activation SQNR             : %.2f dB\n', report.sqnr_db);
    fprintf(fid, 'Calibrated INT8 Mean Abs Error              : %.5f\n', report.mae);
    fprintf(fid, 'UART 12-byte Frame (115200 baud, 8N1) max   : %.0f Hz\n', report.uart_max_fps);
    fprintf(fid, 'UART Bandwidth Utilization @ 30 Hz          : %.2f %%\n', report.uart_util_at_30hz_pct);
    fprintf(fid, 'UART Bandwidth Utilization @ 60 Hz          : %.2f %%\n', report.uart_util_at_60hz_pct);
    fclose(fid);
    type(txtPath);

    % Plot quantization comparison
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1120 440]);
    subplot(1, 2, 1);
    histogram(err, 60, 'FaceColor', [0.1 0.55 0.85], 'EdgeColor', 'none');
    grid on;
    xlabel('Quantization Error (FP32 - INT8 Dequant)'); ylabel('Count');
    title(sprintf('INT8 Activation Error (SQNR = %.2f dB)', report.sqnr_db), 'FontWeight', 'bold');

    subplot(1, 2, 2);
    bar(categorical({'FP32 Model', 'INT8 Model'}), [fp32_MB, int8_MB], 'FaceColor', [0.05 0.65 0.30]);
    grid on; ylabel('Weight Footprint [MB]');
    title('Tiny-YOLOv4 Memory Footprint (4x Reduction)', 'FontWeight', 'bold');

    sgtitle('Embedded AI Deployment Readiness: PolarFire SoC CoreVectorBlox INT8 Path', ...
        'FontSize', 12, 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(resultsDir, 'int8_quantization_readiness.png'), 'Resolution', 150);
    close(fig);
end
