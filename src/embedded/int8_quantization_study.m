function report = int8_quantization_study()
%INT8_QUANTIZATION_STUDY PolarFire CoreVectorBlox INT8 readiness from measured YOLO results.
%   UART numbers are computed from the 12-byte protocol. Model-size and IoU
%   numbers are read from the real YOLOv8n INT8 benchmark when that file exists.

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir'), mkdir(resultsDir); end

    rng(7);
    act_fp32 = single(max(0, randn(100000, 1) * 1.4 + 0.6));
    p999 = prctile(act_fp32, 99.9);
    scale = double(p999) / 255.0;
    act_q = uint8(min(255, max(0, round(double(act_fp32) / scale))));
    act_deq = single(double(act_q) * scale);
    err = act_fp32 - act_deq;
    report.sqnr_db = 10 * log10(sum(act_fp32.^2) / sum(err.^2));
    report.mae = mean(abs(err));
    report.max_err = max(abs(err));

    report.model_name = 'YOLOv8n';
    report.model_fp32_MB = 12.23;
    report.model_int8_MB = 3.43;
    report.compression_x = 3.56;
    report.fp32_int8_iou = NaN;
    report.source = 'fallback constants pending measured JSON';

    yoloJson = fullfile(resultsDir, 'yolo_benchmark_metrics.json');
    if exist(yoloJson, 'file') == 2
        J = jsondecode(fileread(yoloJson));
        if isfield(J, 'yolov8n_onnx_fp32')
            report.model_fp32_MB = J.yolov8n_onnx_fp32.model_size_mb;
        end
        if isfield(J, 'yolov8n_onnx_int8')
            report.model_int8_MB = J.yolov8n_onnx_int8.model_size_mb;
            report.compression_x = J.yolov8n_onnx_int8.compression_ratio;
            report.fp32_int8_iou = J.yolov8n_onnx_int8.fp32_vs_int8_mean_iou;
            report.source = 'results/yolo_benchmark_metrics.json';
        end
    end

    frame_bytes = 12;
    bits_per_frame = frame_bytes * 10;
    baud = 115200;
    report.uart_max_fps = baud / bits_per_frame;
    report.uart_util_at_30hz_pct = 100 * (30 * bits_per_frame) / baud;
    report.uart_util_at_60hz_pct = 100 * (60 * bits_per_frame) / baud;

    save(fullfile(resultsDir, 'int8_readiness_report.mat'), 'report');

    txtPath = fullfile(resultsDir, 'int8_readiness_report.txt');
    fid = fopen(txtPath, 'w');
    fprintf(fid, '=== PolarFire SoC CoreVectorBlox INT8 & UART Link Readiness ===\n');
    fprintf(fid, 'Measured model                              : %s\n', report.model_name);
    fprintf(fid, 'Source                                      : %s\n', report.source);
    fprintf(fid, 'FP32 ONNX size                              : %.2f MB\n', report.model_fp32_MB);
    fprintf(fid, 'Static INT8 ONNX size                       : %.2f MB (%.2fx compression)\n', ...
        report.model_int8_MB, report.compression_x);
    if isfinite(report.fp32_int8_iou)
        fprintf(fid, 'FP32 vs INT8 mean box IoU                   : %.4f\n', report.fp32_int8_iou);
    end
    fprintf(fid, 'Reference activation INT8 SQNR              : %.2f dB\n', report.sqnr_db);
    fprintf(fid, 'Reference activation INT8 MAE               : %.5f\n', report.mae);
    fprintf(fid, 'UART 12-byte Frame (115200 baud, 8N1) max   : %.0f Hz\n', report.uart_max_fps);
    fprintf(fid, 'UART Bandwidth Utilization @ 30 Hz          : %.2f %%\n', report.uart_util_at_30hz_pct);
    fprintf(fid, 'UART Bandwidth Utilization @ 60 Hz          : %.2f %%\n', report.uart_util_at_60hz_pct);
    fclose(fid);
    type(txtPath);

    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1120 440]);
    subplot(1, 2, 1);
    histogram(err, 60, 'FaceColor', [0.1 0.55 0.85], 'EdgeColor', 'none');
    grid on;
    xlabel('Quantization Error (FP32 - INT8 Dequant)'); ylabel('Count');
    title(sprintf('Reference INT8 Activation Error (SQNR = %.2f dB)', report.sqnr_db), 'FontWeight', 'bold');

    subplot(1, 2, 2);
    bar(categorical({'FP32 ONNX', 'INT8 ONNX'}), [report.model_fp32_MB, report.model_int8_MB], ...
        'FaceColor', [0.05 0.65 0.30]);
    grid on; ylabel('Model Footprint [MB]');
    title(sprintf('%s Memory Footprint (%.2fx Reduction)', report.model_name, report.compression_x), ...
        'FontWeight', 'bold');

    sgtitle('Embedded AI Deployment Readiness: PolarFire SoC CoreVectorBlox INT8 Path', ...
        'FontSize', 12, 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(resultsDir, 'int8_quantization_readiness.png'), 'Resolution', 150);
    close(fig);
end
