function stats = run_person_yolo_pipeline()
%RUN_PERSON_YOLO_PIPELINE MATLAB person-detection pipeline for Project #214.
%   Detector priority:
%     1. yolov4ObjectDetector, if the Computer Vision YOLO v4 support package is installed
%     2. YOLOv8n ONNX Runtime deep-learning detector, orchestrated from MATLAB
%     3. peopleDetectorACF after 2x upsample, as a MATLAB-native trained detector
%     4. GMM + BlobAnalysis last-resort fallback
%   Results are scored on MATLAB built-in atrium.mp4 and written to results/.

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    addpath(fullfile(projRoot, 'src', 'vision'));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end

    vidPath = fullfile(matlabroot, 'toolbox', 'vision', 'visiondata', 'atrium.mp4');
    vidReader = VideoReader(vidPath);
    maxFrames = min(120, floor(vidReader.Duration * vidReader.FrameRate));

    detector = create_person_detector(projRoot, vidPath, maxFrames);
    fprintf('Person detector backend: %s\n', detector.backend);
    if isfield(detector, 'comparison')
        cmpPath = fullfile(resultsDir, 'matlab_person_detector_comparison.json');
        fidCmp = fopen(cmpPath, 'w');
        fprintf(fidCmp, '%s\n', jsonencode(detector.comparison, 'PrettyPrint', true));
        fclose(fidCmp);
    end

    detFrames = 0;
    personInstances = 0;
    frameIdx = 0;
    keyIndices = round(linspace(40, maxFrames, 4));
    sampleFrames = {};
    sampleTitles = {};
    tStart = tic;

    while hasFrame(vidReader) && frameIdx < maxFrames
        frameIdx = frameIdx + 1;
        I = readFrame(vidReader);
        [bboxes, labels] = detector.detect(I, frameIdx);

        if ~isempty(bboxes) && frameIdx >= 31
            detFrames = detFrames + 1;
            personInstances = personInstances + size(bboxes, 1);
        end

        if any(frameIdx == keyIndices)
            visImg = I;
            if ~isempty(bboxes)
                visImg = insertObjectAnnotation(visImg, 'rectangle', bboxes, labels, ...
                    'Color', 'cyan', 'LineWidth', 3, 'FontSize', 12);
            end
            sampleFrames{end+1} = visImg; %#ok<AGROW>
            sampleTitles{end+1} = sprintf('Frame %d (%d target(s))', frameIdx, size(bboxes, 1)); %#ok<AGROW>
        end
    end

    elapsed = toc(tStart);
    evalFrames = max(1, frameIdx - 30);
    stats.video_file = 'atrium.mp4';
    stats.backend = detector.backend;
    stats.frames_total = frameIdx;
    stats.processing_fps = frameIdx / max(elapsed, eps);
    jsonOut = fullfile(resultsDir, 'matlab_yolo_person_detections.json');
    if strcmp(detector.family, 'yolov8n-onnx') && exist(jsonOut, 'file') == 2
        raw = jsondecode(fileread(jsonOut));
        if isfield(raw, 'processing_fps')
            stats.processing_fps = raw.processing_fps;
        end
    end
    stats.det_rate_post_warmup = 100 * detFrames / evalFrames;
    stats.person_instances = personInstances;
    stats.yolo_available = detector.is_deep_learning;
    stats.detector_family = detector.family;

    save(fullfile(resultsDir, 'person_pipeline_results.mat'), 'stats');

    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1200 720]);
    for k = 1:numel(sampleFrames)
        subplot(2, 2, k);
        imshow(sampleFrames{k});
        title(sampleTitles{k}, 'FontWeight', 'bold');
    end
    sgtitle(sprintf('Human Detection Pipeline (%s | %.1f FPS | Det Rate %.1f%%)', ...
        stats.backend, stats.processing_fps, stats.det_rate_post_warmup), ...
        'FontSize', 12, 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(resultsDir, 'vision_person_pipeline_panel.png'), 'Resolution', 150);
    close(fig);

    fprintf('=== Person Pipeline Stats ===\n');
    fprintf('Backend: %s\n', stats.backend);
    fprintf('Frames: %d | FPS: %.1f | Post-warmup Det Rate: %.1f%% | Instances: %d\n', ...
        stats.frames_total, stats.processing_fps, stats.det_rate_post_warmup, stats.person_instances);
end
