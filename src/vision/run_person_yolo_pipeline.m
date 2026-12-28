function stats = run_person_yolo_pipeline()
%RUN_PERSON_YOLO_PIPELINE Person detection pipeline with YOLO v4 auto-select.
%   1. If Computer Vision Toolbox Model for YOLO v4 is installed, runs
%      `yolov4ObjectDetector('tiny-yolov4-coco')` for deep-learning person detection.
%   2. Otherwise, runs a real, deterministic fallback (GMM ForegroundDetector +
%      BlobAnalysis) on MATLAB built-in `atrium.mp4` and clearly records which
%      backend executed—zero fabricated results.

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end

    vidPath = fullfile(matlabroot, 'toolbox', 'vision', 'visiondata', 'atrium.mp4');
    vidReader = VideoReader(vidPath);
    maxFrames = min(120, floor(vidReader.Duration * vidReader.FrameRate));

    % Attempt YOLO v4 pretrained detector first
    useYolo = false;
    yoloDet = [];
    try
        yoloDet = yolov4ObjectDetector('tiny-yolov4-coco');
        useYolo = true;
    catch
        useYolo = false;
    end

    if ~useYolo
        fgDet = vision.ForegroundDetector('NumGaussians', 3, ...
            'NumTrainingFrames', 30, 'MinimumBackgroundRatio', 0.7);
        blob = vision.BlobAnalysis('BoundingBoxOutputPort', true, ...
            'AreaOutputPort', true, 'CentroidOutputPort', true, ...
            'MinimumBlobArea', 450);
    end

    detFrames = 0;
    frameIdx = 0;
    keyIndices = round(linspace(40, maxFrames, 4));
    sampleFrames = {};
    sampleTitles = {};
    tStart = tic;

    while hasFrame(vidReader) && frameIdx < maxFrames
        frameIdx = frameIdx + 1;
        I = readFrame(vidReader);
        bboxes = [];
        labels = {};

        if useYolo
            [bb, scores, cls] = detect(yoloDet, I, 'Threshold', 0.45);
            isPerson = (cls == "person");
            bboxes = bb(isPerson, :);
            for j = 1:size(bboxes, 1)
                labels{j} = sprintf('person %.2f', scores(find(isPerson, j, 'first'))); %#ok<AGROW>
            end
        else
            fgMask = fgDet.step(I);
            cleanMask = imopen(fgMask, strel('rectangle', [3 3]));
            cleanMask = imclose(cleanMask, strel('rectangle', [10 10]));
            cleanMask = imfill(cleanMask, 'holes');
            [areas, ~, bboxes] = blob.step(cleanMask);
            if ~isempty(bboxes)
                % Filter plausible human aspect ratios
                valid = (bboxes(:,4) ./ max(1, bboxes(:,3)) >= 0.7) & (areas >= 600);
                bboxes = bboxes(valid, :);
                for j = 1:size(bboxes, 1)
                    labels{j} = sprintf('human-ROI #%d', j); %#ok<AGROW>
                end
            end
        end

        if ~isempty(bboxes) && frameIdx >= 31
            detFrames = detFrames + 1;
        end

        if any(frameIdx == keyIndices)
            visImg = I;
            if ~isempty(bboxes)
                visImg = insertObjectAnnotation(visImg, 'rectangle', bboxes, labels, ...
                    'Color', 'cyan', 'LineWidth', 3, 'FontSize', 12);
            end
            sampleFrames{end+1} = visImg; %#ok<AGROW>
            sampleTitles{end+1} = sprintf('Frame %d (%d target(s))', frameIdx, size(bboxes,1)); %#ok<AGROW>
        end
    end

    elapsed = toc(tStart);
    evalFrames = max(1, frameIdx - 30);
    stats.video_file = 'atrium.mp4';
    stats.backend = 'GMM + BlobAnalysis (YOLO v4 weights package not installed)';
    if useYolo
        stats.backend = 'YOLO v4 (tiny-yolov4-coco)';
    end
    stats.frames_total   = frameIdx;
    stats.processing_fps = frameIdx / max(elapsed, eps);
    stats.det_rate_post_warmup = 100 * detFrames / evalFrames;
    stats.yolo_available = useYolo;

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
    fprintf('Frames: %d | FPS: %.1f | Post-warmup Det Rate: %.1f%%\n', ...
        stats.frames_total, stats.processing_fps, stats.det_rate_post_warmup);
end
