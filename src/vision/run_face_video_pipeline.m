function stats = run_face_video_pipeline()
%RUN_FACE_VIDEO_PIPELINE Real video face detection + KLT tracking + UART link.
%   Runs on MATLAB built-in `visionface.avi` using:
%     1. vision.CascadeObjectDetector (acquisition & periodic re-detection)
%     2. vision.PointTracker (KLT optical flow tracking across frames)
%     3. Pinhole camera range & bearing estimation
%     4. 12-byte UART binary frame encoding + CRC-8 validation
%   Exports annotated multi-frame storyboard and quantitative metrics.

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    addpath(fullfile(projRoot, 'src', 'comm'));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end

    vidPath = fullfile(matlabroot, 'toolbox', 'vision', 'visiondata', 'visionface.avi');
    vidReader = VideoReader(vidPath);
    imgW = vidReader.Width;
    imgH = vidReader.Height;

    % Virtual pinhole camera intrinsics for range/bearing estimation
    fovH_deg = 60.0;
    fx = (imgW / 2) / tand(fovH_deg / 2);
    faceHeightRealM = 0.22; % Typical human face height [m]

    faceDetector = vision.CascadeObjectDetector('MergeThreshold', 4);
    pointTracker = vision.PointTracker('MaxBidirectionalError', 2);

    numPts = 0;
    bboxPoints = [];
    maxFrames = min(150, floor(vidReader.Duration * vidReader.FrameRate));

    frameIdx = 0;
    detFrames = 0;
    kltFrames = 0;
    redetectCount = 0;
    crcPassCount = 0;

    bearingHist = nan(maxFrames, 1);
    rangeHist   = nan(maxFrames, 1);
    modeHist    = zeros(maxFrames, 1); % 0=lost, 1=Cascade, 2=KLT
    sampleKeyFrames = {};
    sampleTitles = {};
    keyIndices = round(linspace(1, maxFrames, 6));

    tStart = tic;
    while hasFrame(vidReader) && frameIdx < maxFrames
        frameIdx = frameIdx + 1;
        frameRGB = readFrame(vidReader);
        frameGray = im2gray(frameRGB);

        detected = 0;
        bbox = [];
        conf = 0;
        mode = 0;

        if numPts < 12
            % Detection mode (Cascade face detector)
            bboxes = faceDetector.step(frameGray);
            if ~isempty(bboxes)
                % Select largest face
                areas = bboxes(:,3) .* bboxes(:,4);
                [~, idx] = max(areas);
                bbox = bboxes(idx, :);

                pts = detectMinEigenFeatures(frameGray, 'ROI', bbox);
                if pts.Count >= 10
                    if numPts > 0
                        release(pointTracker);
                    end
                    initialize(pointTracker, pts.Location, frameGray);
                    oldPts = pts.Location;
                    bboxPoints = bbox2points(bbox);
                    numPts = size(oldPts, 1);
                end
                detected = 1;
                conf = 0.95;
                mode = 1;
                detFrames = detFrames + 1;
                redetectCount = redetectCount + 1;
            end
        else
            % Tracking mode (KLT optical flow)
            [xyPts, isFound] = step(pointTracker, frameGray);
            visiblePts = xyPts(isFound, :);
            oldInliers = oldPts(isFound, :);
            numPts = size(visiblePts, 1);

            if numPts >= 10
                [xform, inlierIdx] = estgeotform2d(oldInliers, visiblePts, 'similarity', 'MaxDistance', 4);
                oldInliers = oldInliers(inlierIdx, :);
                visiblePts = visiblePts(inlierIdx, :);
                bboxPoints = transformPointsForward(xform, bboxPoints);

                xs = bboxPoints(:,1); ys = bboxPoints(:,2);
                x1 = max(1, min(xs)); y1 = max(1, min(ys));
                x2 = min(imgW, max(xs)); y2 = min(imgH, max(ys));
                bbox = [x1, y1, max(1, x2-x1), max(1, y2-y1)];

                oldPts = visiblePts;
                setPoints(pointTracker, oldPts);
                numPts = size(oldPts, 1);

                detected = 1;
                conf = min(0.95, max(0.45, numPts / 40.0));
                mode = 2;
                kltFrames = kltFrames + 1;
            else
                numPts = 0;
            end
        end

        % Geometric range & bearing estimation
        if detected
            cx = bbox(1) + bbox(3)/2;
            bearingNorm = max(-1.0, min(1.0, (cx - imgW/2) / (imgW/2)));
            estRangeM = (fx * faceHeightRealM) / max(10, bbox(4));
            bearingHist(frameIdx) = bearingNorm;
            rangeHist(frameIdx) = estRangeM;
        else
            bearingNorm = 0.0;
            estRangeM = 0.0;
        end
        modeHist(frameIdx) = mode;

        % UART frame encode + CRC-8 loopback verify (simulates PolarFire -> ATSAME70)
        uartFrame = encode_uart_frame(detected, detected, bearingNorm, estRangeM, conf, frameIdx);
        [~, crcOk] = decode_uart_frame(uartFrame);
        if crcOk
            crcPassCount = crcPassCount + 1;
        end

        % Capture keyframes for storyboard
        if any(frameIdx == keyIndices)
            visImg = frameRGB;
            if detected
                lbl = sprintf('%s | d=%.2fm | u=%+.2f', ...
                    ternary(mode == 1, 'FACE-DET', 'KLT-TRK'), estRangeM, bearingNorm);
                col = ternary(mode == 1, 'yellow', 'green');
                visImg = insertObjectAnnotation(visImg, 'rectangle', bbox, lbl, ...
                    'Color', col, 'LineWidth', 3, 'FontSize', 12);
                if mode == 2 && numPts > 0
                    visImg = insertMarker(visImg, oldPts, '+', 'Color', 'cyan', 'Size', 3);
                end
            end
            sampleKeyFrames{end+1} = visImg; %#ok<AGROW>
            sampleTitles{end+1} = sprintf('Frame %d (%.2fs)', frameIdx, frameIdx / vidReader.FrameRate); %#ok<AGROW>
        end
    end

    elapsed = toc(tStart);
    stats.video_file      = 'visionface.avi';
    stats.frames_total    = frameIdx;
    stats.resolution      = sprintf('%dx%d', imgW, imgH);
    stats.processing_fps  = frameIdx / max(elapsed, eps);
    stats.tracking_rate   = 100 * (detFrames + kltFrames) / max(frameIdx, 1);
    stats.cascade_frames  = detFrames;
    stats.klt_frames      = kltFrames;
    stats.redetect_count  = redetectCount;
    stats.uart_crc_pass   = 100 * crcPassCount / max(frameIdx, 1);
    stats.mean_range_m    = mean(rangeHist, 'omitnan');
    stats.std_range_m     = std(rangeHist, 'omitnan');

    save(fullfile(resultsDir, 'face_video_pipeline_results.mat'), ...
        'stats', 'bearingHist', 'rangeHist', 'modeHist');

    % Plot storyboard + telemetry
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1320 760]);
    for k = 1:numel(sampleKeyFrames)
        subplot(2, 3, k);
        imshow(sampleKeyFrames{k});
        title(sampleTitles{k}, 'FontWeight', 'bold');
    end
    sgtitle(sprintf('Real Video Face Detection & KLT Tracking (visionface.avi | %.1f FPS | Track Rate %.1f%% | UART CRC %.0f%%)', ...
        stats.processing_fps, stats.tracking_rate, stats.uart_crc_pass), ...
        'FontSize', 13, 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(resultsDir, 'vision_video_tracking_panel.png'), 'Resolution', 150);
    close(fig);

    fprintf('=== Face Video Pipeline Stats ===\n');
    fprintf('Frames: %d | Res: %s | FPS: %.1f | Track Rate: %.1f%% | Cascade: %d | KLT: %d | UART CRC Pass: %.1f%%\n', ...
        stats.frames_total, stats.resolution, stats.processing_fps, stats.tracking_rate, ...
        stats.cascade_frames, stats.klt_frames, stats.uart_crc_pass);
    fprintf('Estimated Range: %.2f +/- %.2f m\n', stats.mean_range_m, stats.std_range_m);
end

function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end
