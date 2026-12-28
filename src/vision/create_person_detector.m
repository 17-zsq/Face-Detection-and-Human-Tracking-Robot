function detector = create_person_detector(projRoot, vidPath, maxFrames)
%CREATE_PERSON_DETECTOR Select the strongest available MATLAB person detector.
%   Supports both full FP32 `models/yolov8n.onnx` (when present locally) and the
%   Git-tracked `models/yolov8n_int8.onnx` (present on every fresh clone), with
%   portable Python interpreter discovery before falling back to native MATLAB
%   YOLOv4 (`tiny-yolov4-coco`), ACF, or GMM + BlobAnalysis.

    detector = struct();
    detector.backend = '';
    detector.family = '';
    detector.is_deep_learning = false;
    detector.detect = [];

    % 1) YOLOv8n ONNX Runtime helper (checks FP32 first, then Git-tracked INT8 ONNX)
    onnxCandidates = {
        fullfile(projRoot, 'models', 'yolov8n.onnx'),      'MATLAB-orchestrated YOLOv8n ONNX Runtime';
        fullfile(projRoot, 'models', 'yolov8n_int8.onnx'), 'MATLAB-orchestrated YOLOv8n-INT8 ONNX Runtime'
    };
    onnxPath = '';
    onnxLabel = '';
    for k = 1:size(onnxCandidates, 1)
        if exist(onnxCandidates{k, 1}, 'file') == 2
            onnxPath = onnxCandidates{k, 1};
            onnxLabel = onnxCandidates{k, 2};
            break;
        end
    end

    pyExe = find_working_python();
    helper = fullfile(projRoot, 'src', 'vision', 'yolo_onnx_detect_video.py');
    jsonOut = fullfile(projRoot, 'results', 'matlab_yolo_person_detections.json');
    if ~isempty(onnxPath) && ~isempty(pyExe) && exist(helper, 'file') == 2
        cmd = sprintf('"%s" "%s" --video "%s" --model "%s" --out "%s" --max-frames %d', ...
            pyExe, helper, vidPath, onnxPath, jsonOut, maxFrames);
        [status, cmdOut] = system(cmd);
        if status == 0 && exist(jsonOut, 'file') == 2
            raw = jsondecode(fileread(jsonOut));
            detector.backend = onnxLabel;
            detector.family = 'yolov8n-onnx';
            detector.is_deep_learning = true;
            detector.detect = @(I, frameIdx) detect_from_json(raw, I, frameIdx);
            fprintf('%s', cmdOut);
            try
                yoloDet = yolov4ObjectDetector('tiny-yolov4-coco');
                detector.comparison.matlab_yolov4_available = true;
                detector.comparison.matlab_yolov4_model = 'tiny-yolov4-coco';
                detector.yolov4 = yoloDet;
            catch
                detector.comparison.matlab_yolov4_available = false;
            end
            return;
        else
            fprintf('YOLOv8n ONNX helper failed, falling through. Status=%d\n%s\n', status, cmdOut);
        end
    end

    % 2) Native MATLAB Computer Vision Toolbox YOLOv4
    try
        yoloDet = yolov4ObjectDetector('tiny-yolov4-coco');
        detector.backend = 'MATLAB YOLOv4 tiny-yolov4-coco';
        detector.family = 'yolov4';
        detector.is_deep_learning = true;
        detector.detect = @(I, ~) detect_yolov4(yoloDet, I);
        return;
    catch
    end

    % 3) MATLAB ACF people detector with 2x upsample
    try
        acf = peopleDetectorACF('inria-100x41');
        detector.backend = 'MATLAB peopleDetectorACF inria-100x41 (2x upsample)';
        detector.family = 'acf';
        detector.is_deep_learning = false;
        detector.detect = @(I, ~) detect_acf(acf, I);
        return;
    catch
    end

    % 4) Classical deterministic fallback
    fgDet = vision.ForegroundDetector('NumGaussians', 3, ...
        'NumTrainingFrames', 30, 'MinimumBackgroundRatio', 0.7);
    blob = vision.BlobAnalysis('BoundingBoxOutputPort', true, ...
        'AreaOutputPort', true, 'CentroidOutputPort', true, ...
        'MinimumBlobArea', 450);
    detector.backend = 'GMM + BlobAnalysis fallback';
    detector.family = 'gmm';
    detector.is_deep_learning = false;
    detector.detect = @(I, ~) detect_gmm(fgDet, blob, I);
end

function pyExe = find_working_python()
    pyExe = '';
    candidates = {'E:\miniconda\envs\yolo\python.exe'};
    try
        pe = pyenv;
        if strlength(pe.Executable) > 0
            candidates{end+1} = char(pe.Executable);
        end
    catch
    end
    candidates{end+1} = 'python';
    for i = 1:numel(candidates)
        c = candidates{i};
        if i == 1 && exist(c, 'file') ~= 2
            continue;
        end
        [st, ~] = system(sprintf('"%s" -c "import cv2, onnxruntime" 2>nul', c));
        if st == 0
            pyExe = c;
            return;
        end
    end
end

function [bboxes, labels] = detect_yolov4(yoloDet, I)
    [bb, scores, cls] = detect(yoloDet, I, 'Threshold', 0.25);
    isPerson = (cls == "person");
    bboxes = bb(isPerson, :);
    scores = scores(isPerson);
    labels = cell(size(bboxes, 1), 1);
    for j = 1:size(bboxes, 1)
        labels{j} = sprintf('person %.2f', scores(j));
    end
end

function [bboxes, labels] = detect_from_json(raw, ~, frameIdx)
    bboxes = zeros(0, 4);
    labels = {};
    if frameIdx > numel(raw.frames)
        return;
    end
    dets = raw.frames(frameIdx).detections;
    if isempty(dets)
        return;
    end
    if isstruct(dets)
        n = numel(dets);
        bboxes = zeros(n, 4);
        labels = cell(n, 1);
        for j = 1:n
            bboxes(j, :) = dets(j).bbox_xywh(:)';
            labels{j} = sprintf('person %.2f', dets(j).score);
        end
    end
end

function [bboxes, labels] = detect_acf(acf, I)
    scale = 2.0;
    Iu = imresize(I, scale);
    [bb, scores] = detect(acf, Iu, 'Threshold', 8, 'WindowStride', 4, 'NumScaleLevels', 12);
    if isempty(bb)
        bboxes = zeros(0, 4);
        labels = {};
        return;
    end
    bboxes = bb / scale;
    labels = cell(size(bboxes, 1), 1);
    for j = 1:size(bboxes, 1)
        labels{j} = sprintf('acf %.1f', scores(j));
    end
end

function [bboxes, labels] = detect_gmm(fgDet, blob, I)
    fgMask = fgDet.step(I);
    cleanMask = imopen(fgMask, strel('rectangle', [3 3]));
    cleanMask = imclose(cleanMask, strel('rectangle', [10 10]));
    cleanMask = imfill(cleanMask, 'holes');
    [areas, ~, bboxes] = blob.step(cleanMask);
    labels = {};
    if ~isempty(bboxes)
        valid = (bboxes(:, 4) ./ max(1, bboxes(:, 3)) >= 0.7) & (areas >= 600);
        bboxes = bboxes(valid, :);
        labels = cell(size(bboxes, 1), 1);
        for j = 1:size(bboxes, 1)
            labels{j} = sprintf('human-ROI #%d', j);
        end
    end
end
