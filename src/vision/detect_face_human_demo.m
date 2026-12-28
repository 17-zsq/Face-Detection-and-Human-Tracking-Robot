function status = detect_face_human_demo()
%DETECT_FACE_HUMAN_DEMO Phase 1 check of MATLAB Computer Vision & YOLO APIs.
%   Verifies local readiness for Phase 2 two-stage perception:
%     - Face detection via vision.CascadeObjectDetector
%     - YOLO person detection via yolov4ObjectDetector (Computer Vision TB)
%   Runs an offline smoke test on a built-in sample image and saves the
%   annotated result to ../results/vision_face_smoke_test.png.

    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end

    status.cascade_available = (exist('vision.CascadeObjectDetector', 'class') == 8);
    status.yolov4_available  = (exist('yolov4ObjectDetector', 'class') == 8) || (exist('yolov4ObjectDetector', 'file') == 2);
    status.people_detector   = (exist('vision.PeopleDetector', 'class') == 8);

    fprintf('=== Vision Toolbox Readiness Check ===\n');
    fprintf('vision.CascadeObjectDetector : %d\n', status.cascade_available);
    fprintf('vision.PeopleDetector        : %d\n', status.people_detector);
    fprintf('yolov4ObjectDetector         : %d\n', status.yolov4_available);

    % Smoke test face detector on built-in MATLAB image
    sampleImgPath = fullfile(matlabroot, 'toolbox', 'vision', 'visiondata', 'visionteam.jpg');
    if status.cascade_available && exist(sampleImgPath, 'file')
        I = imread(sampleImgPath);
        faceDetector = vision.CascadeObjectDetector('MergeThreshold', 4);
        bboxes = step(faceDetector, I);
        status.sample_faces_detected = size(bboxes, 1);

        I_out = insertObjectAnnotation(I, 'rectangle', bboxes, 'Face', ...
            'LineWidth', 3, 'Color', 'yellow');
        outFile = fullfile(resultsDir, 'vision_face_smoke_test.png');
        imwrite(I_out, outFile);
        fprintf('Face smoke test detected %d face(s) -> %s\n', ...
            status.sample_faces_detected, outFile);
    else
        status.sample_faces_detected = 0;
        fprintf('Skipped face smoke test (detector or sample image missing).\n');
    end
end
