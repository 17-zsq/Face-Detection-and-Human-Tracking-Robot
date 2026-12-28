function run_all()
%RUN_ALL One-command full reproduction entry point for MathWorks Global Student Challenge.
%   Rebuilds Simulink models, runs vision & UART pipelines, 5x4 benchmark,
%   200-trial Monte Carlo robustness study, 100-trial Multi-Person ID retention
%   benchmark, electro-mechanical endurance & formal safety proof, INT8 study,
%   and the full automated verification suite.

    projRoot = fileparts(mfilename('fullpath'));
    addpath(genpath(fullfile(projRoot, 'src')));
    addpath(fullfile(projRoot, 'tests'));

    fprintf('\n[1/8] Building & persisting Simulink models...\n');
    build_tracking_simulink();
    build_champion_simulink();

    fprintf('\n[2/8] Running Phase-1 baseline simulation...\n');
    run_baseline_sim();

    fprintf('\n[3/8] Running real-video face+KLT & person perception pipelines...\n');
    run_face_video_pipeline();
    run_person_yolo_pipeline();

    fprintf('\n[4/8] Running 5-scenario x 4-controller ablation benchmark...\n');
    run_benchmark_suite();

    fprintf('\n[5/8] Running 200-trial Monte Carlo robustness suite...\n');
    run_monte_carlo_suite(200);

    fprintf('\n[6/8] Running 100-trial Multi-Person ID retention benchmark...\n');
    run_multiperson_id_test();

    fprintf('\n[7/8] Running power/endurance & formal safety barrier analysis + INT8 study...\n');
    run_energy_and_safety_analysis();
    int8_quantization_study();

    fprintf('\n[8/8] Running automated verification suite...\n');
    run_verification_suite();
end
