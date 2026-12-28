function run_all()
%RUN_ALL One-command full reproduction entry point for MathWorks Global Student Challenge.
%   Rebuilds Simulink models, runs vision & UART pipelines, 5x4 benchmark,
%   200-trial Monte Carlo robustness study, 100-trial Multi-Person ID retention
%   benchmark, electro-mechanical endurance & formal safety proof, INT8 study,
%   and the full automated verification suite.

    projRoot = fileparts(mfilename('fullpath'));
    addpath(genpath(fullfile(projRoot, 'src')));
    addpath(fullfile(projRoot, 'tests'));

    fprintf('\n[1/9] Building & persisting Simulink models...\n');
    build_tracking_simulink();
    build_champion_simulink();

    fprintf('\n[2/9] Running Phase-1 baseline simulation...\n');
    run_baseline_sim();

    fprintf('\n[3/9] Running real-video face+KLT & MATLAB person perception pipelines...\n');
    run_face_video_pipeline();
    run_person_yolo_pipeline();
    run_closed_loop_video_tracking();

    fprintf('\n[4/9] Building Stateflow supervisor chart...\n');
    build_supervisor_stateflow();

    fprintf('\n[5/9] Running 5-scenario x 4-controller ablation benchmark...\n');
    run_benchmark_suite();

    fprintf('\n[6/9] Running 200-trial Monte Carlo robustness suite...\n');
    run_monte_carlo_suite(200);

    fprintf('\n[7/9] Running 100-trial Multi-Person ID retention benchmark...\n');
    run_multiperson_id_test();

    fprintf('\n[8/9] Running power/endurance & formal safety barrier analysis + INT8 study...\n');
    run_energy_and_safety_analysis();
    int8_quantization_study();

    fprintf('\n[9/9] Running automated verification suite...\n');
    run_verification_suite();
end
