function modelPath = build_supervisor_stateflow()
%BUILD_SUPERVISOR_STATEFLOW Persist a clean hierarchical Stateflow 6-state supervisor.
%   Uses a hierarchical `ACTIVE_TRACKING` superstate around the 5 operational
%   modes (SEARCH, TRACK_FACE, HOLD_DISTANCE, LOST_COASTING, LOST_SWEEP) with a
%   single high-priority outer safety transition into `SAFE_STOP`, eliminating
%   criss-crossing transition lines and label collisions.

    projRoot = fileparts(fileparts(mfilename('fullpath')));
    modelsDir = fullfile(projRoot, 'models');
    resultsDir = fullfile(projRoot, 'results');
    if ~exist(modelsDir, 'dir'), mkdir(modelsDir); end
    if ~exist(resultsDir, 'dir'), mkdir(resultsDir); end

    modelName = 'TrackingSupervisorChart';
    modelPath = fullfile(modelsDir, [modelName '.slx']);
    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    new_system(modelName);
    load_system(modelName);
    set_param(modelName, 'SolverType', 'Fixed-step', 'FixedStep', '0.02', 'StopTime', '1.0');

    add_block('sflib/Chart', [modelName '/Supervisor'], 'Position', [220 70 520 270]);
    add_block('simulink/Sources/Constant', [modelName '/detected'], ...
        'Value', 'true', 'OutDataTypeStr', 'boolean', 'Position', [50 50 95 80]);
    add_block('simulink/Sources/Constant', [modelName '/estRange'], ...
        'Value', '1.50', 'OutDataTypeStr', 'double', 'Position', [50 105 95 135]);
    add_block('simulink/Sources/Constant', [modelName '/estBearing'], ...
        'Value', '0.0', 'OutDataTypeStr', 'double', 'Position', [50 160 95 190]);
    add_block('simulink/Sources/Constant', [modelName '/kfInit'], ...
        'Value', 'true', 'OutDataTypeStr', 'boolean', 'Position', [50 215 95 245]);
    add_block('simulink/Sinks/Terminator', [modelName '/stateOut'], 'Position', [610 110 635 135]);
    add_block('simulink/Sinks/Terminator', [modelName '/sweepOut'], 'Position', [610 195 635 220]);

    rt = sfroot;
    chart = rt.find('-isa', 'Stateflow.Chart', 'Path', [modelName '/Supervisor']);
    chart.ActionLanguage = 'MATLAB';
    chart.ChartUpdate = 'DISCRETE';
    chart.SampleTime = '0.02';

    add_data(chart, 'detected', 'Input', 'boolean');
    add_data(chart, 'estRange', 'Input', 'double');
    add_data(chart, 'estBearing', 'Input', 'double');
    add_data(chart, 'kfInit', 'Input', 'boolean');
    add_data(chart, 'stateId', 'Output', 'double');
    add_data(chart, 'sweepW', 'Output', 'double');
    dLost  = add_data(chart, 'lost_t', 'Local', 'double');
    dSweep = add_data(chart, 'sweep_p', 'Local', 'double');
    dSign  = add_data(chart, 'last_sign', 'Local', 'double');
    dLost.Props.InitialValue  = '0';
    dSweep.Props.InitialValue = '0';
    dSign.Props.InitialValue  = '1';

    % Outer Hierarchical Superstate for Normal Modes (clean single safety exit!)
    sNormal = add_state(chart, 'NORMAL_MODES', [30 30 1120 560], 'NORMAL_MODES');

    % Top Row inside NORMAL_MODES (generous horizontal spacing)
    sSearch = add_state(sNormal, 'SEARCH', [60 95 240 140], sprintf([ ...
        'SEARCH\nentry:\nstateId=0; lost_t=0;\nsweep_p=0; sweepW=0;\n' ...
        'during:\nsweep_p=sweep_p+0.02;\nsweepW=0.55*sin(0.8*sweep_p);']));

    sTrack = add_state(sNormal, 'TRACK_FACE', [450 95 250 140], sprintf([ ...
        'TRACK_FACE\nentry:\nstateId=1; sweepW=0; lost_t=0;\n' ...
        'during:\nif abs(estBearing)>0.026\n  last_sign=sign(estBearing);\nend']));

    sHold = add_state(sNormal, 'HOLD_DISTANCE', [860 95 245 140], sprintf([ ...
        'HOLD_DISTANCE\nentry:\nstateId=2;\nsweepW=0; lost_t=0;']));

    % Bottom Row inside NORMAL_MODES (generous vertical gap y=405)
    sCoast = add_state(sNormal, 'LOST_COASTING', [250 405 250 140], sprintf([ ...
        'LOST_COASTING\nentry:\nstateId=3; sweepW=0;\n' ...
        'during:\nlost_t=lost_t+0.02;']));

    sSweep = add_state(sNormal, 'LOST_SWEEP', [720 405 265 140], sprintf([ ...
        'LOST_SWEEP\nentry:\nstateId=4;\n' ...
        'during:\nsweep_p=sweep_p+0.02;\nsweepW=last_sign*0.65*sin(1.1*sweep_p);']));

    % Dedicated Right-Side Emergency Safety State
    sStop = add_state(chart, 'SAFE_STOP', [1350 230 245 150], sprintf([ ...
        'SAFE_STOP\nentry:\nstateId=5;\nsweepW=0;']));

    % Default transitions
    add_default(sNormal, [180 5]);
    add_default(sSearch, [180 70]);

    % Single clean high-priority safety barrier transition: NORMAL_MODES <-> SAFE_STOP
    tSafeIn = add_trans(sNormal, sStop, '[kfInit && estRange<=0.72]', 3, 9);
    tSafeIn.SourceOClock = 3; tSafeIn.DestinationOClock = 9;
    tSafeOut = add_trans(sStop, sTrack, '[detected && estRange>0.72]', 11, 2);
    tSafeOut.SourceOClock = 11; tSafeOut.DestinationOClock = 2;

    % Clean non-overlapping internal transitions
    add_trans(sSearch, sTrack, '[detected]', 3, 9);
    add_trans(sTrack,  sHold,  '[detected && abs(estRange-1.50)<=0.05]', 2, 10);
    add_trans(sHold,   sTrack, '[detected && abs(estRange-1.50)>0.05]', 8, 4);

    add_trans(sTrack,  sCoast, '[~detected && kfInit]', 7, 1);
    add_trans(sHold,   sCoast, '[~detected && kfInit]', 7, 2);
    add_trans(sCoast,  sTrack, '[detected]', 11, 5);

    add_trans(sCoast,  sSweep, '[lost_t>2.6]', 3, 9);
    add_trans(sSweep,  sTrack, '[detected]', 11, 4);

    add_line(modelName, 'detected/1', 'Supervisor/1', 'autorouting', 'on');
    add_line(modelName, 'estRange/1', 'Supervisor/2', 'autorouting', 'on');
    add_line(modelName, 'estBearing/1', 'Supervisor/3', 'autorouting', 'on');
    add_line(modelName, 'kfInit/1', 'Supervisor/4', 'autorouting', 'on');
    add_line(modelName, 'Supervisor/1', 'stateOut/1', 'autorouting', 'on');
    add_line(modelName, 'Supervisor/2', 'sweepOut/1', 'autorouting', 'on');

    print(['-s' modelName], '-dpng', '-r150', fullfile(resultsDir, 'stateflow_supervisor_model.png'));
    try
        sfprint(chart, 'png', fullfile(resultsDir, 'stateflow_supervisor_chart'), true);
    catch
        print(['-s' modelName], '-dpng', '-r150', fullfile(resultsDir, 'stateflow_supervisor_chart.png'));
    end
    try
        save_system(modelName, modelPath);
    catch
        errPath = [modelPath '.err'];
        if exist(errPath, 'file')
            close_system(modelName, 0);
            movefile(errPath, modelPath, 'f');
            load_system(modelPath);
        end
    end

    sim(modelName, 'StopTime', '0.20');
    close_system(modelName, 0);
    fprintf('Persisted Stateflow supervisor: %s\n', modelPath);
end

function d = add_data(chart, name, scope, dtype)
    d = Stateflow.Data(chart);
    d.Name = name;
    d.Scope = scope;
    d.DataType = dtype;
end

function s = add_state(parent, name, pos, label)
    s = Stateflow.State(parent);
    s.Name = name;
    s.Position = pos;
    s.LabelString = label;
end

function add_default(dest, srcPt)
    t = Stateflow.Transition(dest.Chart);
    t.Destination = dest;
    t.DestinationOClock = 0;
    dstPos = dest.Position;
    t.SourceEndPoint = [srcPt(1), srcPt(2)];
    t.MidPoint = [dstPos(1) + dstPos(3)/2, (srcPt(2) + dstPos(2))/2];
end

function t = add_trans(src, dst, cond, srcClock, dstClock)
    t = Stateflow.Transition(src.Chart);
    t.Source = src;
    t.Destination = dst;
    if nargin >= 5
        t.SourceOClock = srcClock;
        t.DestinationOClock = dstClock;
    end
    t.LabelString = cond;
end
