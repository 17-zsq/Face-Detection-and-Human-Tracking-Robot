function modelPath = build_supervisor_stateflow()
%BUILD_SUPERVISOR_STATEFLOW Persist a real Stateflow 6-state tracking supervisor.
%   Creates models/TrackingSupervisorChart.slx with SEARCH, TRACK_FACE,
%   HOLD_DISTANCE, LOST_COASTING, LOST_SWEEP and SAFE_STOP.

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

    add_block('sflib/Chart', [modelName '/Supervisor'], 'Position', [220 80 520 280]);
    add_block('simulink/Sources/Constant', [modelName '/detected'], ...
        'Value', 'true', 'OutDataTypeStr', 'boolean', 'Position', [40 40 80 70]);
    add_block('simulink/Sources/Constant', [modelName '/estRange'], ...
        'Value', '1.50', 'OutDataTypeStr', 'double', 'Position', [40 90 80 120]);
    add_block('simulink/Sources/Constant', [modelName '/estBearing'], ...
        'Value', '0.0', 'OutDataTypeStr', 'double', 'Position', [40 140 80 170]);
    add_block('simulink/Sources/Constant', [modelName '/kfInit'], ...
        'Value', 'true', 'OutDataTypeStr', 'boolean', 'Position', [40 190 80 220]);
    add_block('simulink/Sinks/Terminator', [modelName '/stateOut'], 'Position', [430 90 450 110]);
    add_block('simulink/Sinks/Terminator', [modelName '/sweepOut'], 'Position', [430 160 450 180]);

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
    dLost = add_data(chart, 'lost_t', 'Local', 'double');
    dSweep = add_data(chart, 'sweep_p', 'Local', 'double');
    dSign = add_data(chart, 'last_sign', 'Local', 'double');
    dLost.Props.InitialValue = '0';
    dSweep.Props.InitialValue = '0';
    dSign.Props.InitialValue = '1';

    sSearch = add_state(chart, 'SEARCH', [40 50 210 110], sprintf([ ...
        'SEARCH\nentry:\nstateId=0;\nlost_t=0;\nsweep_p=0;\nlast_sign=1;\nsweepW=0;\n' ...
        'during:\nsweep_p=sweep_p+0.02;\nsweepW=0.55*sin(0.8*sweep_p);']));
    sTrack = add_state(chart, 'TRACK_FACE', [300 50 230 110], sprintf([ ...
        'TRACK_FACE\nentry:\nstateId=1; sweepW=0; lost_t=0;\n' ...
        'during:\nif abs(estBearing)>0.026, last_sign=sign(estBearing); end']));
    sHold = add_state(chart, 'HOLD_DISTANCE', [580 50 240 110], sprintf([ ...
        'HOLD_DISTANCE\nentry:\nstateId=2; sweepW=0; lost_t=0;']));
    sCoast = add_state(chart, 'LOST_COASTING', [40 250 230 110], sprintf([ ...
        'LOST_COASTING\nentry:\nstateId=3; sweepW=0;\n' ...
        'during:\nlost_t=lost_t+0.02;']));
    sSweep = add_state(chart, 'LOST_SWEEP', [320 250 230 110], sprintf([ ...
        'LOST_SWEEP\nentry:\nstateId=4;\n' ...
        'during:\nsweep_p=sweep_p+0.02;\nsweepW=last_sign*0.65*sin(1.1*sweep_p);']));
    sStop = add_state(chart, 'SAFE_STOP', [600 250 210 110], sprintf([ ...
        'SAFE_STOP\nentry:\nstateId=5; sweepW=0;']));

    add_default(chart, sSearch);
    add_trans(chart, sSearch, sStop, 'kfInit && estRange<=0.72');
    add_trans(chart, sTrack, sStop, 'kfInit && estRange<=0.72');
    add_trans(chart, sHold, sStop, 'kfInit && estRange<=0.72');
    add_trans(chart, sCoast, sStop, 'kfInit && estRange<=0.72');
    add_trans(chart, sSweep, sStop, 'kfInit && estRange<=0.72');
    add_trans(chart, sStop, sTrack, 'detected && estRange>0.72 && abs(estRange-1.50)>0.05');
    add_trans(chart, sStop, sHold, 'detected && estRange>0.72 && abs(estRange-1.50)<=0.05');

    add_trans(chart, sSearch, sTrack, 'detected && abs(estRange-1.50)>0.05');
    add_trans(chart, sSearch, sHold, 'detected && abs(estRange-1.50)<=0.05');
    add_trans(chart, sTrack, sHold, 'detected && abs(estRange-1.50)<=0.05');
    add_trans(chart, sHold, sTrack, 'detected && abs(estRange-1.50)>0.05');
    add_trans(chart, sTrack, sCoast, '~detected && kfInit');
    add_trans(chart, sHold, sCoast, '~detected && kfInit');
    add_trans(chart, sTrack, sSearch, '~detected && ~kfInit');
    add_trans(chart, sCoast, sTrack, 'detected && abs(estRange-1.50)>0.05');
    add_trans(chart, sCoast, sHold, 'detected && abs(estRange-1.50)<=0.05');
    add_trans(chart, sCoast, sSweep, 'lost_t>2.6');
    add_trans(chart, sSweep, sTrack, 'detected && abs(estRange-1.50)>0.05');
    add_trans(chart, sSweep, sHold, 'detected && abs(estRange-1.50)<=0.05');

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

function s = add_state(chart, name, pos, label)
    s = Stateflow.State(chart);
    s.Name = name;
    s.Position = pos;
    s.LabelString = label;
end

function add_default(chart, dest)
    t = Stateflow.Transition(chart);
    t.Destination = dest;
    t.DestinationOClock = 0;
    src = dest.Position;
    t.SourceEndPoint = [src(1) + src(3)/2, src(2) - 20];
    t.MidPoint = [src(1) + src(3)/2, src(2) - 10];
end

function add_trans(chart, src, dst, cond)
    t = Stateflow.Transition(chart);
    t.Source = src;
    t.Destination = dst;
    t.LabelString = cond;
end
