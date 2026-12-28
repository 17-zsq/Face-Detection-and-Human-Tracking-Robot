function replay_mc_failures()
%REPLAY_MC_FAILURES Reproduce Monte Carlo RNG and print close-approach trials.
    projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    addpath(fullfile(projRoot, 'src', 'control'));
    S = load(fullfile(projRoot, 'results', 'monte_carlo_results.mat'));
    failIdx = find(S.opt_mind <= 0.55);
    fprintf('Recorded human-distance failures: %s\n', mat2str(failIdx'));

    rng(20261228);
    n = 200;
    vh = 0.30 + (0.72 - 0.30) * rand(n, 1);
    amp = 0.40 + (1.25 - 0.40) * rand(n, 1);
    freq = 0.18 + (0.36 - 0.18) * rand(n, 1);
    tstop = 15.5 + (20.0 - 15.5) * rand(n, 1);
    rnoise = 0.02 + (0.11 - 0.02) * rand(n, 1);
    bnoise = deg2rad(0.5 + (3.2 - 0.5) * rand(n, 1));
    drop = 0.00 + (0.10 - 0.00) * rand(n, 1);
    occs = 6.5 + (12.0 - 6.5) * rand(n, 1);
    occd = 0.5 + (2.6 - 0.5) * rand(n, 1);
    has = rand(n, 1) < 0.50;
    ox = 4.8 + (6.2 - 4.8) * rand(n, 1);
    oy = 0.55 + (1.05 - 0.55) * rand(n, 1);

    for i = 1:n
        cfg.vh = vh(i); cfg.amp = amp(i); cfg.freq = freq(i); cfg.tstop = tstop(i);
        cfg.rnoise = rnoise(i); cfg.bnoise = bnoise(i); cfg.drop = drop(i);
        cfg.occ = [occs(i), occs(i) + occd(i)];
        if has(i), cfg.obs = [ox(i), oy(i), 0.38]; else, cfg.obs = []; end
        consume_trial(cfg, 'Baseline_P');
        rec = consume_trial(cfg, 'PID_KF_APF_Optimal');
        if any(failIdx == i)
            fprintf('\n=== Trial %d min_hd=%.3f occ=[%.2f %.2f] obs=%d ===\n', ...
                i, min(rec(:, 2)), cfg.occ(1), cfg.occ(2), ~isempty(cfg.obs));
            [~, kk] = min(rec(:, 2));
            a = max(1, kk - 12); b = min(size(rec, 1), kk + 8);
            disp(array2table(rec(a:b, :), 'VariableNames', ...
                {'t', 'dtrue', 'est', 'v', 'st', 'det', 'psi'}));
        end
    end
end

function rec = consume_trial(cfg, methodName)
    dt = 0.02; T = 26.0; N = round(T / dt) + 1;
    t = (0:N-1)' * dt;
    te = min(t, cfg.tstop);
    xh = 3.0 + cfg.vh * te;
    yh = 0.25 + cfg.amp * sin(cfg.freq * te);
    xr = 0; yr = 0; th = 0;
    champ = ChampionController(dt);
    rec = zeros(N, 7);
    for k = 1:N
        tk = t(k);
        d = hypot(xh(k) - xr, yh(k) - yr);
        psi = atan2(sin(atan2(yh(k) - yr, xh(k) - xr) - th), ...
                    cos(atan2(yh(k) - yr, xh(k) - xr) - th));
        in_fov = abs(psi) <= deg2rad(30);
        in_rng = (d >= 0.4) && (d <= 9.0);
        in_occ = (tk >= cfg.occ(1)) && (tk <= cfg.occ(2));
        dropped = rand() < cfg.drop;
        det = 0; zr = 0; zb = 0;
        if in_fov && in_rng && ~in_occ && ~dropped
            det = 1;
            zr = max(0.2, d + cfg.rnoise * randn());
            zb = psi + cfg.bnoise * randn();
        end
        if strcmp(methodName, 'Baseline_P')
            if det
                ed = zr - 1.50; eu = zb / deg2rad(30);
                v = (zr > 0.55 && abs(ed) > 0.05) * (0.90 * ed) * max(0.25, 1.0 - 0.6 * abs(eu));
                w = 2.20 * eu;
            else
                v = 0.0; w = 0.35;
            end
            v = max(0.0, min(1.25, v));
            w = max(-1.85, min(1.85, w));
            st = 0; est = zr;
        else
            obs = [];
            if ~isempty(cfg.obs), obs = cfg.obs; end
            [v, w, st, est] = champ.step(det > 0.5, zr, zb, xr, yr, th, obs);
        end
        rec(k, :) = [tk, d, est, v, st, det, psi];
        if k < N
            xr = xr + v * cos(th) * dt;
            yr = yr + v * sin(th) * dt;
            th = atan2(sin(th + w * dt), cos(th + w * dt));
        end
    end
end
