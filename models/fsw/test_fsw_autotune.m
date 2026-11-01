classdef test_fsw_autotune < matlab.unittest.TestCase
    %TEST_FSW_AUTOTUNE Checks for fsw_autotune (rate-loop autotune, ICD-003).
    %   Tests 1 to 3 check autotune_fit.m and autotune_design.m on exact
    %   frequency responses. Tests 4 to 7 run autotune_step.m in a small
    %   linear loop (a PID on K/s/(tau*s + 1) with a delay) and with scripted
    %   inputs: a whole tune, pass-through, start conditions, every abort and
    %   the retry. Test 8 runs the model against the .m (single and double)
    %   and writes back-to-back vectors to models/test-vectors/autotune/.
    %   Tests 9 to 15 fly a whole tune from the ground in
    %   build_autotune_harness.m on fsw_estimator with noisy sensors: the 7"
    %   quad placeholders, deliberately wrong plants (the gains under test
    %   go through the same loop-margin measurement as fsw_rate_ctrl test
    %   10), a second pass, wind, pilot corrections, an abort and a hex-X.
    %   Test 16 is the code generation check. Key numbers go to
    %   results/fsw_autotune_test_metrics.mat.
    %
    %   Run: run_fsw_autotune_tests  (also saves the results .mat)

    properties (Constant)
        G0 = 9.80665
        Abort = struct('mode', 1, 'stick', 2, 'att', 3, 'nan', 4, 'point', 5, 'fit', 6)
        State = struct('idle', 0, 'wait', 1, 'run', 2, 'done', 3, 'aborted', 4)
        Tau7 = 0.045             % s
    end

    properties
        Metrics     % containers.Map shared by all test methods (handle)
        Runs        % containers.Map of cached harness runs (handle)
        FswDir
        HarnessDir
        Harness
        RateHarness
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.FswDir = fileparts(mfilename('fullpath'));
            addpath(fileparts(tc.FswDir));
            setup_model_paths();
            addpath(tc.FswDir);
            define_buses();
            est = estimator_params();
            estimator_buses(est);
            assignin('base', 'est', est);
            rate = rate_ctrl_params();
            rate_ctrl_buses(rate);
            assignin('base', 'rate', rate);
            att = att_ctrl_params();
            att_ctrl_buses(att);
            assignin('base', 'att', att);
            pos = pos_ctrl_params();
            pos_ctrl_buses(pos);
            assignin('base', 'pos', pos);
            ml = mode_logic_params();
            mode_logic_buses(ml);
            assignin('base', 'ml', ml);
            alloc_buses(alloc_params());
            at = autotune_params(rate);
            autotune_buses(at);
            assignin('base', 'at', at);
            for m = {'fsw_estimator', 'fsw_rate_ctrl', 'fsw_allocation', 'fsw_attitude_ctrl', ...
                     'fsw_pos_ctrl', 'fsw_mode_logic', 'fsw_autotune'}
                load_system(fullfile(tc.FswDir, [m{1} '.slx']));
            end
            tc.Metrics = containers.Map();
            tc.Runs = containers.Map();
            tc.HarnessDir = tc.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            tc.Harness = '';
            tc.RateHarness = '';
        end
    end

    methods (TestClassTeardown)
        function saveMetrics(tc)
            for h = {tc.Harness, tc.RateHarness}
                if ~isempty(h{1}) && bdIsLoaded(h{1})
                    close_system(h{1}, 0);
                end
            end
            metrics = struct();
            keys = tc.Metrics.keys;
            for k = 1:numel(keys)
                metrics.(keys{k}) = tc.Metrics(keys{k});
            end
            resultsDir = fullfile(tc.FswDir, 'results');
            if ~isfolder(resultsDir)
                mkdir(resultsDir);
            end
            save(fullfile(resultsDir, 'fsw_autotune_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        %% Fit and design on exact frequency responses
        function t01_buses_and_params(tc)
            at = autotune_params();
            ints = {'periods', 'n_settle', 'n_half', 'n_gap', 'n_wait', 'max_retries'};
            for f = fieldnames(at).'
                if any(strcmp(f{1}, ints))
                    tc.verifyTrue(isinteger(at.(f{1})), f{1});
                else
                    tc.verifyClass(at.(f{1}), 'single', f{1});
                end
            end
            tc.verifyEqual(numel(at.amp_scale), numel(at.periods));
            tc.verifyTrue(all(diff(double(at.periods)) < 0), 'frequencies ascend');
            st = evalin('base', 'AutotuneState');
            tc.verifyFalse(any(strcmp({st.Elements.DataType}, 'double')), 'AutotuneState has a double field');
            mdl = 'fsw_autotune';
            set_param(mdl, 'SimulationCommand', 'update');
            tc.verifyEqual(get_param(mdl, 'FixedStep'), '1e-3');
            tc.verifyEqual(get_param([mdl '/demand_out'], 'OutDataTypeStr'), 'Bus: TorqueThrustDemand');
            tc.verifyEqual(get_param([mdl '/gains'], 'OutDataTypeStr'), 'Bus: RateGains');
        end

        function t02_fit_exact(tc)
            % Recovers random plants in single precision, gives the same
            % answer whatever the scale of K, and refuses what isn't a plant.
            at = autotune_params();
            rs = RandStream('mt19937ar', 'Seed', 3);
            worst = [0 0 0];
            for k = 1:200
                K = 10^(1 + 2*rand(rs));
                tau = 0.01 + 0.09*rand(rs);
                td = 0.0005 + 0.006*rand(rs);
                [gre, gim] = tc.plantResponse(at, K, tau, td);
                [Kf, tf, df, err, ok] = autotune_fit(gre, gim, at);
                tc.verifyTrue(ok);
                worst = max(worst, [abs(Kf/K - 1), abs(tf/tau - 1), abs(df - td)]);
                tc.verifyLessThan(err, 1e-3);
            end
            tc.record('t02_fit_exact', struct('K_rel', worst(1), 'tau_rel', worst(2), 'td_abs', worst(3)));
            tc.verifyLessThan(worst(1), 2e-3);
            tc.verifyLessThan(worst(2), 2e-3);
            tc.verifyLessThan(worst(3), 2e-5);
            % Not a first-order lag and a delay: a double integrator, zeros,
            % NaN, a lag too small to be a motor, an implausible delay.
            [gre, gim] = tc.plantResponse(at, 500, 0.045, 0.002);
            w = 2*pi./(double(at.periods)*1e-3);
            bad = {single(double(gre)./w), single(double(gim)./w)
                   zeros(7, 1, 'single'), zeros(7, 1, 'single')
                   gre*NaN, gim
                   gre, -gim};
            for k = 1:size(bad, 1)
                [~, ~, ~, ~, ok] = autotune_fit(bad{k, 1}, bad{k, 2}, at);
                tc.verifyFalse(ok, sprintf('case %d', k));
            end
            [gre, gim] = tc.plantResponse(at, 500, 0.002, 0.002);
            [~, ~, ~, ~, ok] = autotune_fit(gre, gim, at);
            tc.verifyFalse(ok, 'tau too small');
            [gre, gim] = tc.plantResponse(at, 500, 0.045, 0.03);
            [~, ~, ~, ~, ok] = autotune_fit(gre, gim, at);
            tc.verifyFalse(ok, 'delay too long');
        end

        function t03_design(tc)
            at = autotune_params();
            % The 7" placeholders: the rule gives back the hand-tuned gains.
            rate = rate_ctrl_params();
            [kp, ki, kd, fc, pm, gm, ok] = autotune_design(single(494), single(0.045), single(0.0017), uint8(1), at);
            tc.verifyTrue(ok);
            tc.verifyEqual(double(kp), double(rate.kp(1)), 'RelTol', 0.02);
            tc.verifyEqual(double(ki), double(rate.ki(1)), 'RelTol', 0.03);
            tc.verifyEqual(double(kd), double(rate.kd(1)), 'RelTol', 0.02);
            tc.verifyEqual(double(fc), 15, 'RelTol', 0.02);
            tc.verifyGreaterThan(rad2deg(double(pm)), 60);
            tc.verifyGreaterThan(double(gm), 12);
            % Yaw: PI only, the crossover where the phase margin is the target.
            [kp, ~, kd, fc, pm, ~, ok] = autotune_design(single(44), single(0.045), single(0.0017), uint8(3), at);
            tc.verifyTrue(ok);
            tc.verifyEqual(double(kd), 0);
            tc.verifyEqual(double(pm), double(at.pm_target), 'AbsTol', deg2rad(1));
            tc.verifyLessThan(double(fc), 3);
            tc.verifyEqual(double(kp), double(rate.kp(3)), 'RelTol', 0.25);
            % Same crossover on a heavier or lighter vehicle: only kp moves.
            [kpH, ~, ~, fcH] = autotune_design(single(250), single(0.045), single(0.0017), uint8(1), at);
            tc.verifyEqual(double(kpH)/0.188, 494/250, 'RelTol', 0.03);
            tc.verifyEqual(double(fcH), 15, 'RelTol', 0.02);
            % A long delay: the crossover comes down until the margins hold.
            [~, ~, ~, fcD, pmD, gmD, ok] = autotune_design(single(494), single(0.045), single(0.015), uint8(1), at);
            tc.verifyTrue(ok);
            tc.verifyLessThan(double(fcD), 13);
            tc.verifyGreaterThanOrEqual(double(pmD), double(at.pm_min));
            tc.verifyGreaterThanOrEqual(double(gmD), double(at.gm_min_db));
            % kp outside the ratio of the flying one: refused.
            [~, ~, ~, ~, ~, ~, ok] = autotune_design(single(30), single(0.045), single(0.0017), uint8(1), at);
            tc.verifyFalse(ok);
        end

        %% autotune_step.m in a small linear loop
        function t04_linear_loop_tune(tc)
            % A whole tune against a known plant, with white noise on the
            % gyro. The right K, tau and Td per axis, the gains of the rule.
            at = autotune_params();
            plant = struct('K', [300 700 60], 'tau', [0.03 0.06 0.05], 'td', [0.003 0.002 0.004]);
            L = tc.linearTune(at, plant, 45, 1e-3, []);
            tc.verifyEqual(double(L.last.status.state), tc.State.done);
            tc.verifyTrue(L.last.gains.valid);
            K = double(L.last.status.K); tau = double(L.last.status.tau); td = double(L.last.status.td);
            m = struct('K', K.', 'tau', tau.', 'td', td.', 'retries', max(L.retries), 'duration_s', L.t_done - L.t_run);
            tc.record('t04_linear_loop', m);
            for a = 1:3
                tc.verifyEqual(K(a), plant.K(a), 'RelTol', 0.02);
                tc.verifyEqual(tau(a), plant.tau(a), 'RelTol', 0.05);
                tc.verifyEqual(td(a), plant.td(a), 'AbsTol', 0.5e-3);
            end
            tc.verifyLessThan(m.duration_s, 35);
            % The sine is continuous: it starts and ends at zero, so the
            % largest step between samples is the sine's own slope.
            f = 1./(double(at.periods)*1e-3);
            maxSlope = max(double(at.amp))*max(2*pi*f.*double(at.amp_scale)*1e-3);
            tc.verifyLessThan(max(max(abs(diff(L.inj)))), 1.05*maxSlope);
            tc.verifyLessThanOrEqual(max(abs(L.inj(:, 1))), double(at.amp(1)*max(at.amp_scale)) + 1e-6);
        end

        function t05_passthrough_and_start(tc)
            at = autotune_params();
            s = autotune_state_init(at);
            dem = tc.demand([0.1; -0.2; 0.05], 0.3);
            % Any other mode, disarmed, landed: the demand exactly as it came.
            for m = [0 1 2 3 4 5 6 7]
                [s, o, g] = autotune_step(s, dem, tc.vs(), tc.mode(m, true), tc.mlst(), tc.alog(), at);
                tc.verifyEqual(o.torque_b, dem.torque_b);
                tc.verifyEqual(o.thrust, dem.thrust);
                tc.verifyFalse(g.valid);
            end
            [~, ~, ~, st] = autotune_step(s, dem, tc.vs(), tc.mode(8, false), tc.mlst(), tc.alog(), at);
            tc.verifyEqual(double(st.state), tc.State.idle);
            % Armed in mode 8 but landed, sticks out or throttle off-centre,
            % or rotating, or tilted: waits, no excitation.
            cases = {tc.mode(8, true), tc.mlst('landed', true), tc.vs()
                     tc.mode(8, true), tc.mlst('sticks', [0.1 0 0 0.5]), tc.vs()
                     tc.mode(8, true), tc.mlst('sticks', [0 0 0 0.8]), tc.vs()
                     tc.mode(8, true), tc.mlst(), tc.vs('rate', [1 0 0])
                     tc.mode(8, true), tc.mlst(), tc.vs('tilt', deg2rad(20))};
            for k = 1:size(cases, 1)
                s = autotune_state_init(at);
                [s, o] = tc.runN(s, 2500, dem, cases{k, 3}, cases{k, 1}, cases{k, 2}, at);
                tc.verifyEqual(double(s.state), tc.State.wait, sprintf('case %d', k));
                tc.verifyEqual(o.torque_b, dem.torque_b);
            end
            % Quiet: it starts after exactly n_wait samples of it.
            s = autotune_state_init(at);
            [s, ~] = tc.runN(s, double(at.n_wait), dem, tc.vs(), tc.mode(8, true), tc.mlst(), at);
            tc.verifyEqual(double(s.state), tc.State.wait);
            [s, ~] = tc.runN(s, 1, dem, tc.vs(), tc.mode(8, true), tc.mlst(), at);
            tc.verifyEqual(double(s.state), tc.State.run);
            % A disturbance restarts the quiet time.
            s = autotune_state_init(at);
            [s, ~] = tc.runN(s, 900, dem, tc.vs(), tc.mode(8, true), tc.mlst(), at);
            [s, ~] = tc.runN(s, 1, dem, tc.vs('rate', [0 1 0]), tc.mode(8, true), tc.mlst(), at);
            [s, ~] = tc.runN(s, 900, dem, tc.vs(), tc.mode(8, true), tc.mlst(), at);
            tc.verifyEqual(double(s.state), tc.State.wait);
        end

        function t06_aborts(tc)
            % Each abort stops the excitation on that step, leaves no gains,
            % and the next run needs the mode left and entered again.
            at = autotune_params();
            dem = tc.demand([0; 0; 0], 0.3);
            on = tc.mode(8, true);
            cases = {'mode', tc.mode(4, true), tc.vs(), tc.mlst()
                     'mode', tc.mode(8, false), tc.vs(), tc.mlst()
                     'stick', on, tc.vs(), tc.mlst('sticks', [0 0.4 0 0.5])
                     'att', on, tc.vs('rate', [7 0 0]), tc.mlst()
                     'att', on, tc.vs('tilt', deg2rad(40)), tc.mlst()
                     'nan', on, tc.vs('rate', [NaN 0 0]), tc.mlst()};
            for k = 1:size(cases, 1)
                s = autotune_state_init(at);
                [s, ~] = tc.runN(s, double(at.n_wait) + 1 + 40, dem, tc.vs(), on, tc.mlst(), at);
                tc.verifyEqual(double(s.state), tc.State.run);
                [s, o, g, st] = autotune_step(s, dem, cases{k, 3}, cases{k, 2}, cases{k, 4}, tc.alog(), at);
                tc.verifyEqual(double(st.abort_reason), tc.Abort.(cases{k, 1}), sprintf('case %d', k));
                tc.verifyEqual(o.torque_b, dem.torque_b, sprintf('case %d', k));
                tc.verifyFalse(g.valid);
                tc.verifyFalse(st.injecting);
                if isequal(cases{k, 2}, on)
                    [s, ~] = tc.runN(s, 2000, dem, tc.vs(), on, tc.mlst(), at);
                    tc.verifyEqual(double(s.state), tc.State.aborted, 'stays aborted in the mode');
                end
                [s, ~] = tc.runN(s, 2, dem, tc.vs(), tc.mode(3, true), tc.mlst(), at);
                tc.verifyEqual(double(s.state), tc.State.idle);
                [s, ~] = tc.runN(s, 2, dem, tc.vs(), on, tc.mlst(), at);
                tc.verifyEqual(double(s.state), tc.State.wait);
                tc.verifyEqual(double(s.abort_reason), 0);
            end
            % A failed fit aborts with the fit reason: a plant that isn't one.
            at2 = at;
            at2.fit_err_max = single(1e-9);
            plant = struct('K', [500 500 44], 'tau', [0.045 0.045 0.045], 'td', [0.002 0.002 0.002]);
            L = tc.linearTune(at2, plant, 15, 1e-3, []);
            tc.verifyEqual(double(L.last.status.abort_reason), tc.Abort.fit);
            tc.verifyFalse(L.last.gains.valid);
            tc.verifyEqual(double(L.last.status.state), tc.State.aborted);
            % A kp outside the ratio of the flying one: the same.
            at3 = at;
            at3.gain_ratio = single(1.01);
            at3.kp0 = at.kp0*10;
            L = tc.linearTune(at3, plant, 15, 1e-3, []);
            tc.verifyEqual(double(L.last.status.abort_reason), tc.Abort.fit);
        end

        function t07_retry(tc)
            % A torque bump during one window: the two halves disagree, the
            % point is flown again, the result is still right. A torque
            % that keeps changing frequency uses up the retries and aborts.
            at = autotune_params();
            plant = struct('K', [500 500 44], 'tau', [0.045 0.045 0.045], 'td', [0.002 0.002 0.002]);
            t0 = 1.0 + 0.9;      % the first point's second half, roughly
            L = tc.linearTune(at, plant, 45, 1e-3, @(t) 60*(t > t0 + 0.2 & t < t0 + 0.25));
            tc.verifyEqual(double(L.last.status.state), tc.State.done);
            tc.verifyGreaterThanOrEqual(max(L.retries), 1);
            tc.verifyEqual(double(L.last.status.K(1)), 500, 'RelTol', 0.03);
            L = tc.linearTune(at, plant, 30, 1e-3, @(t) 300*sign(sin(13*t.^2)));
            tc.verifyEqual(double(L.last.status.state), tc.State.aborted);
            tc.verifyEqual(double(L.last.status.abort_reason), tc.Abort.point);
        end

        function t08_model_back_to_back(tc)
            % A tune with a retry and a second, aborted run, recorded from
            % the linear loop, through the model (single) and autotune_step
            % in single and in double.
            at = autotune_params();
            [t, in] = tc.scriptedInputs(at);
            n = numel(t);
            atD = tc.toDouble(at);
            sS = autotune_state_init(at);
            sD = autotune_state_init(atD);
            uS = zeros(n, 3); uD = zeros(n, 3); stS = zeros(n, 1); stD = zeros(n, 1);
            for k = 1:n
                [dem, vs, fm, ms, al] = tc.inputsAt(in, k);
                [sS, oS, ~, tS] = autotune_step(sS, dem, vs, fm, ms, al, at);
                [sD, oD, ~, tD] = autotune_step(sD, dem, vs, fm, ms, al, atD);
                uS(k, :) = oS.torque_b; uD(k, :) = oD.torque_b;
                stS(k) = tS.state; stD(k) = tD.state;
            end
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.busTs('TorqueThrustDemand', in.demand, t), 'demand');
            ds = ds.addElement(tc.busTs('VehicleState', in.vs, t), 'vehicle_state');
            ds = ds.addElement(tc.busTs('FlightMode', in.mode, t), 'flight_mode');
            ds = ds.addElement(tc.busTs('ModeLogicStatus', in.mlst, t), 'ml_status');
            ds = ds.addElement(tc.busTs('AllocLog', in.alog, t), 'alloc_log_prev');
            sim_in = Simulink.SimulationInput('fsw_autotune');
            sim_in = sim_in.setVariable('at', at);
            sim_in = sim_in.setExternalInput(ds);
            sim_in = sim_in.setModelParameter('StopTime', num2str(t(end), 17));
            so = sim(sim_in);
            tc.assertEmpty(so.ErrorMessage);
            out.demand_out = tc.busToStruct(so.yout.get('demand_out').Values);
            out.gains = tc.busToStruct(so.yout.get('gains').Values);
            out.status = tc.busToStruct(so.yout.get('status').Values);
            m = struct('samples', n, ...
                'states_visited', unique(out.status.state).', ...
                'abort_reasons', unique(out.status.abort_reason).', ...
                'retries_max', max(out.status.retries), ...
                'model_vs_matlab_state_mismatch', nnz(double(out.status.state) ~= stS), ...
                'model_vs_matlab_value_max', max(max(abs(out.demand_out.torque_b - uS))), ...
                'single_vs_double_state_mismatch', nnz(stS ~= stD), ...
                'single_vs_double_value_max', max(max(abs(uS - uD))));
            tc.record('t08_back_to_back', m);
            tc.verifyEqual(m.model_vs_matlab_state_mismatch, 0);
            tc.verifyLessThan(m.model_vs_matlab_value_max, 1e-6);
            tc.verifyEqual(m.single_vs_double_state_mismatch, 0);
            tc.verifyLessThan(m.single_vs_double_value_max, 1e-5);
            tc.verifyTrue(all(ismember([0 1 2 3 4], m.states_visited)), 'not every state visited');
            tc.verifyGreaterThanOrEqual(m.retries_max, 1);

            outDir = fullfile(fileparts(tc.FswDir), 'test-vectors', 'autotune');
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            tc.exportVectors(outDir, in, out, at);
            tc.verifyTrue(isfile(fullfile(outDir, 'tune_status.csv')));
        end

        %% Flights: a whole tune from the ground on fsw_estimator
        function t09_nominal_flight(tc)
            r = tc.getRun('nominal');
            m = tc.tuneMetrics(r);
            m.loop = tc.verifyGains(r);
            tc.record('t09_nominal', m);
            tc.verifyEqual(m.state, tc.State.done);
            tc.verifyEqual(m.K, r.vehicle.K.', 'RelTol', [0.03 0.03 0.12]);
            tc.verifyEqual(m.tau, tc.Tau7*[1 1 1], 'RelTol', [0.05 0.05 0.12]);
            tc.verifyLessThan(m.fit_err, 0.05);
            tc.verifyEqual(m.retries, 0);
            rate = rate_ctrl_params();
            tc.verifyEqual(m.kp(1:2), double(rate.kp(1:2)).', 'RelTol', 0.05);
            tc.verifyEqual(m.kd(1:2), double(rate.kd(1:2)).', 'RelTol', 0.05);
            tc.verifyLessThan(m.duration_s, 35);
            tc.verifyLessThan(m.max_tilt_deg, 15);
            tc.verifyLessThan(m.height_change_m, 0.5);
            tc.verifyEqual(m.modes_flown, 8);
            for a = {'roll', 'pitch', 'yaw'}
                tc.verifyGreaterThanOrEqual(m.loop.(a{1}).phase_margin_deg, 45, a{1});
                tc.verifyGreaterThanOrEqual(m.loop.(a{1}).gain_margin_db, 6, a{1});
            end
        end

        function t10_wrong_plants(tc)
            % The plan's proof: fly the default gains on plants they weren't
            % tuned for. The tune finds the plant, and its gains put the
            % roll/pitch crossover back at 15 Hz with the ICD-003 margins.
            m = struct();
            for name = {'heavy', 'light', 'slow_motor', 'fast_motor'}
                r = tc.getRun(name{1});
                mm = tc.tuneMetrics(r);
                rate = rate_ctrl_params();
                mm.loop_before = tc.loopMargins(r, rate);
                mm.loop = tc.verifyGains(r);
                m.(name{1}) = mm;
                tc.verifyEqual(mm.state, tc.State.done, name{1});
                tc.verifyEqual(mm.K(1:2), r.vehicle.K(1:2).', 'RelTol', 0.06, name{1});
                tc.verifyEqual(mm.tau(1:2), double(r.vehicle.pp.prop.tau_motor)*[1 1], 'RelTol', 0.08, name{1});
                for a = {'roll', 'pitch'}
                    lp = mm.loop.(a{1});
                    tc.verifyEqual(lp.crossover_hz, 15, 'RelTol', 0.15, [name{1} ' ' a{1}]);
                    tc.verifyGreaterThanOrEqual(lp.phase_margin_deg, 45, [name{1} ' ' a{1}]);
                    tc.verifyGreaterThanOrEqual(lp.gain_margin_db, 6, [name{1} ' ' a{1}]);
                end
                tc.verifyGreaterThanOrEqual(mm.loop.yaw.phase_margin_deg, 45, name{1});
                tc.verifyGreaterThanOrEqual(mm.loop.yaw.gain_margin_db, 6, name{1});
            end
            tc.record('t10_wrong_plants', m);
        end

        function t11_second_pass(tc)
            % Tuned gains fly the same plant: a second tune agrees with the
            % first. The fit measures the plant, not the controller.
            r1 = tc.getRun('heavy');
            m1 = tc.tuneMetrics(r1);
            r2 = tc.getRun('heavy_pass2');
            m2 = tc.tuneMetrics(r2);
            m = struct('kp1', m1.kp, 'kp2', m2.kp, 'K1', m1.K, 'K2', m2.K);
            tc.record('t11_second_pass', m);
            tc.verifyEqual(m2.state, tc.State.done);
            tc.verifyEqual(m2.kp, m1.kp, 'RelTol', 0.05);
            tc.verifyEqual(m2.K, m1.K, 'RelTol', 0.05);
        end

        function t12_wind(tc)
            % 5 m/s of mean wind and light Dryden turbulence.
            r = tc.getRun('wind');
            m = tc.tuneMetrics(r);
            tc.record('t12_wind', m);
            tc.verifyEqual(m.state, tc.State.done);
            n = tc.tuneMetrics(tc.getRun('nominal'));
            tc.verifyEqual(m.kp, n.kp, 'RelTol', 0.12);
            tc.verifyEqual(m.K, n.K, 'RelTol', 0.12);
        end

        function t13_pilot_corrections(tc)
            % Slow stick corrections below the abort threshold don't stop or
            % disturb the tune: they are not at the injected frequencies.
            % Yaw is the soft axis of the fit (its kp moved 19% here), so
            % it is held to the margins, not to the nominal kp.
            r = tc.getRun('pilot');
            m = tc.tuneMetrics(r);
            m.loop = tc.verifyGains(r);
            tc.record('t13_pilot', m);
            tc.verifyEqual(m.state, tc.State.done);
            n = tc.tuneMetrics(tc.getRun('nominal'));
            tc.verifyEqual(m.kp(1:2), n.kp(1:2), 'RelTol', 0.05);
            tc.verifyGreaterThanOrEqual(m.loop.yaw.phase_margin_deg, 45);
            tc.verifyGreaterThanOrEqual(m.loop.yaw.gain_margin_db, 6);
        end

        function t14_abort_in_flight(tc)
            % A full stick during the tune and an RC loss during the tune:
            % the excitation stops, the gains are withdrawn and the vehicle
            % keeps flying (RC loss: the usual failsafe RTL lands it).
            r = tc.getRun('abort_stick');
            st = r.at;
            k = find(st.abort_reason ~= 0, 1);
            tc.verifyEqual(double(st.abort_reason(k)), tc.Abort.stick);
            tc.verifyFalse(any(st.injecting(k:end)));
            tc.verifyFalse(any(r.gains.valid));
            tc.verifyEqual(r.demand_out.torque_b(k:end, :), r.demand.torque_b(k:end, :));
            tStick = 12;
            lag = st.t(k) - tStick;
            r2 = tc.getRun('abort_rc');
            st = r2.at;
            k = find(st.abort_reason ~= 0, 1);
            tc.verifyEqual(double(st.abort_reason(k)), tc.Abort.mode);
            tc.verifyFalse(any(st.injecting(k:end)));
            fm = double(r2.fm.mode(end));
            tc.verifyEqual(fm, 0, 'landed and disarmed');
            tc.record('t14_abort', struct('stick_abort_after_s', lag, ...
                'rc_abort_after_s', st.t(k) - 12));
            tc.verifyLessThan(lag, 0.1);
        end

        function t15_hex(tc)
            % 7" hex-X, only the parameters changed.
            r = tc.getRun('hex');
            m = tc.tuneMetrics(r);
            m.loop = tc.verifyGains(r);
            tc.record('t15_hex', m);
            tc.verifyEqual(m.state, tc.State.done);
            tc.verifyEqual(m.K(1:2), r.vehicle.K(1:2).', 'RelTol', 0.06);
            for a = {'roll', 'pitch', 'yaw'}
                tc.verifyGreaterThanOrEqual(m.loop.(a{1}).phase_margin_deg, 45, a{1});
                tc.verifyGreaterThanOrEqual(m.loop.(a{1}).gain_margin_db, 6, a{1});
            end
        end

        function t16_codegen(tc)
            gen = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            cfg = Simulink.fileGenControl('getConfig');
            Simulink.fileGenControl('set', 'CodeGenFolder', gen, 'CacheFolder', gen);
            cleanup = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg));
            tc.assumeTrue(logical(license('test', 'Real-Time_Workshop')), ...
                'Simulink Coder not licensed: code generation check skipped');
            ok = true;
            msg = '';
            mdl = 'fsw_autotune';
            genOnly = get_param(mdl, 'GenCodeOnly');
            set_param(mdl, 'GenCodeOnly', 'on');
            % Restore the setting and leave the model clean, or later
            % harness builds refuse to save a model that references it.
            restore = onCleanup(@() set_param(mdl, 'GenCodeOnly', genOnly, 'Dirty', 'off'));
            try
                slbuild(mdl);
            catch err
                ok = false;
                msg = err.message;
            end
            files = dir(fullfile(gen, '**', [mdl '.c']));
            m.codegen_target = get_param(mdl, 'SystemTargetFile');
            m.codegen_ok = ok && ~isempty(files);
            m.codegen_message = msg;
            if ~isempty(files)
                src = fileread(fullfile(files(1).folder, files(1).name));
                m.codegen_c_lines = numel(strfind(src, newline));
                m.reusable_step_signature = ~isempty(regexp(src, ['void ' mdl '_step\(\s*RT_MODEL'], 'once'));
                m.double_tokens = numel(regexp(src, '\<real_T\>|\<double\>', 'match'));
            end
            tc.record('t16_codegen', m);
            tc.verifyTrue(m.codegen_ok, msg);
            tc.verifyEqual(m.double_tokens, 0);
        end
    end

    methods
        %% Unit-test helpers
        function [gre, gim] = plantResponse(~, at, K, tau, td)
            w = 2*pi./(double(at.periods)*1e-3);
            G = K./(1j*w)./(1j*w*tau + 1).*exp(-1j*w*td);
            gre = single(real(G));
            gim = single(imag(G));
        end

        function v = demand(~, torque, thrust)
            v = struct('t_us', uint64(0), 'torque_b', single(torque), 'thrust', single(thrust));
        end

        function v = vs(~, varargin)
            p = inputParser;
            p.addParameter('rate', [0 0 0]);
            p.addParameter('tilt', 0);
            p.parse(varargin{:});
            v = struct('t_us', uint64(0), 'rate_b', single(p.Results.rate(:)), ...
                'q_nb', single([cos(p.Results.tilt/2); sin(p.Results.tilt/2); 0; 0]));
        end

        function v = mode(~, m, armed)
            v = struct('t_us', uint64(0), 'mode', uint8(m), 'armed', logical(armed), ...
                'flags', uint16(15), 'failsafe_reason', uint8(0));
        end

        function v = mlst(~, varargin)
            p = inputParser;
            p.addParameter('landed', false);
            p.addParameter('sticks', [0 0 0 0.5]);
            p.parse(varargin{:});
            v = struct('landed', p.Results.landed, 'sticks', single(p.Results.sticks(:)));
        end

        function v = alog(~)
            v = struct('achieved', zeros(4, 1, 'single'));
        end

        function [s, o] = runN(tc, s, n, dem, vs, fm, ml, at)
            for k = 1:n
                [s, o] = autotune_step(s, dem, vs, fm, ml, tc.alog(), at);
            end
        end

        function L = linearTune(tc, at, plant, T, noise, dist)
            % autotune_step against a PID on K/s/(tau*s + 1) with a delay,
            % at 1 kHz: u[k] goes through a plant.td delay, then the lag and
            % the integrator, per axis. dist(t) is a torque disturbance on
            % all axes.
            rs = RandStream('mt19937ar', 'Seed', 11);
            n = round(T/1e-3);
            rate = rate_ctrl_params();
            s = autotune_state_init(at);
            w = zeros(3, 1); ld = zeros(3, 1); integ = zeros(3, 1); wPrev = zeros(3, 1);
            df = zeros(3, 1);
            dsteps = max(round(plant.td/1e-3), 1);
            buf = zeros(3, max(dsteps) + 1);
            dt = 1e-3;
            uPrev = zeros(3, 1);
            L.inj = zeros(n, 3);
            L.retries = zeros(n, 1);
            L.t_run = NaN; L.t_done = NaN;
            in = tc.emptyLog(n);
            fm = tc.mode(8, true);
            ms = tc.mlst();
            for k = 1:n
                t = (k - 1)*dt;
                d = 0;
                if ~isempty(dist)
                    d = dist(t);
                end
                y = w + noise*randn(rs, 3, 1);
                % The rate controller: regulate to zero
                e = -y;
                df = df + 0.386*((y - wPrev)/dt - df);
                wPrev = y;
                integ = integ + double(rate.ki).*e*dt;
                uc = double(rate.kp).*e + integ - double(rate.kd).*df;
                dem = tc.demand(uc, 0.2);
                dem.t_us = uint64(t*1e6);
                vs = tc.vs('rate', y.');
                vs.t_us = dem.t_us;
                al = struct('achieved', single([0.2; uPrev]));
                in = tc.logInputs(in, k, dem, vs, fm, ms, al);
                [s, o, g, st] = autotune_step(s, dem, vs, fm, ms, al, at);
                u = double(o.torque_b);
                L.inj(k, :) = (u - double(dem.torque_b)).';
                L.retries(k) = st.retries;
                if isnan(L.t_run) && st.state == 2
                    L.t_run = t;
                end
                if isnan(L.t_done) && st.state >= 3
                    L.t_done = t;
                end
                % Plant
                buf = [u, buf(:, 1:end - 1)];
                ud = zeros(3, 1);
                for a = 1:3
                    ud(a) = buf(a, dsteps(a));
                end
                uPrev = u;
                a1 = exp(-dt./plant.tau(:));
                w = w + dt*ld;
                ld = a1.*ld + (1 - a1).*(plant.K(:).*ud + d);
            end
            L.last = struct('gains', g, 'status', st);
            L.in = in;
        end

        function in = emptyLog(~, n)
            in.demand = struct('t_us', zeros(n, 1, 'uint64'), 'torque_b', zeros(n, 3, 'single'), ...
                'thrust', zeros(n, 1, 'single'));
            in.vs = struct('t_us', zeros(n, 1, 'uint64'), 'q_nb', zeros(n, 4, 'single'), ...
                'rate_b', zeros(n, 3, 'single'));
            in.mode = struct('t_us', zeros(n, 1, 'uint64'), 'mode', zeros(n, 1, 'uint8'), ...
                'armed', false(n, 1));
            in.mlst = struct('t_us', zeros(n, 1, 'uint64'), 'landed', false(n, 1), ...
                'sticks', zeros(n, 4, 'single'));
            in.alog = struct('t_us', zeros(n, 1, 'uint64'), 'achieved', zeros(n, 4, 'single'));
        end

        function in = logInputs(~, in, k, dem, vs, fm, ms, al)
            in.demand.t_us(k) = dem.t_us;
            in.demand.torque_b(k, :) = dem.torque_b;
            in.demand.thrust(k) = dem.thrust;
            in.vs.t_us(k) = vs.t_us;
            in.vs.q_nb(k, :) = vs.q_nb;
            in.vs.rate_b(k, :) = vs.rate_b;
            in.mode.t_us(k) = vs.t_us;
            in.mode.mode(k) = fm.mode;
            in.mode.armed(k) = fm.armed;
            in.mlst.t_us(k) = vs.t_us;
            in.mlst.landed(k) = ms.landed;
            in.mlst.sticks(k, :) = ms.sticks;
            in.alog.t_us(k) = vs.t_us;
            in.alog.achieved(k, :) = al.achieved;
        end

        function [t, in] = scriptedInputs(tc, at)
            % A tune with a bump (one retry), then the mode left and a
            % second run aborted by a stick: every state and two reasons.
            plant = struct('K', [500 500 44], 'tau', [0.045 0.045 0.045], 'td', [0.002 0.002 0.002]);
            L = tc.linearTune(at, plant, 45, 1e-3, @(t) 60*(t > 2.1 & t < 2.15));
            in = L.in;
            n = numel(in.vs.t_us);
            t = (0:n - 1).'*1e-3;
            leave = t >= 41 & t < 41.5;
            in.mode.mode(leave) = 3;
            in.mlst.sticks(t >= 43.5, 2) = 0.5;
        end

        function [dem, vs, fm, ms, al] = inputsAt(~, in, k)
            dem = struct('t_us', in.demand.t_us(k), 'torque_b', in.demand.torque_b(k, :).', ...
                'thrust', in.demand.thrust(k));
            vs = struct('t_us', in.vs.t_us(k), 'rate_b', in.vs.rate_b(k, :).', 'q_nb', in.vs.q_nb(k, :).');
            fm = struct('t_us', in.mode.t_us(k), 'mode', in.mode.mode(k), 'armed', in.mode.armed(k), ...
                'flags', uint16(15), 'failsafe_reason', uint8(0));
            ms = struct('landed', in.mlst.landed(k), 'sticks', in.mlst.sticks(k, :).');
            al = struct('achieved', in.alog.achieved(k, :).');
        end

        function s = busTs(~, busName, data, t)
            % Struct of timeseries for a bus inport; fields not in data are 0.
            b = evalin('base', busName);
            s = struct();
            for e = b.Elements.'
                if isfield(data, e.Name)
                    v = data.(e.Name);
                else
                    v = zeros(numel(t), prod(e.Dimensions));
                end
                switch e.DataType
                    case 'boolean'
                        v = logical(v);
                    otherwise
                        v = cast(v, e.DataType);
                end
                s.(e.Name) = timeseries(v, t);
            end
        end

        function exportVectors(~, outDir, in, out, at)
            n = numel(in.vs.t_us);
            streams = struct();
            streams.demand = in.demand;
            streams.vehicle_state = in.vs;
            streams.flight_mode = in.mode;
            streams.ml_status = in.mlst;
            streams.alloc_log_prev = in.alog;
            for f = fieldnames(out).'
                streams.(f{1}) = rmfield(out.(f{1}), 't');
            end
            vectors = streams;
            vectors.at = at;
            vectors.description = ['fsw_autotune back-to-back vectors: 45 s at 1 kHz, a ' ...
                'whole tune in a linear loop. See README.md.'];
            save(fullfile(outDir, 'tune.mat'), '-struct', 'vectors');
            for name = fieldnames(streams).'
                s = streams.(name{1});
                cols = {}; fmts = {}; data = zeros(n, 0);
                for f = fieldnames(s).'
                    v = s.(f{1});
                    a = double(v);
                    if isinteger(v) || islogical(v)
                        fm = '%d';
                    else
                        fm = '%.9g';
                    end
                    for j = 1:size(a, 2)
                        if size(a, 2) == 1
                            cols{end + 1} = f{1}; %#ok<AGROW>
                        else
                            cols{end + 1} = sprintf('%s_%d', f{1}, j - 1); %#ok<AGROW>
                        end
                        fmts{end + 1} = fm; %#ok<AGROW>
                    end
                    data = [data, a]; %#ok<AGROW>
                end
                fid = fopen(fullfile(outDir, sprintf('tune_%s.csv', name{1})), 'w');
                fprintf(fid, '%s\n', strjoin(cols, ','));
                fprintf(fid, [strjoin(fmts, ','), '\n'], data.');
                fclose(fid);
            end
            p = struct();
            for f = fieldnames(at).'
                p.(f{1}) = double(at.(f{1}));
            end
            fid = fopen(fullfile(outDir, 'tune_at_params.json'), 'w');
            fprintf(fid, '%s\n', jsonencode(p, 'PrettyPrint', true));
            fclose(fid);
        end

        %% Flights
        function r = getRun(tc, name)
            %GETRUN Simulate (or return the cached) tune flight `name`.
            if isKey(tc.Runs, name)
                r = tc.Runs(name);
                return
            end
            if isempty(tc.Harness)
                tc.Harness = build_autotune_harness(tc.HarnessDir);
            end
            v = tc.vehicle(1, 0.045, 'quad_x_7in', false);
            rate = rate_ctrl_params();
            T = 46;
            % The default script: arm, ALT_HOLD-style takeoff in mode 8 at
            % switch low, hover stick, then the tune starts on its own.
            ev = {0, 'mode', -1; 3, 'arm', 1; 4, 'thr', 0.8; 6, 'thr', 0.5};
            stick = @(t) zeros(numel(t), 3);
            switch name
                case 'nominal'
                case 'heavy'
                    v = tc.vehicle(2, 0.045, 'quad_x_7in', false);
                case 'light'
                    v = tc.vehicle(0.5, 0.045, 'quad_x_7in', false);
                case 'slow_motor'
                    v = tc.vehicle(1, 0.07, 'quad_x_7in', false);
                case 'fast_motor'
                    v = tc.vehicle(1, 0.025, 'quad_x_7in', false);
                case 'heavy_pass2'
                    v = tc.vehicle(2, 0.045, 'quad_x_7in', false);
                    m1 = tc.tuneMetrics(tc.getRun('heavy'));
                    rate = tc.tunedRate(m1);
                case 'wind'
                    v.envp.wind.mean_n = [5; 0; 0];
                    v.envp.turb.enable = true;
                case 'pilot'
                    % Slow corrections on roll and pitch, 0.15 stick at 0.3 Hz.
                    stick = @(t) 0.15*[sin(2*pi*0.3*t).*(t > 8), cos(2*pi*0.23*t).*(t > 8), 0*t];
                case 'abort_stick'
                    T = 16;
                    ev = [ev; {12, 'roll', 0.5; 12.5, 'roll', 0}];
                case 'abort_rc'
                    T = 40;
                    ev = [ev; {12, 'valid', 0}];
                case 'hex'
                    v = tc.vehicle(1, 0.045, 'hex', false);
            end
            ml = mode_logic_params();
            ml.mode_slots = uint8([8; 3; 4]);
            ml.rtl_alt = single(6);
            tt = (0:0.001:T).';
            rc = tc.rcScript(tt, ev);
            rc(:, 1:3) = rc(:, 1:3) + stick(tt);
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(timeseries(rc, tt), 'rc_in');
            ds = ds.addElement(timeseries([24*ones(size(tt)), ones(size(tt))], tt), 'batt_in');
            in = Simulink.SimulationInput(tc.Harness);
            in = in.setVariable('veh', v.veh);
            in = in.setVariable('pp', v.pp);
            in = in.setVariable('envp', v.envp);
            in = in.setVariable('sp', sensor_params());
            est = estimator_params();
            in = in.setVariable('est', est);
            in = in.setVariable('est_x0', estimator_state_init(est));
            in = in.setVariable('rate', rate);
            in = in.setVariable('rate_x0', rate_ctrl_state_init(rate));
            in = in.setVariable('att', att_ctrl_params());
            pos = pos_ctrl_params();
            pos.hover_thrust = single(v.hover_tn);
            ml.hover_thrust = single(v.hover_tn);
            in = in.setVariable('pos', pos);
            in = in.setVariable('pos_x0', pos_ctrl_state_init(pos));
            in = in.setVariable('ml', ml);
            in = in.setVariable('ml_x0', mode_logic_state_init(ml));
            in = in.setVariable('alloc', v.alloc);
            in = in.setVariable('alloc_x0', alloc_state_init(v.alloc));
            in = in.setVariable('act_delay_steps', 1);
            in = in.setVariable('use_truth', 0);
            in = in.setVariable('rc_period', 0.02);
            at = autotune_params(rate);
            in = in.setVariable('at', at);
            in = in.setVariable('at_x0', autotune_state_init(at));
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(T, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);
            r.at = tc.busToStruct(so.yout.get('at_status').Values);
            r.gains = tc.busToStruct(so.yout.get('at_gains').Values);
            r.fm = tc.busToStruct(so.yout.get('flight_mode').Values);
            r.demand = tc.busToStruct(so.yout.get('demand').Values);
            r.demand_out = tc.busToStruct(so.yout.get('demand_out').Values);
            tr = tc.busToStruct(so.yout.get('plant_truth').Values);
            r.t = r.demand.t;
            r.pos = interp1(tr.t, tr.pos_n, r.t, 'previous');
            r.q = interp1(tr.t, tr.q_nb, r.t, 'previous');
            r.T = T;
            r.vehicle = v;
            tc.Runs(name) = r;
        end

        function v = vehicle(tc, inertiaScale, tau, frame, atAltitude)
            % 7" placeholders, or a 7" hex-X, with the true inertia and motor
            % lag changed, and the allocation that matches the frame. The
            % FSW's gains don't know about either change. atAltitude: hover
            % 50 m up (the rate harness's loop measurement), else the ground.
            veh = plant_params('7in');
            pp = propulsion_params('quad_x_7in');
            if strcmp(frame, 'hex')
                pp7 = pp;
                pp = propulsion_params('hex_x');
                pp.frame.motor_pos_b = pp.frame.motor_pos_b*0.11/0.08;   % 7" arm length
                pp.prop = pp7.prop;
                pp.batt = pp7.batt;
            end
            veh.inertia = veh.inertia*inertiaScale;
            pp.prop.tau_motor = tau;
            envp = environment_params();
            veh.pos0_n = [0; 0; -50*double(atAltitude)];
            rho = isa_troposphere(envp.home.alt_msl_m - veh.pos0_n(3), envp.isa, 0, envp.g);
            kt = pp.prop.kt*rho/pp.sim.rho_ref;
            n = pp.frame.num_motors;
            t_max = kt*pp.prop.omega_max^2;
            v.hover_tn = veh.mass*tc.G0/(n*t_max);
            if atAltitude
                pp.sim.omega0(1:n) = pp.prop.omega_max*sqrt(v.hover_tn);
            end
            Bm = zeros(3, n);
            for i = 1:n
                e = zeros(8, 1);
                e(i) = 1;
                [~, mi] = motor_wrench(e, pp.prop.kq/pp.prop.kt*e, pp.frame.motor_pos_b, ...
                    pp.frame.motor_axis_b, pp.frame.motor_dir, n);
                Bm(:, i) = mi;
            end
            v.tau_max = 0.5*sum(abs(Bm), 2)*t_max;
            v.K = v.tau_max./diag(veh.inertia);
            v.alloc = alloc_params(pp);
            v.veh = veh;
            v.pp = pp;
            v.envp = envp;
            v.frame = frame;
            v.inertia_scale = inertiaScale;
            v.tau = tau;
        end

        function x = rcScript(~, t, ev)
            % [channels(16) failsafe valid] at times t from {t0, field, value}
            % events (each holds until the next one for that field).
            idx = struct('roll', 1, 'pitch', 2, 'yaw', 3, 'thr', 4, 'arm', 5, 'mode', 6, ...
                'rtl', 7, 'valid', 18);
            x = zeros(numel(t), 18);
            x(:, 5) = -1; x(:, 7) = -1; x(:, 18) = 1;
            [~, order] = sort(cell2mat(ev(:, 1)));
            for k = order.'
                x(t >= ev{k, 1} - 1e-9, idx.(ev{k, 2})) = ev{k, 3};
            end
        end

        function m = tuneMetrics(tc, r)
            st = r.at;
            run = st.state == tc.State.run;
            i0 = find(run, 1);
            i1 = find(st.state == tc.State.done | st.state == tc.State.aborted, 1);
            if isempty(i1)
                i1 = numel(st.t);
            end
            k = r.t >= st.t(i0) & r.t <= st.t(i1);
            tilt = 2*acosd(min(hypot(r.q(k, 1), r.q(k, 4))./sqrt(sum(r.q(k, :).^2, 2)), 1));
            p = r.pos(k, :);
            m = struct('state', double(st.state(end)), 'abort_reason', double(st.abort_reason(end)), ...
                'retries', max(double(st.retries)), 'K', st.K(end, :), 'tau', st.tau(end, :), ...
                'td', st.td(end, :), 'fit_err', max(st.fit_err(end, :)), ...
                'fc_pred', st.fc_pred(end, :), 'pm_pred_deg', rad2deg(st.pm_pred(end, :)), ...
                'gm_pred_db', st.gm_pred(end, :), 'kp', r.gains.kp(end, :), ...
                'ki', r.gains.ki(end, :), 'kd', r.gains.kd(end, :), ...
                'valid', logical(r.gains.valid(end)), 'duration_s', st.t(i1) - st.t(i0), ...
                'max_tilt_deg', max(tilt), 'height_change_m', max(p(:, 3)) - min(p(:, 3)), ...
                'max_drift_m', max(hypot(p(:, 1) - p(1, 1), p(:, 2) - p(1, 2))), ...
                'max_inj_rate', max(max(abs(r.demand_out.torque_b(k, :) - r.demand.torque_b(k, :)))), ...
                'modes_flown', unique(double(r.fm.mode(r.fm.t >= st.t(i0) & r.fm.t <= st.t(i1)))).');
        end

        function rate = tunedRate(~, m)
            rate = rate_ctrl_params();
            rate.kp = single(m.kp(:));
            rate.ki = single(m.ki(:));
            rate.kd = single(m.kd(:));
            rate.kff = single(m.kd(:));
        end

        function lp = verifyGains(tc, r)
            % The gains the run published, on the same plant.
            lp = tc.loopMargins(r, tc.tunedRate(tc.tuneMetrics(r)));
        end

        function lp = loopMargins(tc, r, rate)
            % fsw_rate_ctrl test 10's measurement: a multisine injected
            % between the controller and allocation, loop broken there.
            if isempty(tc.RateHarness)
                tc.RateHarness = build_rate_ctrl_harness(tc.HarnessDir);
            end
            v = tc.vehicle(r.vehicle.inertia_scale, r.vehicle.tau, r.vehicle.frame, true);
            sp = sensor_params('ideal', true);
            sp.imu.aaf_enable = true;
            sp = sensor_params_derive(sp);
            est = estimator_params();
            axes = {'roll', 'pitch', 'yaw'};
            lp = struct();
            for a = 1:3
                T = 5;
                tt = (0:0.001:T).';
                p = tc.sweepProfile(tt, v.hover_tn, a);
                ds = Simulink.SimulationData.Dataset;
                ds = ds.addElement(timeseries(p, tt), 'pilot');
                in = Simulink.SimulationInput(tc.RateHarness);
                in = in.setVariable('veh', v.veh);
                in = in.setVariable('pp', v.pp);
                in = in.setVariable('envp', v.envp);
                in = in.setVariable('sp', sp);
                in = in.setVariable('est', est);
                in = in.setVariable('est_x0', estimator_state_init(est));
                in = in.setVariable('rate', rate);
                in = in.setVariable('rate_x0', rate_ctrl_state_init(rate));
                in = in.setVariable('alloc', v.alloc);
                in = in.setVariable('alloc_x0', alloc_state_init(v.alloc));
                in = in.setVariable('report_sat', 1);
                in = in.setVariable('act_delay_steps', 1);
                in = in.setExternalInput(ds);
                in = in.setModelParameter('StopTime', num2str(T, 17));
                so = sim(in);
                tc.assertEmpty(so.ErrorMessage);
                d = tc.busToStruct(so.yout.get('demand').Values);
                lp.(axes{a}) = tc.loopResponse(d, p, a);
            end
        end

        function p = sweepProfile(tc, t, thrust, axis)
            % Pilot vector [rate_sp(3) thrust armed flags inj(3)]: the rate
            % harness's multisine on one axis from 1 s (Schroeder phases, 4 s
            % analysis window).
            p = zeros(numel(t), 9);
            p(:, 4) = thrust;
            p(:, 5) = 1;
            p(:, 6) = 1;
            [f, amp] = tc.sweepFreqs();
            nf = numel(f);
            ph = -pi*(1:nf).*((1:nf) - 1)/nf;
            on = t >= 1;
            tt = t(on) - 1;
            p(on, 6 + axis) = sin(2*pi*tt*f + ph)*amp(:);
        end

        function [f, amp] = sweepFreqs(~)
            f = [1 1.5 2 3 4 5 6 8 10 12 14 16 18 20 25 30 40 60 80 100 150];
            amp = 0.006*ones(size(f));
        end

        function lr = loopResponse(tc, d, p, a)
            % Break the loop at the controller output: allocation sees
            % u_p = u_c + inj, and u_c = -L*u_p at each injected frequency.
            [f, ~] = tc.sweepFreqs();
            t = d.t;
            k = t >= 1 & t < 5 - 1e-9;
            uc = d.torque_b(k, a);
            inj = interp1((0:size(p, 1) - 1).'*1e-3, p(:, 6 + a), t(k), 'previous');
            up = uc + inj;
            tt = t(k);
            L = zeros(size(f));
            for i = 1:numel(f)
                e = exp(-2j*pi*f(i)*tt);
                L(i) = -(uc.'*e)/(up.'*e);
            end
            ph = unwrap(angle(L))*180/pi;
            mag = abs(L);
            i = find(mag(1:end - 1) >= 1 & mag(2:end) < 1, 1);
            lf = log(f);
            x = (0 - log(mag(i)))/(log(mag(i + 1)) - log(mag(i)));
            fc = exp(lf(i) + x*(lf(i + 1) - lf(i)));
            pm = 180 + ph(i) + x*(ph(i + 1) - ph(i));
            j = find(ph(1:end - 1) > -180 & ph(2:end) <= -180, 1);
            if isempty(j)
                gm = Inf;
            else
                y = (-180 - ph(j))/(ph(j + 1) - ph(j));
                gm = -(log10(mag(j)) + y*(log10(mag(j + 1)) - log10(mag(j))))*20;
            end
            lr = struct('crossover_hz', fc, 'phase_margin_deg', pm, 'gain_margin_db', gm);
        end

        %% Shared
        function p = toDouble(~, p)
            for k = fieldnames(p).'
                if isa(p.(k{1}), 'single')
                    p.(k{1}) = double(p.(k{1}));
                end
            end
        end

        function o = busToStruct(~, v)
            % Bus logged as a struct of timeseries -> struct of arrays (rows
            % = samples), keeping integer and logical types.
            names = fieldnames(v);
            o = struct('t', v.(names{1}).Time);
            for k = 1:numel(names)
                d = v.(names{k}).Data;
                if size(d, 1) ~= numel(o.t)
                    d = reshape(d, [], numel(o.t)).';
                end
                if isa(d, 'single')
                    d = double(d);
                end
                o.(names{k}) = d;
            end
        end

        function record(tc, name, value)
            tc.Metrics(name) = value;
        end
    end
end
