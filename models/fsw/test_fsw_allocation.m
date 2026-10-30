classdef test_fsw_allocation < matlab.unittest.TestCase
    %TEST_FSW_ALLOCATION Checks for fsw_allocation (torque/thrust -> motors).
    %   Tests 1 to 7 run alloc_init.m and alloc_step.m with scripted inputs:
    %   the mixer for quad-X, quad-+, hex-X, octo-X and a quad with its CG
    %   off-centre (same code, parameters only), the delivered wrench through
    %   the plant's own motor equations, axis priority, airmode, the thrust
    %   curve, gating, and randomized properties of the desaturation. Test 8
    %   runs the model against the .m (single and double) and writes
    %   back-to-back vectors to models/test-vectors/alloc/. Tests 9 to 11
    %   fly the rate controller harness (build_rate_ctrl_harness.m: plant +
    %   sensors + fsw_estimator + fsw_rate_ctrl + fsw_allocation) starting in
    %   hover 50 m up: airmode at hover and at zero throttle on the 7" quad
    %   placeholders, and a 7" hex-X with no change but its parameters.
    %   Test 12 is the code generation check. Key numbers go to
    %   results/fsw_allocation_test_metrics.mat.
    %
    %   Run: run_fsw_allocation_tests  (also saves the results .mat)

    properties (Constant)
        G0 = 9.80665
        Airmode = 32        % FlightMode.flags bit5
    end

    properties
        Metrics     % containers.Map shared by all test methods (handle)
        Runs        % containers.Map of cached harness runs (handle)
        FswDir
        HarnessDir
        Harness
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
            alloc = alloc_params();
            alloc_buses(alloc);
            assignin('base', 'alloc', alloc);
            load_system(fullfile(tc.FswDir, 'fsw_estimator.slx'));
            load_system(fullfile(tc.FswDir, 'fsw_rate_ctrl.slx'));
            load_system(fullfile(tc.FswDir, 'fsw_allocation.slx'));
            tc.Metrics = containers.Map();
            tc.Runs = containers.Map();
            tc.HarnessDir = tc.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            tc.Harness = '';
        end
    end

    methods (TestClassTeardown)
        function saveMetrics(tc)
            if ~isempty(tc.Harness) && bdIsLoaded(tc.Harness)
                close_system(tc.Harness, 0);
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
            save(fullfile(resultsDir, 'fsw_allocation_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        %% Unit tests on alloc_init.m and alloc_step.m
        function t01_mixer_quad_x(tc)
            % ICD-003: for a quad-X the mixer is "motor = thrust +/- 0.5*roll
            % +/- 0.5*pitch +/- 0.5*yaw", with the signs of the ICD-005 layout
            % (1 FR CCW, 2 RL CCW, 3 FL CW, 4 RR CW).
            alloc = alloc_params();
            M = double(alloc.M);
            B = double(alloc.B);
            signs = [1 -1  1  1
                     1  1 -1  1
                     1  1  1 -1
                     1 -1 -1 -1];
            m = struct('M', M(1:4, :), 'B_times_M_err', max(abs(B*M - eye(4)), [], 'all'), ...
                'tn_min', double(alloc.tn_min));
            tc.record('t01_mixer', m);
            tc.verifyEqual(M(1:4, :), signs.*[1 0.5 0.5 0.5], 'AbsTol', 1e-6);
            tc.verifyEqual(M(5:8, :), zeros(4, 4));
            tc.verifyLessThan(m.B_times_M_err, 1e-6);
            tc.verifyEqual(m.tn_min, double(alloc.idle)^2, 'AbsTol', 1e-9);
        end

        function t02_frames_wrench(tc)
            % Random demands in the linear range, through allocation and then
            % the plant's own ESC, thrust-curve and motor_wrench equations:
            % the body wrench must be the demand times tau_max (ICD-003).
            frames = tc.frames();
            rs = RandStream('mt19937ar', 'Seed', 91);
            m = struct();
            for f = 1:numel(frames)
                pp = frames(f).pp;
                alloc = alloc_params(pp);
                [tauPerT, n] = tc.tauPerT(pp);
                errT = 0; errM = 0; nsat = 0;
                for k = 1:200
                    th = 0.3 + 0.3*rand(rs);
                    tq = 0.15*(2*rand(rs, 3, 1) - 1);
                    [~, cmd, st] = alloc_step(alloc_state_init(alloc), tc.demand(th, tq, k), ...
                        tc.mode(true, 1), alloc);
                    [F, Mo] = tc.plantWrench(pp, cmd.motor, 1);
                    % Thrust 1 = every motor at full thrust (T_max = 1 here).
                    errT = max(errT, abs(-F(3)/n - th));
                    errM = max(errM, max(abs(Mo./tauPerT - tq)));
                    nsat = nsat + any(st.saturated);
                end
                % Pure collective: no torque, also with the CG off-centre
                % (the collective direction M(:,1) is then not all ones).
                [~, cmd] = alloc_step(alloc_state_init(alloc), tc.demand(0.4, [0; 0; 0], 1), ...
                    tc.mode(true, 1), alloc);
                [~, Mo0] = tc.plantWrench(pp, cmd.motor, 1);
                m.(frames(f).name) = struct('num_motors', n, 'thrust_err', errT, ...
                    'torque_err', errM, 'saturated_steps', nsat, ...
                    'collective_torque', max(abs(Mo0./tauPerT)), ...
                    'collective_dir', double(alloc.M(1:n, 1)).');
                tc.verifyLessThan(errT, 1e-5, frames(f).name);
                tc.verifyLessThan(errM, 1e-5, frames(f).name);
                tc.verifyEqual(nsat, 0, frames(f).name);
                tc.verifyLessThan(m.(frames(f).name).collective_torque, 1e-5, frames(f).name);
            end
            tc.record('t02_frames', m);
            tc.verifyGreaterThan(std(m.quad_x_cg.collective_dir), 0.01);
        end

        function t03_priority(tc)
            alloc = alloc_params();
            s = alloc_state_init(alloc);
            % (a) Roll fits, roll + yaw does not: roll exact, yaw scaled.
            [~, ~, stA, lgA] = alloc_step(s, tc.demand(0.3, [0.3; 0; 0.5], 1), tc.mode(true, 1), alloc);
            % (b) Roll + pitch beyond the motors: scaled together (direction kept).
            [~, ~, stB, lgB] = alloc_step(s, tc.demand(0.5, [0.8; 0.6; 0], 1), tc.mode(true, 1), alloc);
            % (c) Yaw only, hover, airmode on: yaw never raises the collective.
            [~, ~, stC, lgC] = alloc_step(s, tc.demand(0.155, [0; 0; 0.8], 1), ...
                tc.mode(true, 1 + tc.Airmode), alloc);
            m = struct('a_achieved', double(lgA.achieved), 'a_sat', stA.saturated, ...
                'b_achieved', double(lgB.achieved), 'b_sat', stB.saturated, ...
                'b_scale', double(lgB.rp_scale), ...
                'b_ratio', double(lgB.achieved(2)/lgB.achieved(3)), ...
                'c_achieved', double(lgC.achieved), 'c_shift', double(lgC.thrust_shift));
            tc.record('t03_priority', m);
            tc.verifyEqual(m.a_achieved(2), 0.3, 'AbsTol', 1e-6);
            tc.verifyLessThan(m.a_achieved(4), 0.5);
            tc.verifyEqual(stA.saturated, [false; false; true; false]);
            tc.verifyLessThan(m.b_scale, 1);
            tc.verifyEqual(m.b_ratio, 0.8/0.6, 'RelTol', 1e-5);
            tc.verifyEqual(stB.saturated(1:2), [true; true]);
            tc.verifyLessThanOrEqual(m.c_shift, 0);
            tc.verifyEqual(m.c_achieved(1), 0.155, 'AbsTol', 1e-6);
        end

        function t04_airmode(tc)
            % Roll authority at zero throttle, hover and full throttle, with
            % and without airmode (ICD-003 open item: at the 7" hover thrust
            % only about 0.3 of roll torque fits before motors hit idle).
            alloc = alloc_params();
            s = alloc_state_init(alloc);
            cases = {'zero', 0, 0.3; 'hover', 0.155, 0.5; 'full', 1, 0.5};
            m = struct();
            for c = 1:size(cases, 1)
                for air = [0 1]
                    [~, cmd, st, lg] = alloc_step(s, tc.demand(cases{c, 2}, [cases{c, 3}; 0; 0], 1), ...
                        tc.mode(true, 1 + air*tc.Airmode), alloc);
                    key = sprintf('%s_%s', cases{c, 1}, tc.ternary(air, 'air', 'noair'));
                    m.(key) = struct('roll', double(lg.achieved(2)), ...
                        'thrust', double(lg.achieved(1)), 'shift', double(lg.thrust_shift), ...
                        'saturated', st.saturated, 'motor', double(cmd.motor(1:4)).');
                end
            end
            tc.record('t04_airmode', m);
            tc.verifyEqual(m.zero_air.roll, 0.3, 'AbsTol', 1e-6);
            tc.verifyEqual(m.zero_noair.roll, 0, 'AbsTol', 1e-6);
            tc.verifyEqual(m.zero_noair.motor, zeros(1, 4), 'AbsTol', 1e-6);
            tc.verifyEqual(m.hover_air.roll, 0.5, 'AbsTol', 1e-6);
            tc.verifyLessThan(m.hover_noair.roll, 0.35);
            tc.verifyTrue(m.hover_noair.saturated(1));
            tc.verifyFalse(m.hover_air.saturated(1));
            tc.verifyEqual(m.full_air.roll, 0.5, 'AbsTol', 1e-6);
            tc.verifyEqual(m.full_noair.roll, 0.5, 'AbsTol', 1e-6);
            tc.verifyLessThan(m.full_noair.thrust, 1);
        end

        function t05_thrust_curve(tc)
            % The command inverts the plant's thrust curve and idle offset, so
            % the motor makes the thrust allocation asked for (ICD-004).
            pp = propulsion_params('quad_x_7in');
            m = struct();
            for e = [0 0.3 1]
                alloc = alloc_params(pp);
                alloc.thrust_expo = single(e);
                [~, ~, alloc.tn_min] = alloc_init(alloc);
                ppe = pp;
                ppe.prop.plant_thrust_curve = e;
                err = 0;
                for th = linspace(double(alloc.tn_min), 1, 50)
                    [~, cmd] = alloc_step(alloc_state_init(alloc), tc.demand(th, [0; 0; 0], 1), ...
                        tc.mode(true, 1), alloc);
                    tn = tc.plantThrustNorm(ppe, cmd.motor(1:4));
                    err = max(err, max(abs(tn - th)));
                end
                [~, cmd0] = alloc_step(alloc_state_init(alloc), tc.demand(0, [0; 0; 0], 1), ...
                    tc.mode(true, 1), alloc);
                key = sprintf('e%03d', round(100*e));
                m.(key) = struct('thrust_err', err, 'cmd_at_zero_thrust', max(double(cmd0.motor)));
                tc.verifyLessThan(err, 2e-6, key);
                tc.verifyLessThan(m.(key).cmd_at_zero_thrust, 1e-6, key);
            end
            % Mismatch (recorded, not a requirement): allocation assumes
            % thrust_expo 1 while the real curve is 0.5.
            alloc = alloc_params(pp);
            ppm = pp;
            ppm.prop.plant_thrust_curve = 0.5;
            [~, cmd] = alloc_step(alloc_state_init(alloc), tc.demand(0.155, [0.1; 0; 0], 1), ...
                tc.mode(true, 1), alloc);
            [F, Mo] = tc.plantWrench(ppm, cmd.motor, 1);
            tauPerT = tc.tauPerT(pp);
            m.mismatch_expo1_curve05 = struct('thrust', -F(3)/4, 'roll', Mo(1)/tauPerT(1));
            tc.record('t05_thrust_curve', m);
        end

        function t06_gating_robustness(tc)
            alloc = alloc_params();
            s = alloc_state_init(alloc);
            [s, cmd1] = alloc_step(s, tc.demand(0.4, [0.1; 0; 0], 1), tc.mode(true, 1), alloc);
            before = s;
            % Non-finite demands repeat the last commands and freeze the rate
            % integrators (all saturated), state otherwise untouched.
            [s, cmdN, stN, lgN] = alloc_step(s, tc.demand(NaN, [0; 0; 0], 2), tc.mode(true, 1), alloc);
            [s, cmdI, stI] = alloc_step(s, tc.demand(0.4, [Inf; 0; 0], 3), tc.mode(true, 1), alloc);
            after = s;
            after.nonfinite_count = before.nonfinite_count;
            % Out-of-range demands are clamped / scaled, never non-finite.
            [~, cmdHi, stHi] = alloc_step(s, tc.demand(2, [0; 0; 0], 4), tc.mode(true, 1), alloc);
            [~, cmdLo, stLo] = alloc_step(s, tc.demand(-1, [0; 0; 0], 5), tc.mode(true, 1), alloc);
            [~, cmdBig, stBig] = alloc_step(s, tc.demand(0.5, [5; -5; 5], 6), tc.mode(true, 1), alloc);
            % Disarmed: zeros, armed false, state reset.
            [sD, cmdD, stD] = alloc_step(s, tc.demand(0.4, [0.1; 0; 0], 7), tc.mode(false, 1), alloc);
            m = struct('nan_cmd', double(cmdN.motor(1:4)).', 'nan_count', double(lgN.nonfinite_count), ...
                'thrust2_cmd', double(cmdHi.motor(1:4)).', 'thrust_neg_cmd', double(cmdLo.motor(1:4)).', ...
                'big_cmd', double(cmdBig.motor(1:4)).', 'big_sat', stBig.saturated);
            tc.record('t06_gating', m);
            tc.verifyEqual(cmdN.motor, cmd1.motor);
            tc.verifyEqual(cmdI.motor, cmd1.motor);
            tc.verifyTrue(all(stN.saturated) && all(stI.saturated));
            tc.verifyEqual(s.nonfinite_count, uint32(2));
            tc.verifyEqual(after, before);
            tc.verifyEqual(cmdHi.motor(1:4), ones(4, 1, 'single'), 'AbsTol', single(1e-6));
            tc.verifyTrue(stHi.saturated(4) && stLo.saturated(4));
            tc.verifyEqual(cmdLo.motor(1:4), zeros(4, 1, 'single'), 'AbsTol', single(1e-6));
            tc.verifyTrue(all(isfinite(cmdBig.motor)) && all(cmdBig.motor >= 0 & cmdBig.motor <= 1));
            tc.verifyTrue(all(stBig.saturated(1:3)));
            tc.verifyEqual(cmdD.motor, zeros(8, 1, 'single'));
            tc.verifyFalse(cmdD.armed);
            tc.verifyFalse(any(stD.saturated));
            tc.verifyEqual(sD.u_prev, zeros(8, 1, 'single'));
            tc.verifyEqual(cmdD.num_motors, uint8(4));
        end

        function t07_random_properties(tc)
            % 20000 random demands (thrust -0.1..1.1, torque +/-1.2), half
            % with airmode, in double, on the quad-X and hex-X: every motor in
            % [tn_min, 1]; an axis not flagged is delivered exactly; roll/pitch
            % keep their direction; and the roll/pitch and yaw scales are the
            % largest that fit (k + 1e-4 would not).
            m = struct();
            for fname = {'quad_x_7in', 'hex_x'}
                fr = tc.frames();
                pp = fr(strcmp({fr.name}, fname{1})).pp;
                alloc = tc.toDouble(alloc_params(pp));
                rs = RandStream('mt19937ar', 'Seed', 17);
                n = double(alloc.num_motors);
                d = alloc.M(1:n, 1);
                lo = alloc.tn_min;
                bad = struct('bounds', 0, 'exact', 0, 'direction', 0, 'maximal', 0);
                nsat = zeros(1, 4);
                N = 20000;
                for k = 1:N
                    th = double(single(-0.1 + 1.2*rand(rs)));     % as the bus carries them
                    tq = double(single(1.2*(2*rand(rs, 3, 1) - 1)));
                    air = rand(rs) < 0.5;
                    [~, cmd, st, lg] = alloc_step(alloc_state_init(alloc), tc.demand(th, tq, k), ...
                        tc.mode(true, 1 + air*tc.Airmode), alloc);
                    t = lg.thrust_norm(1:n);
                    nsat = nsat + st.saturated.';
                    bad.bounds = bad.bounds + (any(t < lo - 1e-12 | t > 1 + 1e-12) || ...
                        any(cmd.motor < 0 | cmd.motor > 1));
                    a = lg.achieved;
                    want = [th; tq];
                    % achieved is [thrust; torque_b], saturated is [torque_b; thrust].
                    % Tolerance: B and M are single (B*M = I to ~1e-7).
                    sat = st.saturated([4 1 2 3]);
                    for ax = 1:4
                        if ~sat(ax) && abs(a(ax) - want(ax)) > 1e-6
                            bad.exact = bad.exact + 1;
                        end
                    end
                    rp = tq(1:2);
                    if abs(a(2)*rp(2) - a(3)*rp(1)) > 1e-6 || a(2:3).'*rp < -1e-6
                        bad.direction = bad.direction + 1;
                    end
                    % Maximality, rebuilt from the definition.
                    c = min(max(th, max(lo./d)), min(1./d));
                    sMax = tc.ternary(air, Inf, 0);
                    vrp = alloc.M(1:n, 2:3)*tq(1:2);
                    vy = alloc.M(1:n, 4)*tq(3);
                    t1 = c*d + lg.rp_scale*vrp;
                    if air
                        sMaxY = max(max((lo - t1)./d), 0);
                    else
                        sMaxY = 0;
                    end
                    kr = lg.rp_scale; ky = lg.yaw_scale;
                    if (kr < 1 && tc.fits(c*d + min(kr + 1e-4, 1)*vrp, d, lo, sMax)) || ...
                            (ky < 1 && tc.fits(t1 + min(ky + 1e-4, 1)*vy, d, lo, sMaxY))
                        bad.maximal = bad.maximal + 1;
                    end
                end
                m.(fname{1}) = struct('samples', N, 'violations', bad, 'saturated_frac', nsat/N);
                tc.verifyEqual([bad.bounds bad.exact bad.direction bad.maximal], zeros(1, 4), fname{1});
            end
            tc.record('t07_random', m);
        end

        function t08_model_back_to_back(tc)
            % 10 s of random demands and mode changes through the model
            % (single), alloc_step in single and in double.
            [t, in] = tc.randomInputs(10);
            n = numel(t);
            allocS = alloc_params();
            allocD = tc.toDouble(allocS);
            sS = alloc_state_init(allocS);
            sD = alloc_state_init(allocD);
            uS = zeros(n, 8); uD = zeros(n, 8);
            for k = 1:n
                [dm, md] = tc.inputsAt(in, k);
                [sS, oS] = alloc_step(sS, dm, md, allocS);
                [sD, oD] = alloc_step(sD, dm, md, allocD);
                uS(k, :) = oS.motor;
                uD(k, :) = oD.motor;
            end

            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.busTs('TorqueThrustDemand', in.demand, t), 'demand');
            ds = ds.addElement(tc.busTs('FlightMode', in.mode, t), 'flight_mode');
            sim_in = Simulink.SimulationInput('fsw_allocation');
            sim_in = sim_in.setVariable('alloc', allocS);
            sim_in = sim_in.setVariable('alloc_x0', alloc_state_init(allocS));
            sim_in = sim_in.setExternalInput(ds);
            sim_in = sim_in.setModelParameter('StopTime', num2str(t(end), 17));
            so = sim(sim_in);
            tc.assertEmpty(so.ErrorMessage);
            cmd = tc.busToStruct(so.yout.get('actuator_cmd').Values);
            status = tc.busToStruct(so.yout.get('alloc_status').Values);
            lg = tc.busToStruct(so.yout.get('log').Values);
            uM = cmd.motor;

            m = struct('samples', n, 'model_vs_matlab_single_max', max(abs(uM - uS), [], 'all'), ...
                'single_vs_double_max', max(abs(uS - uD), [], 'all'), ...
                'saturated_frac', mean(status.saturated), ...
                'nonfinite_count', double(lg.nonfinite_count(end)));
            tc.record('t08_back_to_back', m);
            tc.verifyLessThan(m.model_vs_matlab_single_max, 1e-6);
            tc.verifyLessThan(m.single_vs_double_max, 1e-4);
            tc.verifyEqual(m.nonfinite_count, 2);

            % Back-to-back vectors for the Rust port
            outDir = fullfile(fileparts(tc.FswDir), 'test-vectors', 'alloc');
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            tc.exportVectors(outDir, in, cmd, status, lg, allocS);
            tc.verifyTrue(isfile(fullfile(outDir, 'random_actuator_cmd.csv')));
        end

        %% Closed loop (rate controller harness)
        function t09_airmode_hover(tc)
            % ICD-003 open item: a 0.5 rad/s roll step at the 7" hover thrust
            % kicks the feed-forward to about 1.0 of torque, which doesn't
            % fit above idle. Airmode raises the collective instead.
            m = struct();
            for name = {'step05_noair', 'step05_air'}
                r = tc.getRun(name{1});
                m.(name{1}) = tc.stepMetrics(r, 0.5);
            end
            tc.record('t09_airmode_hover', m);
            a = m.step05_air;
            tc.verifyLessThan(a.rise_s, 0.03);
            tc.verifyLessThan(a.overshoot, 0.10);
            tc.verifyLessThan(abs(a.alt_change_m), 0.05);
            tc.verifyLessThan(a.roll_sat_frac, m.step05_noair.roll_sat_frac);
            tc.verifyLessThanOrEqual(a.rise_s, m.step05_noair.rise_s);
        end

        function t10_airmode_zero_throttle(tc)
            % Throttle cut to zero in flight, then a 1 rad/s roll step:
            % with airmode the vehicle still rotates, without it it can't.
            % The motors start from idle speed, so the 45 ms motor lag makes
            % this slower than the same step at hover.
            m = struct();
            for name = {'zero_noair', 'zero_air'}
                r = tc.getRun(name{1});
                m.(name{1}) = tc.stepMetrics(r, 1);
            end
            tc.record('t10_airmode_zero', m);
            tc.verifyGreaterThan(m.zero_air.final_frac, 0.9);
            tc.verifyLessThan(m.zero_air.rise_s, 0.1);
            tc.verifyLessThan(m.zero_noair.final_frac, 0.2);
        end

        function t11_hex(tc)
            % 7" hex-X (hex_x geometry, 7" props and arms, 1 kg): only the
            % parameters change. 0.1 rad/s steps with the quad's rate gains.
            r = tc.getRun('hex_steps');
            m = struct();
            for a = 1:3
                m.(tc.axisName(a)) = tc.axisStep(r, a);
            end
            k = r.t >= 0.5;
            % Open-loop collective (nothing holds height): the delivered
            % thrust must be the demanded hover thrust; the drift is recorded.
            m.alt_drift_m = max(abs(r.truth_pos_d(k) - r.truth_pos_d(find(k, 1))));
            m.thrust_err = max(abs(r.log.achieved(k, 1) - r.demand.thrust(k)));
            m.hover_thrust = r.vehicle.hover_tn;
            m.motor_cmd_spread = max(std(r.cmd.motor(k, 1:6), 0, 2));
            tc.record('t11_hex', m);
            for a = 1:2
                ax = tc.axisName(a);
                tc.verifyLessThan(m.(ax).rise_s, 0.03, ax);
                tc.verifyLessThan(m.(ax).overshoot, 0.15, ax);
                tc.verifyLessThan(m.(ax).cross_axis, 0.10, ax);
            end
            tc.verifyLessThan(m.yaw.overshoot, 0.30);
            tc.verifyLessThan(m.thrust_err, 1e-5);
        end

        function t12_codegen(tc)
            gen = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            cfg = Simulink.fileGenControl('getConfig');
            Simulink.fileGenControl('set', 'CodeGenFolder', gen, 'CacheFolder', gen);
            cleanup = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg));
            tc.assumeTrue(logical(license('test', 'Real-Time_Workshop')), ...
                'Simulink Coder not licensed: code generation check skipped');
            ok = true;
            msg = '';
            genOnly = get_param('fsw_allocation', 'GenCodeOnly');
            set_param('fsw_allocation', 'GenCodeOnly', 'on');
            restore = onCleanup(@() tc.restoreModel('fsw_allocation', genOnly));
            try
                slbuild('fsw_allocation');
            catch err
                ok = false;
                msg = err.message;
            end
            files = dir(fullfile(gen, '**', 'fsw_allocation.c'));
            m.codegen_target = get_param('fsw_allocation', 'SystemTargetFile');
            m.codegen_ok = ok && ~isempty(files);
            m.codegen_message = msg;
            if ~isempty(files)
                src = fileread(fullfile(files(1).folder, files(1).name));
                m.codegen_c_lines = numel(strfind(src, newline));
                m.reusable_step_signature = ~isempty(regexp(src, 'void fsw_allocation_step\(\s*RT_MODEL', 'once'));
                % Double-precision math in the step function would run in
                % software on the Cortex-M7's single-precision FPU path.
                m.double_tokens = numel(regexp(src, '\<real_T\>|\<double\>', 'match'));
            end
            tc.record('t12_codegen', m);
            tc.verifyTrue(m.codegen_ok, msg);
            tc.verifyEqual(m.double_tokens, 0);
        end
    end

    methods
        %% Unit-test helpers
        function v = demand(~, th, tq, k)
            v = struct('t_us', uint64(k*1000), 'torque_b', single(tq(:)), 'thrust', single(th));
        end

        function v = mode(~, armed, flags)
            v = struct('t_us', uint64(0), 'mode', uint8(1), 'armed', armed, ...
                'flags', uint16(flags), 'failsafe_reason', uint8(0));
        end

        function fr = frames(~)
            % Parameter sets the same allocation code must handle.
            fr = struct('name', {}, 'pp', {});
            fr(end + 1) = struct('name', 'quad_x_7in', 'pp', propulsion_params('quad_x_7in'));
            fr(end + 1) = struct('name', 'quad_x', 'pp', propulsion_params('quad_x'));
            pp = propulsion_params('quad_x');           % quad-+: 1 right CCW, 2 left CCW, 3 front CW, 4 rear CW
            ang = deg2rad([90 -90 0 180]);
            pp.frame.motor_pos_b(1:2, 1:4) = sqrt(2)*0.08*[cos(ang); sin(ang)];
            fr(end + 1) = struct('name', 'quad_plus', 'pp', pp);
            fr(end + 1) = struct('name', 'hex_x', 'pp', propulsion_params('hex_x'));
            pp = propulsion_params('quad_x');           % octo-X, alternating spin
            ang = deg2rad(22.5 + 45*(0:7));
            pp.frame.num_motors = 8;
            pp.frame.motor_pos_b = [0.15*[cos(ang); sin(ang)]; zeros(1, 8)];
            pp.frame.motor_dir = repmat([1; -1], 4, 1);
            pp.frame.motor_axis_b = repmat([0; 0; -1], 1, 8);
            fr(end + 1) = struct('name', 'octo_x', 'pp', pp);
            pp = propulsion_params('quad_x_7in');       % CG 2 cm forward of the motor centre
            pp.frame.motor_pos_b(1, 1:4) = pp.frame.motor_pos_b(1, 1:4) - 0.02;
            fr(end + 1) = struct('name', 'quad_x_cg', 'pp', pp);
        end

        function [tauPerT, n] = tauPerT(~, pp)
            % tau_max/T_max per axis, from the plant's motor_wrench (ICD-003).
            n = pp.frame.num_motors;
            mo = zeros(3, n);
            for i = 1:n
                e = zeros(8, 1);
                e(i) = 1;
                [~, mo(:, i)] = motor_wrench(e, pp.prop.kq/pp.prop.kt*e, pp.frame.motor_pos_b, ...
                    pp.frame.motor_axis_b, pp.frame.motor_dir, n);
            end
            tauPerT = 0.5*sum(abs(mo), 2);
        end

        function tn = plantThrustNorm(~, pp, u)
            % plant_propulsion's ESC map and thrust curve (steady state).
            u_esc = pp.prop.idle + (1 - pp.prop.idle)*double(u(:));
            e = pp.prop.plant_thrust_curve;
            tn = (1 - e)*u_esc + e*u_esc.^2;
        end

        function [F, Mo] = plantWrench(tc, pp, u, tMax)
            n = pp.frame.num_motors;
            T = zeros(8, 1);
            T(1:n) = tc.plantThrustNorm(pp, u(1:n))*tMax;
            [F, Mo] = motor_wrench(T, pp.prop.kq/pp.prop.kt*T, pp.frame.motor_pos_b, ...
                pp.frame.motor_axis_b, pp.frame.motor_dir, n);
        end

        function ok = fits(~, t, d, lo, sMax)
            % Some collective shift <= sMax puts every motor in [lo, 1].
            sLo = max((lo - t)./d);
            sHi = min(min((1 - t)./d), sMax);
            ok = sLo <= sHi + 1e-12;
        end

        function [t, in] = randomInputs(~, T)
            % Random demands with steps and ramps, thrust excursions outside
            % 0..1, airmode toggling, a disarmed period, one NaN and one Inf.
            % Times are k*1 ms exactly as the solver computes them, because
            % the model holds (doesn't interpolate) its inputs.
            rs = RandStream('mt19937ar', 'Seed', 29);
            t = (0:round(T/0.001)).'*0.001;
            n = numel(t);
            th = 0.35 + 0.45*sin(2*pi*0.3*t) + 0.1*randn(rs, n, 1);
            th = filter(0.05, [1 -0.95], th);
            tq = 0.6*(randi(rs, 5, ceil(n/200), 3) - 3)/2;
            tq = repelem(tq, 200, 1);
            tq = tq(1:n, :) + 0.2*sin(2*pi*[2 3 5].*t);
            in.demand.t_us = uint64(round(t*1e6));
            in.demand.torque_b = tq;
            in.demand.thrust = th;
            in.demand.thrust(4001) = NaN;
            in.demand.torque_b(6001, 3) = Inf;
            flags = ones(n, 1);
            flags(mod(t, 3) >= 1.5) = 1 + 32;
            in.mode.t_us = uint64(round(t*1e6));
            in.mode.mode = ones(n, 1);
            in.mode.armed = ~(t >= 3 & t < 3.5);
            in.mode.flags = flags;
            in.mode.failsafe_reason = zeros(n, 1);
        end

        function [dm, md] = inputsAt(~, in, k)
            dm = struct('t_us', in.demand.t_us(k), 'torque_b', single(in.demand.torque_b(k, :).'), ...
                'thrust', single(in.demand.thrust(k)));
            md = struct('t_us', in.mode.t_us(k), 'mode', uint8(in.mode.mode(k)), ...
                'armed', logical(in.mode.armed(k)), 'flags', uint16(in.mode.flags(k)), ...
                'failsafe_reason', uint8(in.mode.failsafe_reason(k)));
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

        function exportVectors(~, outDir, in, cmd, status, lg, alloc)
            n = numel(in.demand.thrust);
            streams = struct();
            streams.demand = in.demand;
            streams.flight_mode = in.mode;
            streams.actuator_cmd = rmfield(cmd, 't');
            streams.alloc_status = rmfield(status, 't');
            streams.log = rmfield(lg, 't');
            vectors = streams;
            vectors.alloc = alloc;
            vectors.description = ['fsw_allocation back-to-back vectors: 10 s of random ' ...
                'inputs at 1 kHz. See README.md.'];
            save(fullfile(outDir, 'random.mat'), '-struct', 'vectors');
            for name = fieldnames(streams).'
                s = streams.(name{1});
                cols = {}; fmts = {}; data = zeros(n, 0);
                for f = fieldnames(s).'
                    v = s.(f{1});
                    a = double(v);
                    if isinteger(v) || islogical(v) || any(strcmp(f{1}, {'mode', 'armed', 'flags', ...
                            'failsafe_reason', 'saturated', 'num_motors', 'airmode', 'active', ...
                            'nonfinite_count'}))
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
                fid = fopen(fullfile(outDir, sprintf('random_%s.csv', name{1})), 'w');
                fprintf(fid, '%s\n', strjoin(cols, ','));
                fprintf(fid, [strjoin(fmts, ','), '\n'], data.');
                fclose(fid);
            end
            % Parameters as doubles; matrices as arrays of rows (B is 4x8, M 8x4).
            p = alloc;
            for f = fieldnames(p).'
                v = double(p.(f{1}));
                if ~isvector(v) && ~isscalar(v)
                    v = num2cell(v, 2);
                end
                p.(f{1}) = v;
            end
            fid = fopen(fullfile(outDir, 'random_alloc_params.json'), 'w');
            fprintf(fid, '%s\n', jsonencode(p, 'PrettyPrint', true));
            fclose(fid);
        end

        %% Closed-loop helpers
        function r = getRun(tc, name)
            %GETRUN Simulate (or return the cached) harness run `name`.
            if isKey(tc.Runs, name)
                r = tc.Runs(name);
                return
            end
            if isempty(tc.Harness)
                tc.Harness = build_rate_ctrl_harness(tc.HarnessDir);
            end
            rate = rate_ctrl_params();
            sp = sensor_params('ideal', true);
            sp.imu.aaf_enable = true;                 % keep the filter delay (ICD-001)
            sp = sensor_params_derive(sp);
            pp = propulsion_params('quad_x_7in');
            if strcmp(name, 'hex_steps')
                % hex_x geometry with the 7" props and arm length
                pp7 = pp;
                pp = propulsion_params('hex_x');
                pp.frame.motor_pos_b = pp.frame.motor_pos_b*0.11/0.08;
                pp.prop = pp7.prop;
                pp.batt = pp7.batt;
            end
            v = tc.vehicle(pp);
            th = v.hover_tn;
            switch name
                case {'step05_noair', 'step05_air'}
                    air = strcmp(name, 'step05_air');
                    T = 2; pilot = @(t) tc.rollStep(t, th, th, 0.5, 1 + air*tc.Airmode);
                case {'zero_noair', 'zero_air'}
                    air = strcmp(name, 'zero_air');
                    T = 2; pilot = @(t) tc.rollStep(t, th, 0, 1, 1 + air*tc.Airmode);
                case 'hex_steps'
                    T = 4; pilot = @(t) tc.axisSteps(t, th, 0.1);
            end
            tt = (0:0.001:T).';
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(timeseries(pilot(tt), tt), 'pilot');
            in = Simulink.SimulationInput(tc.Harness);
            in = in.setVariable('veh', v.veh);
            in = in.setVariable('pp', v.pp);
            in = in.setVariable('envp', v.envp);
            in = in.setVariable('sp', sp);
            est = estimator_params();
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
            truth = tc.busToStruct(so.yout.get('plant_truth').Values);
            r.sp = tc.busToStruct(so.yout.get('rate_sp').Values);
            r.demand = tc.busToStruct(so.yout.get('demand').Values);
            r.alloc = tc.busToStruct(so.yout.get('alloc_status').Values);
            r.log = tc.busToStruct(so.yout.get('alloc_log').Values);
            r.cmd = tc.busToStruct(so.yout.get('actuator_cmd').Values);
            r.t = r.demand.t;
            r.pilot = pilot(r.t);
            % Truth sampled at the 1 kHz FSW steps
            r.rate_true = interp1(truth.t, truth.rate_b, r.t, 'previous');
            r.truth_pos_d = interp1(truth.t, truth.pos_n(:, 3), r.t, 'previous');
            r.T = T;
            r.vehicle = v;
            tc.Runs(name) = r;
        end

        function v = vehicle(tc, pp)
            % 1 kg / 7" placeholders on frame pp, hovering 50 m up with the
            % motors at hover speed, and the allocation parameters for pp.
            veh = plant_params('7in');
            envp = environment_params();
            veh.pos0_n = [0; 0; -50];
            rho = isa_troposphere(envp.home.alt_msl_m + 50, envp.isa, 0, envp.g);
            kt = pp.prop.kt*rho/pp.sim.rho_ref;
            n = pp.frame.num_motors;
            t_max = kt*pp.prop.omega_max^2;
            v.hover_tn = veh.mass*tc.G0/(n*t_max);
            pp.sim.omega0(1:n) = pp.prop.omega_max*sqrt(v.hover_tn);
            v.alloc = alloc_params(pp);
            v.veh = veh;
            v.pp = pp;
            v.envp = envp;
        end

        % Pilot vector: [rate_sp(3) thrust armed flags inj(3)]
        function p = rollStep(~, t, hover, thrust, A, flags)
            % Hover; thrust -> `thrust` at 1.0 s; roll step of A rad/s at
            % 1.2 s held 0.3 s; hover thrust again from 1.6 s.
            p = zeros(numel(t), 9);
            p(:, 4) = hover;
            p(t >= 1.0 & t < 1.6, 4) = thrust;
            p(:, 5) = 1;
            p(:, 6) = flags;
            p(t >= 1.2 & t < 1.5, 1) = A;
        end

        function p = axisSteps(~, t, thrust, A)
            % Steps of A rad/s: roll at 1.0 s, pitch at 2.0 s, yaw at 3.0 s
            % (held 0.5 s each).
            p = zeros(numel(t), 9);
            p(:, 4) = thrust;
            p(:, 5) = 1;
            p(:, 6) = 1;
            for a = 1:3
                p(t >= a & t < a + 0.5, a) = A;
            end
        end

        function sm = stepMetrics(~, r, A)
            % Roll step at 1.2 s (rollStep).
            t0 = 1.2;
            k = r.t >= t0 & r.t < t0 + 0.3;
            tt = r.t(k) - t0;
            y = r.rate_true(k, 1) - r.rate_true(find(k, 1) - 1, 1);
            k10 = find(y >= 0.1*A, 1);
            k90 = find(y >= 0.9*A, 1);
            if isempty(k10) || isempty(k90)
                rise = Inf;
            else
                rise = tt(k90) - tt(k10);
            end
            kz = r.t >= 1.0 & r.t < 1.6;
            sm = struct('rise_s', rise, 'overshoot', max(y)/A - 1, ...
                'final_frac', mean(y(tt >= 0.2))/A, ...
                'roll_sat_frac', mean(r.alloc.saturated(k, 1)), ...
                'thrust_sat_frac', mean(r.alloc.saturated(k, 4)), ...
                'max_shift', max(r.log.thrust_shift(k)), ...
                'min_shift', min(r.log.thrust_shift(k)), ...
                'alt_change_m', -(r.truth_pos_d(find(r.t >= t0 + 0.3, 1)) - r.truth_pos_d(find(k, 1))), ...
                'fall_m', max(r.truth_pos_d(kz)) - r.truth_pos_d(find(kz, 1)));
        end

        function sm = axisStep(~, r, a)
            t0 = a;
            k = r.t >= t0 & r.t < t0 + 0.5;
            tt = r.t(k) - t0;
            A = r.sp.rate_b_sp(find(k, 1), a);
            y = r.rate_true(k, a) - r.rate_true(find(k, 1) - 1, a);
            k10 = find(y >= 0.1*A, 1);
            k90 = find(y >= 0.9*A, 1);
            other = setdiff(1:3, a);
            base = r.rate_true(find(k, 1) - 1, other);
            sm = struct('rise_s', tt(k90) - tt(k10), 't90_s', tt(k90), ...
                'overshoot', max(y)/A - 1, ...
                'cross_axis', max(abs(r.rate_true(k, other) - base), [], 'all')/A, ...
                'final_err', abs(y(end) - A)/A, ...
                'sat_frac', mean(any(r.alloc.saturated(k, 1:3), 2)));
        end

        function n = axisName(~, a)
            names = {'roll', 'pitch', 'yaw'};
            n = names{a};
        end

        %% Shared
        function restoreModel(~, mdl, genOnly)
            % Put GenCodeOnly back and leave the model clean, so later
            % harness saves don't trip over a dirty referenced model.
            set_param(mdl, 'GenCodeOnly', genOnly);
            set_param(mdl, 'Dirty', 'off');
        end

        function x = ternary(~, c, a, b)
            if c
                x = a;
            else
                x = b;
            end
        end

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
            tc.log(1, sprintf('%s: %s', name, jsonencode(value)));
        end
    end
end
