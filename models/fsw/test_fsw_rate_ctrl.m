classdef test_fsw_rate_ctrl < matlab.unittest.TestCase
    %TEST_FSW_RATE_CTRL Checks for fsw_rate_ctrl (body-rate PID).
    %   Tests 1 to 7 run rate_ctrl_step.m with scripted inputs. Test 8 runs
    %   the model against the .m (single and double) and writes back-to-back
    %   vectors to models/test-vectors/rate_ctrl/. Tests 9 to 13 fly the 7"
    %   quad placeholders (plant_params('7in'), propulsion_params('quad_x_7in'))
    %   in build_rate_ctrl_harness.m: plant + sensors + fsw_estimator +
    %   fsw_rate_ctrl + fsw_allocation, starting in hover 50 m up. Test 14
    %   is the code generation check. Key numbers go to
    %   results/fsw_rate_ctrl_test_metrics.mat.
    %
    %   Run: run_fsw_rate_ctrl_tests  (also saves the results .mat)

    properties (Constant)
        G0 = 9.80665
        Step = 0.1          % rad/s, linear-range step (the FF kick of a bigger
                            % step saturates the motors at hover thrust)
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
            load_system(fullfile(tc.FswDir, 'fsw_estimator.slx'));
            alloc_buses(alloc_params());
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
            save(fullfile(resultsDir, 'fsw_rate_ctrl_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        %% Unit tests on rate_ctrl_step.m
        function t01_zero(tc)
            rate = rate_ctrl_params();
            s = rate_ctrl_state_init(rate);
            for k = 1:100
                [s, out] = rate_ctrl_step(s, tc.sp([0; 0; 0], 0.37), tc.vs([0; 0; 0], k), ...
                    tc.mode(true, 1), tc.alloc(false), rate);
                tc.verifyEqual(out.torque_b, single([0; 0; 0]));
                tc.verifyEqual(out.thrust, single(0.37));
                tc.verifyEqual(out.t_us, uint64(k*1000));
            end
            tc.record('t01_zero', struct('ok', true));
        end

        function t02_p_and_cross_axis(tc)
            rate = rate_ctrl_params();
            rate.ki(:) = 0;
            rate.kff(:) = 0;
            s = rate_ctrl_state_init(rate);
            [~, out] = rate_ctrl_step(s, tc.sp([1; 0; 0], 0.5), tc.vs([0; 0; 0], 1), ...
                tc.mode(true, 1), tc.alloc(false), rate);
            m = struct('roll', double(out.torque_b(1)), 'kp', double(rate.kp(1)), ...
                'pitch', double(out.torque_b(2)), 'yaw', double(out.torque_b(3)));
            tc.record('t02_p', m);
            tc.verifyEqual(out.torque_b(1), rate.kp(1), 'RelTol', single(1e-6));
            tc.verifyEqual(out.torque_b(2:3), single([0; 0]));
        end

        function t03_integrator_and_clamp(tc)
            rate = rate_ctrl_params();
            rate.kp(:) = 0; rate.kd(:) = 0; rate.kff(:) = 0;
            s = rate_ctrl_state_init(rate);
            e = [0.5; -0.5; 0.5];
            n = 3000;
            u = zeros(3, n);
            for k = 1:n
                [s, out] = rate_ctrl_step(s, tc.sp(e, 0.5), tc.vs([0; 0; 0], k), ...
                    tc.mode(true, 1), tc.alloc(false), rate);
                u(:, k) = out.torque_b;
            end
            % Ramp: ki*e per second until the clamp.
            k100 = 100;
            slope = u(:, k100)/(k100*1e-3);
            expect = double(rate.ki).*e;
            m = struct('slope', slope, 'expected_slope', expect, 'final', u(:, end), ...
                'i_limit', double(rate.i_limit));
            tc.record('t03_integrator', m);
            tc.verifyEqual(slope, expect, 'AbsTol', 1e-4);
            tc.verifyEqual(abs(u(:, end)), double(rate.i_limit), 'AbsTol', 1e-7);
        end

        function t04_d_on_measurement(tc)
            rate = rate_ctrl_params();
            rate.kp(:) = 0; rate.ki(:) = 0; rate.kff(:) = 0;
            % (a) setpoint step with the rate constant: no D contribution.
            s = rate_ctrl_state_init(rate);
            dmax = 0;
            for k = 1:200
                spv = [0; 0; 0] + (k > 50)*[2; -2; 2];
                [s, out, st] = rate_ctrl_step(s, tc.sp(spv, 0.5), tc.vs([0.3; 0.3; 0.3], k), ...
                    tc.mode(true, 1), tc.alloc(false), rate);
                dmax = max(dmax, max(abs(double(out.torque_b))));
            end
            % (b) rate ramp at 10 rad/s^2: D settles to -kd*10.
            s = rate_ctrl_state_init(rate);
            n = 100;
            dterm = zeros(3, n);
            for k = 1:n
                w = 10*(k*1e-3)*[1; 1; 1];
                [s, ~, st] = rate_ctrl_step(s, tc.sp([0; 0; 0], 0.5), tc.vs(w, k), ...
                    tc.mode(true, 1), tc.alloc(false), rate);
                dterm(:, k) = st.d;
            end
            tauF = 1/(2*pi*double(rate.dterm_lpf_hz));
            k5 = ceil(10*tauF/1e-3) + 1;   % +1: the first step only seeds rate_prev
            m = struct('setpoint_step_max_torque', dmax, ...
                'd_after_10tau', dterm(:, k5), 'd_expected', -double(rate.kd)*10, ...
                'k_10tau', k5);
            tc.record('t04_d', m);
            tc.verifyEqual(dmax, 0);
            tc.verifyEqual(dterm(:, k5), -double(rate.kd)*10, 'AbsTol', 0.01*0.0085*10);
            tc.verifyEqual(dterm(:, end), -double(rate.kd)*10, 'AbsTol', 1e-6);
        end

        function t05_antiwindup_logic(tc)
            rate = rate_ctrl_params();
            rate.kd(:) = 0; rate.kff(:) = 0;
            s = rate_ctrl_state_init(rate);
            e = [0.5; 0.5; 0.5];
            run = @(s, sat, flags, n) tc.stepN(s, e, sat, flags, n, rate);
            [s, i0] = run(s, false, 1, 50);              % integrating
            [s, i1, fr1] = run(s, true, 1, 50);          % saturated, error pushes further
            % Error reversed while saturated: allowed to unwind.
            [s, i2] = tc.stepN(s, -e, true, 1, 50, rate);
            % On the ground (flags bit4): frozen on every axis.
            [~, i3, fr3] = run(s, false, 1 + 16, 50);
            m = struct('i_before', i0, 'i_sat_same_sign', i1, 'frozen_sat', fr1, ...
                'i_sat_reversed', i2, 'i_ground', i3, 'frozen_ground', fr3);
            tc.record('t05_antiwindup', m);
            tc.verifyGreaterThan(i0, 0);
            tc.verifyEqual(i1, i0, 'AbsTol', 1e-7);
            tc.verifyTrue(all(fr1));
            tc.verifyLessThan(i2, i1);
            tc.verifyEqual(i3, i2, 'AbsTol', 1e-7);
            tc.verifyTrue(all(fr3));
        end

        function t06_gating_and_reset(tc)
            rate = rate_ctrl_params();
            s = rate_ctrl_state_init(rate);
            for k = 1:200                                % build up I, D and FF state
                [s, out] = rate_ctrl_step(s, tc.sp([1; -1; 1], 0.5), tc.vs([0.2; 0.1; 0], k), ...
                    tc.mode(true, 1), tc.alloc(false), rate);
            end
            tc.verifyNotEqual(s.integ, zeros(3, 1, 'single'));
            % Disarmed, then armed but rate control disabled.
            [s, outD] = rate_ctrl_step(s, tc.sp([1; -1; 1], 0.5), tc.vs([0.2; 0.1; 0], 201), ...
                tc.mode(false, 1), tc.alloc(false), rate);
            tc.verifyEqual(outD.torque_b, single([0; 0; 0]));
            tc.verifyEqual(outD.thrust, single(0.5));
            tc.verifyEqual(s, rate_ctrl_state_init(rate));
            [s, outE] = rate_ctrl_step(s, tc.sp([1; -1; 1], 0.5), tc.vs([0.2; 0.1; 0], 202), ...
                tc.mode(true, 0), tc.alloc(false), rate);
            tc.verifyEqual(outE.torque_b, single([0; 0; 0]));
            % Re-arm with 3 rad/s present and setpoint 3 rad/s: first tick has
            % no D or FF kick (and zero error, so zero torque).
            [~, out1, st1] = rate_ctrl_step(s, tc.sp([3; 3; 3], 0.5), tc.vs([3; 3; 3], 203), ...
                tc.mode(true, 1), tc.alloc(false), rate);
            m = struct('first_tick_torque', double(out1.torque_b), 'd', double(st1.d), ...
                'ff', double(st1.ff));
            tc.record('t06_gating', m);
            tc.verifyEqual(out1.torque_b, single([0; 0; 0]));
            tc.verifyEqual(st1.d, single([0; 0; 0]));
            tc.verifyEqual(st1.ff, single([0; 0; 0]));
        end

        function t07_robustness(tc)
            rate = rate_ctrl_params();
            s = rate_ctrl_state_init(rate);
            for k = 1:100
                [s, out] = rate_ctrl_step(s, tc.sp([0.5; 0; 0], 0.5), tc.vs([0.1; 0; 0], k), ...
                    tc.mode(true, 1), tc.alloc(false), rate);
            end
            before = s;
            [s, outN, stN] = rate_ctrl_step(s, tc.sp([0.5; 0; 0], 0.5), tc.vs([NaN; 0; 0], 101), ...
                tc.mode(true, 1), tc.alloc(false), rate);
            after = s;
            after.nonfinite_count = before.nonfinite_count;
            [s, outI] = rate_ctrl_step(s, tc.sp([0.5; 0; 0], Inf), tc.vs([0.1; 0; 0], 102), ...
                tc.mode(true, 1), tc.alloc(false), rate);
            [~, outBig, stBig] = rate_ctrl_step(s, tc.sp([100; -100; 100], 0.5), tc.vs([0; 0; 0], 103), ...
                tc.mode(true, 1), tc.alloc(false), rate);
            m = struct('nan_torque', double(outN.torque_b), 'nan_count', double(stN.nonfinite_count), ...
                'inf_thrust_out', double(outI.thrust), 'big_torque', double(outBig.torque_b), ...
                'big_clamped', stBig.clamped);
            tc.record('t07_robustness', m);
            tc.verifyEqual(outN.torque_b, single([0; 0; 0]));
            tc.verifyEqual(stN.nonfinite_count, uint32(1));
            tc.verifyEqual(after, before);
            tc.verifyEqual(outI.thrust, single(0));
            tc.verifyTrue(all(isfinite(outI.torque_b)));
            tc.verifyEqual(outBig.torque_b, single([1; -1; 1]));
            tc.verifyTrue(all(stBig.clamped));
            tc.verifyTrue(all(isfinite(outBig.torque_b)) && all(isfinite(outI.torque_b)));
        end

        function t08_model_back_to_back(tc)
            % 10 s of random inputs and mode changes through the model
            % (single), rate_ctrl_step in single and in double.
            [t, in] = tc.randomInputs(10);
            n = numel(t);
            rateS = rate_ctrl_params();
            rateD = tc.toDouble(rateS);
            sS = rate_ctrl_state_init(rateS);
            sD = rate_ctrl_state_init(rateD);
            uS = zeros(n, 3); uD = zeros(n, 3);
            for k = 1:n
                [sp, vs, mode, alloc] = tc.inputsAt(in, k);
                [sS, oS] = rate_ctrl_step(sS, sp, vs, mode, alloc, rateS);
                [sD, oD] = rate_ctrl_step(sD, sp, vs, mode, alloc, rateD);
                uS(k, :) = oS.torque_b;
                uD(k, :) = oD.torque_b;
            end

            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.busTs('RateSetpoint', in.sp, t), 'rate_sp');
            ds = ds.addElement(tc.busTs('VehicleState', in.vs, t), 'vehicle_state');
            ds = ds.addElement(tc.busTs('FlightMode', in.mode, t), 'flight_mode');
            ds = ds.addElement(tc.busTs('AllocationStatus', in.alloc, t), 'alloc_status');
            sim_in = Simulink.SimulationInput('fsw_rate_ctrl');
            sim_in = sim_in.setVariable('rate', rateS);
            sim_in = sim_in.setVariable('rate_x0', rate_ctrl_state_init(rateS));
            sim_in = sim_in.setExternalInput(ds);
            sim_in = sim_in.setModelParameter('StopTime', num2str(t(end), 17));
            so = sim(sim_in);
            tc.assertEmpty(so.ErrorMessage);
            demand = tc.busToStruct(so.yout.get('torque_thrust').Values);
            status = tc.busToStruct(so.yout.get('status').Values);
            uM = demand.torque_b;

            m = struct('samples', n, 'model_vs_matlab_single_max', max(abs(uM - uS), [], 'all'), ...
                'single_vs_double_max', max(abs(uS - uD), [], 'all'), ...
                'max_abs_torque', max(abs(uS), [], 'all'), ...
                'nonfinite_count', double(status.nonfinite_count(end)));
            tc.record('t08_back_to_back', m);
            tc.verifyLessThan(m.model_vs_matlab_single_max, 1e-6);
            tc.verifyLessThan(m.single_vs_double_max, 1e-4);
            tc.verifyEqual(m.nonfinite_count, 1);

            % Back-to-back vectors for the Rust port
            outDir = fullfile(fileparts(tc.FswDir), 'test-vectors', 'rate_ctrl');
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            tc.exportVectors(outDir, in, demand, status, rateS);
            tc.verifyTrue(isfile(fullfile(outDir, 'random_demand.csv')));
        end

        %% Closed loop (harness)
        function t09_step_response(tc)
            m = struct();
            for name = {'steps', 'steps_noff'}
                r = tc.getRun(name{1});
                for a = 1:3
                    m.(name{1}).(tc.axisName(a)) = tc.stepMetrics(r, a);
                end
            end
            tc.record('t09_steps', m);
            for a = 1:2
                ax = tc.axisName(a);
                tc.verifyLessThan(m.steps.(ax).rise_s, 0.025, ax);
                tc.verifyLessThan(m.steps.(ax).overshoot, 0.10, ax);
                tc.verifyLessThan(m.steps.(ax).cross_axis, 0.05, ax);
                % The feed-forward makes it faster without more overshoot.
                % Without it the setpoint path is P + I only and waits on
                % the motor lag (rise ~75 ms, ~11% overshoot from the
                % integrator catching up): recorded, not a requirement.
                tc.verifyLessThan(m.steps.(ax).rise_s, m.steps_noff.(ax).rise_s, ax);
                tc.verifyLessThanOrEqual(m.steps.(ax).overshoot, m.steps_noff.(ax).overshoot, ax);
            end
            tc.verifyLessThan(m.steps.yaw.overshoot, 0.25);
            tc.verifyLessThan(m.steps.yaw.cross_axis, 0.05);
        end

        function t10_loop_margins(tc)
            m = struct();
            for a = 1:3
                r = tc.getRun(sprintf('sweep_%d', a));
                lr = tc.loopResponse(r, a);
                m.(tc.axisName(a)) = lr;
            end
            tc.record('t10_margins', m);
            for a = 1:3
                ax = tc.axisName(a);
                tc.verifyGreaterThanOrEqual(m.(ax).phase_margin_deg, 45, ax);
                tc.verifyGreaterThanOrEqual(m.(ax).gain_margin_db, 6, ax);
            end
            % ICD-003: rate-loop bandwidth >= 15 Hz roll/pitch.
            tc.verifyGreaterThanOrEqual(m.roll.bandwidth_hz, 15);
            tc.verifyGreaterThanOrEqual(m.pitch.bandwidth_hz, 15);
        end

        function t11_throttle_independence(tc)
            names = {'steps_t016', 'steps_t040', 'steps_t070'};
            rise = zeros(1, 3);
            m = struct();
            for k = 1:3
                r = tc.getRun(names{k});
                sm = tc.stepMetrics(r, 1);
                rise(k) = sm.rise_s;
                m.(names{k}) = sm;
            end
            m.rise_spread = (max(rise) - min(rise))/min(rise);
            tc.record('t11_throttle', m);
            tc.verifyLessThan(m.rise_spread, 0.20);
        end

        function t12_windup(tc)
            m = struct();
            for name = {'windup', 'windup_noaw'}
                r = tc.getRun(name{1});
                m.(name{1}) = tc.windupMetrics(r);
            end
            tc.record('t12_windup', m);
            w = m.windup;
            tc.verifyLessThan(w.overshoot_hold, 0.10);
            tc.verifyLessThan(w.overshoot_release, 0.10);
            tc.verifyLessThan(w.settle_release_s, 0.2);
            % The flags reached the controller and froze it.
            tc.verifyGreaterThan(w.frozen_frac, 0);
            tc.verifyLessThanOrEqual(w.overshoot_release, m.windup_noaw.overshoot_release);
        end

        function t13_noise(tc)
            r = tc.getRun('noise');
            k = r.t >= 1;
            tq = r.demand.torque_b(k, :);
            dd = r.status.d(k, :);
            m = struct('torque_std', std(tq), 'dterm_std', std(dd), ...
                'p_std', std(r.status.p(k, :)), 'ff_std', std(r.status.ff(k, :)), ...
                'motor_cmd_std', std(r.cmd.motor(k, 1:4)), ...
                'dterm_share', std(dd)./max(std(tq), eps));
            tc.record('t13_noise', m);
            % Sanity bound only: the threshold for flight comes from this
            % number (the D low-pass and the future notch are tuned on it).
            tc.verifyLessThan(m.torque_std, 0.05);
        end

        function t14_codegen(tc)
            gen = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            cfg = Simulink.fileGenControl('getConfig');
            Simulink.fileGenControl('set', 'CodeGenFolder', gen, 'CacheFolder', gen);
            cleanup = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg));
            tc.assumeTrue(logical(license('test', 'Real-Time_Workshop')), ...
                'Simulink Coder not licensed: code generation check skipped');
            ok = true;
            msg = '';
            genOnly = get_param('fsw_rate_ctrl', 'GenCodeOnly');
            set_param('fsw_rate_ctrl', 'GenCodeOnly', 'on');
            restore = onCleanup(@() set_param('fsw_rate_ctrl', 'GenCodeOnly', genOnly));
            try
                slbuild('fsw_rate_ctrl');
            catch err
                ok = false;
                msg = err.message;
            end
            files = dir(fullfile(gen, '**', 'fsw_rate_ctrl.c'));
            m.codegen_target = get_param('fsw_rate_ctrl', 'SystemTargetFile');
            m.codegen_ok = ok && ~isempty(files);
            m.codegen_message = msg;
            if ~isempty(files)
                src = fileread(fullfile(files(1).folder, files(1).name));
                m.codegen_c_lines = numel(strfind(src, newline));
                m.reusable_step_signature = ~isempty(regexp(src, 'void fsw_rate_ctrl_step\(\s*RT_MODEL', 'once'));
                % Double-precision math in the step function would run in
                % software on the Cortex-M7's single-precision FPU path.
                m.double_tokens = numel(regexp(src, '\<real_T\>|\<double\>', 'match'));
            end
            tc.record('t14_codegen', m);
            tc.verifyTrue(m.codegen_ok, msg);
            tc.verifyEqual(m.double_tokens, 0);
        end
    end

    methods
        %% Unit-test helpers
        function [s, i, frozen] = stepN(tc, s, e, sat, flags, n, rate)
            for k = 1:n
                [s, ~, st] = rate_ctrl_step(s, tc.sp(e, 0.5), tc.vs([0; 0; 0], k), ...
                    tc.mode(true, flags), tc.alloc(sat), rate);
            end
            i = double(st.i(1));
            frozen = st.frozen;
        end

        function v = sp(~, w, thrust)
            v = struct('t_us', uint64(0), 'rate_b_sp', single(w(:)), 'thrust', single(thrust));
        end

        function v = vs(~, w, k)
            v = struct('t_us', uint64(k*1000), 'rate_b', single(w(:)));
        end

        function v = mode(~, armed, flags)
            v = struct('t_us', uint64(0), 'mode', uint8(1), 'armed', armed, ...
                'flags', uint16(flags), 'failsafe_reason', uint8(0));
        end

        function v = alloc(~, sat)
            v = struct('t_us', uint64(0), 'saturated', repmat(logical(sat), 4, 1));
        end

        function [t, in] = randomInputs(~, T)
            % Smooth random rates and setpoints, setpoint steps, mode changes,
            % saturation flags and one NaN, all reproducible.
            rs = RandStream('mt19937ar', 'Seed', 61);
            t = (0:0.001:T).';
            n = numel(t);
            walk = cumsum(randn(rs, n, 3), 1)*0.05;
            wlp = filter(0.02, [1 -0.98], walk);
            spv = 2*(randi(rs, 3, ceil(n/250), 3) - 2);
            spv = repelem(spv, 250, 1);
            spv = spv(1:n, :) + 0.3*sin(2*pi*[3 5 7].*t);
            in.sp.t_us = uint64(round(t*1e6));
            in.sp.rate_b_sp = spv;
            in.sp.thrust = 0.3 + 0.2*sin(2*pi*0.5*t);
            in.vs.t_us = uint64(round(t*1e6));
            in.vs.rate_b = wlp + 0.8*spv.*(t > 0);
            in.vs.rate_b(4001, 2) = NaN;
            armed = ~(t >= 3 & t < 3.5);
            flags = ones(n, 1);
            flags(t >= 5 & t < 5.5) = 0;            % rate control disabled
            flags(t >= 7 & t < 8) = 17;             % integrators frozen
            in.mode.t_us = uint64(round(t*1e6));
            in.mode.mode = ones(n, 1);
            in.mode.armed = armed;
            in.mode.flags = flags;
            in.mode.failsafe_reason = zeros(n, 1);
            sat = repelem(rand(rs, ceil(n/100), 1) < 0.2, 100, 1);
            in.alloc.t_us = uint64(round(t*1e6));
            in.alloc.saturated = repmat(sat(1:n), 1, 4);
        end

        function [sp, vs, mode, alloc] = inputsAt(~, in, k)
            sp = struct('t_us', in.sp.t_us(k), 'rate_b_sp', single(in.sp.rate_b_sp(k, :).'), ...
                'thrust', single(in.sp.thrust(k)));
            vs = struct('t_us', in.vs.t_us(k), 'rate_b', single(in.vs.rate_b(k, :).'));
            mode = struct('t_us', in.mode.t_us(k), 'mode', uint8(in.mode.mode(k)), ...
                'armed', logical(in.mode.armed(k)), 'flags', uint16(in.mode.flags(k)), ...
                'failsafe_reason', uint8(in.mode.failsafe_reason(k)));
            alloc = struct('t_us', in.alloc.t_us(k), 'saturated', logical(in.alloc.saturated(k, :).'));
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

        function exportVectors(~, outDir, in, demand, status, rate)
            n = numel(in.sp.thrust);
            streams = struct();
            streams.rate_sp = in.sp;
            streams.vehicle_state = in.vs;
            streams.flight_mode = in.mode;
            streams.alloc_status = in.alloc;
            streams.demand = rmfield(demand, 't');
            streams.status = rmfield(status, 't');
            vectors = streams;
            vectors.rate = rate;
            vectors.description = ['fsw_rate_ctrl back-to-back vectors: 10 s of random ' ...
                'inputs at 1 kHz. See README.md.'];
            save(fullfile(outDir, 'random.mat'), '-struct', 'vectors');
            for name = fieldnames(streams).'
                s = streams.(name{1});
                cols = {}; fmts = {}; data = zeros(n, 0);
                for f = fieldnames(s).'
                    v = s.(f{1});
                    a = double(v);
                    if isinteger(v) || islogical(v) || any(strcmp(f{1}, {'mode', 'armed', 'flags', ...
                            'failsafe_reason', 'saturated', 'frozen', 'clamped', 'active', 'nonfinite_count'}))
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
            fid = fopen(fullfile(outDir, 'random_rate_params.json'), 'w');
            fprintf(fid, '%s\n', jsonencode(structfun(@double, rate, 'UniformOutput', false), ...
                'PrettyPrint', true));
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
            v = tc.vehicle();
            th = v.hover_tn;
            reportSat = true;
            A = tc.Step;
            switch name
                case 'steps'
                    T = 4; pilot = @(t) tc.stepProfile(t, th, A);
                case 'steps_noff'
                    T = 4; pilot = @(t) tc.stepProfile(t, th, A);
                    rate.kff(:) = 0;
                case {'steps_t016', 'steps_t040', 'steps_t070'}
                    th = str2double(name(end - 2:end))/100;
                    T = 1.6; pilot = @(t) tc.stepProfile(t, th, A);
                case {'sweep_1', 'sweep_2', 'sweep_3'}
                    T = 5; pilot = @(t) tc.sweepProfile(t, th, str2double(name(end)));
                case {'windup', 'windup_noaw'}
                    T = 2.5; pilot = @(t) tc.windupProfile(t, th);
                    reportSat = strcmp(name, 'windup');
                case 'noise'
                    sp = sensor_params();
                    T = 6; pilot = @(t) tc.stepProfile(t, th, 0);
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
            in = in.setVariable('report_sat', double(reportSat));
            in = in.setVariable('act_delay_steps', 1);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(T, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);
            r.truth = tc.busToStruct(so.yout.get('plant_truth').Values);
            r.vs = tc.busToStruct(so.yout.get('vehicle_state').Values);
            r.sp = tc.busToStruct(so.yout.get('rate_sp').Values);
            r.demand = tc.busToStruct(so.yout.get('demand').Values);
            r.status = tc.busToStruct(so.yout.get('status').Values);
            r.alloc = tc.busToStruct(so.yout.get('alloc_status').Values);
            r.cmd = tc.busToStruct(so.yout.get('actuator_cmd').Values);
            r.t = r.demand.t;
            r.pilot = pilot(r.t);
            % Truth sampled at the 1 kHz FSW steps
            r.rate_true = interp1(r.truth.t, r.truth.rate_b, r.t, 'previous');
            r.T = T;
            r.vehicle = v;
            tc.Runs(name) = r;
        end

        function v = vehicle(tc)
            % 7" quad placeholders, hovering 50 m up with the motors at
            % hover speed, and the allocation parameters that match them.
            veh = plant_params('7in');
            pp = propulsion_params('quad_x_7in');
            envp = environment_params();
            veh.pos0_n = [0; 0; -50];
            rho = isa_troposphere(envp.home.alt_msl_m + 50, envp.isa, 0, envp.g);
            kt = pp.prop.kt*rho/pp.sim.rho_ref;
            n = pp.frame.num_motors;
            t_max = kt*pp.prop.omega_max^2;
            v.hover_tn = veh.mass*tc.G0/(n*t_max);
            pp.sim.omega0(1:n) = pp.prop.omega_max*sqrt(v.hover_tn);
            % Moment per newton of each motor: tau_max per axis (ICD-003).
            Bm = zeros(3, n);
            for i = 1:n
                e = zeros(8, 1);
                e(i) = 1;
                [~, mi] = motor_wrench(e, pp.prop.kq/pp.prop.kt*e, pp.frame.motor_pos_b, ...
                    pp.frame.motor_axis_b, pp.frame.motor_dir, n);
                Bm(:, i) = mi;                           % N*m per N of thrust
            end
            tauMaxPerT = 0.5*sum(abs(Bm), 2);           % tau_max/T_max per axis
            v.alloc = alloc_params(pp);
            v.tau_max = tauMaxPerT*t_max;               % N*m, normalized torque 1
            v.K = v.tau_max./diag(veh.inertia);          % rad/s^2 per unit torque
            v.veh = veh;
            v.pp = pp;
            v.envp = envp;
        end

        % Pilot vector: [rate_sp(3) thrust armed flags inj(3)]
        function p = stepProfile(~, t, thrust, A)
            % Steps of A rad/s: roll at 1.0 s, pitch at 2.0 s, yaw at 3.0 s
            % (held 0.5 s each).
            p = zeros(numel(t), 9);
            p(:, 4) = thrust;
            p(:, 5) = 1;
            p(:, 6) = 1;
            for a = 1:3
                on = t >= a & t < a + 0.5;
                p(on, a) = A;
            end
        end

        function p = sweepProfile(tc, t, thrust, axis)
            % Multisine injection on one axis from 1 s: 16 frequencies on the
            % 0.25 Hz grid of the 4 s analysis window, Schroeder phases.
            p = tc.stepProfile(t, thrust, 0);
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

        function p = windupProfile(~, t, hover)
            % ICD-003: full-stick roll (15 rad/s) for 1 s from 0.5 s with
            % allocation saturating roll, then release (setpoint 0). Throttle
            % 0.08 (below the 0.155 hover, airmode off) during the stick, so
            % only about 0.15 of roll torque fits above idle; hover throttle
            % again at the release. (At full throttle fsw_allocation gives up
            % collective instead of roll, so roll never saturates there; the
            % test-only mixer it replaced clipped, which is what this test
            % used to rely on.)
            p = zeros(numel(t), 9);
            p(:, 4) = hover;
            p(t >= 0.4 & t < 1.5, 4) = 0.08;
            p(:, 5) = 1;
            p(:, 6) = 1;
            p(t >= 0.5 & t < 1.5, 1) = 15;
        end

        function sm = stepMetrics(tc, r, a)
            t0 = a;
            k = r.t >= t0 & r.t < t0 + 0.5;
            tt = r.t(k) - t0;
            A = r.sp.rate_b_sp(find(k, 1), a);
            if A == 0
                A = tc.Step;
            end
            y = r.rate_true(k, a) - r.rate_true(find(k, 1) - 1, a);
            k10 = find(y >= 0.1*A, 1);
            k90 = find(y >= 0.9*A, 1);
            other = setdiff(1:3, a);
            base = r.rate_true(find(k, 1) - 1, other);
            sm = struct('rise_s', tt(k90) - tt(k10), 't90_s', tt(k90), ...
                'overshoot', max(y)/A - 1, ...
                'cross_axis', max(abs(r.rate_true(k, other) - base), [], 'all')/A, ...
                'final_err', abs(y(end) - A)/A, ...
                'motor_sat_frac', mean(r.alloc.saturated(k, 1)));
        end

        function lr = loopResponse(tc, r, a)
            % Break the loop at the controller output: allocation sees
            % u_p = u_c + inj, and u_c = -L*u_p at each injected frequency.
            [f, ~] = tc.sweepFreqs();
            k = r.t >= 1 & r.t < 5 - 1e-9;                % 4 s = whole periods of every f
            uc = r.demand.torque_b(k, a);
            inj = r.pilot(k, 6 + a);
            up = uc + inj;
            tt = r.t(k);
            L = zeros(size(f));
            for i = 1:numel(f)
                e = exp(-2j*pi*f(i)*tt);
                L(i) = -(uc.'*e)/(up.'*e);
            end
            ph = unwrap(angle(L))*180/pi;
            mag = abs(L);
            % Crossover: first |L| = 1, log-interpolated.
            i = find(mag(1:end - 1) >= 1 & mag(2:end) < 1, 1);
            lf = log(f);
            x = (0 - log(mag(i)))/(log(mag(i + 1)) - log(mag(i)));
            fc = exp(lf(i) + x*(lf(i + 1) - lf(i)));
            pm = 180 + ph(i) + x*(ph(i + 1) - ph(i));
            % Gain margin at the -180 deg crossing.
            j = find(ph(1:end - 1) > -180 & ph(2:end) <= -180, 1);
            if isempty(j)
                gm = Inf; f180 = NaN;
            else
                y = (-180 - ph(j))/(ph(j + 1) - ph(j));
                gm = -(log10(mag(j)) + y*(log10(mag(j + 1)) - log10(mag(j))))*20;
                f180 = exp(lf(j) + y*(lf(j + 1) - lf(j)));
            end
            % Closed-loop bandwidth of L/(1 + L): first drop below -3 dB.
            T = abs(L./(1 + L));
            b = find(T < 1/sqrt(2), 1);
            if isempty(b)
                bw = f(end);
            elseif b == 1
                bw = f(1);
            else
                z = (log(1/sqrt(2)) - log(T(b - 1)))/(log(T(b)) - log(T(b - 1)));
                bw = exp(lf(b - 1) + z*(lf(b) - lf(b - 1)));
            end
            lr = struct('f_hz', f, 'L_mag_db', 20*log10(mag), 'L_phase_deg', ph, ...
                'crossover_hz', fc, 'phase_margin_deg', pm, 'gain_margin_db', gm, ...
                'f180_hz', f180, 'bandwidth_hz', bw, 'peak_T', max(T), ...
                'motor_sat_frac', mean(r.alloc.saturated(k, 1)), ...
                'K_rad_s2', r.vehicle.K(a));
        end

        function wm = windupMetrics(~, r)
            A = 15;
            w = r.rate_true(:, 1);
            hold = r.t >= 0.5 & r.t < 1.5;
            rel = r.t >= 1.5;
            tr = r.t(rel) - 1.5;
            wr = w(rel);
            settle = find(abs(wr) > 0.05*A, 1, 'last');
            if isempty(settle)
                ts = 0;
            else
                ts = tr(min(settle + 1, numel(tr)));
            end
            wm = struct('overshoot_hold', max(w(hold))/A - 1, ...
                't_reach_90_s', r.t(find(hold & w >= 0.9*A, 1)) - 0.5, ...
                'overshoot_release', max(0, -min(wr))/A, ...
                'settle_release_s', ts, ...
                'max_integrator', max(abs(r.status.i(:, 1))), ...
                'frozen_frac', mean(r.status.frozen(hold | rel, 1)), ...
                'sat_frac', mean(r.alloc.saturated(hold | rel, 1)));
        end

        function n = axisName(~, a)
            names = {'roll', 'pitch', 'yaw'};
            n = names{a};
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
            tc.log(1, sprintf('%s: %s', name, jsonencode(value)));
        end
    end
end
