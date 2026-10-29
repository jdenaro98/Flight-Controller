classdef test_fsw_attitude_ctrl < matlab.unittest.TestCase
    %TEST_FSW_ATTITUDE_CTRL Checks for fsw_attitude_ctrl (tilt-priority attitude P).
    %   Tests 1 to 6 run att_ctrl_step.m with scripted inputs. Test 7 runs
    %   the model against the .m (single and double) and writes back-to-back
    %   vectors to models/test-vectors/att_ctrl/. Tests 8 to 11 fly the 7"
    %   quad placeholders (plant_params('7in'), propulsion_params('quad_x_7in'))
    %   in build_att_ctrl_harness.m: plant + sensors + fsw_estimator +
    %   fsw_attitude_ctrl + fsw_rate_ctrl + a TEST-ONLY mixer, starting in
    %   hover 50 m up, with truth VehicleState into the controllers (M2: the
    %   switch at the ICD-002 boundary). Test 13 flies the large step on
<<<<<<< ours
    %   the estimate instead and records how far it drifts from truth.
    %   Test 12 is the code generation check, run last. Key numbers go to
=======
    %   fsw_estimator instead and checks the estimate stays with truth.
    %   Test 12 is the code generation check. Key numbers go to
>>>>>>> theirs
    %   results/fsw_attitude_ctrl_test_metrics.mat.
    %
    %   Run: run_fsw_attitude_ctrl_tests  (also saves the results .mat)

    properties (Constant)
        G0 = 9.80665
        Step = 0.005        % rad, linear-range roll/pitch step (kp*Step = 0.1
                            % rad/s, the rate tests' linear step: bigger steps
                            % saturate the motors at hover thrust)
        YawStep = 0.02      % rad, linear-range yaw step
        Flags = 3           % FlightMode.flags: rate and attitude control enabled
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
            att = att_ctrl_params();
            att_ctrl_buses(att);
            assignin('base', 'att', att);
            load_system(fullfile(tc.FswDir, 'fsw_estimator.slx'));
            load_system(fullfile(tc.FswDir, 'fsw_rate_ctrl.slx'));
            load_system(fullfile(tc.FswDir, 'fsw_attitude_ctrl.slx'));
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
            save(fullfile(resultsDir, 'fsw_attitude_ctrl_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        %% Unit tests on att_ctrl_step.m
        function t01_zero(tc)
            att = att_ctrl_params();
            q = tc.eul(0.3, -0.2, 2.0);
            for k = 1:20
                [n, out, st] = att_ctrl_step(uint32(0), tc.sp(q, 0, 0.37), tc.vs(q, k), ...
                    tc.mode(true, tc.Flags), att);
                tc.verifyEqual(out.rate_b_sp, single([0; 0; 0]), 'AbsTol', single(1e-5));
                tc.verifyEqual(out.thrust, single(0.37));
                tc.verifyEqual(out.t_us, uint64(k*2000));
                tc.verifyTrue(st.active);
                tc.verifyEqual(n, uint32(0));
            end
        end

        function t02_small_angle(tc)
            % A 0.01 rad error about each body axis gives kp*angle on that
            % axis only, also from a tilted, yawed attitude.
            att = att_ctrl_params();
            th = 0.01;
            m = struct();
            for q0 = {tc.eul(0, 0, 0), tc.eul(0.4, -0.3, 1.2)}
                for a = 1:3
                    for sgn = [-1 1]
                        ax = zeros(3, 1);
                        ax(a) = sgn;
                        dq = [cos(th/2); sin(th/2)*ax];
                        q_sp = quat_mul(q0{1}, dq);           % rotation about body axis a
                        [~, out] = att_ctrl_step(uint32(0), tc.sp(q_sp, 0, 0.5), ...
                            tc.vs(q0{1}, 1), tc.mode(true, tc.Flags), att);
                        w = double(out.rate_b_sp);
                        expected = double(att.kp(a))*th*sgn;
                        tc.verifyEqual(w(a), expected, 'RelTol', 0.01);
                        other = setdiff(1:3, a);
                        tc.verifyLessThan(max(abs(w(other))), 0.01*abs(expected));
                        m.(sprintf('ratio_%s', tc.axisName(a))) = w(a)/expected;
                    end
                end
            end
            tc.record('t02_small_angle', m);
        end

        function t03_shortest_path(tc)
            att = att_ctrl_params();
            q = tc.eul(0.2, 0.1, -0.5);
            % q and -q are the same attitude.
            [~, out] = att_ctrl_step(uint32(0), tc.sp(-q, 0, 0.5), tc.vs(q, 1), ...
                tc.mode(true, tc.Flags), att);
            tc.verifyEqual(out.rate_b_sp, single([0; 0; 0]), 'AbsTol', single(1e-5));
            % A 190 deg yaw error turns the 170 deg way (negative), clamped.
            q0 = tc.eul(0, 0, 0);
            [~, out] = att_ctrl_step(uint32(0), tc.sp(tc.eul(0, 0, deg2rad(190)), 0, 0.5), ...
                tc.vs(q0, 1), tc.mode(true, tc.Flags), att);
            tc.verifyLessThan(out.rate_b_sp(3), single(0));
            % And 170 deg turns positive.
            [~, out] = att_ctrl_step(uint32(0), tc.sp(tc.eul(0, 0, deg2rad(170)), 0, 0.5), ...
                tc.vs(q0, 1), tc.mode(true, tc.Flags), att);
            tc.verifyGreaterThan(out.rate_b_sp(3), single(0));
        end

        function t04_tilt_priority(tc)
            % Kinematic loop (omega = rate_b_sp exactly, 500 Hz) from level
            % to 30 deg roll and 90 deg yaw. The thrust axis should go
            % straight to its target (a great circle), and the tilt should
            % be done well before the yaw.
            att = att_ctrl_params();
            q = tc.eul(0, 0, 0);
            q_sp = tc.eul(deg2rad(30), 0, deg2rad(90));
            z0 = tc.zAxis(q);
            z1 = tc.zAxis(q_sp);
            nrm = cross(z0, z1)/norm(cross(z0, z1));   % normal of the great circle
            dt = double(att.dt);
            n = 2000;
            tilt = zeros(n, 1); yawErr = zeros(n, 1); offPlane = zeros(n, 1);
            for k = 1:n
                [~, out] = att_ctrl_step(uint32(0), tc.sp(q_sp, 0, 0.5), tc.vs(q, k), ...
                    tc.mode(true, tc.Flags), att);
                w = double(out.rate_b_sp);
                dq = [cos(norm(w)*dt/2); sin(norm(w)*dt/2)*w/max(norm(w), eps)];
                q = quat_mul(q, dq);
                q = q/norm(q);
                z = tc.zAxis(q);
                tilt(k) = acosd(min(max(z.'*z1, -1), 1));
                offPlane(k) = asind(abs(z.'*nrm));
                e = quat_mul(quat_conj(q), q_sp);
                yawErr(k) = abs(rad2deg(2*atan2(e(4), e(1))));
                if yawErr(k) > 180
                    yawErr(k) = 360 - yawErr(k);
                end
            end
            t = (1:n).'*dt;
            kTilt = find(tilt < 3, 1);
            kYaw = find(yawErr < 45, 1);
            m = struct('t_tilt_3deg_s', t(kTilt), 't_yaw_half_s', t(kYaw), ...
                'max_off_plane_deg', max(offPlane), 'final_tilt_deg', tilt(end), ...
                'final_yaw_deg', yawErr(end));
            tc.record('t04_tilt_priority', m);
            tc.verifyLessThan(m.t_tilt_3deg_s, m.t_yaw_half_s);
            tc.verifyLessThan(m.max_off_plane_deg, 3);
            tc.verifyLessThan(m.final_tilt_deg, 0.1);
            tc.verifyLessThan(m.final_yaw_deg, 0.5);
        end

        function t05_rate_limit_and_ff(tc)
            att = att_ctrl_params();
            % Large errors clamp at the limits and set the flags.
            q0 = tc.eul(0, 0, 0);
            [~, out, st] = att_ctrl_step(uint32(0), tc.sp(tc.eul(1.0, -1.0, 2.0), 0, 0.5), ...
                tc.vs(q0, 1), tc.mode(true, tc.Flags), att);
            tc.verifyLessThanOrEqual(abs(out.rate_b_sp), att.rate_limit);
            tc.verifyTrue(any(st.limited));
            tc.verifyEqual(abs(out.rate_b_sp(st.limited)), att.rate_limit(st.limited));
            % Yaw feed-forward is about N down: at 30 deg bank, zero error,
            % 1 rad/s maps to [0; sin 30; cos 30] in body.
            q = tc.eul(deg2rad(30), 0, 0.7);
            [~, out, st] = att_ctrl_step(uint32(0), tc.sp(q, 1, 0.5), tc.vs(q, 1), ...
                tc.mode(true, tc.Flags), att);
            tc.verifyEqual(double(out.rate_b_sp), [0; 0.5; cosd(30)], 'AbsTol', 1e-5);
            tc.verifyFalse(any(st.limited));
            % ... and it is clamped with the rest.
            [~, out, st] = att_ctrl_step(uint32(0), tc.sp(q0, 5, 0.5), tc.vs(q0, 1), ...
                tc.mode(true, tc.Flags), att);
            tc.verifyEqual(out.rate_b_sp(3), att.rate_limit(3));
            tc.verifyTrue(st.limited(3));
        end

        function t06_gating_and_robustness(tc)
            att = att_ctrl_params();
            q = tc.eul(0, 0, 0);
            q_sp = tc.eul(0.3, 0, 0);
            % Disarmed, or attitude control disabled: zero rate, thrust passes.
            for md = {tc.mode(false, tc.Flags), tc.mode(true, 1)}
                [n, out, st] = att_ctrl_step(uint32(4), tc.sp(q_sp, 1, 0.4), tc.vs(q, 1), md{1}, att);
                tc.verifyEqual(out.rate_b_sp, single([0; 0; 0]));
                tc.verifyEqual(out.thrust, single(0.4));
                tc.verifyFalse(st.active);
                tc.verifyEqual(n, uint32(4));
            end
            % Non-finite or zero quaternions skip the step and count.
            bad = {tc.sp([NaN; 0; 0; 0], 0, 0.4), tc.vs(q, 1)
                   tc.sp(q_sp, 0, 0.4), tc.vs([1; Inf; 0; 0], 1)
                   tc.sp(q_sp, NaN, 0.4), tc.vs(q, 1)
                   tc.sp([0; 0; 0; 0], 0, 0.4), tc.vs(q, 1)};
            n = uint32(0);
            for k = 1:size(bad, 1)
                [n, out, st] = att_ctrl_step(n, bad{k, 1}, bad{k, 2}, tc.mode(true, tc.Flags), att);
                tc.verifyEqual(out.rate_b_sp, single([0; 0; 0]));
                tc.verifyFalse(st.active);
                tc.verifyEqual(n, uint32(k));
                tc.verifyEqual(st.nonfinite_count, uint32(k));
            end
            % NaN thrust alone: zero thrust, control still runs.
            [~, out, st] = att_ctrl_step(uint32(0), tc.sp(q_sp, 0, NaN), tc.vs(q, 1), ...
                tc.mode(true, tc.Flags), att);
            tc.verifyEqual(out.thrust, single(0));
            tc.verifyTrue(st.active);
            tc.verifyGreaterThan(out.rate_b_sp(1), single(0));
            % A 180 deg tilt error (and close to it) stays finite and turns.
            for q_flip = {[0; 1; 0; 0], tc.eul(pi - 1e-3, 0, 0), tc.eul(0, 0, 0)}
                [~, out] = att_ctrl_step(uint32(0), tc.sp(q_flip{1}, 0, 0.5), ...
                    tc.vs(tc.eul(0, 0, 0.3), 1), tc.mode(true, tc.Flags), att);
                tc.verifyTrue(all(isfinite(out.rate_b_sp)));
            end
            [~, out] = att_ctrl_step(uint32(0), tc.sp([0; 1; 0; 0], 0, 0.5), ...
                tc.vs(q, 1), tc.mode(true, tc.Flags), att);
            tc.verifyGreaterThan(norm(out.rate_b_sp), single(1));
            % A quaternion slightly off unit norm gives the same answer.
            [~, a] = att_ctrl_step(uint32(0), tc.sp(q_sp, 0, 0.5), tc.vs(q, 1), ...
                tc.mode(true, tc.Flags), att);
            [~, b] = att_ctrl_step(uint32(0), tc.sp(1.01*q_sp, 0, 0.5), tc.vs(0.99*q, 1), ...
                tc.mode(true, tc.Flags), att);
            tc.verifyEqual(b.rate_b_sp, a.rate_b_sp, 'AbsTol', single(1e-5));
        end

        function t07_model_back_to_back(tc)
            % 10 s of random inputs and mode changes through the model
            % (single), att_ctrl_step in single and in double.
            [t, in] = tc.randomInputs(10);
            n = numel(t);
            attS = att_ctrl_params();
            attD = tc.toDouble(attS);
            nS = uint32(0); nD = uint32(0);
            uS = zeros(n, 3); uD = zeros(n, 3);
            for k = 1:n
                [sp, vs, mode] = tc.inputsAt(in, k);
                [nS, oS] = att_ctrl_step(nS, sp, vs, mode, attS);
                [nD, oD] = att_ctrl_step(nD, sp, vs, mode, attD);
                uS(k, :) = oS.rate_b_sp;
                uD(k, :) = oD.rate_b_sp;
            end

            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.busTs('AttitudeSetpoint', in.sp, t), 'att_sp');
            ds = ds.addElement(tc.busTs('VehicleState', in.vs, t), 'vehicle_state');
            ds = ds.addElement(tc.busTs('FlightMode', in.mode, t), 'flight_mode');
            sim_in = Simulink.SimulationInput('fsw_attitude_ctrl');
            sim_in = sim_in.setVariable('att', attS);
            sim_in = sim_in.setExternalInput(ds);
            sim_in = sim_in.setModelParameter('StopTime', num2str(t(end), 17));
            so = sim(sim_in);
            tc.assertEmpty(so.ErrorMessage);
            rsp = tc.busToStruct(so.yout.get('rate_sp').Values);
            status = tc.busToStruct(so.yout.get('status').Values);
            uM = rsp.rate_b_sp;

            % Single vs double differs most where the error is near 180 deg
            % (the shortest way flips); compare away from those steps.
            near180 = any(abs(abs(uS) - double(attS.rate_limit).') < 1e-3, 2);
            m = struct('samples', n, 'model_vs_matlab_single_max', max(abs(uM - uS), [], 'all'), ...
                'single_vs_double_max', max(abs(uS - uD), [], 'all'), ...
                'single_vs_double_unclamped_max', max(abs(uS(~near180, :) - uD(~near180, :)), [], 'all'), ...
                'max_abs_rate_sp', max(abs(uS), [], 'all'), ...
                'limited_frac', mean(any(status.limited, 2)), ...
                'nonfinite_count', double(status.nonfinite_count(end)));
            tc.record('t07_back_to_back', m);
            % Generated code vs interpreted MATLAB, both single: a few ulp
            % of the error, multiplied by kp = 20 (outputs up to 3.5 rad/s).
            tc.verifyLessThan(m.model_vs_matlab_single_max, 2e-5);
            tc.verifyLessThan(m.single_vs_double_unclamped_max, 1e-3);
            tc.verifyEqual(m.nonfinite_count, 2);

            % Back-to-back vectors for the Rust port
            outDir = fullfile(fileparts(tc.FswDir), 'test-vectors', 'att_ctrl');
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            tc.exportVectors(outDir, in, rsp, status, attS);
            tc.verifyTrue(isfile(fullfile(outDir, 'random_rate_sp.csv')));
        end

        %% Closed loop (harness)
        function t08_step_response(tc)
            r = tc.getRun('steps');
            m = struct();
            for a = 1:3
                m.(tc.axisName(a)) = tc.stepMetrics(r, a);
            end
            tc.record('t08_steps', m);
            for a = 1:2
                ax = tc.axisName(a);
                % Sizing (att_ctrl_params.m): 74 ms rise, no overshoot.
                tc.verifyLessThan(m.(ax).rise_s, 0.10, ax);
                tc.verifyLessThan(m.(ax).overshoot, 0.10, ax);
                tc.verifyLessThan(m.(ax).cross_axis, 0.10, ax);
                tc.verifyLessThan(m.(ax).final_err, 0.05, ax);
            end
            % Yaw: sized for ~490 ms rise.
            tc.verifyLessThan(m.yaw.rise_s, 0.8);
            tc.verifyLessThan(m.yaw.overshoot, 0.15);
            tc.verifyLessThan(m.yaw.final_err, 0.10);
        end

        function t09_loop_margins(tc)
            m = struct();
            for a = 1:3
                r = tc.getRun(sprintf('sweep_%d', a));
                m.(tc.axisName(a)) = tc.loopResponse(r, a);
            end
            tc.record('t09_margins', m);
            for a = 1:3
                ax = tc.axisName(a);
                tc.verifyGreaterThanOrEqual(m.(ax).phase_margin_deg, 45, ax);
                tc.verifyGreaterThanOrEqual(m.(ax).gain_margin_db, 6, ax);
            end
            % ICD-003: 3-5x below the rate loop (15.1 Hz crossover).
            for a = 1:2
                ax = tc.axisName(a);
                tc.verifyGreaterThanOrEqual(m.(ax).crossover_hz, 2.5, ax);
                tc.verifyLessThanOrEqual(m.(ax).crossover_hz, 5, ax);
            end
        end

        function t10_large_step(tc)
            % 20 deg roll step at hover: the rate loop's feed-forward kick
            % clips the motors (no airmode yet), so this only has to stay
            % stable and settle. The overshoot is the baseline for model 9.
            m = tc.largeStepMetrics(tc.getRun('large_step'));
            tc.record('t10_large_step', m);
            tc.verifyLessThan(m.settle_5pct_s, 0.5);
            tc.verifyLessThan(m.overshoot, 0.25);
            tc.verifyLessThan(m.max_pitch_deg, 3);
        end

        function t11_yaw_step(tc)
            r = tc.getRun('yaw_step');
            e = tc.eulerTruth(r);
            k = r.t >= 1;
            tilt = rad2deg(max(sqrt(e(k, 1).^2 + e(k, 2).^2)));
            A = 0.1;
            y = e(k, 3) - e(find(k, 1) - 1, 3);
            tt = r.t(k) - 1;
            m = struct('max_tilt_deg', tilt, 't90_s', tt(find(y >= 0.9*A, 1)), ...
                'overshoot', max(y)/A - 1, 'final_err', abs(y(end) - A)/A);
            tc.record('t11_yaw_step', m);
            tc.verifyLessThan(m.max_tilt_deg, 1);
            tc.verifyLessThan(m.final_err, 0.05);
        end

        function t13_large_step_on_estimate(tc)
            % Same step with fsw_estimator in the loop. Recorded for the
            % estimator: a multirotor's accelerometer sees thrust, not
            % gravity, so the stage-1 tilt correction (est.kp_acc) pulls the
            % estimate towards the thrust axis while the vehicle holds a
            % tilt and accelerates sideways (below the 0.5 m/s^2 GPS
            % reference threshold of ICD-002 at first).
            r = tc.getRun('large_step_est');
            m = tc.largeStepMetrics(r);
            et = tc.eulerTruth(r);
            n = numel(r.t);
            ee = zeros(n, 3);
            for k = 1:n
                ee(k, :) = dcm_to_euler(quat_to_dcm(r.est.q_nb(k, :).')).';
            end
            k = r.t >= 1;
            m.max_est_roll_err_deg = rad2deg(max(abs(et(k, 1) - ee(k, 1))));
            m.final_est_roll_err_deg = rad2deg(et(end, 1) - ee(end, 1));
            m.final_true_roll_deg = rad2deg(et(end, 1));
            tc.record('t13_large_step_on_estimate', m);
            % Sanity only: it stays upright and near the setpoint.
            tc.verifyLessThan(abs(m.final_true_roll_deg - 20), 10);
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
            mdl = 'fsw_attitude_ctrl';
            genOnly = get_param(mdl, 'GenCodeOnly');
            set_param(mdl, 'GenCodeOnly', 'on');
<<<<<<< ours
            % Leave the model clean: the harness can't be saved while a
            % model it references is dirty.
=======
            % Restore the setting and leave the model clean, or later
            % harness builds refuse to save a model that references it.
>>>>>>> theirs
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
            tc.record('t12_codegen', m);
            tc.verifyTrue(m.codegen_ok, msg);
            tc.verifyEqual(m.double_tokens, 0);
        end
<<<<<<< ours
=======

        function t13_large_step_on_estimate(tc)
            % Same step with fsw_estimator in the loop. A multirotor's
            % accelerometer sees thrust, not gravity, so a plain gravity
            % tilt reference pulls the estimate towards level while the
            % vehicle holds a bank and accelerates sideways (before the GPS
            % reference of ICD-002 has a window of it). Before the
            % estimator's tilt-error gate (est.acc_err_*) this step left the
            % estimate 5.2 deg off and the vehicle at 24.5 deg true.
            r = tc.getRun('large_step_est');
            m = tc.largeStepMetrics(r);
            et = tc.eulerTruth(r);
            n = numel(r.t);
            ee = zeros(n, 3);
            for k = 1:n
                ee(k, :) = dcm_to_euler(quat_to_dcm(r.est.q_nb(k, :).')).';
            end
            k = r.t >= 1;
            m.max_est_roll_err_deg = rad2deg(max(abs(et(k, 1) - ee(k, 1))));
            m.final_est_roll_err_deg = rad2deg(et(end, 1) - ee(end, 1));
            m.final_true_roll_deg = rad2deg(et(end, 1));
            tc.record('t13_large_step_on_estimate', m);
            tc.verifyLessThan(m.max_est_roll_err_deg, 1);
            tc.verifyLessThan(abs(m.final_true_roll_deg - 20), 1);
            tc.verifyLessThan(m.settle_5pct_s, 0.5);
        end
>>>>>>> theirs
    end

    methods
        %% Unit-test helpers
        function q = eul(~, roll, pitch, yaw)
            q = euler_to_quat(roll, pitch, yaw);
        end

        function z = zAxis(~, q)
            R = quat_to_dcm(double(q));
            z = R(:, 3);
        end

        function v = sp(~, q, yaw_ff, thrust)
            v = struct('t_us', uint64(0), 'q_nb_sp', single(q(:)), ...
                'yaw_rate_ff', single(yaw_ff), 'thrust', single(thrust));
        end

        function v = vs(~, q, k)
            v = struct('t_us', uint64(k*2000), 'q_nb', single(q(:)));
        end

        function v = mode(~, armed, flags)
            v = struct('t_us', uint64(0), 'mode', uint8(2), 'armed', armed, ...
                'flags', uint16(flags), 'failsafe_reason', uint8(0));
        end

        function [t, in] = randomInputs(tc, T)
            % Wandering attitude, setpoint steps every 250 ms (some large,
            % some given as -q), yaw feed-forward, mode changes, one NaN and
            % one zero quaternion, all reproducible. 500 Hz.
            rs = RandStream('mt19937ar', 'Seed', 71);
            t = (0:0.002:T).';
            n = numel(t);
            walk = filter(0.01, [1 -0.99], cumsum(randn(rs, n, 3), 1)*0.05);
            eu = [0.5*tanh(walk(:, 1)), 0.5*tanh(walk(:, 2)), 2*walk(:, 3)];
            nStep = ceil(n/125);
            eSp = [0.6*(rand(rs, nStep, 2) - 0.5)*2, pi*(rand(rs, nStep, 1) - 0.5)*2];
            eSp(5, :) = [0.9, -0.9, 2.5];             % big combined error
            eSp = repelem(eSp, 125, 1);
            eSp = eSp(1:n, :);
            flip = repelem(rand(rs, nStep, 1) < 0.3, 125, 1);
            flip = flip(1:n);
            q = zeros(n, 4); qs = zeros(n, 4);
            for k = 1:n
                q(k, :) = tc.eul(eu(k, 1), eu(k, 2), eu(k, 3)).';
                qs(k, :) = tc.eul(eSp(k, 1), eSp(k, 2), eSp(k, 3)).';
                % Small attitude offsets around the setpoint now and then.
                if mod(k, 250) > 200
                    qs(k, :) = quat_mul(q(k, :).', tc.eul(0.02, -0.01, 0.03)).';
                end
                if flip(k)
                    qs(k, :) = -qs(k, :);
                end
            end
            qs(t >= 6 & t < 6.2, :) = repmat([0 1 0 0], nnz(t >= 6 & t < 6.2), 1);  % flipped
            q(t >= 6 & t < 6.2, :) = repmat([1 0 0 0], nnz(t >= 6 & t < 6.2), 1);
            q(2001, 2) = NaN;                                % t = 4.000 s
            qs(2251, :) = 0;                                 % t = 4.500 s
            in.sp.t_us = uint64(round(t*1e6));
            in.sp.q_nb_sp = qs;
            in.sp.yaw_rate_ff = 0.5*sin(2*pi*0.3*t);
            in.sp.thrust = 0.3 + 0.2*sin(2*pi*0.5*t);
            in.vs.t_us = uint64(round(t*1e6));
            in.vs.q_nb = q;
            armed = ~(t >= 3 & t < 3.5);
            flags = 3*ones(n, 1);
            flags(t >= 5 & t < 5.5) = 1;            % attitude control disabled
            in.mode.t_us = uint64(round(t*1e6));
            in.mode.mode = 2*ones(n, 1);
            in.mode.armed = armed;
            in.mode.flags = flags;
            in.mode.failsafe_reason = zeros(n, 1);
        end

        function [sp, vs, mode] = inputsAt(~, in, k)
            sp = struct('t_us', in.sp.t_us(k), 'q_nb_sp', single(in.sp.q_nb_sp(k, :).'), ...
                'yaw_rate_ff', single(in.sp.yaw_rate_ff(k)), 'thrust', single(in.sp.thrust(k)));
            vs = struct('t_us', in.vs.t_us(k), 'q_nb', single(in.vs.q_nb(k, :).'));
            mode = struct('t_us', in.mode.t_us(k), 'mode', uint8(in.mode.mode(k)), ...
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

        function exportVectors(~, outDir, in, rsp, status, att)
            n = numel(in.sp.thrust);
            streams = struct();
            streams.att_sp = in.sp;
            streams.vehicle_state = in.vs;
            streams.flight_mode = in.mode;
            streams.rate_sp = rmfield(rsp, 't');
            streams.status = rmfield(status, 't');
            vectors = streams;
            vectors.att = att;
            vectors.description = ['fsw_attitude_ctrl back-to-back vectors: 10 s of random ' ...
                'inputs at 500 Hz. See README.md.'];
            save(fullfile(outDir, 'random.mat'), '-struct', 'vectors');
            for name = fieldnames(streams).'
                s = streams.(name{1});
                cols = {}; fmts = {}; data = zeros(n, 0);
                for f = fieldnames(s).'
                    v = s.(f{1});
                    a = double(v);
                    if isinteger(v) || islogical(v) || any(strcmp(f{1}, {'mode', 'armed', 'flags', ...
                            'failsafe_reason', 'limited', 'active', 'nonfinite_count'}))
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
            fid = fopen(fullfile(outDir, 'random_att_params.json'), 'w');
            fprintf(fid, '%s\n', jsonencode(structfun(@double, att, 'UniformOutput', false), ...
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
                tc.Harness = build_att_ctrl_harness(tc.HarnessDir);
            end
            sp = sensor_params('ideal', true);
            sp.imu.aaf_enable = true;                 % keep the filter delay (ICD-001)
            sp = sensor_params_derive(sp);
            v = tc.vehicle();
            th = v.hover_tn;
            useTruth = 1;
            switch name
                case 'steps'
                    T = 7.2; pilot = @(t) tc.stepProfile(t, th, [tc.Step tc.Step tc.YawStep], 1.2);
                case {'sweep_1', 'sweep_2', 'sweep_3'}
                    T = 9; pilot = @(t) tc.sweepProfile(t, th, str2double(name(end)));
                case {'large_step', 'large_step_est'}
                    T = 2; pilot = @(t) tc.stepProfile(t, th, [deg2rad(20) 0 0], 10);
                    useTruth = double(strcmp(name, 'large_step'));
                case 'yaw_step'
                    T = 3; pilot = @(t) tc.stepProfile(t, th, [0 0 0.1], 10);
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
            rate = rate_ctrl_params();
            in = in.setVariable('rate', rate);
            in = in.setVariable('rate_x0', rate_ctrl_state_init(rate));
            in = in.setVariable('att', att_ctrl_params());
            in = in.setVariable('mix', v.mix);
            in = in.setVariable('act_delay_steps', 1);
            in = in.setVariable('use_truth', useTruth);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(T, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);
            r.truth = tc.busToStruct(so.yout.get('plant_truth').Values);
            r.vs = tc.busToStruct(so.yout.get('vehicle_state').Values);
            r.est = tc.busToStruct(so.yout.get('est_state').Values);
            r.sp = tc.busToStruct(so.yout.get('rate_sp').Values);
            r.demand = tc.busToStruct(so.yout.get('demand').Values);
            r.att_status = tc.busToStruct(so.yout.get('att_status').Values);
            r.alloc = tc.busToStruct(so.yout.get('alloc_status').Values);
            r.t = r.demand.t;
            r.pilot = pilot(r.t);
            % Truth sampled at the 1 kHz FSW steps
            r.q_true = interp1(r.truth.t, r.truth.q_nb, r.t, 'previous');
            r.T = T;
            r.vehicle = v;
            tc.Runs(name) = r;
        end

        function v = vehicle(tc)
            % 7" quad placeholders hovering 50 m up, and the TEST-ONLY mixer
            % that matches them (same as test_fsw_rate_ctrl).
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
            Bm = zeros(3, n);
            for i = 1:n
                e = zeros(8, 1);
                e(i) = 1;
                [~, mi] = motor_wrench(e, pp.prop.kq/pp.prop.kt*e, pp.frame.motor_pos_b, ...
                    pp.frame.motor_axis_b, pp.frame.motor_dir, n);
                Bm(:, i) = mi;
            end
            tauMaxPerT = 0.5*sum(abs(Bm), 2);
            Bn = [ones(1, n)/n; Bm./tauMaxPerT];
            M = zeros(8, 4);
            M(1:n, :) = pinv(Bn);
            v.mix = struct('M', M, 'active', [true(n, 1); false(8 - n, 1)], ...
                'tn_min', pp.prop.idle^2, 'idle', pp.prop.idle, 'report_sat', true);
            v.veh = veh;
            v.pp = pp;
            v.envp = envp;
        end

        % Pilot vector: [q_nb_sp(4) yaw_rate_ff thrust armed flags inj(3)]
        function p = stepProfile(tc, t, thrust, A, hold)
            % Attitude steps of A(a) rad from level, each held `hold` s with
            % `hold` s of level in between: roll at 1 s, pitch at
            % 1 + 2*hold, yaw at 1 + 4*hold (a single step starts at 1 s).
            n = numel(t);
            p = zeros(n, 11);
            p(:, 1) = 1;
            p(:, 6) = thrust;
            p(:, 7) = 1;
            p(:, 8) = tc.Flags;
            for a = 1:3
                if A(a) == 0
                    continue
                end
                t0 = 1 + 2*(a - 1)*hold*(nnz(A) > 1);
                on = t >= t0 & t < t0 + hold;
                e = zeros(1, 3);
                e(a) = A(a);
                p(on, 1:4) = repmat(tc.eul(e(1), e(2), e(3)).', nnz(on), 1);
            end
        end

        function p = sweepProfile(tc, t, thrust, axis)
            % Multisine rate injection between the two controllers on one
            % axis from 1 s: Schroeder phases, frequencies on the 0.125 Hz
            % grid of the 8 s analysis window.
            p = tc.stepProfile(t, thrust, [0 0 0], 1);
            [f, amp] = tc.sweepFreqs(axis);
            nf = numel(f);
            ph = -pi*(1:nf).*((1:nf) - 1)/nf;
            on = t >= 1;
            tt = t(on) - 1;
            p(on, 8 + axis) = sin(2*pi*tt*f + ph)*amp(:);
        end

        function [f, amp] = sweepFreqs(~, axis)
            if axis < 3
                f = [0.5 1 1.5 2 2.5 3 3.5 4 5 6 8 10 12 15 20 25 30];
            else
                f = [0.125 0.25 0.375 0.5 0.625 0.75 1 1.25 1.5 2 3 4 6 8];
            end
            amp = 0.01*ones(size(f));                % rad/s each
        end

        function e = eulerTruth(~, r)
            n = numel(r.t);
            e = zeros(n, 3);
            for k = 1:n
                e(k, :) = dcm_to_euler(quat_to_dcm(r.q_true(k, :).')).';
            end
        end

        function sm = stepMetrics(tc, r, a)
            A = [tc.Step tc.Step tc.YawStep];
            A = A(a);
            t0 = 1 + 2*(a - 1)*1.2;
            e = tc.eulerTruth(r);
            k = r.t >= t0 & r.t < t0 + 1.2;
            tt = r.t(k) - t0;
            k0 = find(k, 1) - 1;
            y = e(k, a) - e(k0, a);
            k10 = find(y >= 0.1*A, 1);
            k90 = find(y >= 0.9*A, 1);
            other = setdiff(1:3, a);
            sm = struct('rise_s', tt(k90) - tt(k10), 't90_s', tt(k90), ...
                'overshoot', max(y)/A - 1, ...
                'cross_axis', max(abs(e(k, other) - e(k0, other)), [], 'all')/A, ...
                'final_err', abs(y(end) - A)/A, ...
                'motor_sat_frac', mean(r.alloc.saturated(k, 1)));
        end

        function m = largeStepMetrics(tc, r)
            A = deg2rad(20);
            e = tc.eulerTruth(r);
            k = r.t >= 1;
            tt = r.t(k) - 1;
            y = e(k, 1);
            out = find(abs(y - A) > 0.05*A, 1, 'last');
            m = struct('overshoot', max(y)/A - 1, ...
                'settle_5pct_s', tt(min(out + 1, numel(tt))), ...
                't90_s', tt(find(y >= 0.9*A, 1)), ...
                'max_pitch_deg', rad2deg(max(abs(e(k, 2)))), ...
                'max_rate_sp', max(abs(r.sp.rate_b_sp(k, 1))), ...
                'motor_sat_frac', mean(r.alloc.saturated(k, 1)), ...
                'alt_loss_m', max(r.truth.pos_n(:, 3)) - r.truth.pos_n(1, 3));
        end

        function lr = loopResponse(tc, r, a)
            % Break the loop at the attitude controller output: the rate
            % loop sees u_p = u_c + inj, and u_c = -L*u_p at each injected
            % frequency.
            [f, ~] = tc.sweepFreqs(a);
            k = r.t >= 1 & r.t < 9 - 1e-9;                % 8 s = whole periods of every f
            up = r.sp.rate_b_sp(k, a);
            inj = r.pilot(k, 8 + a);
            uc = up - inj;
            tt = r.t(k);
            L = zeros(size(f));
            for i = 1:numel(f)
                e = exp(-2j*pi*f(i)*tt);
                L(i) = -(uc.'*e)/(up.'*e);
            end
            ph = unwrap(angle(L))*180/pi;
            mag = abs(L);
            lf = log(f);
            i = find(mag(1:end - 1) >= 1 & mag(2:end) < 1, 1);
            x = (0 - log(mag(i)))/(log(mag(i + 1)) - log(mag(i)));
            fc = exp(lf(i) + x*(lf(i + 1) - lf(i)));
            pm = 180 + ph(i) + x*(ph(i + 1) - ph(i));
            j = find(ph(1:end - 1) > -180 & ph(2:end) <= -180, 1);
            if isempty(j)
                gm = Inf; f180 = NaN;
            else
                y = (-180 - ph(j))/(ph(j + 1) - ph(j));
                gm = -(log10(mag(j)) + y*(log10(mag(j + 1)) - log10(mag(j))))*20;
                f180 = exp(lf(j) + y*(lf(j + 1) - lf(j)));
            end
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
                'motor_sat_frac', mean(r.alloc.saturated(k, 1)));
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
