classdef test_fsw_estimator < matlab.unittest.TestCase
    %TEST_FSW_ESTIMATOR Checks for fsw_estimator (stage 1, complementary filters).
    %   Closed-loop runs use build_estimator_harness.m: plant + sensors +
    %   fsw_estimator, flown by a TEST-ONLY truth-feedback stabilizer. Runs
    %   are cached and shared between tests. "Realistic" sensors are the
    %   sensor_params defaults with the accelerometer calibrated (ICD-005
    %   cal.accel_bias/scale): residual bias and cross-axis cut to 10%.
    %   Key numbers go to results/fsw_estimator_test_metrics.mat; test 13
    %   writes back-to-back vectors to models/test-vectors/estimator/.
    %
    %   Run: run_fsw_estimator_tests  (also saves the results .mat)

    properties (Constant)
        G0 = 9.80665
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
            load_system(fullfile(tc.FswDir, 'fsw_estimator.slx'));
            tc.Metrics = containers.Map();
            tc.Runs = containers.Map();
            tc.HarnessDir = tc.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            tc.Harness = build_estimator_harness(tc.HarnessDir);
        end
    end

    methods (TestClassTeardown)
        function saveMetrics(tc)
            if bdIsLoaded(tc.Harness)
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
            save(fullfile(resultsDir, 'fsw_estimator_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        function t01_static_ideal(tc)
            r = tc.getRun('static_ideal');
            e = tc.errors(r);
            after = r.t >= 0.01;
            bad = find(after & ~r.vs.att_valid);
            m = struct('max_tilt_err_rad', max(e.tilt(after)), ...
                'max_heading_err_rad', max(abs(e.heading(after))), ...
                'max_abs_bias', max(abs(r.vs.gyro_bias_b), [], 'all'), ...
                'att_invalid_samples', numel(bad), 'att_std_deg_max', rad2deg(max(r.vs.att_std_rad(after))), ...
                'clip_max', max(r.in.imu.clip_count));
            if ~isempty(bad)
                m.att_invalid_t = r.t(bad([1 end])).';
            end
            tc.record('t01_static_ideal', m);
            tc.verifyLessThan(m.max_tilt_err_rad, 1e-3);
            tc.verifyLessThan(m.max_heading_err_rad, 1e-3);
            tc.verifyLessThan(m.max_abs_bias, 1e-4);
            tc.verifyTrue(all(r.vs.att_valid(after)));
        end

        function t02_static_realistic(tc)
            r = tc.getRun('static');
            e = tc.errors(r);
            last = r.t >= r.t(end) - 60;
            sp = r.sp;
            biasTrue = (sp.imu.R_b_s*sp.imu.gyro_bias0).';
            biasEnd = mean(r.vs.gyro_bias_b(last, :));
            m = struct('tilt_err_deg_last60', rad2deg(max(e.tilt(last))), ...
                'heading_err_deg_last60', rad2deg(max(abs(e.heading(last)))), ...
                'bias_true_turn_on', biasTrue, 'bias_est', biasEnd, ...
                'bias_err', biasEnd - biasTrue, ...
                'on_ground_frac', mean(r.vs.on_ground(last)));
            tc.record('t02_static', m);
            tc.verifyLessThan(m.tilt_err_deg_last60, 0.5);
            tc.verifyLessThan(m.heading_err_deg_last60, 2);
            % The walk moves the true bias by ~2e-5*sqrt(300/3) = 2e-4 rad/s.
            tc.verifyLessThan(max(abs(m.bias_err)), 1e-3);
            tc.verifyTrue(all(r.vs.on_ground(last)));
        end

        function t03_initial_error_converges(tc)
            % Replay the static run's recorded inputs through estimator_step
            % (MATLAB), force a 30 deg tilt + 90 deg heading error into the
            % state 1 s in, and watch it converge.
            r = tc.getRun('static');
            est = estimator_params();
            n = 12000;
            x = estimator_state_init(est);
            tilt = zeros(n, 1);
            head = zeros(n, 1);
            kForce = 1000;
            for k = 1:n
                [imu, mag, baro, gps] = tc.inputsAt(r, k);
                [x, vs] = estimator_step(x, imu, mag, baro, gps, est);
                if k == kForce
                    x.q = quat_mul(x.q, single(euler_to_quat(deg2rad(30), 0, deg2rad(90))));
                end
                [tilt(k), head(k)] = tc.attErr(double(vs.q_nb), r.truth.q_nb(k, :).');
            end
            t = (0:n - 1).'/1000 - (kForce - 1)/1000;
            at5 = find(t >= 5, 1);
            m = struct('tilt_deg_at_force', rad2deg(tilt(kForce + 1)), ...
                'heading_deg_at_force', rad2deg(head(kForce + 1)), ...
                'tilt_deg_after_5s', rad2deg(tilt(at5)), ...
                'heading_deg_after_5s', rad2deg(abs(head(at5))), ...
                'max_tilt_deg_after_force', rad2deg(max(tilt(kForce + 1:end))), ...
                'time_to_2deg_tilt_s', t(find(t > 0 & tilt < deg2rad(2), 1)), ...
                'time_to_5deg_heading_s', t(find(t > 0 & abs(head) < deg2rad(5), 1)));
            tc.record('t03_initial_error', m);
            tc.verifyLessThan(m.tilt_deg_after_5s, 2);
            tc.verifyLessThan(m.heading_deg_after_5s, 5);
            % No flip: the tilt error never grows past the injected 30 deg.
            tc.verifyLessThan(m.max_tilt_deg_after_force, 35);
        end

        function t04_hover(tc)
            r = tc.getRun('hover');
            e = tc.errors(r);
            w = r.t >= 10;
            m = struct('tilt_rms_deg', rad2deg(rms(e.tilt(w))), ...
                'tilt_max_deg', rad2deg(max(e.tilt(w))), ...
                'heading_rms_deg', rad2deg(rms(e.heading(w))), ...
                'heading_max_deg', rad2deg(max(abs(e.heading(w)))), ...
                'att_std_deg_mean', rad2deg(mean(r.vs.att_std_rad(w))));
            tc.record('t04_hover', m);
            tc.verifyLessThan(m.tilt_rms_deg, 2);
            tc.verifyLessThan(m.heading_rms_deg, 5);
            tc.verifyTrue(all(r.vs.att_valid(w)));
        end

        function t05_aggressive_and_gating(tc)
            % Default (GPS acceleration reference, gated gravity fallback)
            % against gravity-only references with and without the norm gate.
            on = tc.getRun('aggressive');
            gated = tc.getRun('aggressive_gravity_gated');
            ungated = tc.getRun('aggressive_gravity_ungated');
            w = on.t >= 12;
            tilt = @(r) tc.errors(r).tilt;
            eOn = tc.errors(on);
            eG = tilt(gated);
            eU = tilt(ungated);
            trueTiltDeg = rad2deg(acos(min(1, on.truthR33)));
            m = struct('tilt_rms_deg', rad2deg(rms(eOn.tilt(w))), ...
                'tilt_max_deg', rad2deg(max(eOn.tilt(w))), ...
                'tilt_rms_deg_gravity_gated', rad2deg(rms(eG(w))), ...
                'tilt_max_deg_gravity_gated', rad2deg(max(eG(w))), ...
                'tilt_rms_deg_gravity_ungated', rad2deg(rms(eU(w))), ...
                'tilt_max_deg_gravity_ungated', rad2deg(max(eU(w))), ...
                'heading_rms_deg', rad2deg(rms(eOn.heading(w))), ...
                'max_true_tilt_deg', max(trueTiltDeg(w)), ...
                'max_true_rate_dps', rad2deg(max(abs(on.truth.rate_b(w, :)), [], 'all')));
            tc.record('t05_aggressive', m);
            tc.verifyLessThan(m.tilt_rms_deg, 5);
            tc.verifyLessThan(m.tilt_rms_deg_gravity_gated, m.tilt_rms_deg_gravity_ungated);
            tc.verifyLessThan(m.tilt_rms_deg, m.tilt_rms_deg_gravity_ungated);
            tc.verifyGreaterThan(m.max_true_tilt_deg, 25);
            tc.verifyGreaterThan(m.max_true_rate_dps, 150);
        end

        function t06_position_velocity_and_latency_comp(tc)
            on = tc.getRun('translate');
            off = tc.getRun('translate_nocomp');
            m = struct();
            runs = struct('on', on, 'off', off);
            for c = {'on', 'off'}
                r = runs.(c{1});
                w = r.t >= 15;
                ev = r.vs.vel_n(w, 1:2) - r.truth.vel_n(w, 1:2);
                ep = r.vs.pos_n(w, 1:2) - r.truth.pos_n(w, 1:2);
                m.(c{1}) = struct('vel_err_rms', rms(ev(:)), 'pos_err_rms', rms(ep(:)), ...
                    'pos_err_max', max(vecnorm(ep, 2, 2)));
            end
            gpsSigma = max(on.sp.gps.pos_sigma_m(1:2));
            m.gps_pos_sigma_per_axis = gpsSigma;
            m.max_speed = max(vecnorm(on.truth.vel_n(on.t >= 15, 1:2), 2, 2));
            tc.record('t06_pos_vel', m);
            tc.verifyLessThan(m.on.vel_err_rms, 0.3);
            tc.verifyLessThan(m.on.pos_err_rms, 2*gpsSigma);
            tc.verifyLessThan(m.on.vel_err_rms, m.off.vel_err_rms);
            tc.verifyLessThan(m.on.pos_err_rms, m.off.pos_err_rms);
        end

        function t07_altitude(tc)
            r = tc.getRun('hover');
            w = r.t >= 10;
            eh = -r.vs.pos_n(:, 3) + r.truth.pos_n(:, 3);
            hold = r.t >= 9 & r.t < 12;
            m = struct('alt_err_rms', rms(eh(w)), 'alt_err_max', max(abs(eh(w))), ...
                'climb_est_m', mean(-r.vs.pos_n(hold, 3)), ...
                'climb_true_m', mean(-r.truth.pos_n(hold, 3)), ...
                'climb_rate_err_rms', rms(r.vs.vel_n(w, 3) - r.truth.vel_n(w, 3)));
            tc.record('t07_altitude', m);
            tc.verifyLessThan(m.alt_err_rms, 0.5);
            tc.verifyEqual(m.climb_est_m, m.climb_true_m, 'AbsTol', 0.5);
            tc.verifyTrue(all(r.vs.alt_valid(r.t >= 0.1)));
        end

        function t08_gps_dropout(tc)
            r = tc.getRun('faults');
            est = estimator_params();
            off = 40; on = 50;
            tVel = r.t(find(r.t > off & ~r.vs.vel_valid, 1)) - off;
            tPos = r.t(find(r.t > off & ~r.vs.pos_valid, 1)) - off;
            tBack = r.t(find(r.t > on & r.vs.vel_valid & r.vs.pos_valid, 1)) - on;
            iVel = find(r.t >= off + tVel, 1);
            iPos = find(r.t >= off + tPos, 1);
            velErrAtDrop = norm(r.vs.vel_n(iVel, 1:2) - r.truth.vel_n(iVel, 1:2));
            posErrAtDrop = norm(r.vs.pos_n(iPos, 1:2) - r.truth.pos_n(iPos, 1:2));
            iEnd = find(r.t >= on, 1) - 1;
            after = r.t >= on + 5 & r.t < on + 10;
            ep = r.vs.pos_n(after, 1:2) - r.truth.pos_n(after, 1:2);
            m = struct('vel_valid_drop_s', tVel, 'pos_valid_drop_s', tPos, ...
                'vel_err_at_drop', velErrAtDrop, 'pos_err_at_drop', posErrAtDrop, ...
                'pos_std_before', r.vs.pos_std_m(find(r.t >= off, 1) - 1, 1), ...
                'pos_std_end_of_dropout', r.vs.pos_std_m(iEnd, 1), ...
                'pos_err_end_of_dropout', norm(r.vs.pos_n(iEnd, 1:2) - r.truth.pos_n(iEnd, 1:2)), ...
                'flags_back_s', tBack, 'pos_err_rms_5_10s_after', rms(ep(:)));
            tc.record('t08_gps_dropout', m);
            tc.verifyLessThanOrEqual(tVel, est.gps_vel_timeout_s + 0.11);
            tc.verifyLessThanOrEqual(tPos, est.gps_pos_timeout_s + 0.11);
            tc.verifyLessThan(velErrAtDrop, 0.5);
            tc.verifyLessThan(posErrAtDrop, 2*max(r.sp.gps.pos_sigma_m(1:2)) + 1);
            tc.verifyGreaterThan(m.pos_std_end_of_dropout, 5*m.pos_std_before);
            tc.verifyLessThan(tBack, 0.25);
            tc.verifyLessThan(m.pos_err_rms_5_10s_after, 2*max(r.sp.gps.pos_sigma_m(1:2)));
        end

        function t09_mag_disturbance(tc)
            r = tc.getRun('faults');
            e = tc.errors(r);
            win = r.t >= 60 & r.t < 70;
            after = r.t >= 75 & r.t < 78;
            m = struct('heading_err_max_during_deg', rad2deg(max(abs(e.heading(win)))), ...
                'heading_err_rms_after_deg', rad2deg(rms(e.heading(after))), ...
                'tilt_err_max_during_deg', rad2deg(max(e.tilt(win))));
            tc.record('t09_mag_disturbance', m);
            tc.verifyLessThan(m.heading_err_max_during_deg, 10);
            tc.verifyLessThan(m.heading_err_rms_after_deg, 5);
        end

        function t10_imu_clip(tc)
            % 20 ms of the gyro reading +full scale on roll (clip_count > 0)
            % at 80 s while truth is hovering.
            r = tc.getRun('faults');
            est = estimator_params();
            e = tc.errors(r);
            k80 = find(r.t >= 80, 1);
            invalid = ~r.vs.att_valid(r.t >= 80 & r.t < 81);
            back = r.t(find(r.t > 80 & r.vs.att_valid, 1)) - 80;
            rec = r.t(find(r.t > 80.1 & e.tilt < deg2rad(2), 1)) - 80;
            m = struct('att_valid_false_from_first_clip_step', ~r.vs.att_valid(k80), ...
                'att_valid_back_after_s', back, ...
                'peak_tilt_err_deg', rad2deg(max(e.tilt(r.t >= 80 & r.t < 85))), ...
                'time_to_tilt_err_below_2deg_s', rec, ...
                'heading_err_max_deg', rad2deg(max(abs(e.heading(r.t >= 80 & r.t < 85)))));
            tc.record('t10_imu_clip', m);
            tc.verifyTrue(all(invalid));
            tc.verifyLessThan(rec, 3);
            tc.verifyGreaterThanOrEqual(back, est.clip_hold_s);
        end

        function t11_output_latency(tc)
            r = tc.getRun('hover');
            tc.verifyEqual(r.vs.t_us, r.in.imu.t_us);
            tc.record('t11_latency', struct('same_step', isequal(r.vs.t_us, r.in.imu.t_us)));
        end

        function t12_numerics_and_codegen(tc)
            % Replay 20 s of hover inputs through estimator_step in single
            % and in double; compare with each other and with the model.
            r = tc.getRun('hover');
            n = 20000;
            estS = estimator_params();
            estD = tc.toDouble(estS);
            xS = estimator_state_init(estS);
            xD = estimator_state_init(estD);
            dq = 0; dp = 0; dv = 0; dqModel = 0;
            for k = 1:n
                [imu, mag, baro, gps] = tc.inputsAt(r, k);
                [xS, vS] = estimator_step(xS, imu, mag, baro, gps, estS);
                [xD, vD] = estimator_step(xD, imu, mag, baro, gps, estD);
                dq = max(dq, tc.quatAngle(double(vS.q_nb), vD.q_nb));
                dp = max(dp, max(abs(double(vS.pos_n) - vD.pos_n)));
                dv = max(dv, max(abs(double(vS.vel_n) - vD.vel_n)));
                dqModel = max(dqModel, tc.quatAngle(double(vS.q_nb), r.vs.q_nb(k, :).'));
            end
            m = struct('single_vs_double_max_att_rad', dq, 'single_vs_double_max_pos_m', dp, ...
                'single_vs_double_max_vel_mps', dv, 'matlab_single_vs_model_max_att_rad', dqModel);

            % Code generation (reusable function). ERT if Embedded Coder is
            % licensed, otherwise GRT.
            gen = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            cfg = Simulink.fileGenControl('getConfig');
            Simulink.fileGenControl('set', 'CodeGenFolder', gen, 'CacheFolder', gen);
            cleanup = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg));
            % Needs Simulink Coder; without it this part is skipped (the
            % numerics checks above still ran and are recorded).
            tc.record('t12_numerics', m);
            tc.verifyLessThan(dq, deg2rad(0.1));
            tc.verifyLessThan(dp, 0.05);
            tc.verifyLessThan(dv, 0.01);
            tc.verifyLessThan(dqModel, 1e-5);
            tc.assumeTrue(logical(license('test', 'Real-Time_Workshop')), ...
                'Simulink Coder not licensed: code generation check skipped');
            % Production hardware is the STM32H7's Cortex-M7, so generate the
            % code without compiling it for the host.
            ok = true;
            msg = '';
            genOnly = get_param('fsw_estimator', 'GenCodeOnly');
            set_param('fsw_estimator', 'GenCodeOnly', 'on');
            restore = onCleanup(@() set_param('fsw_estimator', 'GenCodeOnly', genOnly));
            try
                slbuild('fsw_estimator');
            catch err
                ok = false;
                msg = err.message;
            end
            files = dir(fullfile(gen, '**', 'fsw_estimator.c'));
            m.codegen_target = get_param('fsw_estimator', 'SystemTargetFile');
            m.codegen_hardware = get_param('fsw_estimator', 'ProdHWDeviceType');
            m.codegen_ok = ok && ~isempty(files);
            m.codegen_message = msg;
            m.embedded_coder = license('test', 'RTW_Embedded_Coder');
            if ~isempty(files)
                src = fileread(fullfile(files(1).folder, files(1).name));
                m.codegen_c_lines = numel(strfind(src, newline));
                m.reusable_step_signature = ~isempty(regexp(src, 'void fsw_estimator_step\(\s*RT_MODEL', 'once'));
            end
            tc.record('t12_numerics', m);
            tc.verifyTrue(m.codegen_ok, msg);
        end

        function t13_export_vectors(tc)
            outDir = fullfile(fileparts(tc.FswDir), 'test-vectors', 'estimator');
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            info = struct();
            for name = {'hover', 'aggressive'}
                r = tc.getRun(name{1});
                info.(name{1}) = tc.exportRun(r, outDir, name{1}, 30);
            end
            tc.record('t13_export', info);
            tc.verifyTrue(isfile(fullfile(outDir, 'hover.mat')));
            tc.verifyTrue(isfile(fullfile(outDir, 'aggressive_vehicle_state.csv')));
        end
    end

    methods
        function r = getRun(tc, name)
            %GETRUN Simulate (or return the cached) harness run `name`.
            if isKey(tc.Runs, name)
                r = tc.Runs(name);
                return
            end
            sp = tc.realisticSensors();
            est = estimator_params();
            faults = @(t) zeros(numel(t), 5);
            switch name
                case 'static_ideal'
                    sp = sensor_params('ideal', true);
                    T = 10; script = @(t) tc.profileStatic(t);
                case 'static'
                    T = 300; script = @(t) tc.profileStatic(t);
                case 'hover'
                    T = 130; script = @(t) tc.profileHover(t);
                case {'aggressive', 'aggressive_gravity_gated', 'aggressive_gravity_ungated'}
                    T = 60; script = @(t) tc.profileAggressive(t);
                    est.acc_gps_comp = strcmp(name, 'aggressive');
                    est.acc_gating = ~strcmp(name, 'aggressive_gravity_ungated');
                case {'translate', 'translate_nocomp'}
                    T = 60; script = @(t) tc.profileTranslate(t);
                    est.gps_delay_comp = ~strcmp(name, 'translate_nocomp');
                case 'faults'
                    T = 90; script = @(t) tc.profileHover(t);
                    faults = @(t) [t >= 40 & t < 50, 0.3*(t >= 60 & t < 70), ...
                        0*t, 0*t, t >= 80 & t < 80.02];
            end
            r = tc.simulate(T, script, faults, sp, est);
            tc.Runs(name) = r;
        end

        function r = simulate(tc, T, scriptFcn, faultFcn, sp, est)
            veh = plant_params();
            veh.pos0_n = [0; 0; veh.mass*tc.G0/veh.contact.k];   % resting on the ground
            pp = propulsion_params();
            envp = environment_params();
            stab = tc.stabParams(veh, pp, envp);
            tt = (0:0.001:T).';
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(timeseries(scriptFcn(tt), tt), 'script');
            ds = ds.addElement(timeseries(double(faultFcn(tt)), tt), 'faults');
            in = Simulink.SimulationInput(tc.Harness);
            in = in.setVariable('veh', veh);
            in = in.setVariable('pp', pp);
            in = in.setVariable('envp', envp);
            in = in.setVariable('sp', sp);
            in = in.setVariable('est', est);
            in = in.setVariable('est_x0', estimator_state_init(est));
            in = in.setVariable('stab', stab);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(T, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);
            r.vs = tc.busToStruct(so.yout.get('vehicle_state').Values);
            r.home = tc.busToStruct(so.yout.get('home_position').Values);
            r.truth = tc.busToStruct(so.yout.get('plant_truth').Values);
            for s = {'imu', 'mag', 'baro', 'gps'}
                r.in.(s{1}) = tc.busToStruct(so.yout.get(['est_' s{1}]).Values);
            end
            r.t = r.vs.t;
            r.truthR33 = 1 - 2*(r.truth.q_nb(:, 2).^2 + r.truth.q_nb(:, 3).^2);
            r.sp = sp;
            r.est = est;
            r.T = T;
        end

        function sp = realisticSensors(~)
            % Defaults, with the accelerometer calibrated (ICD-005
            % cal.accel_bias/scale): 10% residual bias and cross-axis.
            sp = sensor_params();
            sp.imu.accel_bias0 = 0.1*sp.imu.accel_bias0;
            sp.imu.accel_M = eye(3) + 0.1*(sp.imu.accel_M - eye(3));
        end

        function stab = stabParams(tc, veh, pp, envp)
            % TEST-ONLY stabilizer gains and the vehicle model it inverts.
            rho = isa_troposphere(envp.home.alt_msl_m + 5, envp.isa, 0, envp.g);
            stab.g = tc.G0;
            stab.mass = veh.mass;
            stab.J = veh.inertia;
            stab.kt = pp.prop.kt*rho/pp.sim.rho_ref;
            stab.kq_over_kt = pp.prop.kq/pp.prop.kt;
            stab.omega_max = pp.prop.omega_max;
            stab.idle = pp.prop.idle;
            stab.t_max = stab.kt*pp.prop.omega_max^2;
            stab.motor_pos_b = pp.frame.motor_pos_b;
            stab.motor_axis_b = pp.frame.motor_axis_b;
            stab.motor_dir = pp.frame.motor_dir;
            stab.kp_pos = 1.5;
            stab.kd_pos = 2.2;
            stab.a_max = 6;
            stab.k_att = 6;
            stab.k_rate = 15;
        end

        % Scripts: [pos_sp(3) yaw_sp rate_mode rate_sp(3) armed acc_ff(3)]
        function s = profileStatic(~, t)
            s = zeros(numel(t), 12);
        end

        function s = profileHover(~, t)
            s = zeros(numel(t), 12);
            s(:, 9) = t >= 1;
            s(:, 3) = -10*min(max((t - 2)/5, 0), 1);
        end

        function s = profileAggressive(tc, t)
            % Hover, then 8 m position steps every 3 s at the 6 m/s^2
            % acceleration limit (tilts ~30 deg), then rate doublets of
            % +/-200 dps on roll and pitch, then hold.
            s = tc.profileHover(t);
            steps = t >= 12 & t < 36;
            s(steps, 1) = 8*mod(floor((t(steps) - 12)/3), 2);
            s(steps, 2) = 8*mod(floor((t(steps) - 13.5)/3), 2);
            dbl = t >= 38 & t < 52;
            ph = mod(t - 38, 2);
            on = dbl & ph < 0.3;
            axis = 1 + mod(floor((t - 38)/2), 2);              % alternate roll/pitch
            sgn = 1 - 2*(ph >= 0.15);
            s(on, 5) = 1;
            for a = 1:2
                k = on & axis == a;
                s(k, 5 + a) = 3.5*sgn(k);                      % 200 dps
            end
        end

        function s = profileTranslate(tc, t)
            % Hover, then a 6 m circle every 12 s (about 3 m/s) with
            % feed-forward acceleration.
            s = tc.profileHover(t);
            c = t >= 12;
            w = 2*pi/12;
            tc_ = t(c) - 12;
            s(c, 1) = 6*sin(w*tc_);
            s(c, 2) = 6*(1 - cos(w*tc_));
            s(c, 10) = -6*w^2*sin(w*tc_);
            s(c, 11) = 6*w^2*cos(w*tc_);
        end

        function e = errors(tc, r)
            % Tilt (angle between body z axes) and heading error per sample.
            n = numel(r.t);
            e.tilt = zeros(n, 1);
            e.heading = zeros(n, 1);
            for k = 1:n
                [e.tilt(k), e.heading(k)] = tc.attErr(r.vs.q_nb(k, :).', r.truth.q_nb(k, :).');
            end
        end

        function [tilt, heading] = attErr(~, qe, qt)
            Re = quat_to_dcm(qe);
            Rt = quat_to_dcm(qt);
            tilt = acos(min(1, max(-1, Re(:, 3).'*Rt(:, 3))));
            heading = atan2(Re(2, 1), Re(1, 1)) - atan2(Rt(2, 1), Rt(1, 1));
            heading = mod(heading + pi, 2*pi) - pi;
        end

        function a = quatAngle(~, q1, q2)
            d = abs(q1(:).'*q2(:))/(norm(q1)*norm(q2));
            a = 2*acos(min(1, d));
        end

        function [imu, mag, baro, gps] = inputsAt(~, r, k)
            % ICD-001 structs for 1 kHz step k of a recorded run.
            I = r.in.imu; M = r.in.mag; B = r.in.baro; G = r.in.gps;
            imu = struct('t_us', I.t_us(k), 'gyro_b', single(I.gyro_b(k, :).'), ...
                'accel_b', single(I.accel_b(k, :).'), 'gyro_raw_b', single(I.gyro_raw_b(k, :).'), ...
                'temp_c', single(I.temp_c(k)), 'clip_count', uint16(I.clip_count(k)), ...
                'valid', I.valid(k), 'instance', uint8(I.instance(k)));
            mag = struct('t_us', M.t_us(k), 'field_b', single(M.field_b(k, :).'), ...
                'valid', M.valid(k), 'instance', uint8(M.instance(k)));
            baro = struct('t_us', B.t_us(k), 'pressure_pa', single(B.pressure_pa(k)), ...
                'temp_c', single(B.temp_c(k)), 'valid', B.valid(k));
            gps = struct('t_us', G.t_us(k), 'lat_rad', G.lat_rad(k), 'lon_rad', G.lon_rad(k), ...
                'alt_m', single(G.alt_m(k)), 'vel_n', single(G.vel_n(k, :).'), ...
                'h_acc_m', single(G.h_acc_m(k)), 'v_acc_m', single(G.v_acc_m(k)), ...
                's_acc_mps', single(G.s_acc_mps(k)), 'num_sats', uint8(G.num_sats(k)), ...
                'fix_type', uint8(G.fix_type(k)), 'valid', G.valid(k));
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

        function info = exportRun(~, r, outDir, name, seconds)
            % Back-to-back vectors: the estimator's 1 kHz inputs (ICD-001, as
            % it saw them) and its outputs (ICD-002) for the first `seconds`.
            n = min(numel(r.t), round(seconds*1000));
            cut = @(s) structfun(@(a) a(1:n, :), s, 'UniformOutput', false);
            vectors.imu = cut(r.in.imu);
            vectors.mag = cut(r.in.mag);
            vectors.baro = cut(r.in.baro);
            vectors.gps = cut(r.in.gps);
            vectors.vehicle_state = cut(r.vs);
            vectors.home_position = cut(r.home);
            vectors.truth = cut(r.truth);
            vectors.est = r.est;
            vectors.description = sprintf(['fsw_estimator back-to-back vectors, run "%s", ' ...
                'first %g s at 1 kHz. See README.md.'], name, seconds);
            save(fullfile(outDir, [name '.mat']), '-struct', 'vectors');
            streams = {'imu', 'mag', 'baro', 'gps', 'vehicle_state', 'home_position'};
            for k = 1:numel(streams)
                s = vectors.(streams{k});
                s = rmfield(s, 't');
                % Integers and booleans exact, f64 (lat/lon) with 17 digits,
                % everything else (f32 in the ICD) with 9, which round-trips f32.
                cols = {};
                fmts = {};
                data = [];
                for f = fieldnames(s).'
                    v = s.(f{1});
                    a = double(v);
                    if isinteger(v) || islogical(v)
                        fm = '%d';
                    elseif any(strcmp(f{1}, {'lat_rad', 'lon_rad'}))
                        fm = '%.17g';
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
                fid = fopen(fullfile(outDir, sprintf('%s_%s.csv', name, streams{k})), 'w');
                fprintf(fid, '%s\n', strjoin(cols, ','));
                fmt = [strjoin(fmts, ','), '\n'];
                fprintf(fid, fmt, data.');
                fclose(fid);
            end
            fid = fopen(fullfile(outDir, sprintf('%s_est_params.json', name)), 'w');
            fprintf(fid, '%s\n', jsonencode(structfun(@double, r.est, 'UniformOutput', false), ...
                'PrettyPrint', true));
            fclose(fid);
            d = dir(fullfile(outDir, [name '*']));
            info = struct('samples', n, 'files', {{d.name}}, 'total_bytes', sum([d.bytes]));
        end

        function record(tc, name, value)
            tc.Metrics(name) = value;
            tc.log(1, sprintf('%s: %s', name, jsonencode(value)));
        end
    end
end
