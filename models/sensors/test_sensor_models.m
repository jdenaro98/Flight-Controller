classdef test_sensor_models < matlab.unittest.TestCase
    %TEST_SENSOR_MODELS Checks for sensor_models.slx.
    %   Each test drives the model with PlantTruth/EnvState timeseries and
    %   checks the ICD-001 messages against truth, closed-form noise levels,
    %   or timing. The IMU runs at 1 kHz (FW-1 Stage A) unless a test says
    %   8 kHz (Stage B). Key numbers are collected in Metrics and saved to
    %   results/sensor_models_test_metrics.mat (not tracked by git).
    %
    %   Run: results = runtests('test_sensor_models')
    %   or   run_sensor_models_tests  (also saves the results .mat)

    properties (Constant)
        Model = 'sensor_models'
        G0 = 9.80665
    end

    properties
        Metrics     % containers.Map shared by all test methods (handle)
        SensDir
        Static      % cached 600 s static run (tests 2 and 3)
    end

    methods (TestClassSetup)
        function loadModel(tc)
            tc.SensDir = fileparts(mfilename('fullpath'));
            addpath(fileparts(tc.SensDir));
            setup_model_paths();
            define_buses();
            load_system(fullfile(tc.SensDir, [tc.Model '.slx']));
            tc.Metrics = containers.Map();
        end
    end

    methods (TestClassTeardown)
        function saveMetrics(tc)
            metrics = struct();
            keys = tc.Metrics.keys;
            for k = 1:numel(keys)
                metrics.(keys{k}) = tc.Metrics(keys{k});
            end
            resultsDir = fullfile(tc.SensDir, 'results');
            if ~isfolder(resultsDir)
                mkdir(resultsDir);
            end
            save(fullfile(resultsDir, 'sensor_models_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        function t1_ideal_equals_truth(tc)
            % (a) 1 kHz, time-varying rates and specific force: each message
            % equals truth at its sample instant to single precision.
            sp = sensor_params('ideal', true);
            tt = (0:1e-3:2).';
            w = [0.3*sin(pi*tt), -0.2*tt, 0.1 + 0*tt];
            f = [sin(tt), cos(tt), -tc.G0 + 0.5*sin(3*tt)];
            out = tc.simulate(sp, 2, tc.truthTs(tt, struct('rate_b', w, 'specific_force_b', f)));
            imu = out.imu;
            i = round(double(imu.t_us)/1e3) + 1;
            errG = max(abs(imu.gyro_b - double(single(w(i, :)))), [], 'all');
            errA = max(abs(imu.accel_b - double(single(f(i, :)))), [], 'all');
            tc.verifyEqual(double(imu.t_us), imu.t*1e6, 'AbsTol', 1e-6);
            tc.verifyEqual(imu.gyro_b, double(single(w(i, :))));
            tc.verifyEqual(imu.accel_b, double(single(f(i, :))));
            tc.verifyEqual(imu.gyro_raw_b, imu.gyro_b);   % Stage A: raw = output

            % (b) At rest, level.
            rest = tc.simulate(sp, 0.1, tc.truthTs([0; 0.1], struct()));
            tc.verifyEqual(rest.imu.accel_b(end, :), double(single([0 0 -tc.G0])));
            tc.verifyEqual(rest.imu.gyro_b(end, :), [0 0 0]);

            % (c) Lever arm: IMU 5 cm forward, 2 cm right, 1 cm up, spinning
            % at 5 rad/s about z: a = f + w x (w x r).
            spL = sp;
            spL.imu.pos_b = [0.05; 0.02; -0.01];
            wz = [0 0 5];
            lev = tc.simulate(spL, 0.1, tc.truthTs([0; 0.1], struct('rate_b', wz)));
            aExp = [0 0 -tc.G0] + cross(wz, cross(wz, spL.imu.pos_b.'));
            tc.verifyEqual(lev.imu.accel_b(end, :), double(single(aExp)));

            % (d) 8 kHz: a linear ramp averages to its value at the window
            % midpoint, which is what t_us says.
            sp8 = sensor_params('ideal', true, 'imu_odr_hz', 8000);
            tt8 = (0:0.125e-3:0.5).';
            w8 = [2*tt8, -tt8, 0.5 + 0*tt8];
            out8 = tc.simulate(sp8, 0.5, tc.truthTs(tt8, struct('rate_b', w8)), 0.125e-3);
            tMid = double(out8.imu.t_us)/1e6;
            err8 = max(abs(out8.imu.gyro_b(2:end, :) - [2*tMid(2:end), -tMid(2:end), 0.5 + 0*tMid(2:end)]), [], 'all');
            tc.record('t1_ideal', struct('max_err_gyro_1k', errG, 'max_err_accel_1k', errA, ...
                'lever_arm_accel', lev.imu.accel_b(end, :), 'expected', aExp, ...
                'max_err_8k_ramp_vs_midpoint', err8));
            % t_us is rounded to 1 us, so allow 0.5 us of slope (2 rad/s^2).
            tc.verifyLessThan(err8, 2*0.5e-6 + 1e-6);
        end

        function t2_white_noise_levels(tc)
            % 600 s static, default errors. Output std matches the noise
            % density through the chain (AAF), and the Allan deviation is
            % N/sqrt(tau) where white noise dominates. Quantization adds
            % lsb^2/12 per sample. Both within 10%.
            out = tc.staticRun();
            sp = out.sp;
            m = struct();
            names = {'gyro', 'accel'};
            for k = 1:2
                y = out.imu.([names{k} '_b']);
                N = sp.imu.([names{k} '_noise']);
                lsb = sp.imu.([names{k} '_lsb']);
                [sigmaPred, nEff] = tc.chainNoise(sp, N, lsb);
                s = std(y);
                tau = [0.02 0.1 0.2];
                ad = tc.allanDev(y, 1/sp.imu.out_hz, tau);
                adPred = nEff./sqrt(tau(:));
                m.(names{k}) = struct('std', s, 'std_pred', sigmaPred, ...
                    'tau', tau, 'allan', ad, 'allan_pred', adPred.');
                tc.verifyEqual(s, sigmaPred*[1 1 1], 'RelTol', 0.10);
                tc.verifyEqual(ad, repmat(adPred, 1, 3), 'RelTol', 0.10);
            end
            tc.record('t2_noise', m);
        end

        function t3_bias_and_bias_walk(tc)
            % Same 600 s run. The turn-on bias shows as the mean (it moves by
            % the walk, ~K sqrt(T/3)); the walk shows as the Allan deviation
            % rising again at long tau, ~K sqrt(tau/3) once it dominates.
            out = tc.staticRun();
            sp = out.sp;
            T = 600;
            g = out.imu.gyro_b;
            meanErr = mean(g) - sp.imu.gyro_bias0.';
            walkScale = sp.imu.gyro_walk*sqrt(T/3);
            tau = [1 30];
            ad = tc.allanDev(g, 1/sp.imu.out_hz, tau);
            adWalk = sp.imu.gyro_walk*sqrt(30/3);
            tc.record('t3_bias', struct('gyro_bias0', sp.imu.gyro_bias0.', ...
                'gyro_mean', mean(g), 'mean_minus_bias0', meanErr, ...
                'walk_scale_600s', walkScale, 'allan_tau1', ad(1, :), ...
                'allan_tau30', ad(2, :), 'walk_pred_tau30', adWalk));

            tc.verifyLessThan(max(abs(meanErr)), 4*walkScale);
            tc.verifyGreaterThan(min(abs(sp.imu.gyro_bias0)), 4*walkScale);   % bias clearly visible
            tc.verifyGreaterThan(ad(2, :), ad(1, :));                          % rises again
            tc.verifyGreaterThan(ad(2, :), adWalk/2);
            tc.verifyLessThan(ad(2, :), adWalk*2);
        end

        function t4_saturation_clips_and_counts(tc)
            % 40 rad/s (2292 dps) about z is past the 2000 dps range.
            sp = sensor_params();
            fs = 32767*sp.imu.gyro_lsb;
            over = tc.simulate(sp, 0.2, tc.truthTs([0; 0.2], struct('rate_b', [0 0 40])));
            under = tc.simulate(sp, 0.2, tc.truthTs([0; 0.2], struct('rate_b', [0 0 30])));
            sp8 = sensor_params('imu_odr_hz', 8000);
            over8 = tc.simulate(sp8, 0.2, tc.truthTs([0; 0.2], struct('rate_b', [0 0 40])), 0.125e-3);
            tc.record('t4_saturation', struct('full_scale', fs, ...
                'gyro_z_over', over.imu.gyro_b(end, 3), ...
                'clip_count_1k', unique(over.imu.clip_count).', ...
                'clip_count_8k', unique(over8.imu.clip_count(2:end)).', ...
                'clip_count_under', max(under.imu.clip_count)));

            tc.verifyEqual(over.imu.gyro_b(end, 3), fs, 'RelTol', 1e-6);
            tc.verifyEqual(unique(over.imu.clip_count), 1);
            tc.verifyEqual(unique(over8.imu.clip_count(2:end)), 8);
            tc.verifyEqual(max(under.imu.clip_count), 0);
            tc.verifyEqual(over8.imu.gyro_b(end, 3), fs, 'RelTol', 1e-6);
        end

        function t5_board_rotation_invisible_in_body_frame(tc)
            % Ideal mode: body-frame outputs are identical whatever the board,
            % chip and mag rotations are.
            tt = (0:1e-3:1).';
            truth = tc.truthTs(tt, struct('rate_b', [sin(tt), 2*cos(tt), 0.5 + 0*tt], ...
                'specific_force_b', [0.3 + 0*tt, -0.2*tt, -tc.G0 + 0*tt], ...
                'q_nb', tc.yawQuat(tt)));
            ref = tc.simulate(sensor_params('ideal', true), 1, truth);
            rot = sensor_params('ideal', true);
            rot.board.rot_b_brd = 'ROT_YAW_90';
            rot.imu.rot = 'ROT_ROLL_180';
            rot.mag.rot = 'ROT_YAW_270';
            rot = sensor_params_derive(rot);
            out = tc.simulate(rot, 1, truth);
            tc.record('t5_rotation', struct('R_b_s_imu', rot.imu.R_b_s, ...
                'max_diff_gyro', max(abs(out.imu.gyro_b - ref.imu.gyro_b), [], 'all'), ...
                'max_diff_accel', max(abs(out.imu.accel_b - ref.imu.accel_b), [], 'all'), ...
                'max_diff_mag', max(abs(out.mag.field_b - ref.mag.field_b), [], 'all')));

            tc.verifyNotEqual(rot.imu.R_b_s, eye(3));
            tc.verifyEqual(out.imu.gyro_b, ref.imu.gyro_b);
            tc.verifyEqual(out.imu.accel_b, ref.imu.accel_b);
            tc.verifyEqual(out.mag.field_b, ref.mag.field_b);
        end

        function t6_timing_and_imu_delay(tc)
            sp = sensor_params();
            out = tc.simulate(sp, 2, tc.truthTs([0; 2], struct()));
            rates = struct('imu', 1000, 'mag', 100, 'baro', 50, 'gps', 10);
            m = struct();
            for f = fieldnames(rates).'
                o = out.(f{1});
                tc.verifyEqual(diff(o.t), (1/rates.(f{1}))*ones(numel(o.t) - 1, 1), ...
                    'AbsTol', 1e-12, f{1});
                % (GPS: only valid fixes; before the first one t_us is 0.)
                ok = true(size(o.t));
                if strcmp(f{1}, 'gps')
                    ok = o.valid;
                end
                tc.verifyTrue(all(diff(double(o.t_us(ok))) > 0), [f{1} ' t_us monotonic']);
                m.([f{1} '_rate_hz']) = 1/mean(diff(o.t));
            end
            tc.verifyEqual(double(out.imu.t_us), round(out.imu.t*1e6));
            tc.verifyEqual(double(out.mag.t_us), round(out.mag.t*1e6));
            tc.verifyEqual(double(out.gps.t_us(out.gps.valid)), ...
                round((out.gps.t(out.gps.valid) - 0.1)*1e6));

            % IMU delay on a rate ramp, errors off but the AAF on. ICD-001
            % splits it in two: the filter delay (AAF group delay + decimation
            % window) is a design value listed in ICD-001, checked here; the
            % 250 us budget is transport delay (t_us to publish, less the
            % window), which is zero in the sim and measured on hardware in
            % FW-1 WP8.
            designFilterDelay = struct('odr1000', 672e-6, 'odr8000', 1306e-6);   % ICD-001
            for odr = [1000 8000]
                spD = sensor_params('ideal', true, 'imu_odr_hz', odr);
                spD.imu.aaf_enable = true;
                spD = sensor_params_derive(spD);
                step = min(0.25e-3, 1/odr);
                tt = [0; 1];
                o = tc.simulate(spD, 1, tc.truthTs(tt, struct('rate_b', [tt, 0*tt, 0*tt])), step);
                window = o.imu.t(end) - double(o.imu.t_us(end))/1e6;
                windowModel = (spD.imu.decimation - 1)/2/odr;
                measured = o.imu.t(end) - o.imu.gyro_b(end, 1);
                predicted = spD.imu.aaf_delay_s + windowModel;
                design = designFilterDelay.(sprintf('odr%d', odr));
                transport = window - windowModel;
                key = sprintf('imu_delay_%dHz', odr);
                m.(key) = struct('aaf_hz', spD.imu.aaf_hz, 'aaf_delay_s', spD.imu.aaf_delay_s, ...
                    'window_delay_s', windowModel, 'filter_delay_predicted_s', predicted, ...
                    'filter_delay_measured_s', measured, 'filter_delay_design_s', design, ...
                    'transport_delay_s', transport);
                tc.verifyEqual(measured, predicted, 'RelTol', 0.01);
                tc.verifyEqual(measured, design, 'RelTol', 0.02, ...
                    'filter delay no longer matches the ICD-001 design value');
                % t_us is rounded to the microsecond.
                tc.verifyEqual(transport, 0, 'AbsTol', 0.5e-6 + 1e-12);
            end
            tc.record('t6_timing', m);
        end

        function t7_mag_yaw_sweep(tc)
            % One full turn in yaw. With residual iron off, |field| stays
            % constant (to the noise) and the horizontal field traces a circle
            % of radius |B_h| about the origin. With the default residuals the
            % circle moves to the hard-iron offset (plus soft-iron x Bz).
            envp = environment_params();
            Tturn = 3.6;
            tt = (0:1e-3:Tturn).';
            truth = tc.truthTs(tt, struct('q_nb', tc.yawQuat(tt*2*pi/Tturn), ...
                'rate_b', repmat([0 0 2*pi/Tturn], numel(tt), 1)));
            sp = sensor_params();
            sp.mag.hard_iron_g = zeros(3, 1);
            sp.mag.soft_iron = eye(3);
            clean = tc.simulate(sp, Tturn, truth);
            B = clean.mag.field_b;
            Bh = norm(envp.mag_n(1:2));
            [c, r] = tc.fitCircle(B(:, 1), B(:, 2));
            nB = vecnorm(B, 2, 2);

            def = tc.simulate(sensor_params(), Tturn, truth);
            spd = sensor_params();
            [cd, rd] = tc.fitCircle(def.mag.field_b(:, 1), def.mag.field_b(:, 2));
            Bz = envp.mag_n(3);
            cdPred = spd.mag.hard_iron_g(1:2) + spd.mag.soft_iron(1:2, 3)*Bz;
            tc.record('t7_mag', struct('norm_mean', mean(nB), 'norm_std', std(nB), ...
                'norm_expected', norm(envp.mag_n), 'circle_center', c, 'circle_radius', r, ...
                'radius_expected', Bh, 'default_center', cd, 'default_center_pred', cdPred.', ...
                'default_radius', rd));

            tc.verifyEqual(mean(nB), norm(envp.mag_n), 'AbsTol', 1e-3);
            tc.verifyLessThan(std(nB), 2*sp.mag.noise_g);
            tc.verifyLessThan(norm(c), 1e-3);
            tc.verifyEqual(r, Bh, 'RelTol', 0.01);
            tc.verifyEqual(cd, cdPred.', 'AbsTol', 1.5e-3);
        end

        function t8_baro_noise_and_climb(tc)
            envp = environment_params();
            sp = sensor_params();
            [rho0, p0, T0] = isa_troposphere(envp.home.alt_msl_m, envp.isa, 0, envp.g);

            % (a) 60 s static at home. Differencing removes the slow drift:
            % std(diff(p))/sqrt(2) is the white noise.
            st = tc.simulate(sp, 60, tc.truthTs([0; 60], struct()), [], ...
                tc.envTs([0; 60], struct('pressure_pa', p0, 'temp_k', T0, 'rho', rho0)));
            p = st.baro.pressure_pa;
            noisePa = std(diff(p))/sqrt(2);
            noiseM = noisePa/(rho0*tc.G0);

            % (b) Climb 10 m in 10 s, starting at 5 s.
            tt = (0:0.01:20).';
            h = min(max(tt - 5, 0), 10);
            [~, pp, TT] = isa_troposphere(envp.home.alt_msl_m + h, envp.isa, 0, envp.g);
            cl = tc.simulate(sp, 20, tc.truthTs([0; 20], struct()), [], ...
                tc.envTs(tt, struct('pressure_pa', pp, 'temp_k', TT, 'rho', rho0 + 0*tt)));
            alt = tc.baroAlt(cl.baro.pressure_pa, envp);
            t = cl.baro.t;
            climb = mean(alt(t >= 17)) - mean(alt(t < 4));

            % (c) No baro fitted: valid false.
            spOff = sp;
            spOff.baro.enabled = false;
            off = tc.simulate(spOff, 1, tc.truthTs([0; 1], struct()));
            tc.record('t8_baro', struct('noise_pa', noisePa, 'noise_pa_param', sp.baro.noise_pa, ...
                'noise_alt_m', noiseM, 'climb_measured_m', climb, ...
                'tco_offset_pa', sp.baro.tco_pa_per_k*(T0 - sp.baro.t_ref_k)));

            tc.verifyEqual(noisePa, sp.baro.noise_pa, 'RelTol', 0.10);
            tc.verifyEqual(noiseM, 0.12, 'AbsTol', 0.02);
            tc.verifyEqual(climb, 10, 'AbsTol', 0.3);
            tc.verifyFalse(any(off.baro.valid));
            tc.verifyTrue(all(st.baro.valid));
        end

        function t9_gps_rate_delay_and_lla(tc)
            envp = environment_params();
            % (a) Ideal, constant position 1 km N, 500 m E, 100 m up: LLA back
            % to NED within 1 cm, and the message fields.
            sp = sensor_params('ideal', true);
            pos = [1000 500 -100];
            vel = [1 -2 0.5];
            st = tc.simulate(sp, 1, tc.truthTs([0; 1], struct('pos_n', pos, 'vel_n', vel)));
            g = st.gps;
            ok = find(g.valid);
            back = lla_to_ned(g.lat_rad(end), g.lon_rad(end), g.alt_m(end), envp.home);
            rt = norm(back.' - pos);

            % (b) Delay: truth north = 10 sin(2 pi 0.5 t); find the lag that
            % best aligns the GPS north (converted back to NED) with truth.
            tt = (0:1e-3:10).';
            pn = [10*sin(pi*tt), 0*tt, 0*tt];
            mv = tc.simulate(sp, 10, tc.truthTs(tt, struct('pos_n', pn, ...
                'vel_n', [10*pi*cos(pi*tt), 0*tt, 0*tt])));
            gv = mv.gps;
            k = find(gv.valid);
            north = zeros(numel(k), 1);
            for i = 1:numel(k)
                p = lla_to_ned(gv.lat_rad(k(i)), gv.lon_rad(k(i)), gv.alt_m(k(i)), envp.home);
                north(i) = p(1);
            end
            lags = (0:300)*1e-3;
            score = zeros(size(lags));
            for j = 1:numel(lags)
                ref = 10*sin(pi*(gv.t(k) - lags(j)));
                score(j) = sum(north.*ref)/sqrt(sum(north.^2)*sum(ref.^2));
            end
            [~, jBest] = max(score);
            lag = lags(jBest);

            % (c) Default errors: accuracy fields filled.
            dflt = tc.simulate(sensor_params(), 1, tc.truthTs([0; 1], struct('pos_n', pos)));
            tc.record('t9_gps', struct('rate_hz', 1/mean(diff(g.t)), ...
                'lla_roundtrip_err_m', rt, 'lat_deg', rad2deg(g.lat_rad(end)), ...
                'lon_deg', rad2deg(g.lon_rad(end)), 'alt_m', g.alt_m(end), ...
                'delay_measured_s', lag, 'first_valid_t', g.t(ok(1)), ...
                'h_acc', dflt.gps.h_acc_m(end), 'v_acc', dflt.gps.v_acc_m(end), ...
                's_acc', dflt.gps.s_acc_mps(end)));

            tc.verifyEqual(diff(g.t), 0.1*ones(numel(g.t) - 1, 1), 'AbsTol', 1e-12);
            tc.verifyLessThan(rt, 0.01);
            tc.verifyEqual(g.vel_n(end, :), double(single(vel)));
            tc.verifyEqual(g.t(ok(1)), 0.1, 'AbsTol', 1e-9);
            tc.verifyFalse(any(g.valid(g.t < 0.1 - 1e-9)));
            tc.verifyEqual(unique(g.fix_type(ok)), 3);
            tc.verifyEqual(unique(g.num_sats), 12);
            tc.verifyEqual(lag, 0.1, 'AbsTol', 1e-3);
            tc.verifyGreaterThan([dflt.gps.h_acc_m(end) dflt.gps.v_acc_m(end) dflt.gps.s_acc_mps(end)], 0);
        end

        function t10_imu_8khz_noise(tc)
            % Stage B: 8 kHz chain, 8:1 averaging. Output noise matches the
            % density through AAF + boxcar, Allan matches N/sqrt(tau).
            sp = sensor_params('imu_odr_hz', 8000);
            out = tc.simulate(sp, 60, tc.truthTs([0; 60], struct()), 0.125e-3);
            m = struct();
            names = {'gyro', 'accel'};
            for k = 1:2
                y = out.imu.([names{k} '_b'])(2:end, :);
                N = sp.imu.([names{k} '_noise']);
                lsb = sp.imu.([names{k} '_lsb']);
                [sigmaPred, nEff] = tc.chainNoise(sp, N, lsb);
                s = std(y);
                tau = [0.02 0.1];
                ad = tc.allanDev(y, 1/sp.imu.out_hz, tau);
                adPred = nEff./sqrt(tau(:));
                m.(names{k}) = struct('std', s, 'std_pred', sigmaPred, 'allan', ad, ...
                    'allan_pred', adPred.');
                tc.verifyEqual(s, sigmaPred*[1 1 1], 'RelTol', 0.10);
                tc.verifyEqual(ad, repmat(adPred, 1, 3), 'RelTol', 0.10);
            end
            % gyro_raw_b is the latest 8 kHz sample: AAF but no averaging. The
            % AAF already band-limits it, so the 8:1 average lowers the noise
            % only a little; check it against the AAF-only prediction.
            spRaw = sp;
            spRaw.imu.decimation = 1;
            m.raw_std = std(out.imu.gyro_raw_b(2:end, :));
            m.raw_std_pred = tc.chainNoise(spRaw, sp.imu.gyro_noise, sp.imu.gyro_lsb);
            tc.verifyEqual(m.raw_std, m.raw_std_pred*[1 1 1], 'RelTol', 0.10);
            tc.verifyGreaterThan(m.raw_std, m.gyro.std);
            tc.record('t10_imu_8k', m);
        end
    end

    methods
        function out = simulate(tc, sp, tStop, truth, stepSize, env)
            %SIMULATE Run sensor_models; return out.imu/mag/baro/gps as
            %   structs of double arrays (rows = samples) plus .t.
            if nargin < 5 || isempty(stepSize)
                stepSize = 0.25e-3;
            end
            if nargin < 6
                env = tc.envTs([0; tStop], struct());
            end
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(truth, 'plant_truth');
            ds = ds.addElement(env, 'env');
            in = Simulink.SimulationInput(tc.Model);
            in = in.setVariable('sp', sp);
            in = in.setVariable('envp', environment_params());
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(tStop, 17), ...
                'FixedStep', num2str(stepSize, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);
            for name = {'imu', 'mag', 'baro', 'gps'}
                v = so.yout.get(name{1}).Values;
                o = struct('t', v.t_us.Time);
                for f = fieldnames(v).'
                    d = v.(f{1}).Data;
                    if ~ismatrix(d) || size(d, 1) ~= numel(o.t)
                        d = reshape(d, [], numel(o.t)).';
                    end
                    if isa(d, 'uint64') || isa(d, 'logical')
                        o.(f{1}) = d;
                    else
                        o.(f{1}) = double(d);
                    end
                end
                out.(name{1}) = o;
            end
            out.sp = sp;
        end

        function out = staticRun(tc)
            % 600 s at rest with default errors, run once for tests 2 and 3.
            if isempty(tc.Static)
                tc.Static = tc.simulate(sensor_params(), 600, tc.truthTs([0; 600], struct()));
            end
            out = tc.Static;
        end

        function s = truthTs(tc, tt, f)
            % PlantTruth timeseries on time vector tt. Fields given in f
            % (rows per sample, or one constant row) override rest-level
            % defaults at home.
            n = numel(tt);
            d = struct('t_s', tt, 'specific_force_b', [0 0 -tc.G0], ...
                'rate_b', [0 0 0], 'ang_accel_b', [0 0 0], 'q_nb', [1 0 0 0], ...
                'pos_n', [0 0 0], 'vel_n', [0 0 0], 'on_ground', false);
            for k = fieldnames(f).'
                d.(k{1}) = f.(k{1});
            end
            for k = fieldnames(d).'
                v = d.(k{1});
                if size(v, 1) == 1 && n > 1
                    v = repmat(v, n, 1);
                end
                s.(k{1}) = timeseries(v, tt);
            end
        end

        function s = envTs(tc, tt, f)
            % EnvState timeseries at home; fields in f override.
            envp = environment_params();
            [rho, p, T] = isa_troposphere(envp.home.alt_msl_m, envp.isa, 0, envp.g);
            d = struct('g_n', [0 0 tc.G0], 'wind_n', [0 0 0], 'rho', rho, ...
                'pressure_pa', p, 'temp_k', T, 'mag_n', envp.mag_n.');
            for k = fieldnames(f).'
                d.(k{1}) = f.(k{1});
            end
            n = numel(tt);
            for k = fieldnames(d).'
                v = d.(k{1});
                if size(v, 1) == 1 && n > 1
                    v = repmat(v, n, 1);
                end
                s.(k{1}) = timeseries(v, tt);
            end
        end

        function [sigma, nEff] = chainNoise(~, sp, N, lsb)
            % Std of the 1 kHz output for white noise of density N plus
            % quantization, through the AAF and the decimation average, and
            % the effective density that sets the Allan deviation.
            odr = sp.imu.odr_hz;
            varIn = N^2*odr + lsb^2/12;
            h = 1;
            if sp.imu.aaf_enable
                h = filter(sp.imu.aaf_b, sp.imu.aaf_a, [1 zeros(1, 4999)]);
            end
            g = conv(h, ones(1, sp.imu.decimation)/sp.imu.decimation);
            sigma = sqrt(varIn*sum(g.^2));
            nEff = sqrt(varIn/odr);
        end

        function ad = allanDev(~, y, dt, tau)
            % Overlapping Allan deviation of each column of y at the given tau.
            theta = [zeros(1, size(y, 2)); cumsum(y)*dt];
            n = size(y, 1);
            ad = zeros(numel(tau), size(y, 2));
            for i = 1:numel(tau)
                m = round(tau(i)/dt);
                d = theta(1 + 2*m:n + 1, :) - 2*theta(1 + m:n + 1 - m, :) + theta(1:n + 1 - 2*m, :);
                ad(i, :) = sqrt(sum(d.^2)/(2*(m*dt)^2*(n + 1 - 2*m)));
            end
        end

        function q = yawQuat(~, psi)
            q = [cos(psi/2), 0*psi, 0*psi, sin(psi/2)];
        end

        function [c, r] = fitCircle(~, x, y)
            % Least-squares circle: x^2 + y^2 = 2 a x + 2 b y + c0.
            A = [2*x, 2*y, ones(size(x))];
            p = A\(x.^2 + y.^2);
            c = p(1:2).';
            r = sqrt(p(3) + p(1)^2 + p(2)^2);
        end

        function h = baroAlt(~, p, envp)
            % Inverse ISA (dT = 0): altitude MSL from pressure.
            isa = envp.isa;
            h = isa.T0/isa.lapse*(1 - (p/isa.P0).^(isa.lapse*isa.R/envp.g));
        end

        function record(tc, name, value)
            tc.Metrics(name) = value;
            tc.log(1, sprintf('%s: %s', name, jsonencode(value)));
        end
    end
end
