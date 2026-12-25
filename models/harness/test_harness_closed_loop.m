classdef test_harness_closed_loop < matlab.unittest.TestCase
    %TEST_HARNESS_CLOSED_LOOP Checks for harness_closed_loop: the whole loop.
    %   Test 1 checks the structure: the FSW boundary (ICD-001 in, ICD-004
    %   out), the variants, and that the two vehicles differ only in
    %   parameters. Test 2 shows the wiring matches build_mode_logic_harness.m
    %   sample for sample. Tests 3 to 6 fly the standard mission
    %   (closed_loop_mission.m) on the 7" quad-X and hex-X placeholders, on
    %   truth with ideal sensors (M2), then on fsw_estimator with every
    %   sensor error on (M3). Test 7 flies it in wind and turbulence. Test 8
    %   flies the board (HIL) against SIL, if FC_HIL_PORT names one. Test 9 writes the whole chain's
    %   inputs and outputs to models/test-vectors/closed_loop/. Test 10 flies
    %   a whole autotune through fsw_autotune in place. Test 11 flies the
    %   Rust flight core (SIL, fsw/sil) against tests 5 and 6. Key numbers go
    %   to results/harness_closed_loop_test_metrics.mat.
    %
    %   Run: run_harness_closed_loop_tests  (also saves the results .mat)

    properties (Constant)
        % ICD-003 mode numbers
        DISARMED = 0; ANGLE = 2; ALT_HOLD = 3; POS_HOLD = 4; RTL = 5; LAND = 6
        Mdl = 'harness_closed_loop'
    end

    properties
        Metrics     % containers.Map shared by all test methods (handle)
        Runs        % containers.Map of cached flights (handle)
        HarnessDir
        ModelsDir
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.HarnessDir = fileparts(mfilename('fullpath'));
            tc.ModelsDir = fileparts(tc.HarnessDir);
            addpath(tc.ModelsDir);
            setup_model_paths();
            closed_loop_setup();
            load_system(fullfile(tc.HarnessDir, [tc.Mdl '.slx']));
            tc.Metrics = containers.Map();
            tc.Runs = containers.Map();
        end
    end

    methods (TestClassTeardown)
        function saveMetrics(tc)
            metrics = struct();
            keys = tc.Metrics.keys;
            for k = 1:numel(keys)
                metrics.(keys{k}) = tc.Metrics(keys{k});
            end
            resultsDir = fullfile(tc.HarnessDir, 'results');
            if ~isfolder(resultsDir)
                mkdir(resultsDir);
            end
            save(fullfile(resultsDir, 'harness_closed_loop_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        function t01_structure(tc)
            mdl = tc.Mdl;
            % The FSW boundary: these ports and no others.
            b = [mdl '/fsw'];
            ins = find_system(b, 'SearchDepth', 1, 'BlockType', 'Inport');
            outs = find_system(b, 'SearchDepth', 1, 'BlockType', 'Outport');
            tc.verifyEqual(get_param(ins, 'Name'), {'imu'; 'mag'; 'baro'; 'gps'; 'rc'; 'battery'; ...
                'vehicle_state_truth'});
            tc.verifyEqual(get_param(outs, 'Name'), {'actuator_cmd'});
            % Variants
            ch = get_param(b, 'Variants');
            tc.verifyEqual(sort(regexprep({ch.BlockName}, '.*/', '')), {'fsw_hil', 'fsw_mil', 'fsw_sil'});
            tc.verifyEqual(get_param([b '/fsw_mil'], 'VariantControl'), 'fsw_host == 1');
            sw = get_param([b '/fsw_mil/state_source'], 'Variants');
            tc.verifyEqual(sort({sw.Name}), {'use_truth == 0', 'use_truth == 1'});
            % The FSW models are referenced, the plants copied in (ICD-006).
            refs = find_system([b '/fsw_mil'], 'LookUnderMasks', 'all', 'BlockType', 'ModelReference');
            tc.verifyEqual(sort(get_param(refs, 'ModelName')), sort({'fsw_allocation'; ...
                'fsw_attitude_ctrl'; 'fsw_autotune'; 'fsw_estimator'; 'fsw_mode_logic'; 'fsw_pos_ctrl'; 'fsw_rate_ctrl'}));
            tc.verifyEmpty(find_system([mdl '/plant'], 'BlockType', 'ModelReference'));
            tc.verifyEqual(get_param(mdl, 'AlgebraicLoopMsg'), 'error');
            % Vehicles: parameters only, and only these ones.
            q = closed_loop_params('quad_x_7in');
            h = closed_loop_params('hex_x_7in');
            differ = {};
            for f = fieldnames(q).'
                if ~isequaln(q.(f{1}), h.(f{1}))
                    differ{end + 1} = f{1}; %#ok<AGROW>
                end
            end
            tc.verifyEqual(sort(differ), sort({'pp', 'pos', 'ml', 'alloc', 'ml_x0'}));
            tc.verifyEqual(diffFields(q.pos, h.pos), {'hover_thrust'});
            tc.verifyEqual(sort(diffFields(q.ml, h.ml)), {'hover_thrust'; 'hte_max'; 'hte_min'});
            tc.verifyEqual(q.pp.frame.num_motors, 4);
            tc.verifyEqual(h.pp.frame.num_motors, 6);
            tc.record('t01_structure', struct('hover_quad', double(q.ml.hover_thrust), ...
                'hover_hex', double(h.ml.hover_thrust)));

            function d = diffFields(a, b)
                d = {};
                for g = fieldnames(a).'
                    if ~isequaln(a.(g{1}), b.(g{1}))
                        d{end + 1, 1} = g{1}; %#ok<AGROW>
                    end
                end
                if numel(d) == 1
                    d = d(1);
                end
            end
        end

        function t02_matches_mode_logic_harness(tc)
            % Same inputs through this model and build_mode_logic_harness.m:
            % the same truth and actuator commands, on the estimate (every
            % FSW block in the path), with the sensor errors on.
            mission = tc.shortMission();
            cfg = closed_loop_setup('quad_x_7in');
            r = fly_closed_loop(cfg, mission);
            folder = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            h = build_mode_logic_harness(folder);
            cleanup = onCleanup(@() close_system(h, 0));
            cfg.ml.rtl_alt = single(mission.rtl_alt);
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(timeseries(mission.rc, mission.t), 'rc_in');
            ds = ds.addElement(timeseries(mission.batt, mission.t), 'batt_in');
            in = Simulink.SimulationInput(h);
            for f = fieldnames(cfg).'
                in = in.setVariable(f{1}, cfg.(f{1}));
            end
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(mission.T, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);
            cmd = so.yout.get('actuator_cmd').Values.motor;
            pos = so.yout.get('plant_truth').Values.pos_n;
            motor = squeeze(cmd.Data);
            if size(motor, 1) == 8
                motor = motor.';
            end
            pn = squeeze(pos.Data);
            if size(pn, 1) == 3
                pn = pn.';
            end
            m.max_motor_diff = max(abs(double(motor) - r.cmd.motor), [], 'all');
            m.max_pos_diff_m = max(abs(interp1(pos.Time, pn, r.t, 'previous') - r.truth.pos_n), [], 'all');
            m.max_height_m = max(-r.truth.pos_n(:, 3));
            tc.record('t02_matches_mode_logic_harness', m);
            tc.verifyLessThan(m.max_motor_diff, 1e-5);
            tc.verifyLessThan(m.max_pos_diff_m, 1e-6);
            tc.verifyGreaterThan(m.max_height_m, 1);
        end

        function t03_mission_quad_truth(tc)
            tc.checkMission('quad_truth', tc.limitsTruth());
        end

        function t04_mission_hex_truth(tc)
            tc.checkMission('hex_truth', tc.limitsTruth());
        end

        function t05_mission_quad_estimate(tc)
            tc.checkMission('quad_est', tc.limitsEstimate());
        end

        function t06_mission_hex_estimate(tc)
            tc.checkMission('hex_est', tc.limitsEstimate());
        end

        function t07_mission_in_wind(tc)
            % 4 m/s mean wind and Dryden turbulence, on the estimate: flies
            % the same sticks and comes home. ALT_HOLD and ANGLE drift.
            lim = tc.limitsEstimate();
            lim.landing_dist_m = 3;
            lim.ground_tilt_deg = 15;
            lim.max_tilt_deg = 45;
            lim.hold_err_m = 1;
            lim.speed_err = 1.5;
            lim.sat_frac = 0.1;
            lim.spike_frac = 0.03;
            lim.bank_err_deg = 8;
            tc.checkMission('quad_wind', lim);
            tc.checkMission('hex_wind', lim);
        end

        function t08_hil_matches_sil(tc)
            % The Rust flight core on the board (fsw_host 3) flies the
            % standard mission on the estimate, against the same core on the
            % PC (fsw_host 2). Runs only when FC_HIL_PORT is set: '' can't
            % be told from unset, so name the port (or 'virtual').
            port = getenv('FC_HIL_PORT');
            tc.assumeTrue(~isempty(port), ['No board: flash the hil firmware, then ' ...
                'setenv(''FC_HIL_PORT'', ''/dev/cu.usbmodem...'') (or ''virtual'')']);
            cfg = closed_loop_setup('quad_x_7in', 'fsw_host', 2);
            sil = fly_closed_loop(cfg, closed_loop_mission());
            cfg.fsw_host = 3;
            hil = fly_closed_loop(cfg, closed_loop_mission());
            tc.verifyEqual(tc.modeSequence(hil), tc.modeSequence(sil));
            k = numel(sil.t);
            m.port = port;
            m.arm_t_diff_s = abs(hil.t(find(hil.cmd.armed, 1)) - sil.t(find(sil.cmd.armed, 1)));
            m.disarm_t_diff_s = abs(hil.t(find(hil.cmd.armed, 1, 'last')) - sil.t(find(sil.cmd.armed, 1, 'last')));
            m.max_pos_diff_m = max(vecnorm(hil.truth.pos_n(1:k, :) - sil.truth.pos_n(1:k, :), 2, 2));
            m.landing_dist_m = norm(hil.truth.pos_n(end, 1:2));
            m.sil_landing_dist_m = norm(sil.truth.pos_n(end, 1:2));
            m.wall_s = hil.wall_s;
            m.real_time_factor = hil.t(end)/hil.wall_s;
            tc.record('t08_hil_matches_sil', m);
            % The limits of SIL against MIL (test 11).
            tc.verifyLessThan(m.arm_t_diff_s, 1e-3);
            tc.verifyLessThan(m.disarm_t_diff_s, 0.05);
            tc.verifyLessThan(m.max_pos_diff_m, 0.03);
            tc.verifyLessThan(m.landing_dist_m, tc.limitsEstimate().landing_dist_m);
            tc.verifyFalse(hil.cmd.armed(end), 'disarmed at the end');
        end

        function t09_export_vectors(tc)
            % The FSW's boundary, as flown in tests 5 and 6: ICD-001 in,
            % ICD-004 and FlightMode out.
            outDir = fullfile(tc.ModelsDir, 'test-vectors', 'closed_loop');
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            m = struct();
            for name = {'quad_est', 'hex_est'}
                r = tc.getRun(name{1});
                tc.exportVectors(outDir, name{1}, r);
                m.(name{1}) = struct('steps_1k', numel(r.t), 'steps_500', numel(r.fm.t));
                tc.verifyTrue(isfile(fullfile(outDir, [name{1} '_actuator_cmd.csv'])));
            end
            tc.record('t09_export_vectors', m);
        end

        function t11_sil_matches_mil(tc)
            % The Rust flight core (fsw/sil) flies the standard mission on
            % the estimate in place of the Simulink FSW (fsw_host 2), quad
            % and hex, against tests 5 and 6. Closed loop, so the flights
            % stay together only as far as 1-ulp differences let them.
            lib = fullfile(fileparts(tc.ModelsDir), 'fsw', 'target', 'release', 'libfc_sil.a');
            tc.assumeTrue(isfile(lib), ['Build the Rust core first: ' ...
                'cd fsw && cargo build --release -p sil']);
            m = struct();
            for name = {'quad_est', 'hex_est'}
                mil = tc.getRun(name{1});
                cfg = mil.cfg;
                cfg.fsw_host = 2;
                sil = fly_closed_loop(cfg, closed_loop_mission());
                tc.verifyEqual(tc.modeSequence(sil), tc.modeSequence(mil), name{1});
                % FlightMode: MIL logs it at 500 Hz, SIL at 1 kHz.
                j = interp1(sil.fm.t, 1:numel(sil.fm.t), mil.fm.t, 'nearest', 'extrap');
                k = numel(sil.t);
                both = sil.fm.armed(j) & mil.fm.armed;
                s.mode_steps_differ = nnz(sil.fm.mode(j) ~= mil.fm.mode & both);
                s.arm_t_diff_s = abs(sil.t(find(sil.cmd.armed, 1)) - mil.t(find(mil.cmd.armed, 1)));
                s.disarm_t_diff_s = abs(sil.t(find(sil.cmd.armed, 1, 'last')) - mil.t(find(mil.cmd.armed, 1, 'last')));
                s.max_pos_diff_m = max(vecnorm(sil.truth.pos_n(1:k, :) - mil.truth.pos_n(1:k, :), 2, 2));
                s.landing_dist_m = norm(sil.truth.pos_n(end, 1:2));
                s.mil_landing_dist_m = norm(mil.truth.pos_n(end, 1:2));
                s.wall_s = sil.wall_s;
                s.mil_wall_s = mil.wall_s;
                % Measured 2026-11-17: modes equal on every step while
                % armed, arming on the same step, the auto-disarm 2 and 6 ms
                % apart (the land detector's timers see the touchdown a hair
                % apart), paths within 5 mm. Limits leave room for 1-ulp
                % drift, not for a schedule slip (a step late is 1 cm+).
                tc.verifyLessThan(s.mode_steps_differ, numel(tc.modeSequence(mil)), name{1});
                tc.verifyLessThan(s.arm_t_diff_s, 1e-3, name{1});
                tc.verifyLessThan(s.disarm_t_diff_s, 0.05, name{1});
                tc.verifyLessThan(s.max_pos_diff_m, 0.03, name{1});
                tc.verifyLessThan(s.landing_dist_m, tc.limitsEstimate().landing_dist_m, name{1});
                tc.verifyFalse(sil.cmd.armed(end), [name{1} ': disarmed at the end']);
                m.(name{1}) = s;
            end
            tc.record('t11_sil_matches_mil', m);
        end

        function t10_autotune_in_the_loop(tc)
            % fsw_autotune in place: a whole tune on the hex-X on the
            % estimate, from the mode switch, then an RTL landing.
            cfg = closed_loop_setup('hex_x_7in');
            cfg.ml.mode_slots = uint8([8; 3; 4]);       % switch low = AUTOTUNE
            mission = closed_loop_mission(100, {0, 'mode', 0; 10, 'arm', 1; 11, 'thr', 0.8
                                                14.5, 'thr', 0.5; 16, 'mode', -1; 60, 'mode', 1; 62, 'nav', 1});
            r = fly_closed_loop(cfg, mission);
            st = double(r.at_status.state);
            m.states = st([true; diff(st) ~= 0]).';
            m.modes = double(r.fm.mode(:)).';
            m.modes = m.modes([true, diff(m.modes) ~= 0]);
            m.kp = r.at_gains.kp(end, :);
            m.kd = r.at_gains.kd(end, :);
            m.final_rate_kp = double(r.cfg.rate.kp).';
            m.landing_dist_m = norm(r.truth.pos_n(end, 1:2));
            tc.record('t10_autotune_in_the_loop', m);
            tc.verifyTrue(any(m.modes == 8), 'AUTOTUNE reported');
            tc.verifyEqual(max(st), 3, 'tune finished without an abort');
            tc.verifyEqual(m.kp(1:2), m.final_rate_kp(1:2), 'RelTol', 0.5);
            tc.verifyFalse(r.fm.armed(end));
        end
    end

    methods
        function mission = shortMission(~)
            % Takeoff and POS_HOLD only.
            mission = closed_loop_mission(20, {0, 'mode', 0; 10, 'arm', 1; 11, 'thr', 0.8
                                               13, 'thr', 0.5; 15, 'mode', 1; 17, 'pitch', 0.5; 18, 'pitch', 0});
        end

        function r = getRun(tc, name)
            %GETRUN Fly (or return the cached) mission `name`.
            if isKey(tc.Runs, name)
                r = tc.Runs(name);
                return
            end
            vehicle = 'quad_x_7in';
            if startsWith(name, 'hex')
                vehicle = 'hex_x_7in';
            end
            args = {};
            if endsWith(name, 'truth')
                args = {'use_truth', true, 'ideal', true};
            elseif endsWith(name, 'wind')
                args = {'wind_n', [3; 2; 0], 'turbulence', true};
            end
            cfg = closed_loop_setup(vehicle, args{:});
            r = fly_closed_loop(cfg, closed_loop_mission());
            tc.Runs(name) = r;
        end

        function q = modeSequence(~, r)
            % FlightMode.mode with repeats removed.
            md = double(r.fm.mode(:)).';
            q = md([true, diff(md) ~= 0]);
        end

        function lim = limitsTruth(~)
            lim = struct('hold_err_m', 0.1, 'speed_err', 0.4, 'bank_err_deg', 0.5, 'overshoot', 1.2, ...
                'landing_dist_m', 0.5, 'land_detect_s', 2, 'ground_tilt_deg', 1, 'touchdown_mps', 0.9, ...
                'sat_frac', 0.005, 'spike_frac', 0.005, 'hover_rel_err', 0.03, 'max_tilt_deg', 36);
        end

        function lim = limitsEstimate(~)
            % Against truth, so these include the estimator's own errors:
            % about 2.5 deg of tilt from the IMU's bias and misalignment
            % and about 2 m of GPS offset.
            lim = struct('hold_err_m', 0.5, 'speed_err', 0.6, 'bank_err_deg', 4, 'overshoot', 1.3, ...
                'landing_dist_m', 2.5, 'land_detect_s', 3, 'ground_tilt_deg', 5, 'touchdown_mps', 0.9, ...
                'sat_frac', 0.03, 'spike_frac', 0.01, 'hover_rel_err', 0.05, 'max_tilt_deg', 40);
        end

        function checkMission(tc, name, lim)
            r = tc.getRun(name);
            m = tc.missionMetrics(r);
            tc.record(['mission_' name], m);
            tc.verifyEqual(m.modes, [tc.DISARMED tc.ALT_HOLD tc.POS_HOLD tc.ANGLE tc.POS_HOLD ...
                tc.RTL tc.LAND tc.DISARMED], name);
            tc.verifyEqual(m.airmode_on_ground_steps, 0, name);
            tc.verifyLessThan(m.hover_hold_err_m, lim.hold_err_m, name);
            tc.verifyLessThan(m.hover_est_rel_err, lim.hover_rel_err, name);
            tc.verifyLessThan(m.hover_torque_peak, 0.5, name);
            tc.verifyLessThan(abs(m.roll_step_deg - m.roll_step_cmd_deg), lim.bank_err_deg, name);
            tc.verifyLessThan(abs(m.pitch_step_deg - m.pitch_step_cmd_deg), lim.bank_err_deg, name);
            tc.verifyLessThan(m.roll_t90_s, 0.25, name);
            tc.verifyLessThan(m.roll_overshoot, lim.overshoot, name);
            tc.verifyGreaterThan(m.yaw_angle_change_deg, 20, name);
            tc.verifyLessThan(abs(m.north_speed_mps - m.speed_cmd_mps), lim.speed_err, name);
            tc.verifyLessThan(abs(m.east_speed_mps - m.speed_cmd_mps), lim.speed_err, name);
            tc.verifyGreaterThan(m.yaw_pos_change_deg, 20, name);
            tc.verifyGreaterThan(m.climb_step_m, 0.5, name);
            tc.verifyGreaterThan(m.min_height_steps_m, 0.5, name);
            tc.verifyLessThan(m.max_tilt_deg, lim.max_tilt_deg, name);
            tc.verifyLessThan(m.touchdown_mps, lim.touchdown_mps, name);
            tc.verifyLessThan(m.landing_dist_m, lim.landing_dist_m, name);
            tc.verifyLessThan(m.land_detect_after_touchdown_s, lim.land_detect_s, name);
            tc.verifyLessThan(m.ground_tilt_deg, lim.ground_tilt_deg, name);
            tc.verifyTrue(m.disarmed_at_end, name);
            tc.verifyEqual(m.max_motor_cmd_after_disarm, 0, name);
            tc.verifyLessThan(m.sat_frac, lim.sat_frac, name);
            tc.verifyLessThan(m.spike_frac, lim.spike_frac, name);
            tc.verifyEqual(m.nonfinite, 0, name);
        end

        function m = missionMetrics(tc, r)
            % Against the standard mission's event times.
            cfg = r.cfg;
            n = cfg.pp.frame.num_motors;
            eu = tc.eulerTruth(r);
            at = @(t) find(r.t >= t, 1);
            win = @(a, b) r.t >= a & r.t < b;
            armed = interp1(r.fm.t, double(r.fm.armed), r.t, 'previous', 0) > 0.5;

            m.modes = double(r.fm.mode(:)).';
            m.modes = m.modes([true, diff(m.modes) ~= 0]);
            m.wall_s = r.wall_s;

            % Airmode while on the ground (with the land detector's delay)
            og = r.truth.on_ground;
            core = false(size(og));
            d = diff([false; og; false]);
            a = find(d == 1);
            b = find(d == -1) - 1;
            for k = 1:numel(a)
                core(r.t >= r.t(a(k)) + double(cfg.ml.land_time_s) + 1 & r.t <= r.t(b(k)) - 0.5) = true;
            end
            ga = interp1(r.t, double(core), r.fm.t, 'previous', 'extrap') > 0.5;
            m.airmode_on_ground_steps = nnz(bitand(r.fm.flags, 32) ~= 0 & ga);

            % Hover in POS_HOLD, 17 to 19 s. The hold reference is the
            % estimate's, so the error is the estimate's too: spread about
            % the mean, then the latched setpoint on truth runs.
            k = win(17, 19);
            m.hover_hold_err_m = max(vecnorm(r.truth.pos_n(k, :) - mean(r.truth.pos_n(k, :), 1), 2, 2));
            m.hover_torque_rms = sqrt(mean(r.demand.torque_b(k, 1:2).^2, 'all'));
            m.hover_torque_peak = max(abs(r.demand.torque_b(k, 1:2)), [], 'all');
            hv = r.st.hover_thrust(find(r.st.t <= 19, 1, 'last'));
            m.hover_est_rel_err = abs(hv/double(cfg.ml.hover_thrust) - 1);

            % ANGLE: stick 0.3 -> bank (deadband, no expo in ANGLE)
            x = (0.3 - double(cfg.ml.rc_deadband))/(1 - double(cfg.ml.rc_deadband));
            cmd = rad2deg(double(cfg.ml.angle_max))*x;
            m.roll_step_cmd_deg = cmd;
            m.pitch_step_cmd_deg = -cmd;
            base = mean(eu(win(19.5, 20), :), 1);
            m.roll_step_deg = rad2deg(mean(eu(win(20.7, 21), 1)) - base(1));
            base2 = mean(eu(win(21.7, 22), :), 1);
            m.pitch_step_deg = rad2deg(mean(eu(win(22.7, 23), 2)) - base2(2));
            y = (eu(win(20, 21), 1) - base(1))/deg2rad(m.roll_step_deg);
            m.roll_t90_s = find(y >= 0.9, 1)*1e-3;
            m.roll_overshoot = max(y);
            m.yaw_angle_change_deg = rad2deg(eu(at(25.5), 3) - eu(at(24), 3));

            % POS_HOLD: stick 0.6 -> speed, north 27 to 29 s then east 31 to
            % 33 s (at heading psi0, the yaw steps happen before and after).
            psi = eu(at(27), 3);
            Rp = [cos(psi) sin(psi); -sin(psi) cos(psi)];
            vb = (Rp*r.truth.vel_n(:, 1:2).').';
            x = (0.6 - double(cfg.ml.rc_deadband))/(1 - double(cfg.ml.rc_deadband));
            m.speed_cmd_mps = double(cfg.ml.vel_max_xy)*x;
            m.north_speed_mps = mean(vb(win(28.3, 29), 1));
            m.east_speed_mps = mean(vb(win(32.3, 33), 2));
            m.yaw_pos_change_deg = rad2deg(eu(at(37), 3) - eu(at(35), 3));
            m.climb_step_m = -(r.truth.pos_n(at(39.9), 3) - r.truth.pos_n(at(37.4), 3));
            m.max_dist_from_home_m = max(vecnorm(r.truth.pos_n(:, 1:2), 2, 2));
            m.rtl_max_height_m = max(-r.truth.pos_n(r.t >= 40, 3));

            % Landing (the last touchdown)
            touch = find(og & [false; ~og(1:end - 1)], 1, 'last');
            m.touchdown_s = r.t(touch);
            ktd = win(r.t(touch) - 0.2, r.t(touch));
            m.touchdown_mps = max(r.truth.vel_n(ktd, 3));
            m.landing_dist_m = norm(r.truth.pos_n(end, 1:2));
            kl = find(r.st.landed & r.st.t > m.touchdown_s, 1);
            m.land_detect_after_touchdown_s = NaN;
            if ~isempty(kl)
                m.land_detect_after_touchdown_s = r.st.t(kl) - m.touchdown_s;
            end
            kground = r.t >= m.touchdown_s;
            m.ground_tilt_deg = rad2deg(max(hypot(eu(kground, 1), eu(kground, 2))));
            m.disarmed_at_end = ~r.fm.armed(end);
            kd = find(r.fm.armed, 1, 'last');
            m.disarm_s = r.fm.t(min(kd + 1, numel(r.fm.t)));
            m.max_motor_cmd_after_disarm = max(r.cmd.motor(r.t > m.disarm_s + 0.01, :), [], 'all');
            % Flight, from takeoff to touchdown
            first = find(~og & armed, 1);
            kf = r.t >= r.t(first) + 1 & r.t < m.touchdown_s;
            m.takeoff_s = r.t(first);
            m.max_height_m = max(-r.truth.pos_n(:, 3));
            m.min_height_steps_m = min(-r.truth.pos_n(win(16, 40), 3));
            m.max_tilt_deg = rad2deg(max(hypot(eu(kf, 1), eu(kf, 2))));
            m.sat_frac = mean(any(r.alloc_status.saturated(kf, 1:2), 2));
            m.spike_frac = mean(any(r.cmd.motor(kf, 1:n) > 0.98, 2));
            m.max_motor_cmd = max(r.cmd.motor(kf, 1:n), [], 'all');
            m.max_est_pos_err_m = max(vecnorm(r.est.pos_n(kf, :) - r.truth.pos_n(kf, :), 2, 2));
            m.max_est_vel_err_mps = max(vecnorm(r.est.vel_n(kf, :) - r.truth.vel_n(kf, :), 2, 2));
            m.nonfinite = double(r.st.nonfinite_count(end)) + double(r.alloc_log.nonfinite_count(end)) ...
                + double(r.pos_status.nonfinite_count(end));
        end

        function e = eulerTruth(~, r)
            n = numel(r.t);
            e = zeros(n, 3);
            for k = 1:n
                e(k, :) = dcm_to_euler(quat_to_dcm(r.truth.q_nb(k, :).')).';
            end
            e(:, 3) = unwrap(e(:, 3));
        end

        function exportVectors(~, outDir, name, r)
            streams = struct('imu', r.imu, 'mag', r.mag, 'baro', r.baro, 'gps', r.gps, ...
                'rc', r.rc, 'battery', r.battery, 'flight_mode', r.fm, 'actuator_cmd', r.cmd);
            vectors = streams;
            vectors.cfg = r.cfg;
            vectors.description = ['harness_closed_loop whole-chain vectors: the standard mission ' ...
                'on the estimate. See README.md.'];
            save(fullfile(outDir, [name '.mat']), '-struct', 'vectors');
            % The flight software's parameter sets, for the Rust whole-chain
            % replay (fc-core tests/closed_loop_vectors.rs).
            fswParams = struct('est', r.cfg.est, 'rate', r.cfg.rate, 'att', r.cfg.att, ...
                'pos', r.cfg.pos, 'ml', r.cfg.ml, 'alloc', r.cfg.alloc);
            fid = fopen(fullfile(outDir, [name '_fsw_params.json']), 'w');
            fprintf(fid, '%s', jsonencode(fswParams));
            fclose(fid);
            for s = fieldnames(streams).'
                v = rmfield(streams.(s{1}), 't');
                cols = {}; fmts = {}; data = zeros(numel(streams.(s{1}).t), 0);
                for f = fieldnames(v).'
                    x = v.(f{1});
                    a = double(x);
                    if isinteger(x) || islogical(x)
                        fm = '%d';
                    elseif isa(x, 'double')
                        fm = '%.17g';                 % lat/lon: 9 digits is 6 cm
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
                fid = fopen(fullfile(outDir, sprintf('%s_%s.csv', name, s{1})), 'w');
                fprintf(fid, '%s\n', strjoin(cols, ','));
                fprintf(fid, [strjoin(fmts, ','), '\n'], data.');
                fclose(fid);
            end
        end

        function record(tc, name, value)
            tc.Metrics(name) = value;
            tc.log(1, sprintf('%s: %s', name, jsonencode(value)));
        end
    end
end
