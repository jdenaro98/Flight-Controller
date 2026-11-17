classdef test_fsw_mode_logic < matlab.unittest.TestCase
    %TEST_FSW_MODE_LOGIC Checks for fsw_mode_logic (arming, modes, failsafes).
    %   Tests 1 to 8 run mode_logic_step.m with scripted inputs. Test 9 runs
    %   the model against the .m (single and double) and writes back-to-back
    %   vectors to models/test-vectors/mode_logic/. Tests 10 to 16 fly the 7"
    %   quad placeholders (plant_params('7in'), propulsion_params('quad_x_7in'))
    %   in build_mode_logic_harness.m from the ground, with scripted RC
    %   sticks and switches: plant + sensors + fsw_estimator +
    %   fsw_mode_logic + fsw_pos_ctrl + fsw_attitude_ctrl + fsw_rate_ctrl +
    %   fsw_allocation, truth VehicleState into the FSW (M2). Test 17 flies a
    %   whole mission on fsw_estimator. Test 18 is the code generation
    %   check. Key numbers go to results/fsw_mode_logic_test_metrics.mat.
    %
    %   Run: run_fsw_mode_logic_tests  (also saves the results .mat)

    properties (Constant)
        G0 = 9.80665
        % ICD-003 mode numbers
        DISARMED = 0; ACRO = 1; ANGLE = 2; ALT_HOLD = 3; POS_HOLD = 4
        RTL = 5; LAND = 6; FAILSAFE = 7
        % Mode switch positions for the default slots [ANGLE ALT_HOLD POS_HOLD]
        SwAngle = -1; SwAlt = 0; SwPos = 1
        VCell = 4.0         % V/cell, charged battery in the scripts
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
            pos = pos_ctrl_params();
            pos_ctrl_buses(pos);
            assignin('base', 'pos', pos);
            ml = mode_logic_params();
            mode_logic_buses(ml);
            assignin('base', 'ml', ml);
            alloc_buses(alloc_params());
            for m = {'fsw_estimator', 'fsw_rate_ctrl', 'fsw_allocation', 'fsw_attitude_ctrl', ...
                     'fsw_pos_ctrl', 'fsw_mode_logic'}
                load_system(fullfile(tc.FswDir, [m{1} '.slx']));
            end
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
            save(fullfile(resultsDir, 'fsw_mode_logic_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        %% Unit tests on mode_logic_step.m
        function t01_buses_and_params(tc)
            ml = mode_logic_params();
            for f = fieldnames(ml).'
                v = ml.(f{1});
                if any(strcmp(f{1}, {'rc_map', 'mode_slots', 'nav_slots'}))
                    tc.verifyClass(v, 'uint8', f{1});
                else
                    tc.verifyClass(v, 'single', f{1});
                end
            end
            tc.verifyTrue(all(ismember(ml.mode_slots, uint8([1 2 3 4 6 8]))));
            tc.verifyTrue(all(ismember(ml.nav_slots, uint8([0 1 2 3 4 5 6 8]))));
            tc.verifyTrue(all(ml.rc_map(1:6) >= 1 & ml.rc_map(1:6) <= 16));
            tc.verifyLessThan(ml.batt_v_crit, ml.batt_v_low);
            tc.verifyLessThan(ml.hte_min, ml.hover_thrust);
            tc.verifyGreaterThan(ml.hte_max, ml.hover_thrust);
            b = evalin('base', 'RcInput');
            tc.verifyEqual({b.Elements.Name}, {'t_us', 'channels', 'rssi', 'failsafe', 'valid'});
            b = evalin('base', 'BatteryStatus');
            tc.verifyEqual({b.Elements.Name}, {'t_us', 'voltage_v', 'current_a', 'valid'});
            b = evalin('base', 'PositionSetpoint');
            tc.verifyEqual(b.Elements(end).Name, 'hover_thrust');
            mdl = 'fsw_mode_logic';
            set_param(mdl, 'SimulationCommand', 'update');
            tc.verifyEqual(get_param(mdl, 'FixedStep'), '2e-3');
            tc.verifyEqual(get_param([mdl '/flight_mode'], 'OutDataTypeStr'), 'Bus: FlightMode');
            st = evalin('base', 'ModeLogicState');
            tc.verifyFalse(any(strcmp({st.Elements.DataType}, 'double')), 'ModeLogicState has a double field');
        end

        function t02_arming_checks(tc)
            ml = mode_logic_params();
            vs = tc.vs();
            % Switch high at boot: not armed until it has been seen low.
            s = mode_logic_state_init(ml);
            [s, o] = tc.hold(ml, s, 0.2, tc.rc('arm', 1), vs);
            tc.verifyFalse(o.mode.armed);
            tc.verifyTrue(bitand(o.st.arm_checks, uint16(64)) ~= 0);
            [s, o] = tc.hold(ml, s, 0.1, tc.rc(), vs);
            tc.verifyEqual(o.st.arm_checks, uint16(0));
            [~, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1), vs);
            tc.verifyTrue(o.mode.armed);
            tc.verifyEqual(double(o.mode.mode), tc.ANGLE);
            tc.verifyEqual(o.mode.flags, uint16(3 + 16));     % rate + attitude, integrators frozen
            tc.verifyEqual(o.mode.failsafe_reason, uint8(0));

            % Each failing check blocks arming and is reported.
            vsTilt = tc.vs('eul', [deg2rad(40) 0 0]);
            cases = {'rc invalid',   tc.rc('valid', 0),        vs, 24, 1
                     'throttle up',  tc.rc('thr', 0.3),         vs, 24, 2
                     'no attitude',  tc.rc(),                   tc.vs('att_valid', false), 24, 4
                     'tilted',       tc.rc(),                   vsTilt, 24, 8
                     'battery low',  tc.rc(),                   vs, 3.4*6, 16
                     'no position',  tc.rc('mode', tc.SwPos),   tc.vs('pos_valid', false), 24, 32
                     'RTL selected', tc.rc('nav', 1),           vs, 24, 32};
            m = struct();
            for k = 1:size(cases, 1)
                s = mode_logic_state_init(ml);
                [s, ~] = tc.hold(ml, s, 0.1, tc.rc(), vs, cases{k, 4});
                r = cases{k, 2};
                [s, ~] = tc.hold(ml, s, 0.2, r, cases{k, 3}, cases{k, 4});
                r.channels(5) = 1;
                [~, o] = tc.hold(ml, s, 0.05, r, cases{k, 3}, cases{k, 4});
                tc.verifyFalse(o.mode.armed, cases{k, 1});
                tc.verifyTrue(bitand(o.st.arm_checks, uint16(cases{k, 5})) ~= 0, cases{k, 1});
                m.(matlab.lang.makeValidName(cases{k, 1})) = double(o.st.arm_checks);
            end
            tc.record('t02_arm_checks', m);

            % Arming takes a rising edge: lowering the throttle with the
            % switch already high does not arm.
            s = mode_logic_state_init(ml);
            [s, ~] = tc.hold(ml, s, 0.1, tc.rc(), vs);
            [s, ~] = tc.hold(ml, s, 0.2, tc.rc('arm', 1, 'thr', 0.3), vs);
            [~, o] = tc.hold(ml, s, 0.5, tc.rc('arm', 1), vs);
            tc.verifyFalse(o.mode.armed);
        end

        function t03_disarm(tc)
            ml = mode_logic_params();
            vs = tc.vs();
            % Kill switch in flight: disarmed on the same step.
            s = tc.armedInAir(ml, tc.SwAngle, tc.vs('pos', [0 0 -3]));
            [~, o] = tc.hold(ml, s, 0.002, tc.rc('thr', 0.5), tc.vs('pos', [0 0 -3]));
            tc.verifyFalse(o.mode.armed);
            tc.verifyEqual(double(o.mode.mode), tc.DISARMED);
            tc.verifyEqual(o.mode.flags, uint16(0));

            % Armed on the ground, never took off: disarmed after 10 s.
            s = tc.armed(ml, tc.SwAngle);
            [~, ~, L] = tc.hold(ml, s, 11, tc.rc('arm', 1), vs);
            tOff = L.t(find(~L.armed, 1));
            % (armed() spends 9 steps after the arming step)
            tc.verifyEqual(tOff, double(ml.disarm_preflight_s) - 9*double(ml.dt), 'AbsTol', 0.003);

            % Landing: landed after land_time_s at rest with low collective,
            % then disarmed disarm_land_s later once the throttle is low.
            s = tc.armedInAir(ml, tc.SwAngle, tc.vs('pos', [0 0 -3]));
            [s, ~, L1] = tc.hold(ml, s, 2, tc.rc('arm', 1, 'thr', 0.2), vs);
            tLand = L1.t(find(L1.landed, 1));
            tc.verifyTrue(all(L1.armed));
            [s, ~, L2] = tc.hold(ml, s, 3, tc.rc('arm', 1), vs);
            tOff2 = L2.t(find(~L2.armed, 1));
            m = struct('preflight_disarm_s', tOff, 'land_detect_s', tLand, ...
                'land_disarm_s', tOff2);
            tc.record('t03_disarm', m);
            tc.verifyEqual(tLand, double(ml.land_time_s), 'AbsTol', 0.03);
            tc.verifyEqual(tOff2, double(ml.disarm_land_s), 'AbsTol', 0.03);
            % The switch is still high: it must go low before arming again.
            [~, o] = tc.hold(ml, s, 0.1, tc.rc('arm', 1), vs);
            tc.verifyTrue(bitand(o.st.arm_checks, uint16(64)) ~= 0);
        end

        function t04_stick_shaping(tc)
            ml = mode_logic_params();
            ml.mode_slots = uint8([1; 2; 4]);              % switch low = ACRO
            vs = tc.vs('pos', [0 0 -3]);
            s = tc.armedInAir(ml, tc.SwAngle, vs);
            % ACRO full sticks: max rates, stick forward = nose down.
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', -1, 'roll', 1, 'pitch', 1, 'yaw', 1, 'thr', 0.5), vs);
            tc.verifyEqual(double(o.mode.mode), tc.ACRO);
            tc.verifyEqual(double(o.rate.rate_b_sp), double(ml.acro_rate_max.*[1; -1; 1]), 'RelTol', 1e-4);
            tc.verifyEqual(double(o.rate.thrust), double(ml.hover_thrust), 'RelTol', 1e-4);
            % Half stick: deadband then expo.
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', -1, 'roll', 0.5, 'thr', 1), vs);
            x = (0.5 - double(ml.rc_deadband))/(1 - double(ml.rc_deadband));
            e = double(ml.acro_expo(1));
            tc.verifyEqual(double(o.rate.rate_b_sp(1)), double(ml.acro_rate_max(1))*((1 - e)*x + e*x^3), 'RelTol', 1e-4);
            tc.verifyEqual(double(o.rate.thrust), double(ml.thr_max), 'RelTol', 1e-4);
            % Smoothing: roll stick step 0 -> 1, 10-90% rise of the rate setpoint.
            [s, ~] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', -1, 'thr', 0.5), vs);
            [~, ~, L] = tc.hold(ml, s, 0.2, tc.rc('arm', 1, 'mode', -1, 'roll', 1, 'thr', 0.5), vs);
            y = L.rate(:, 1)/double(ml.acro_rate_max(1));
            rise = L.t(find(y >= 0.9, 1)) - L.t(find(y >= 0.1, 1));
            tc.verifyLessThan(max(y), 1 + 1e-6);

            % ANGLE: roll right = right wing down, forward = nose down,
            % diagonal limited to angle_max.
            ml = mode_logic_params();
            s = tc.armedInAir(ml, tc.SwAngle, vs);
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', -1, 'roll', 0.5, 'thr', 0.5), vs);
            eu = dcm_to_euler(quat_to_dcm(double(o.att.q_nb_sp)));
            tc.verifyEqual(eu(1), double(ml.angle_max)*x, 'AbsTol', 1e-5);
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', -1, 'pitch', 0.5, 'thr', 0.5), vs);
            eu = dcm_to_euler(quat_to_dcm(double(o.att.q_nb_sp)));
            tc.verifyEqual(eu(2), -double(ml.angle_max)*x, 'AbsTol', 1e-5);
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', -1, 'roll', 1, 'pitch', 1, 'thr', 0.5), vs);
            R = quat_to_dcm(double(o.att.q_nb_sp));
            tilt = acos(R(3, 3));
            tc.verifyEqual(tilt, double(ml.angle_max), 'AbsTol', 1e-5);
            % Yaw stick: heading rate feed-forward, the heading setpoint kept
            % within yaw_err_max of the (here fixed) heading.
            [~, o] = tc.hold(ml, s, 1, tc.rc('arm', 1, 'mode', -1, 'yaw', 1, 'thr', 0.5), vs);
            eu = dcm_to_euler(quat_to_dcm(double(o.att.q_nb_sp)));
            tc.verifyEqual(double(o.att.yaw_rate_ff), double(ml.yaw_rate_max), 'RelTol', 1e-4);
            tc.verifyEqual(eu(3), double(ml.yaw_err_max), 'AbsTol', 1e-4);
            % Throttle curve: 0 -> 0, 0.5 -> hover_thrust, 1 -> thr_max.
            thrOut = zeros(1, 3);
            for k = 1:3
                [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', -1, 'thr', (k - 1)/2), vs);
                thrOut(k) = o.att.thrust;
            end
            tc.verifyEqual(thrOut, double([0 ml.hover_thrust ml.thr_max]), 'AbsTol', 1e-5);
            tc.record('t04_stick_shaping', struct('smoothing_rise_10_90_ms', 1e3*rise, ...
                'diagonal_tilt_deg', rad2deg(tilt)));
            tc.verifyGreaterThan(rise, 0.015);
            tc.verifyLessThan(rise, 0.030);
        end

        function t05_mode_selection(tc)
            ml = mode_logic_params();
            vs = tc.vs('pos', [10 0 -5], 'eul', [0 0 pi/2]);
            s = tc.armedInAir(ml, tc.SwAngle, vs);
            % Switch positions and controller enables (airborne: airmode).
            sw = [tc.SwAngle tc.SwAlt tc.SwPos];
            want = [tc.ANGLE tc.ALT_HOLD tc.POS_HOLD];
            flags = [3 15 15] + 32;
            for k = 1:3
                [s, o] = tc.hold(ml, s, 0.1, tc.rc('arm', 1, 'mode', sw(k), 'thr', 0.5), vs);
                tc.verifyEqual(double(o.mode.mode), want(k));
                tc.verifyEqual(double(o.mode.flags), flags(k));
            end
            % POS_HOLD at heading 90 deg: stick forward flies east at
            % vel_max_xy; centred, it brakes then holds the position.
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', tc.SwPos, 'pitch', 1, 'thr', 0.5), vs);
            tc.verifyEqual(double(o.pos.vel_n(1:2)), [0; double(ml.vel_max_xy)], 'AbsTol', 1e-4);
            tc.verifyTrue(all(isnan(o.pos.pos_n(1:2))));
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5), vs);
            tc.verifyEqual(double(o.pos.pos_n), [10; 0; -5], 'AbsTol', 1e-5);
            tc.verifyTrue(o.st.xy_hold && o.st.z_hold);
            tc.verifyEqual(o.pos.hover_thrust, o.st.hover_thrust);
            % Degradation with the estimator's validity, and recovery.
            [s, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5), tc.vs('pos', [10 0 -5], 'pos_valid', false));
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.ALT_HOLD 3]);
            [s, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5), ...
                tc.vs('pos', [10 0 -5], 'pos_valid', false, 'alt_valid', false));
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.ANGLE 3]);
            [s, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5), vs);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.POS_HOLD 0]);
            % ALT_HOLD: stick -> acceleration feed-forward, velocity
            % setpoint = the measured velocity.
            vsm = tc.vs('pos', [10 0 -5], 'vel', [1 2 0]);
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', tc.SwAlt, 'roll', 1, 'thr', 0.5), vsm);
            tc.verifyEqual(double(o.pos.vel_n(1:2)), [1; 2], 'AbsTol', 1e-6);
            tc.verifyEqual(norm(double(o.pos.accel_n(1:2))), tc.G0*tan(double(ml.alt_tilt_max)), 'RelTol', 1e-4);
            % Nav switch high away from home: RTL; within rtl_direct_radius: LAND.
            [s, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwPos, 'nav', 1, 'thr', 0.5), vs);
            tc.verifyEqual(double(o.mode.mode), tc.RTL);
            [s, ~] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5), vs);
            [s, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwPos, 'nav', 1, 'thr', 0.5), tc.vs('pos', [1 1 -5]));
            tc.verifyEqual(double(o.mode.mode), tc.LAND);
            % Once RTL has handed over to LAND, an estimator dropout (an IMU
            % clip on touchdown) doesn't hand the sticks back.
            [~, o] = tc.hold(ml, s, 0.5, tc.rc('arm', 1, 'mode', tc.SwPos, 'nav', 1, 'thr', 0.5), ...
                tc.vs('pos', [1 1 -5], 'att_valid', false, 'alt_valid', false));
            tc.verifyEqual(double(o.mode.mode), tc.LAND);
            % AUTOTUNE reports mode 8 and flies as ALT_HOLD, or as ANGLE
            % without an altitude estimate.
            ml.mode_slots = uint8([2; 3; 8]);
            s = tc.armedInAir(ml, tc.SwPos, vs);
            [s, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5), vs);
            tc.verifyEqual(double(o.mode.mode), 8);
            tc.verifyEqual(double(o.mode.flags), 15 + 32);
            tc.verifyEqual(double(o.pos.pos_n(3)), -5, 'AbsTol', 1e-5);
            tc.verifyTrue(all(isnan(o.pos.pos_n(1:2))));
            [~, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5), ...
                tc.vs('pos', [10 0 -5], 'alt_valid', false));
            tc.verifyEqual([double(o.mode.mode) double(o.mode.flags) double(o.mode.failsafe_reason)], [8 35 3]);
            % Nav switch (Justin's layout): mode switch low/mid ANGLE, high
            % ACRO; nav low = the mode switch, mid POS_HOLD, high RTL, in
            % any mode switch position.
            ml = mode_logic_params();
            ml.mode_slots = uint8([2; 2; 1]);
            ml.nav_slots = uint8([0; 4; 5]);
            want = [tc.ANGLE tc.ANGLE tc.ACRO; tc.POS_HOLD tc.POS_HOLD tc.POS_HOLD; tc.RTL tc.RTL tc.RTL];
            sw = [tc.SwAngle tc.SwAlt tc.SwPos];
            got = zeros(3);
            for i = 1:3
                for j = 1:3
                    s = tc.armedInAir(ml, sw(j), vs);
                    [~, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', sw(j), 'nav', sw(i), 'thr', 0.5), vs);
                    got(i, j) = double(o.mode.mode);
                end
            end
            tc.verifyEqual(got, want);
            % Nav switch unmapped: mid-stick channel 7 does nothing.
            ml.rc_map(7) = 0;
            s = tc.armedInAir(ml, tc.SwPos, vs);
            [~, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwPos, 'nav', 1, 'thr', 0.5), vs);
            tc.verifyEqual(double(o.mode.mode), tc.ACRO);
        end

        function t06_failsafes(tc)
            ml = mode_logic_params();
            vs = tc.vs('pos', [20 0 -5]);
            pilot = tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5);
            lost = pilot; lost.valid = false;
            s0 = tc.armedInAir(ml, tc.SwPos, vs);
            % A glitch shorter than fs_rc_timeout_s is ridden through.
            [s, o, L] = tc.hold(ml, s0, 0.4, lost, vs);
            tc.verifyTrue(all(L.mode == tc.POS_HOLD));
            tc.verifyFalse(o.st.rc_lost);
            [s, ~] = tc.hold(ml, s, 0.1, pilot, vs);
            % RC loss: RTL with position, after the timeout.
            [s, o, L] = tc.hold(ml, s, 1, lost, vs);
            tFs = L.t(find(L.mode == tc.RTL, 1));
            tc.verifyEqual(tFs, double(ml.fs_rc_timeout_s), 'AbsTol', 0.005);
            tc.verifyEqual(double(o.mode.failsafe_reason), 1);
            % RC back, switch not moved: still RTL. Switch moved: pilot's.
            [s, o] = tc.hold(ml, s, 0.2, pilot, vs);
            tc.verifyEqual(double(o.mode.mode), tc.RTL);
            [~, o] = tc.hold(ml, s, 0.1, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0.5), vs);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.ALT_HOLD 0]);
            % Any switch move hands back, even one that keeps the requested
            % mode (nav mid POS_HOLD overrides the mode switch here).
            ml2 = ml;
            ml2.mode_slots = uint8([2; 2; 1]);
            ml2.nav_slots = uint8([0; 4; 5]);
            pilot2 = tc.rc('arm', 1, 'mode', tc.SwAngle, 'nav', 0, 'thr', 0.5);
            lost2 = pilot2; lost2.valid = false;
            s = tc.armedInAir(ml2, tc.SwAngle, vs);
            [s, o] = tc.hold(ml2, s, 0.1, pilot2, vs);
            tc.verifyEqual(double(o.mode.mode), tc.POS_HOLD);
            [s, ~] = tc.hold(ml2, s, 1, lost2, vs);
            [s, o] = tc.hold(ml2, s, 0.1, pilot2, vs);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.RTL 1]);
            [~, o] = tc.hold(ml2, s, 0.1, tc.rc('arm', 1, 'mode', tc.SwAlt, 'nav', 0, 'thr', 0.5), vs);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.POS_HOLD 0]);
            % RC loss without position: FAILSAFE (descent, no position hold).
            vsNoPos = tc.vs('pos', [20 0 -5], 'pos_valid', false);
            [~, o] = tc.hold(ml, s0, 1, lost, vsNoPos);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.FAILSAFE 1]);
            tc.verifyEqual(o.pos.vel_n, single([0; 0; ml.land_speed]));
            % RC loss on the ground: disarm.
            s = tc.armed(ml, tc.SwAngle);
            r = tc.rc('arm', 1, 'mode', tc.SwAngle); r.valid = false;
            [~, o] = tc.hold(ml, s, 0.6, r, tc.vs());
            tc.verifyFalse(o.mode.armed);
            % RTL losing position: FAILSAFE, reason kept.
            [s, ~] = tc.hold(ml, s0, 1, lost, vs);
            [~, o] = tc.hold(ml, s, 0.01, lost, vsNoPos);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.FAILSAFE 1]);

            % Low battery: RTL once; the pilot can take over and it does not
            % come back. Critical: LAND.
            [s, o, L] = tc.hold(ml, s0, 6, pilot, vs, 3.45*6);
            tLow = L.t(find(L.mode == tc.RTL, 1));
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.RTL 2]);
            tc.verifyTrue(o.st.batt_low && ~o.st.batt_crit);
            [s, o] = tc.hold(ml, s, 3, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0.5), vs, 3.45*6);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.ALT_HOLD 0]);
            % (descending as commanded, so LAND doesn't detect a landing)
            vsDown = tc.vs('pos', [20 0 -5], 'vel', [0 0 0.7]);
            [s, o, L] = tc.hold(ml, s, 4, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0.5), vsDown, 3.2*6);
            tCrit = L.t(find(L.mode == tc.LAND, 1));
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.LAND 2]);
            % RC loss during the battery action: RC loss becomes the reason.
            [~, o] = tc.hold(ml, s, 1, lost, vsDown, 3.2*6);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.LAND 1]);
            % Geofence: RTL.
            vsFar = tc.vs('pos', [310 0 -5]);
            s = tc.armedInAir(ml, tc.SwPos, vsFar);
            [~, o] = tc.hold(ml, s, 0.01, pilot, vsFar);
            tc.verifyEqual([double(o.mode.mode) double(o.mode.failsafe_reason)], [tc.RTL 4]);
            tc.record('t06_failsafes', struct('rc_loss_to_rtl_s', tFs, ...
                'low_batt_to_rtl_s', tLow, 'crit_batt_to_land_s', tCrit));
        end

        function t07_land_detector_and_airmode(tc)
            ml = mode_logic_params();
            vs = tc.vs();
            % ANGLE on the ground: integrators frozen, no airmode, until the
            % collective passes takeoff_thr_frac x hover_thrust.
            s = tc.armed(ml, tc.SwAngle);
            [s, ~, L] = tc.hold(ml, s, 1, tc.rc('arm', 1, 'mode', tc.SwAngle, 'thr', 0.3), vs);
            tc.verifyTrue(all(bitand(L.flags, 16) ~= 0) && all(bitand(L.flags, 32) == 0));
            [~, o] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', tc.SwAngle, 'thr', 0.45), vs);
            tc.verifyEqual(double(o.mode.flags), 3 + 32);
            % ALT_HOLD on the ground: mid-stick does not take off (presses
            % down); climb commanded, airborne only once it climbs.
            s = tc.armed(ml, tc.SwAlt);
            [s, o] = tc.hold(ml, s, 1, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0.5), vs);
            tc.verifyTrue(o.st.landed);
            tc.verifyEqual(o.pos.vel_n(3), ml.vel_max_down);
            [s, o] = tc.hold(ml, s, 1, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0.8), vs);
            tc.verifyTrue(o.st.landed);
            tc.verifyEqual(double(o.pos.vel_n(3)), -0.5*double(ml.vel_max_up), 'AbsTol', 1e-5);
            [s, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0.8), tc.vs('vel', [0 0 -0.5]));
            tc.verifyFalse(o.st.landed);
            tc.verifyEqual(double(o.mode.flags), 15 + 32);
            % No false landing: descending as commanded, or a slow commanded
            % descent at its own speed.
            vsAir = tc.vs('pos', [0 0 -5], 'vel', [0 0 1.4]);
            [s, ~, L] = tc.hold(ml, s, 3, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0), vsAir);
            tc.verifyFalse(any(L.landed));
            [s, ~, L] = tc.hold(ml, s, 3, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0.35), tc.vs('pos', [0 0 -5], 'vel', [0 0 0.18]));
            tc.verifyFalse(any(L.landed));
            % Descent commanded but not happening: landed after land_time_s.
            [~, o, L] = tc.hold(ml, s, 1.5, tc.rc('arm', 1, 'mode', tc.SwAlt, 'thr', 0), vs);
            tLand = L.t(find(L.landed, 1));
            tc.verifyEqual(tLand, double(ml.land_time_s), 'AbsTol', 0.03);
            tc.verifyEqual(double(o.mode.flags), 15 + 16);
            % ANGLE in the air with a low collective is falling, not landed.
            s = tc.armedInAir(ml, tc.SwAngle, tc.vs('pos', [0 0 -5]));
            [~, ~, L] = tc.hold(ml, s, 2, tc.rc('arm', 1, 'mode', tc.SwAngle, 'thr', 0.2), tc.vs('pos', [0 0 -5], 'vel', [0 0 2]));
            tc.verifyFalse(any(L.landed));
            ml.airmode = single(0);
            s = tc.armedInAir(ml, tc.SwAngle, tc.vs('pos', [0 0 -5]));
            [~, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', tc.SwAngle, 'thr', 0.5), tc.vs('pos', [0 0 -5]));
            tc.verifyEqual(double(o.mode.flags), 3);
            % Ground contact in POS_HOLD with the stick down: the descent
            % stalls, and after land_contact_s it stops steering (no position
            % setpoint, velocity setpoint = measured) and stops estimating
            % the hover thrust. Before that it still holds position.
            ml = mode_logic_params();
            vsG = tc.vs('pos', [3 0 -1], 'vel', [0.1 0 0]);
            s = tc.armedInAir(ml, tc.SwPos, tc.vs('pos', [3 0 -1]));
            s.air_s = ml.hte_airborne_s;
            [s, o] = tc.hold(ml, s, 0.1, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0.5), vsG);
            tc.verifyEqual(double(o.pos.pos_n(1:2)), [3; 0], 'AbsTol', 1e-5);
            h0 = o.st.hover_thrust;
            [~, o, L] = tc.hold(ml, s, 0.3, tc.rc('arm', 1, 'mode', tc.SwPos, 'thr', 0), vsG, 24, 0.08);
            tc.verifyTrue(all(isnan(o.pos.pos_n(1:2))));
            tc.verifyEqual(double(o.pos.vel_n(1:2)), [0.1; 0], 'AbsTol', 1e-6);
            tc.verifyEqual(o.st.hover_thrust, h0, 'AbsTol', single(5e-4), 'not while on the ground');
            tc.verifyFalse(any(L.landed));
            tc.record('t07_land_detector', struct('alt_hold_land_detect_s', tLand));
        end

        function t08_hover_thrust_estimator(tc)
            ml = mode_logic_params();
            hTrue = 0.19;
            th = 0.2;
            tilt = deg2rad(10);
            ad = tc.G0 - tc.G0*th*cos(tilt)/hTrue;   % vertical acceleration that thrust gives
            vs = tc.vs('pos', [0 0 -5], 'eul', [tilt 0 0], 'acc', [0 0 ad]);
            s = tc.armedInAir(ml, tc.SwAngle, tc.vs('pos', [0 0 -5]));
            s.air_s = single(0);
            r = tc.rc('arm', 1, 'mode', tc.SwAngle, 'thr', 0.5);
            [s, o] = tc.hold(ml, s, 0.9, r, vs, 24, th);
            tc.verifyEqual(o.st.hover_thrust, ml.hover_thrust, 'not before hte_airborne_s');
            [s, o, L] = tc.hold(ml, s, 10, r, vs, 24, th);
            t63 = L.t(find(abs(L.hover - hTrue) < abs(double(ml.hover_thrust) - hTrue)*exp(-1), 1));
            tc.verifyEqual(double(o.pos.hover_thrust), hTrue, 'RelTol', 0.01);
            % Gated: large vertical acceleration, landed; disabled -> NaN.
            h0 = o.st.hover_thrust;
            [~, o] = tc.hold(ml, s, 1, r, tc.vs('pos', [0 0 -5], 'acc', [0 0 3]), 24, 0.1);
            tc.verifyEqual(o.st.hover_thrust, h0);
            ml.hte_enable = single(0);
            [~, o] = tc.hold(ml, s, 0.01, r, vs, 24, th);
            tc.verifyTrue(isnan(o.pos.hover_thrust));
            tc.record('t08_hover_thrust_estimator', struct('time_constant_s', t63, ...
                'final_rel_err', double(h0)/hTrue - 1));
        end

        function t09_model_back_to_back(tc)
            % 40 s of scripted inputs at 500 Hz through the model (single),
            % mode_logic_step in single and in double.
            [t, in] = tc.randomInputs(40);
            n = numel(t);
            mlS = mode_logic_params();
            mlS.mode_slots = uint8([1; 3; 4]);         % ACRO on switch low, so the vectors cover it
            mlD = tc.toDouble(mlS);
            sS = mode_logic_state_init(mlS);
            sD = mode_logic_state_init(mlD);
            modeS = zeros(n, 1); modeD = zeros(n, 1); flagS = zeros(n, 1); flagD = zeros(n, 1);
            thS = zeros(n, 1); thD = zeros(n, 1);
            for k = 1:n
                [rc, vs, batt, dmd] = tc.inputsAt(in, k);
                [sS, mS, pS, aS, rS] = mode_logic_step(sS, rc, vs, batt, dmd, mlS);
                [sD, mD, pD, aD, rD] = mode_logic_step(sD, rc, vs, batt, dmd, mlD);
                modeS(k) = mS.mode; modeD(k) = mD.mode;
                flagS(k) = mS.flags; flagD(k) = mD.flags;
                thS(k) = aS.thrust + rS.thrust + sum(pS.vel_n(isfinite(pS.vel_n)));
                thD(k) = aD.thrust + rD.thrust + sum(pD.vel_n(isfinite(pD.vel_n)));
            end

            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.busTs('RcInput', in.rc, t), 'rc');
            ds = ds.addElement(tc.busTs('VehicleState', in.vs, t), 'vehicle_state');
            ds = ds.addElement(tc.busTs('BatteryStatus', in.batt, t), 'battery');
            ds = ds.addElement(tc.busTs('TorqueThrustDemand', in.demand, t), 'demand_prev');
            sim_in = Simulink.SimulationInput('fsw_mode_logic');
            sim_in = sim_in.setVariable('ml', mlS);
            sim_in = sim_in.setExternalInput(ds);
            sim_in = sim_in.setModelParameter('StopTime', num2str(t(end), 17));
            so = sim(sim_in);
            tc.assertEmpty(so.ErrorMessage);
            out.flight_mode = tc.busToStruct(so.yout.get('flight_mode').Values);
            out.pos_sp = tc.busToStruct(so.yout.get('pos_sp').Values);
            out.att_sp = tc.busToStruct(so.yout.get('att_sp').Values);
            out.rate_sp = tc.busToStruct(so.yout.get('rate_sp').Values);
            out.status = tc.busToStruct(so.yout.get('status').Values);
            v = out.pos_sp.vel_n; v(~isfinite(v)) = 0;
            thM = out.att_sp.thrust + out.rate_sp.thrust + sum(v, 2);

            visited = unique(out.flight_mode.mode).';
            m = struct('samples', n, ...
                'model_vs_matlab_mode_mismatch', nnz(double(out.flight_mode.mode) ~= modeS), ...
                'model_vs_matlab_flags_mismatch', nnz(double(out.flight_mode.flags) ~= flagS), ...
                'model_vs_matlab_value_max', max(abs(thM - thS)), ...
                'single_vs_double_mode_mismatch', nnz(modeS ~= modeD), ...
                'single_vs_double_flags_mismatch', nnz(flagS ~= flagD), ...
                'single_vs_double_value_max', max(abs(thS - thD)), ...
                'modes_visited', visited, ...
                'failsafe_reasons', unique(out.flight_mode.failsafe_reason).', ...
                'nonfinite_count', double(out.status.nonfinite_count(end)));
            tc.record('t09_back_to_back', m);
            tc.verifyEqual(m.model_vs_matlab_mode_mismatch, 0);
            tc.verifyEqual(m.model_vs_matlab_flags_mismatch, 0);
            tc.verifyLessThan(m.model_vs_matlab_value_max, 1e-5);
            tc.verifyEqual(m.single_vs_double_mode_mismatch, 0);
            tc.verifyEqual(m.single_vs_double_flags_mismatch, 0);
            tc.verifyLessThan(m.single_vs_double_value_max, 1e-3);
            tc.verifyTrue(all(ismember(0:7, visited)), 'not every mode visited');
            tc.verifyEqual(m.nonfinite_count, 4);

            outDir = fullfile(fileparts(tc.FswDir), 'test-vectors', 'mode_logic');
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            tc.exportVectors(outDir, in, out, mlS);
            tc.verifyTrue(isfile(fullfile(outDir, 'random_flight_mode.csv')));
        end

        %% Closed loop (harness), from the ground
        function t10_angle_flight(tc)
            r = tc.getRun('angle');
            m = tc.flightMetrics(r);
            tc.record('t10_angle_flight', m);
            tc.verifyEqual(m.modes, [tc.DISARMED tc.ANGLE tc.DISARMED]);
            tc.verifyLessThan(m.airmode_on_ground_steps, 1);
            tc.verifyGreaterThan(m.max_height_m, 0.4);
            tc.verifyTrue(m.disarmed_at_end);
            tc.verifyLessThan(m.land_detect_after_touchdown_s, 1.5);
            tc.verifyLessThan(m.max_motor_cmd_after_disarm, 1e-6);
        end

        function t11_alt_hold_flight(tc)
            r = tc.getRun('alt');
            m = tc.flightMetrics(r);
            % Height hold: latched height vs truth, over the hover window,
            % and while the roll stick is out (7 to 8 s).
            k = r.t >= 5 & r.t < 12;
            zl = interp1(r.st.t, double(r.ml_pos.pos_n(:, 3)), r.t(k), 'previous');
            m.hold_max_err_m = max(abs(r.truth.pos_n(k, 3) - zl), [], 'omitnan');
            m.hover_thrust_est = r.st.hover_thrust(find(r.st.t <= 12, 1, 'last'));
            tc.record('t11_alt_hold_flight', m);
            tc.verifyEqual(m.modes, [tc.DISARMED tc.ALT_HOLD tc.DISARMED]);
            tc.verifyLessThan(m.airmode_on_ground_steps, 1);
            tc.verifyGreaterThan(m.max_height_m, 2.5);
            tc.verifyLessThan(m.hold_max_err_m, 0.15);
            tc.verifyTrue(m.disarmed_at_end);
            tc.verifyLessThan(m.land_detect_after_touchdown_s, 1.5);
        end

        function t12_pos_hold_flight(tc)
            r = tc.getRun('pos');
            m = tc.flightMetrics(r);
            % Stick forward 6 to 8 s at 0.6: about 0.6*5 m/s north (heading 0).
            k = r.t >= 7.2 & r.t < 8;
            m.fwd_speed_mps = mean(r.truth.vel_n(k, 1));
            m.fwd_cross_mps = max(abs(r.truth.vel_n(k, 2)));
            % Released at 8 s: braking distance and the hold after the latch.
            i8 = find(r.t >= 8, 1);
            kh = r.t >= 11 & r.t < 14;
            m.brake_dist_m = max(r.truth.pos_n(r.t >= 8 & r.t < 14, 1)) - r.truth.pos_n(i8, 1);
            holdXY = interp1(r.st.t, double(r.ml_pos.pos_n(:, 1:2)), r.t(kh), 'previous');
            m.hold_max_err_m = max(vecnorm(r.truth.pos_n(kh, 1:2) - holdXY, 2, 2));
            % Yaw stick 0.5 from 14 to 16 s
            eu = tc.eulerTruth(r);
            m.yaw_change_deg = rad2deg(eu(end, 3) - eu(find(r.t >= 14, 1), 3));
            tc.record('t12_pos_hold_flight', m);
            tc.verifyEqual(m.fwd_speed_mps, 3, 'AbsTol', 0.3);
            tc.verifyLessThan(m.hold_max_err_m, 0.1);
            tc.verifyLessThan(m.brake_dist_m, 3);
            tc.verifyGreaterThan(m.yaw_change_deg, 20);
        end

        function t13_rc_loss_rtl(tc)
            r = tc.getRun('rtl');
            m = tc.flightMetrics(r);
            kr = r.fm.mode == tc.RTL;
            m.rtl_start_s = r.fm.t(find(kr, 1));
            m.rtl_max_height_m = max(-r.truth.pos_n(r.t >= m.rtl_start_s, 3));
            m.reason_during_rtl = double(unique(r.fm.failsafe_reason(kr))).';
            m.landing_dist_from_home_m = norm(r.truth.pos_n(end, 1:2));
            m.max_dist_from_home_m = max(vecnorm(r.truth.pos_n(:, 1:2), 2, 2));
            tc.record('t13_rc_loss_rtl', m);
            tc.verifyEqual(m.modes, [tc.DISARMED tc.POS_HOLD tc.RTL tc.LAND tc.DISARMED]);
            tc.verifyEqual(m.reason_during_rtl, 1);
            tc.verifyEqual(m.rtl_start_s, 10.5, 'AbsTol', 0.03);
            tc.verifyEqual(m.rtl_max_height_m, double(r.ml.rtl_alt), 'AbsTol', 0.5);
            tc.verifyLessThan(m.landing_dist_from_home_m, 1);
            tc.verifyTrue(m.disarmed_at_end);
        end

        function t14_bumpless_engage(tc)
            % ALT_HOLD -> ANGLE (hover stick) -> ALT_HOLD with pos.hover_thrust
            % 20% low: height change after the re-engage at 14 s, with the
            % hover-thrust estimate and without it.
            m = struct();
            for name = {'engage_hte', 'engage_nohte'}
                r = tc.getRun(name{1});
                k0 = find(r.t >= 14, 1);
                k = r.t >= 14 & r.t < 19;
                dz = -(r.truth.pos_n(k, 3) - r.truth.pos_n(k0, 3));
                m.(name{1}) = struct('max_height_dev_m', max(abs(dz)), ...
                    'hover_est_at_12s', r.st.hover_thrust(find(r.st.t <= 12, 1, 'last')), ...
                    'hover_true', r.vehicle.hover_tn, ...
                    'modes', tc.modeSequence(r.fm.mode));
            end
            tc.record('t14_bumpless_engage', m);
            tc.verifyEqual(m.engage_hte.modes, [tc.DISARMED tc.ALT_HOLD tc.ANGLE tc.ALT_HOLD]);
            tc.verifyEqual(m.engage_hte.hover_est_at_12s, m.engage_hte.hover_true, 'RelTol', 0.03);
            tc.verifyLessThan(m.engage_hte.max_height_dev_m, 0.1);
            tc.verifyGreaterThan(m.engage_nohte.max_height_dev_m, 2*m.engage_hte.max_height_dev_m);
        end

        function t15_airmode_gate(tc)
            % ACRO armed on the ground at zero throttle with full roll stick:
            % no airmode, no spin-up, no flip. Then a takeoff turns airmode on.
            r = tc.getRun('acro_ground');
            kg = r.fm.t >= 1.2 & r.fm.t < 2.5;
            eu = tc.eulerTruth(r);
            kt = r.t >= 1.5 & r.t < 2.5;
            ka = r.t >= 1.5 & r.t < 2.5;
            m = struct('ground_airmode_steps', nnz(bitand(r.fm.flags(kg), 32)), ...
                'ground_frozen_frac', mean(bitand(r.fm.flags(kg), 16) ~= 0), ...
                'ground_max_tilt_deg', rad2deg(max(abs(eu(kt, 1)))), ...
                'ground_max_motor_cmd', max(r.cmd.motor(ka, 1:4), [], 'all'), ...
                'air_airmode_frac', mean(bitand(r.fm.flags(r.fm.t >= 4.5), 32) ~= 0), ...
                'modes', tc.modeSequence(r.fm.mode));
            tc.record('t15_airmode_gate', m);
            tc.verifyEqual(m.modes, [tc.DISARMED tc.ACRO]);
            tc.verifyEqual(m.ground_airmode_steps, 0);
            tc.verifyEqual(m.ground_frozen_frac, 1);
            tc.verifyLessThan(m.ground_max_tilt_deg, 2);
            tc.verifyLessThan(m.ground_max_motor_cmd, 0.02);
            tc.verifyEqual(m.air_airmode_frac, 1);
        end

        function t16_battery_failsafe(tc)
            r = tc.getRun('battery');
            m = tc.flightMetrics(r);
            m.reasons = double(unique(r.fm.failsafe_reason(r.fm.mode == tc.LAND))).';
            m.land_start_s = r.fm.t(find(r.fm.mode == tc.LAND, 1));
            m.landing_dist_m = norm(r.truth.pos_n(end, 1:2));
            tc.record('t16_battery_failsafe', m);
            tc.verifyEqual(m.modes, [tc.DISARMED tc.ALT_HOLD tc.LAND tc.DISARMED]);
            tc.verifyEqual(m.reasons, 2);
            tc.verifyTrue(m.disarmed_at_end);
            tc.verifyLessThan(m.landing_dist_m, 0.5);
        end

        function t17_mission_on_estimate(tc)
            % Arm, ALT_HOLD takeoff, POS_HOLD, fly out, RTL switch, land,
            % disarm, on fsw_estimator (M3 preview).
            r = tc.getRun('mission_est');
            m = tc.flightMetrics(r);
            k = r.t >= 4;
            m.max_est_pos_err_m = max(vecnorm(r.est.pos_n(k, :) - r.truth.pos_n(k, :), 2, 2));
            m.landing_dist_from_home_m = norm(r.truth.pos_n(end, 1:2));
            m.max_dist_from_home_m = max(vecnorm(r.truth.pos_n(:, 1:2), 2, 2));
            tc.record('t17_mission_on_estimate', m);
            tc.verifyEqual(m.modes, [tc.DISARMED tc.ALT_HOLD tc.POS_HOLD tc.RTL tc.LAND tc.DISARMED]);
            tc.verifyLessThan(m.airmode_on_ground_steps, 1);
            tc.verifyLessThan(m.landing_dist_from_home_m, 1.5);
            tc.verifyTrue(m.disarmed_at_end);
        end

        function t18_codegen(tc)
            gen = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            cfg = Simulink.fileGenControl('getConfig');
            Simulink.fileGenControl('set', 'CodeGenFolder', gen, 'CacheFolder', gen);
            cleanup = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg));
            tc.assumeTrue(logical(license('test', 'Real-Time_Workshop')), ...
                'Simulink Coder not licensed: code generation check skipped');
            ok = true;
            msg = '';
            mdl = 'fsw_mode_logic';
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
            tc.record('t18_codegen', m);
            tc.verifyTrue(m.codegen_ok, msg);
            tc.verifyEqual(m.double_tokens, 0);
        end
    end

    methods
        %% Unit-test helpers
        function r = rc(~, varargin)
            % RcInput with the default map: name/value pairs roll, pitch,
            % yaw, thr, arm, mode, nav (stick/switch values), valid.
            o = struct('roll', 0, 'pitch', 0, 'yaw', 0, 'thr', 0, 'arm', -1, ...
                'mode', -1, 'nav', -1, 'valid', 1);
            for k = 1:2:numel(varargin)
                o.(varargin{k}) = varargin{k + 1};
            end
            ch = zeros(16, 1, 'single');
            ch(1:7) = [o.roll o.pitch o.yaw o.thr o.arm o.mode o.nav];
            r = struct('t_us', uint64(0), 'channels', ch, 'rssi', uint8(100), ...
                'failsafe', false, 'valid', o.valid > 0);
        end

        function v = vs(~, varargin)
            % VehicleState at rest on the ground, level, everything valid.
            o = struct('pos', [0 0 0], 'vel', [0 0 0], 'acc', [0 0 0], 'eul', [0 0 0], ...
                'rate', [0 0 0], 'att_valid', true, 'vel_valid', true, 'pos_valid', true, ...
                'alt_valid', true);
            for k = 1:2:numel(varargin)
                o.(varargin{k}) = varargin{k + 1};
            end
            e = o.eul;
            v = struct('t_us', uint64(0), 'q_nb', single(euler_to_quat(e(1), e(2), e(3))), ...
                'rate_b', single(o.rate(:)), 'accel_n', single(o.acc(:)), 'vel_n', single(o.vel(:)), ...
                'pos_n', single(o.pos(:)), 'att_valid', o.att_valid, 'vel_valid', o.vel_valid, ...
                'pos_valid', o.pos_valid, 'alt_valid', o.alt_valid);
        end

        function [s, o, L] = hold(tc, ml, s, T, rc, vs, volts, thrust)
            % Hold the inputs for T s. L logs every step.
            if nargin < 7
                volts = 6*tc.VCell;
            end
            if nargin < 8
                thrust = 0.15;
            end
            batt = struct('t_us', uint64(0), 'voltage_v', single(volts), ...
                'current_a', single(NaN), 'valid', true);
            dmd = struct('t_us', uint64(0), 'torque_b', zeros(3, 1, 'single'), ...
                'thrust', single(thrust));
            n = max(1, round(T/double(ml.dt)));
            L = struct('t', (1:n).'*double(ml.dt), 'mode', zeros(n, 1), 'armed', false(n, 1), ...
                'flags', zeros(n, 1), 'landed', false(n, 1), 'rate', zeros(n, 3), ...
                'hover', zeros(n, 1));
            for k = 1:n
                [s, o.mode, o.pos, o.att, o.rate, o.st] = mode_logic_step(s, rc, vs, batt, dmd, ml);
                L.mode(k) = o.mode.mode;
                L.armed(k) = o.mode.armed;
                L.flags(k) = o.mode.flags;
                L.landed(k) = o.st.landed;
                L.rate(k, :) = o.rate.rate_b_sp;
                L.hover(k) = o.st.hover_thrust;
            end
        end

        function s = armed(tc, ml, sw)
            % Armed on the ground with the mode switch at sw.
            s = mode_logic_state_init(ml);
            sw0 = tc.SwAngle;
            if ml.mode_slots(1) ~= 2
                sw0 = sw;
            end
            [s, ~] = tc.hold(ml, s, 0.1, tc.rc('mode', sw0), tc.vs());
            [s, o] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', sw0), tc.vs());
            tc.assertTrue(o.mode.armed);
            [s, ~] = tc.hold(ml, s, 0.01, tc.rc('arm', 1, 'mode', sw), tc.vs());
        end

        function s = armedInAir(tc, ml, sw, vs)
            % Armed, taken off in ANGLE (mid-stick collective), then the
            % mode switch at sw and the state vs, for 0.5 s.
            s = tc.armed(ml, tc.SwAngle);
            sw0 = tc.SwAngle;
            [s, o] = tc.hold(ml, s, 0.05, tc.rc('arm', 1, 'mode', sw0, 'thr', 0.5), tc.vs());
            tc.assertFalse(o.st.landed);
            [s, ~] = tc.hold(ml, s, 0.5, tc.rc('arm', 1, 'mode', sw, 'thr', 0.5), vs);
        end

        function [t, in] = randomInputs(~, T)
            % A scripted flight at 500 Hz that visits every mode and branch:
            % arming, takeoff, mode switch moves, an RC glitch and an RC loss
            % (FAILSAFE, no position then), validity drops (degradation to
            % ANGLE), the RTL switch, low then critical battery (LAND), a landing,
            % the kill switch, a refused arm, and four non-finite inputs.
            % The state is synthetic (consistent enough for the logic).
            rs = RandStream('mt19937ar', 'Seed', 1010);
            dt = 0.002;
            n = round(T/dt) + 1;
            t = (0:n - 1).'*dt;                        % exact k*dt (held inports pick the right sample)
            % Height: ground until 3 s, up to 5 m by 6 s, down from 30 to 0 at 36.
            h = 5*min(max((t - 3)/3, 0), 1) - 5*min(max((t - 30)/6, 0), 1);
            vz = -[diff(h); 0]/dt;
            walk = cumsum(filter(0.01, [1 -0.99], randn(rs, n, 2)), 1)*0.02;
            pxy = 12*tanh(walk) + [8*min(max((t - 6)/10, 0), 1), 0*t];
            pxy(h <= 0, :) = repmat(pxy(find(h > 0, 1), :), nnz(h <= 0), 1);
            vxy = [diff(pxy); 0 0]/dt;
            air = h > 0.05;
            eu = [0.1*sin(2*pi*0.3*t).*air, 0.1*cos(2*pi*0.2*t).*air, 2*tanh(cumsum(randn(rs, n, 1))*0.01)];
            q = zeros(n, 4);
            for k = 1:n
                q(k, :) = euler_to_quat(eu(k, 1), eu(k, 2), eu(k, 3)).';
            end
            rates = 0.05*randn(rs, n, 3).*air;
            acc = [0.3*randn(rs, n, 2).*air, -[diff(-vz); 0]/dt];
            acc(:, 3) = max(min(acc(:, 3), 3), -3);
            % Sticks: smooth random roll/pitch/yaw, scripted throttle.
            st = 0.6*tanh(filter(0.02, [1 -0.98], randn(rs, n, 3)));
            thr = 0*t;
            thr(t >= 3 & t < 6) = 0.8;
            thr(t >= 6 & t < 30) = 0.5 + 0.08*sin(2*pi*0.1*t(t >= 6 & t < 30));
            thr(t >= 30) = 0.05;
            arm = -ones(n, 1);
            arm(t >= 2 & t < 38) = 1;
            arm(t >= 39) = 1;                          % re-arm attempt...
            thr(t >= 38.5) = 0.3;                      % ...with the throttle up: refused
            mode = zeros(n, 1);                        % ALT_HOLD
            mode(t >= 8 & t < 11) = 1;                 % POS_HOLD
            mode(t >= 11 & t < 13) = -1;               % ACRO (slots [1 3 4] in test 9)
            mode(t >= 13 & t < 22) = 1;
            mode(t >= 23 & t < 25) = 0;                % moves: ends the RC-loss RTL
            mode(t >= 25) = 1;
            nav = -ones(n, 1);
            nav(t >= 9 & t < 10) = 1;                  % nav switch high: RTL
            valid = true(n, 1);
            valid(t >= 12 & t < 12.2) = false;         % glitch
            valid(t >= 20 & t < 21.5) = false;         % RC loss -> RTL
            ch = zeros(n, 16);
            ch(:, 1:7) = [st, thr, arm, mode, nav];
            ch(abs(t - 19) < dt/2, 2) = NaN;          % non-finite channel
            in.rc.t_us = uint64(round(t*1e6));
            in.rc.channels = ch;
            in.rc.rssi = 100*valid;
            in.rc.failsafe = false(n, 1);
            in.rc.valid = valid;
            in.vs.t_us = uint64(round(t*1e6));
            q(abs(t - 18) < dt/2, :) = NaN;           % non-finite state
            in.vs.q_nb = q;
            in.vs.rate_b = rates;
            in.vs.accel_n = acc;
            in.vs.vel_n = [vxy, vz];
            in.vs.pos_n = [pxy, -h];
            in.vs.att_valid = ~(t >= 17 & t < 17.2);
            in.vs.vel_valid = true(n, 1);
            in.vs.pos_valid = ~(t >= 14 & t < 16 | t >= 20.2 & t < 21.2);  % RC loss without position: FAILSAFE
            in.vs.alt_valid = ~(t >= 15 & t < 15.5);
            volts = 6*4.0*ones(n, 1);
            volts(t >= 25) = 6*3.45;                   % low battery -> RTL (once)
            volts(t >= 28) = 6*3.2;                    % critical -> LAND, lands at 36
            volts(abs(t - 26) < dt/2) = NaN;          % non-finite voltage
            in.batt.t_us = uint64(round(t*1e6));
            in.batt.voltage_v = volts;
            in.batt.current_a = NaN(n, 1);
            in.batt.valid = true(n, 1);
            in.demand.t_us = uint64(round(t*1e6));
            in.demand.torque_b = zeros(n, 3);
            in.demand.thrust = 0.15 + 0.02*randn(rs, n, 1).*air;
            in.demand.thrust(abs(t - 27) < dt/2) = NaN; % non-finite feedback
        end

        function [rc, vs, batt, dmd] = inputsAt(~, in, k)
            rc = struct('t_us', in.rc.t_us(k), 'channels', single(in.rc.channels(k, :).'), ...
                'rssi', uint8(in.rc.rssi(k)), 'failsafe', in.rc.failsafe(k), 'valid', in.rc.valid(k));
            vs = struct('t_us', in.vs.t_us(k), 'q_nb', single(in.vs.q_nb(k, :).'), ...
                'rate_b', single(in.vs.rate_b(k, :).'), 'accel_n', single(in.vs.accel_n(k, :).'), ...
                'vel_n', single(in.vs.vel_n(k, :).'), 'pos_n', single(in.vs.pos_n(k, :).'), ...
                'att_valid', in.vs.att_valid(k), 'vel_valid', in.vs.vel_valid(k), ...
                'pos_valid', in.vs.pos_valid(k), 'alt_valid', in.vs.alt_valid(k));
            batt = struct('t_us', in.batt.t_us(k), 'voltage_v', single(in.batt.voltage_v(k)), ...
                'current_a', single(in.batt.current_a(k)), 'valid', in.batt.valid(k));
            dmd = struct('t_us', in.demand.t_us(k), 'torque_b', single(in.demand.torque_b(k, :).'), ...
                'thrust', single(in.demand.thrust(k)));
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

        function exportVectors(~, outDir, in, out, ml)
            n = numel(in.rc.valid);
            streams = struct();
            streams.rc = in.rc;
            streams.vehicle_state = in.vs;
            streams.battery = in.batt;
            streams.demand_prev = in.demand;
            for f = fieldnames(out).'
                streams.(f{1}) = rmfield(out.(f{1}), 't');
            end
            vectors = streams;
            vectors.ml = ml;
            vectors.description = ['fsw_mode_logic back-to-back vectors: 40 s of scripted ' ...
                'inputs at 500 Hz. See README.md.'];
            save(fullfile(outDir, 'random.mat'), '-struct', 'vectors');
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
                fid = fopen(fullfile(outDir, sprintf('random_%s.csv', name{1})), 'w');
                fprintf(fid, '%s\n', strjoin(cols, ','));
                fprintf(fid, [strjoin(fmts, ','), '\n'], data.');
                fclose(fid);
            end
            fid = fopen(fullfile(outDir, 'random_ml_params.json'), 'w');
            fprintf(fid, '%s\n', jsonencode(structfun(@double, ml, 'UniformOutput', false), ...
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
                tc.Harness = build_mode_logic_harness(tc.HarnessDir);
            end
            sp = sensor_params('ideal', true);
            sp.imu.aaf_enable = true;                 % keep the filter delay (ICD-001)
            sp = sensor_params_derive(sp);
            v = tc.vehicle();
            pos = pos_ctrl_params();
            ml = mode_logic_params();
            useTruth = 1;
            batt = {};
            % Scripts: {t, field, value} from that time on (rcScript).
            arm = {0, 'arm', -1; 1, 'arm', 1};
            switch name
                case 'angle'
                    % Low hop in ANGLE: up, hover at mid-stick, down, cut.
                    % The pilot holds the stick that really hovers (sh).
                    T = 12.5;
                    h = double(ml.hover_thrust);
                    sh = 0.5 + (v.hover_tn - h)/(2*(1 - h));
                    ev = [arm; {0, 'mode', tc.SwAngle; 1.5, 'thr', 0.53; 2.0, 'thr', 0.40
                          2.8, 'thr', sh; 3.5, 'roll', 0.2; 4.0, 'roll', 0; 5.4, 'thr', 0.25
                          9.0, 'thr', 0}];
                case 'alt'
                    T = 20;
                    ev = [arm; {0, 'mode', tc.SwAlt; 2, 'thr', 0.8; 4, 'thr', 0.5
                          7, 'roll', 0.5; 8, 'roll', 0; 12, 'thr', 0}];
                case 'pos'
                    T = 18;
                    ev = [arm; {0, 'mode', tc.SwPos; 2, 'thr', 0.8; 4, 'thr', 0.5
                          6, 'pitch', 0.6; 8, 'pitch', 0; 14, 'yaw', 0.5; 16, 'yaw', 0}];
                case 'rtl'
                    T = 34;
                    ml.rtl_alt = single(8);
                    ev = [arm; {0, 'mode', tc.SwPos; 2, 'thr', 0.8; 4, 'thr', 0.5
                          5, 'pitch', 1; 7, 'pitch', 0; 10, 'valid', 0}];
                case {'engage_hte', 'engage_nohte'}
                    % hover_thrust parameters 20% low; the pilot knows the
                    % stick position that really hovers in ANGLE.
                    T = 19;
                    h = 0.8*v.hover_tn;
                    pos.hover_thrust = single(h);
                    ml.hover_thrust = single(h);
                    ml.hte_enable = single(strcmp(name, 'engage_hte'));
                    sh = 0.5 + (v.hover_tn - h)/(2*(1 - h));
                    ev = [arm; {0, 'mode', tc.SwAlt; 2, 'thr', 0.8; 4, 'thr', 0.5; 11, 'thr', sh
                          12, 'mode', tc.SwAngle; 14, 'mode', tc.SwAlt}];
                case 'acro_ground'
                    T = 5;
                    ml.mode_slots = uint8([1; 2; 4]);
                    ev = [arm; {0, 'mode', -1; 1.5, 'roll', 1; 2.5, 'roll', 0; 3.0, 'thr', 0.55
                          3.4, 'thr', 0.5; 4.0, 'roll', 0.3; 4.2, 'roll', 0}];
                case 'battery'
                    T = 22;
                    ev = [arm; {0, 'mode', tc.SwAlt; 2, 'thr', 0.8; 4, 'thr', 0.5; 14, 'thr', 0}];
                    batt = {6, 6*3.2};
                case 'mission_est'
                    T = 36;
                    ml.rtl_alt = single(6);
                    useTruth = 0;
                    ev = {0, 'arm', -1; 3, 'arm', 1; 0, 'mode', tc.SwAlt; 4, 'thr', 0.8; 6, 'thr', 0.5
                          8, 'mode', tc.SwPos; 9, 'pitch', 0.6; 11, 'pitch', 0; 15, 'nav', 1};
            end
            tt = (0:0.001:T).';
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(timeseries(tc.rcScript(tt, ev), tt), 'rc_in');
            ds = ds.addElement(timeseries(tc.battScript(tt, batt), tt), 'batt_in');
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
            in = in.setVariable('pos', pos);
            in = in.setVariable('pos_x0', pos_ctrl_state_init(pos));
            in = in.setVariable('ml', ml);
            in = in.setVariable('ml_x0', mode_logic_state_init(ml));
            in = in.setVariable('alloc', v.alloc);
            in = in.setVariable('alloc_x0', alloc_state_init(v.alloc));
            in = in.setVariable('act_delay_steps', 1);
            in = in.setVariable('use_truth', useTruth);
            in = in.setVariable('rc_period', 0.02);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(T, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);
            r.truth = tc.busToStruct(so.yout.get('plant_truth').Values);
            r.vs = tc.busToStruct(so.yout.get('vehicle_state').Values);
            r.est = tc.busToStruct(so.yout.get('est_state').Values);
            r.fm = tc.busToStruct(so.yout.get('flight_mode').Values);
            r.st = tc.busToStruct(so.yout.get('ml_status').Values);
            r.ml_pos = tc.busToStruct(so.yout.get('ml_pos_sp').Values);
            r.demand = tc.busToStruct(so.yout.get('demand').Values);
            r.cmd = tc.busToStruct(so.yout.get('actuator_cmd').Values);
            r.t = r.demand.t;
            r.truth.pos_n = interp1(r.truth.t, r.truth.pos_n, r.t, 'previous');
            r.truth.vel_n = interp1(r.truth.t, r.truth.vel_n, r.t, 'previous');
            r.truth.on_ground = interp1(r.truth.t, double(r.truth.on_ground), r.t, 'previous') > 0.5;
            r.q_true = interp1(r.truth.t, r.truth.q_nb, r.t, 'previous');
            r.truth.t = r.t;
            r.T = T;
            r.ml = ml;
            r.vehicle = v;
            tc.Runs(name) = r;
        end

        function x = rcScript(~, t, ev)
            % [channels(16) failsafe valid] at times t from {t0, field, value}
            % events (each holds until the next one for that field).
            idx = struct('roll', 1, 'pitch', 2, 'yaw', 3, 'thr', 4, 'arm', 5, 'mode', 6, ...
                'nav', 7, 'valid', 18);
            x = zeros(numel(t), 18);
            x(:, 5) = -1; x(:, 7) = -1; x(:, 18) = 1;
            [~, order] = sort(cell2mat(ev(:, 1)));
            for k = order.'
                x(t >= ev{k, 1} - 1e-9, idx.(ev{k, 2})) = ev{k, 3};
            end
        end

        function x = battScript(tc, t, ev)
            x = [6*tc.VCell*ones(numel(t), 1), ones(numel(t), 1)];
            for k = 1:2:numel(ev)
                x(t >= ev{k} - 1e-9, 1) = ev{k + 1};
            end
        end

        function v = vehicle(tc)
            % 7" quad placeholders on the ground at home, and the
            % allocation parameters that match them.
            veh = plant_params('7in');
            pp = propulsion_params('quad_x_7in');
            envp = environment_params();
            veh.pos0_n = [0; 0; 0];
            rho = isa_troposphere(envp.home.alt_msl_m, envp.isa, 0, envp.g);
            kt = pp.prop.kt*rho/pp.sim.rho_ref;
            n = pp.frame.num_motors;
            v.hover_tn = veh.mass*tc.G0/(n*kt*pp.prop.omega_max^2);
            v.alloc = alloc_params(pp);
            v.veh = veh;
            v.pp = pp;
            v.envp = envp;
        end

        function seq = modeSequence(~, m)
            m = double(m(:)).';
            seq = m([true, diff(m) ~= 0]);
        end

        function m = flightMetrics(tc, r)
            % Mode sequence, airmode while on the ground, height, landing
            % and disarm times (truth ground contact).
            % "On the ground" for the airmode check: inside a ground-contact
            % span, at least land_time_s + 0.2 s after it began (the land
            % detector's delay) and 0.5 s before it ends (lift-off follows
            % the throttle).
            og = r.truth.on_ground;
            core = false(size(og));
            d = diff([false; og; false]);
            a = find(d == 1);
            b = find(d == -1) - 1;
            for k = 1:numel(a)
                core(r.t >= r.t(a(k)) + double(r.ml.land_time_s) + 0.2 & r.t <= r.t(b(k)) - 0.5) = true;
            end
            ga = interp1(r.t, double(core), r.fm.t, 'previous', 'extrap') > 0.5;
            armed = r.fm.armed;
            touch = find(og & [false; ~og(1:end - 1)], 1, 'last');
            m.modes = tc.modeSequence(r.fm.mode);
            m.airmode_on_ground_steps = nnz(bitand(r.fm.flags, 32) ~= 0 & ga);
            m.max_height_m = max(-r.truth.pos_n(:, 3));
            m.takeoff_s = r.fm.t(find(bitand(r.fm.flags, 32) ~= 0, 1));
            m.disarmed_at_end = ~armed(end);
            m.touchdown_s = NaN; m.land_detect_after_touchdown_s = NaN; m.disarm_s = NaN;
            if ~isempty(touch)
                m.touchdown_s = r.t(touch);
                kl = find(r.st.landed & r.st.t > m.touchdown_s, 1);
                if ~isempty(kl)
                    m.land_detect_after_touchdown_s = r.st.t(kl) - m.touchdown_s;
                end
            end
            kd = find(armed, 1, 'last');
            if ~isempty(kd) && kd < numel(armed)
                m.disarm_s = r.fm.t(kd + 1);
                m.max_motor_cmd_after_disarm = max(r.cmd.motor(r.t > m.disarm_s + 0.01, :), [], 'all');
            else
                m.max_motor_cmd_after_disarm = NaN;
            end
        end

        function e = eulerTruth(~, r)
            n = numel(r.t);
            e = zeros(n, 3);
            for k = 1:n
                e(k, :) = dcm_to_euler(quat_to_dcm(r.q_true(k, :).')).';
            end
            e(:, 3) = unwrap(e(:, 3));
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
