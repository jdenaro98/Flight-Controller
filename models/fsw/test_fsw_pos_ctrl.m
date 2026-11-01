classdef test_fsw_pos_ctrl < matlab.unittest.TestCase
    %TEST_FSW_POS_CTRL Checks for fsw_pos_ctrl (position P + velocity PID).
    %   Tests 1 to 6 run pos_ctrl_step.m with scripted inputs. Test 7 runs
    %   the model against the .m (single and double) and writes back-to-back
    %   vectors to models/test-vectors/pos_ctrl/. Tests 8 to 16 fly the 7"
    %   quad placeholders (plant_params('7in'), propulsion_params('quad_x_7in'))
    %   in build_pos_ctrl_harness.m: plant + sensors + fsw_estimator +
    %   fsw_pos_ctrl + fsw_attitude_ctrl + fsw_rate_ctrl + fsw_allocation,
    %   starting in hover 50 m up, with truth VehicleState into the
    %   controllers (M2: the switch at the ICD-002 boundary). Test 18 flies
    %   a position step on fsw_estimator instead. Test 17 is the code
    %   generation check. Key numbers go to
    %   results/fsw_pos_ctrl_test_metrics.mat.
    %
    %   Run: run_fsw_pos_ctrl_tests  (also saves the results .mat)

    properties (Constant)
        G0 = 9.80665
        Z0 = -50            % m, start (and hold) altitude in N
        Flags = 15          % FlightMode.flags: rate, attitude, velocity and position control
        StepXY = 2          % m, horizontal position step
        StepZ = 1           % m, climb step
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
            load_system(fullfile(tc.FswDir, 'fsw_estimator.slx'));
            alloc_buses(alloc_params());
            load_system(fullfile(tc.FswDir, 'fsw_rate_ctrl.slx'));
            load_system(fullfile(tc.FswDir, 'fsw_allocation.slx'));
            load_system(fullfile(tc.FswDir, 'fsw_attitude_ctrl.slx'));
            load_system(fullfile(tc.FswDir, 'fsw_pos_ctrl.slx'));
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
            save(fullfile(resultsDir, 'fsw_pos_ctrl_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        %% Unit tests on pos_ctrl_step.m
        function t01_buses_and_params(tc)
            pos = pos_ctrl_params();
            for f = fieldnames(pos).'
                tc.verifyClass(pos.(f{1}), 'single', f{1});
            end
            tc.verifyGreaterThan(pos.hover_thrust, pos.thrust_min);
            tc.verifyLessThan(pos.hover_thrust, pos.thrust_max);
            tc.verifyLessThan(pos.tilt_max, single(pi/2));
            tc.verifyGreaterThan(min([pos.vel_max_xy pos.vel_max_up pos.vel_max_down pos.acc_max_xy]), single(0));
            % The ICD-003 bus matches the PositionSetpoint fields.
            b = evalin('base', 'PositionSetpoint');
            tc.verifyEqual({b.Elements.Name}, {'t_us', 'pos_n', 'vel_n', 'accel_n', 'yaw_rad', 'yaw_rate', 'hover_thrust'});
            tc.verifyEqual({b.Elements.DataType}, {'uint64', 'single', 'single', 'single', 'single', 'single', 'single'});
            % Model compiles, 50 Hz, single in and out.
            mdl = 'fsw_pos_ctrl';
            set_param(mdl, 'SimulationCommand', 'update');
            tc.verifyEqual(get_param(mdl, 'FixedStep'), '0.02');
            tc.verifyEqual(get_param([mdl '/att_sp'], 'OutDataTypeStr'), 'Bus: AttitudeSetpoint');
            st = evalin('base', 'PosCtrlState');
            types = {st.Elements.DataType};
            tc.verifyFalse(any(strcmp(types, 'double')), 'PosCtrlState has a double field');
        end

        function t02_hold(tc)
            % At the setpoint, at rest, tilted heading 2 rad: level at the
            % current heading, hover collective, no drift over 50 steps.
            pos = pos_ctrl_params();
            s = pos_ctrl_state_init(pos);
            q = euler_to_quat(0, 0, 2);
            for k = 1:50
                [s, out, st] = pos_ctrl_step(s, tc.sp([1; 2; -10], NaN(3, 1), NaN(3, 1), NaN, 0), ...
                    tc.vs(q, [1; 2; -10], [0; 0; 0], k), tc.mode(true, tc.Flags), pos);
            end
            tc.verifyEqual(double(out.q_nb_sp), euler_to_quat(0, 0, 2), 'AbsTol', 1e-5);
            tc.verifyEqual(out.thrust, pos.hover_thrust, 'AbsTol', single(1e-6));
            tc.verifyEqual(out.yaw_rate_ff, single(0));
            tc.verifyEqual(out.t_us, uint64(50*20000));
            tc.verifyTrue(st.active);
            tc.verifyEqual(st.pos_ctrl, true(3, 1));
            tc.verifyEqual(s.integ, single([0; 0; 0]));
            % Mode logic's hover estimate replaces the parameter when it is
            % within thrust_min..max; outside that range it is ignored.
            sp = tc.sp([1; 2; -10], NaN(3, 1), NaN(3, 1), NaN, 0);
            for h = [0.18 0.9 0.01]
                sp.hover_thrust = single(h);
                [~, out] = pos_ctrl_step(s, sp, tc.vs(q, [1; 2; -10], [0; 0; 0], 51), ...
                    tc.mode(true, tc.Flags), pos);
                expected = single(h);
                if h > pos.thrust_max || h < pos.thrust_min
                    expected = pos.hover_thrust;
                end
                tc.verifyEqual(out.thrust, expected, 'AbsTol', single(1e-6));
            end
        end

        function t03_attitude_construction(tc)
            pos = pos_ctrl_params();
            q0 = euler_to_quat(0, 0, 0);
            % Accelerate north: nose down. East: right wing down. Up: more thrust.
            cases = {[2; 0; 0], 'pitch', -1; [0; 2; 0], 'roll', 1; [0; 0; -2], 'thrust', 1};
            m = struct();
            for k = 1:size(cases, 1)
                [~, out] = pos_ctrl_step(pos_ctrl_state_init(pos), ...
                    tc.sp(NaN(3, 1), [0; 0; 0], cases{k, 1}, 0, 0), tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), ...
                    tc.mode(true, tc.Flags), pos);
                e = dcm_to_euler(quat_to_dcm(double(out.q_nb_sp)));
                a = norm(cases{k, 1});
                switch cases{k, 2}
                    case 'pitch'
                        tc.verifyEqual(e(2), -atan(a/tc.G0), 'AbsTol', 1e-5);
                        tc.verifyEqual(e(1), 0, 'AbsTol', 1e-6);
                    case 'roll'
                        tc.verifyEqual(e(1), atan(a/tc.G0), 'AbsTol', 1e-5);
                        tc.verifyEqual(e(2), 0, 'AbsTol', 1e-6);
                    case 'thrust'
                        tc.verifyEqual(double(out.thrust), double(pos.hover_thrust)*(tc.G0 + a)/tc.G0, 'RelTol', 1e-5);
                end
                if k < 3
                    tc.verifyEqual(double(out.thrust), double(pos.hover_thrust)*hypot(a, tc.G0)/tc.G0, 'RelTol', 1e-5);
                end
            end
            % Randomized: the setpoint's thrust axis is -f/|f| for the
            % limited acceleration, its ZYX yaw is yaw_rad, the tilt stays
            % within tilt_max and the collective within its limits.
            rs = RandStream('mt19937ar', 'Seed', 81);
            worst = struct('yaw_err', 0, 'tilt_over', -Inf, 'axis_err', 0);
            for k = 1:500
                acc = [8*randn(rs, 2, 1); 6*randn(rs)];
                yaw = pi*(2*rand(rs) - 1);
                [~, out, st] = pos_ctrl_step(pos_ctrl_state_init(pos), ...
                    tc.sp(NaN(3, 1), [0; 0; 0], acc, yaw, 0), tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), ...
                    tc.mode(true, tc.Flags), pos);
                R = quat_to_dcm(double(out.q_nb_sp));
                e = dcm_to_euler(R);
                f = double(st.acc_sp) - [0; 0; tc.G0];
                worst.yaw_err = max(worst.yaw_err, abs(angle(exp(1i*(e(3) - yaw)))));
                worst.tilt_over = max(worst.tilt_over, acos(R(3, 3)) - double(pos.tilt_max));
                worst.axis_err = max(worst.axis_err, norm(R(:, 3) + f/norm(f)));
                tc.verifyGreaterThanOrEqual(out.thrust, pos.thrust_min);
                tc.verifyLessThanOrEqual(out.thrust, pos.thrust_max);
            end
            m.random = worst;
            tc.verifyLessThan(worst.yaw_err, 1e-4);
            tc.verifyLessThan(worst.tilt_over, 1e-5);
            tc.verifyLessThan(worst.axis_err, 1e-5);
            % thrust_proj: the collective scales with the cosine between
            % the commanded and the current thrust axis.
            p2 = pos;
            p2.thrust_proj = single(1);
            q20 = euler_to_quat(deg2rad(20), 0, 0);
            [~, a] = pos_ctrl_step(pos_ctrl_state_init(pos), tc.sp(NaN(3, 1), [0; 0; 0], [0; 0; 0], 0, 0), ...
                tc.vs(q20, [0; 0; 0], [0; 0; 0], 1), tc.mode(true, tc.Flags), pos);
            [~, b] = pos_ctrl_step(pos_ctrl_state_init(p2), tc.sp(NaN(3, 1), [0; 0; 0], [0; 0; 0], 0, 0), ...
                tc.vs(q20, [0; 0; 0], [0; 0; 0], 1), tc.mode(true, tc.Flags), p2);
            tc.verifyEqual(double(b.thrust), double(a.thrust)*cosd(20), 'RelTol', 1e-5);
            tc.record('t03_attitude_construction', m);
        end

        function t04_limits_and_antiwindup(tc)
            pos = pos_ctrl_params();
            q0 = euler_to_quat(0, 0, 0);
            g = tc.G0;
            % Vertical first: a fast descent (little thrust) plus a big
            % sideways demand keeps the vertical part and shrinks the
            % horizontal part to tilt_max.
            [~, ~, st] = pos_ctrl_step(pos_ctrl_state_init(pos), ...
                tc.sp(NaN(3, 1), [0; 0; 0], [4; 3; 6], 0, 0), tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), ...
                tc.mode(true, tc.Flags), pos);
            tc.verifyEqual(double(st.acc_sp(3)), 6, 'AbsTol', 1e-5);
            tc.verifyEqual(double(st.tilt_rad), double(pos.tilt_max), 'AbsTol', 1e-5);
            tc.verifyEqual(st.acc_limited, [true; true; false]);
            % Horizontal direction kept.
            tc.verifyEqual(atan2(double(st.acc_sp(2)), double(st.acc_sp(1))), atan2(3, 4), 'AbsTol', 1e-5);
            % The collective clamps: a climb past thrust_max.
            [~, out, st] = pos_ctrl_step(pos_ctrl_state_init(pos), ...
                tc.sp(NaN(3, 1), [0; 0; 0], [0; 0; -100], 0, 0), tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), ...
                tc.mode(true, tc.Flags), pos);
            tc.verifyEqual(out.thrust, pos.thrust_max, 'AbsTol', single(1e-6));
            tc.verifyTrue(st.acc_limited(3));
            % ... and a dive below thrust_min.
            [~, out] = pos_ctrl_step(pos_ctrl_state_init(pos), ...
                tc.sp(NaN(3, 1), [0; 0; 0], [0; 0; 30], 0, 0), tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), ...
                tc.mode(true, tc.Flags), pos);
            tc.verifyEqual(out.thrust, pos.thrust_min, 'AbsTol', single(1e-6));
            % Near thrust_max the horizontal part shrinks so |f| fits.
            fz = -0.995*g*double(pos.thrust_max/pos.hover_thrust);
            [~, out, st] = pos_ctrl_step(pos_ctrl_state_init(pos), ...
                tc.sp(NaN(3, 1), [0; 0; 0], [5; 0; fz + g], 0, 0), tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), ...
                tc.mode(true, tc.Flags), pos);
            tc.verifyEqual(out.thrust, pos.thrust_max, 'RelTol', single(1e-5));
            tc.verifyLessThan(double(st.acc_sp(1)), 5);
            % Speed limits: horizontal norm, separate climb and descent.
            [~, ~, st] = pos_ctrl_step(pos_ctrl_state_init(pos), ...
                tc.sp([30; 40; -100], NaN(3, 1), NaN(3, 1), 0, 0), tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), ...
                tc.mode(true, tc.Flags), pos);
            tc.verifyEqual(double(st.vel_sp), [3; 4; -double(pos.vel_max_up)], 'AbsTol', 1e-5);
            tc.verifyEqual(st.vel_limited, true(3, 1));
            [~, ~, st] = pos_ctrl_step(pos_ctrl_state_init(pos), ...
                tc.sp([0; 0; 100], NaN(3, 1), NaN(3, 1), 0, 0), tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), ...
                tc.mode(true, tc.Flags), pos);
            tc.verifyEqual(double(st.vel_sp(3)), double(pos.vel_max_down), 'AbsTol', 1e-6);

            % Anti-windup: a limited axis whose error pushes further in
            % freezes; the other way it is free to unwind.
            s = pos_ctrl_state_init(pos);
            [s, ~, st] = pos_ctrl_step(s, tc.sp(NaN(3, 1), [5; 0; 0], NaN(3, 1), 0, 0), ...
                tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), tc.mode(true, tc.Flags), pos);
            tc.verifyEqual(st.frozen, [true; false; false]);
            tc.verifyEqual(s.integ, single([0; 0; 0]));
            s.integ = single([1; 0; 0]);
            [s, ~, st] = pos_ctrl_step(s, tc.sp(NaN(3, 1), [-0.1; 0; 0], [10; 0; 0], 0, 0), ...
                tc.vs(q0, [0; 0; 0], [0; 0; 0], 2), tc.mode(true, tc.Flags), pos);
            tc.verifyTrue(st.acc_limited(1));
            tc.verifyFalse(st.frozen(1));
            tc.verifyLessThan(s.integ(1), single(1));
            % Not limited: integrates ki*e*dt.
            s = pos_ctrl_state_init(pos);
            [s, ~, st] = pos_ctrl_step(s, tc.sp(NaN(3, 1), [0.1; 0; 0], NaN(3, 1), 0, 0), ...
                tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), tc.mode(true, tc.Flags), pos);
            tc.verifyFalse(any(st.frozen));
            tc.verifyEqual(s.integ(1), pos.vel_ki(1)*single(0.1)*pos.dt, 'RelTol', single(1e-6));
            % vel_aw = 0 integrates into the limit.
            p0 = pos;
            p0.vel_aw = single(0);
            [s, ~, st] = pos_ctrl_step(pos_ctrl_state_init(p0), tc.sp(NaN(3, 1), [5; 0; 0], NaN(3, 1), 0, 0), ...
                tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), tc.mode(true, tc.Flags), p0);
            tc.verifyFalse(st.frozen(1));
            tc.verifyGreaterThan(s.integ(1), single(0));
            % The integrator clamps at vel_i_limit.
            s = pos_ctrl_state_init(pos);
            s.initialized = true;
            s.integ = [pos.vel_i_limit(1) - single(1e-3); 0; 0];
            for k = 1:20
                s = pos_ctrl_step(s, tc.sp(NaN(3, 1), [0.1; 0; 0], NaN(3, 1), 0, 0), ...
                    tc.vs(q0, [0; 0; 0], [0; 0; 0], k), tc.mode(true, tc.Flags), pos);
            end
            tc.verifyEqual(s.integ(1), pos.vel_i_limit(1));
            % Integrators frozen (bit4): no change on any axis.
            s = pos_ctrl_state_init(pos);
            s.initialized = true;
            s.integ = single([0.1; -0.2; 0.3]);
            [s, ~, st] = pos_ctrl_step(s, tc.sp(NaN(3, 1), [0.5; 0.5; 0.5], NaN(3, 1), 0, 0), ...
                tc.vs(q0, [0; 0; 0], [0; 0; 0], 1), tc.mode(true, tc.Flags + 16), pos);
            tc.verifyEqual(s.integ, single([0.1; -0.2; 0.3]));
            tc.verifyEqual(st.frozen, true(3, 1));
        end

        function t05_setpoint_semantics_and_validity(tc)
            pos = pos_ctrl_params();
            q0 = euler_to_quat(0, 0, 0);
            p = [1; -2; -10];
            v = [0.5; 0.2; -0.1];
            vs = tc.vs(q0, p, v, 1);
            run = @(sp, vs) tc.stepOnce(pos, sp, vs, tc.Flags);
            % pos finite: P on the error plus the velocity feed-forward.
            [~, st] = run(tc.sp([2; -2; -11], [0.3; NaN; 0], NaN(3, 1), 0, 0), vs);
            tc.verifyEqual(double(st.vel_sp), double(pos.kp).*[1; 0; -1] + [0.3; 0; 0], 'AbsTol', 1e-6);
            tc.verifyEqual(st.pos_ctrl, true(3, 1));
            % pos NaN: vel_n is the setpoint (here x only).
            [~, st] = run(tc.sp([NaN; -2; -10], [1.5; NaN; NaN], NaN(3, 1), 0, 0), vs);
            tc.verifyEqual(double(st.vel_sp(1)), 1.5, 'AbsTol', 1e-6);
            tc.verifyEqual(st.pos_ctrl, [false; true; true]);
            % accel_n is a feed-forward on top, NaN = 0.
            [~, a] = run(tc.sp(p, NaN(3, 1), NaN(3, 1), 0, 0), tc.vs(q0, p, [0; 0; 0], 1));
            [~, b] = run(tc.sp(p, NaN(3, 1), [0.7; NaN; NaN], 0, 0), tc.vs(q0, p, [0; 0; 0], 1));
            tc.verifyEqual(double(b.acc_sp - a.acc_sp), [0.7; 0; 0], 'AbsTol', 1e-6);
            % Both NaN on an axis, or any Inf: skip the step and count.
            bad = {tc.sp([NaN; 0; 0], [NaN; 0; 0], NaN(3, 1), 0, 0), vs
                   tc.sp(p, [Inf; 0; 0], NaN(3, 1), 0, 0), vs
                   tc.sp(p, NaN(3, 1), NaN(3, 1), Inf, 0), vs
                   tc.sp(p, NaN(3, 1), NaN(3, 1), 0, 0), tc.vs(q0, [NaN; 0; 0], v, 1)
                   tc.sp(p, NaN(3, 1), NaN(3, 1), 0, 0), tc.vs([0; 0; 0; 0], p, v, 1)};
            s = pos_ctrl_state_init(pos);
            for k = 1:size(bad, 1)
                [s, out, st] = pos_ctrl_step(s, bad{k, 1}, bad{k, 2}, tc.mode(true, tc.Flags), pos);
                tc.verifyFalse(st.active);
                tc.verifyEqual(st.nonfinite_count, uint32(k));
                tc.verifyEqual(out.thrust, pos.hover_thrust);
                tc.verifyEqual(double(out.q_nb_sp([2 3])), [0; 0]);   % level
                tc.verifyTrue(all(isfinite(out.q_nb_sp)));
            end
            tc.verifyFalse(s.initialized);
            % Validity: no horizontal position -> velocity (feed-forward or
            % zero) and flagged; no horizontal velocity -> accel feed-forward
            % only, integrator frozen; no altitude -> vertical velocity.
            vsn = vs;
            vsn.pos_valid = false;
            [~, st] = run(tc.sp([5; 5; -10], [0.2; NaN; 0], NaN(3, 1), 0, 0), vsn);
            tc.verifyEqual(st.pos_ctrl, [false; false; true]);
            tc.verifyEqual(st.degraded, [true; true; false]);
            tc.verifyEqual(double(st.vel_sp(1:2)), [0.2; 0], 'AbsTol', 1e-6);
            vsn = vs;
            vsn.vel_valid = false;
            [~, st] = run(tc.sp(p, NaN(3, 1), [0.4; NaN; NaN], 0, 0), vsn);
            tc.verifyEqual(double(st.acc_sp(1:2)), [0.4; 0], 'AbsTol', 1e-6);
            tc.verifyEqual(st.frozen, [true; true; false]);
            tc.verifyEqual(st.degraded, [true; true; false]);
            vsn = vs;
            vsn.alt_valid = false;
            [~, st] = run(tc.sp([1; -2; -20], NaN(3, 1), NaN(3, 1), 0, 0), vsn);
            tc.verifyEqual(st.pos_ctrl, [true; true; false]);
            tc.verifyEqual(double(st.vel_sp(3)), 0, 'AbsTol', 1e-6);
            tc.verifyTrue(st.degraded(3));
        end

        function t06_gating_and_yaw(tc)
            pos = pos_ctrl_params();
            q = euler_to_quat(0.1, -0.1, 1.0);
            vs = tc.vs(q, [0; 0; -10], [0; 0; 0], 1);
            sp = tc.sp([3; 0; -10], NaN(3, 1), NaN(3, 1), 0.5, 0);
            % Disarmed, or velocity control off: state reset, level at the
            % current heading, zero collective.
            for md = {tc.mode(false, tc.Flags), tc.mode(true, 3)}
                s = pos_ctrl_state_init(pos);
                s.initialized = true;
                s.integ = single([1; 1; 1]);
                s.nonfinite_count = uint32(3);
                [s, out, st] = pos_ctrl_step(s, sp, vs, md{1}, pos);
                tc.verifyFalse(st.active);
                tc.verifyFalse(s.initialized);
                tc.verifyEqual(s.integ, single([0; 0; 0]));
                tc.verifyEqual(s.nonfinite_count, uint32(3));
                tc.verifyEqual(out.thrust, single(0));
                tc.verifyEqual(double(out.q_nb_sp), euler_to_quat(0, 0, 1.0), 'AbsTol', 1e-5);
            end
            % Position control off (bit3 clear): velocity only.
            [~, st] = tc.stepOnce(pos, tc.sp([3; 0; -10], [0.4; NaN; NaN], NaN(3, 1), 0.5, 0), vs, 7);
            tc.verifyEqual(st.pos_ctrl, false(3, 1));
            tc.verifyEqual(double(st.vel_sp), [0.4; 0; 0], 'AbsTol', 1e-6);
            % Yaw: NaN latches the current heading on the first step, then
            % integrates yaw_rate; yaw_rate is the feed-forward either way.
            s = pos_ctrl_state_init(pos);
            hold = tc.sp([0; 0; -10], NaN(3, 1), NaN(3, 1), NaN, 0.5);
            [s, out] = pos_ctrl_step(s, hold, vs, tc.mode(true, tc.Flags), pos);
            e = dcm_to_euler(quat_to_dcm(double(out.q_nb_sp)));
            tc.verifyEqual(e(3), 1.0 + 0.5*0.02, 'AbsTol', 1e-5);
            tc.verifyEqual(out.yaw_rate_ff, single(0.5));
            for k = 2:50
                [s, out] = pos_ctrl_step(s, hold, tc.vs(euler_to_quat(0, 0, -2), [0; 0; -10], [0; 0; 0], k), ...
                    tc.mode(true, tc.Flags), pos);
            end
            e = dcm_to_euler(quat_to_dcm(double(out.q_nb_sp)));
            tc.verifyEqual(e(3), 1.0 + 50*0.5*0.02, 'AbsTol', 1e-4);   % ignores the attitude now
            % A finite yaw_rad wins; going back to NaN re-latches.
            [s, out] = pos_ctrl_step(s, tc.sp([0; 0; -10], NaN(3, 1), NaN(3, 1), -0.3, 0), vs, ...
                tc.mode(true, tc.Flags), pos);
            e = dcm_to_euler(quat_to_dcm(double(out.q_nb_sp)));
            tc.verifyEqual(e(3), -0.3, 'AbsTol', 1e-5);
            [~, out] = pos_ctrl_step(s, tc.sp([0; 0; -10], NaN(3, 1), NaN(3, 1), NaN, 0), vs, ...
                tc.mode(true, tc.Flags), pos);
            e = dcm_to_euler(quat_to_dcm(double(out.q_nb_sp)));
            tc.verifyEqual(e(3), 1.0, 'AbsTol', 1e-4);
            % Heading wraps through +/-pi.
            s = pos_ctrl_state_init(pos);
            for k = 1:10
                [s, out] = pos_ctrl_step(s, tc.sp([0; 0; -10], NaN(3, 1), NaN(3, 1), NaN, 2), ...
                    tc.vs(euler_to_quat(0, 0, 3.1), [0; 0; -10], [0; 0; 0], k), tc.mode(true, tc.Flags), pos);
            end
            tc.verifyLessThan(abs(s.yaw_hold), single(pi));
            e = dcm_to_euler(quat_to_dcm(double(out.q_nb_sp)));
            tc.verifyEqual(angle(exp(1i*(e(3) - (3.1 + 0.4)))), 0, 'AbsTol', 1e-4);
        end

        function t07_model_back_to_back(tc)
            % 20 s of random inputs and mode changes through the model
            % (single), pos_ctrl_step in single and in double.
            [t, in] = tc.randomInputs(20);
            n = numel(t);
            posS = pos_ctrl_params();
            posD = tc.toDouble(posS);
            sS = pos_ctrl_state_init(posS);
            sD = pos_ctrl_state_init(posD);
            qS = zeros(n, 4); qD = zeros(n, 4); thS = zeros(n, 1); thD = zeros(n, 1);
            for k = 1:n
                [sp, vs, mode] = tc.inputsAt(in, k);
                [sS, oS] = pos_ctrl_step(sS, sp, vs, mode, posS);
                [sD, oD] = pos_ctrl_step(sD, sp, vs, mode, posD);
                qS(k, :) = oS.q_nb_sp; qD(k, :) = oD.q_nb_sp;
                thS(k) = oS.thrust; thD(k) = oD.thrust;
            end

            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.busTs('PositionSetpoint', in.sp, t), 'pos_sp');
            ds = ds.addElement(tc.busTs('VehicleState', in.vs, t), 'vehicle_state');
            ds = ds.addElement(tc.busTs('FlightMode', in.mode, t), 'flight_mode');
            sim_in = Simulink.SimulationInput('fsw_pos_ctrl');
            sim_in = sim_in.setVariable('pos', posS);
            sim_in = sim_in.setExternalInput(ds);
            sim_in = sim_in.setModelParameter('StopTime', num2str(t(end), 17));
            so = sim(sim_in);
            tc.assertEmpty(so.ErrorMessage);
            asp = tc.busToStruct(so.yout.get('att_sp').Values);
            status = tc.busToStruct(so.yout.get('status').Values);

            m = struct('samples', n, ...
                'model_vs_matlab_single_q_max', max(abs(asp.q_nb_sp - qS), [], 'all'), ...
                'model_vs_matlab_single_thrust_max', max(abs(asp.thrust - thS)), ...
                'single_vs_double_q_max', max(abs(qS - qD), [], 'all'), ...
                'single_vs_double_thrust_max', max(abs(thS - thD)), ...
                'acc_limited_frac', mean(any(status.acc_limited, 2)), ...
                'active_frac', mean(status.active), ...
                'nonfinite_count', double(status.nonfinite_count(end)));
            tc.record('t07_back_to_back', m);
            tc.verifyLessThan(m.model_vs_matlab_single_q_max, 1e-5);
            tc.verifyLessThan(m.model_vs_matlab_single_thrust_max, 1e-6);
            tc.verifyLessThan(m.single_vs_double_q_max, 1e-4);
            tc.verifyLessThan(m.single_vs_double_thrust_max, 1e-5);
            tc.verifyEqual(m.nonfinite_count, 3);

            % Back-to-back vectors for the Rust port
            outDir = fullfile(fileparts(tc.FswDir), 'test-vectors', 'pos_ctrl');
            if ~isfolder(outDir)
                mkdir(outDir);
            end
            tc.exportVectors(outDir, in, asp, status, posS);
            tc.verifyTrue(isfile(fullfile(outDir, 'random_att_sp.csv')));
        end

        %% Closed loop (harness)
        function t08_hover(tc)
            % 10 s position hold at the start point.
            r = tc.getRun('hover');
            k = r.t >= 1;
            e = r.truth.pos_n(k, :) - [0 0 tc.Z0];
            m = struct('max_xy_err_m', max(hypot(e(:, 1), e(:, 2))), ...
                'max_z_err_m', max(abs(e(:, 3))), ...
                'max_tilt_deg', rad2deg(max(r.status.tilt_rad(r.status.t >= 1))), ...
                'mean_thrust', mean(r.att.thrust(r.att.t >= 1)), ...
                'hover_tn', r.vehicle.hover_tn);
            tc.record('t08_hover', m);
            tc.verifyLessThan(m.max_xy_err_m, 0.02);
            tc.verifyLessThan(m.max_z_err_m, 0.05);
            tc.verifyLessThan(m.max_tilt_deg, 0.5);
        end

        function t09_position_steps(tc)
            r = tc.getRun('steps');
            m.x = tc.stepMetrics(r, 1, 2, tc.StepXY, 7);
            m.z = tc.stepMetrics(r, 3, 9, -tc.StepZ, 7);
            m.x.max_alt_dev_m = max(abs(r.truth.pos_n(r.t >= 2 & r.t < 9, 3) - tc.Z0));
            m.max_tilt_deg = rad2deg(max(r.status.tilt_rad));
            m.motor_sat_frac = mean(r.alloc.saturated(:, 1));
            tc.record('t09_position_steps', m);
            for ax = {'x', 'z'}
                tc.verifyLessThan(m.(ax{1}).overshoot, 0.10, ax{1});
                tc.verifyLessThan(m.(ax{1}).settle_5pct_s, 4, ax{1});
                tc.verifyLessThan(m.(ax{1}).final_err, 0.03, ax{1});
                tc.verifyLessThan(m.(ax{1}).cross_axis_m, 0.1, ax{1});
            end
            tc.verifyLessThan(m.x.max_alt_dev_m, 0.15);
        end

        function t10_diagonal(tc)
            % A long diagonal step: the speed limit is on the norm, and the
            % path is a straight line.
            r = tc.getRun('diagonal');
            p = r.truth.pos_n(:, 1:2);
            v = r.truth.vel_n(:, 1:2);
            d = [1 1]/sqrt(2);
            k = r.t >= 1;
            m = struct('max_speed_mps', max(hypot(v(k, 1), v(k, 2))), ...
                'max_cross_track_m', max(abs(p(k, :)*[d(2); -d(1)])), ...
                'final_err_m', norm(p(end, :) - [6 6]), ...
                'max_tilt_deg', rad2deg(max(r.status.tilt_rad)));
            tc.record('t10_diagonal', m);
            pos = pos_ctrl_params();
            tc.verifyLessThan(m.max_speed_mps, 1.05*double(pos.vel_max_xy));
            tc.verifyGreaterThan(m.max_speed_mps, 0.9*double(pos.vel_max_xy));
            tc.verifyLessThan(m.max_cross_track_m, 0.05);
            tc.verifyLessThan(m.final_err_m, 0.1);
        end

        function t11_velocity_step(tc)
            % Velocity mode (pos_n x, y NaN): a 2 m/s step north.
            r = tc.getRun('vel_step');
            A = 2;
            k = r.t >= 1;
            tt = r.t(k) - 1;
            y = r.truth.vel_n(k, 1);
            out = find(abs(y - A) > 0.05*A, 1, 'last');
            m = struct('rise_s', tt(find(y >= 0.9*A, 1)) - tt(find(y >= 0.1*A, 1)), ...
                'overshoot', max(y)/A - 1, 'settle_5pct_s', tt(min(out + 1, numel(tt))), ...
                'final_err', abs(mean(y(tt > 4)) - A)/A, ...
                'max_cross_mps', max(abs(r.truth.vel_n(k, 2))), ...
                'max_alt_dev_m', max(abs(r.truth.pos_n(k, 3) - tc.Z0)));
            tc.record('t11_velocity_step', m);
            tc.verifyLessThan(m.overshoot, 0.15);
            tc.verifyLessThan(m.settle_5pct_s, 2);
            tc.verifyLessThan(m.final_err, 0.02);
            tc.verifyLessThan(m.max_alt_dev_m, 0.15);
        end

        function t12_velocity_loop_margins(tc)
            m = struct();
            names = {'xy', 'z'};
            for a = 1:2
                r = tc.getRun(['sweep_' names{a}]);
                m.(names{a}) = tc.loopResponse(r, 2*a - 1);
            end
            tc.record('t12_margins', m);
            for a = 1:2
                ax = names{a};
                tc.verifyGreaterThanOrEqual(m.(ax).phase_margin_deg, 45, ax);
                tc.verifyGreaterThanOrEqual(m.(ax).gain_margin_db, 6, ax);
                % 3-5x below the attitude loop (3.26 Hz crossover).
                tc.verifyGreaterThanOrEqual(m.(ax).crossover_hz, 0.5, ax);
                tc.verifyLessThanOrEqual(m.(ax).crossover_hz, 1.1, ax);
            end
        end

        function t13_hover_thrust_error(tc)
            % pos.hover_thrust 20% high and 20% low: the vertical integrator
            % takes it out.
            m = struct();
            for name = {'hover_hi', 'hover_lo'}
                r = tc.getRun(name{1});
                k = r.t >= 0.1;
                dz = r.truth.pos_n(k, 3) - tc.Z0;
                tt = r.t(k);
                out = find(abs(dz) > 0.05, 1, 'last');
                m.(name{1}) = struct('max_alt_err_m', max(abs(dz)), ...
                    'final_alt_err_m', abs(dz(end)), ...
                    'settle_5cm_s', tt(min(out + 1, numel(tt))), ...
                    'final_integ_z', r.status.integ(end, 3));
            end
            tc.record('t13_hover_thrust_error', m);
            for name = {'hover_hi', 'hover_lo'}
                tc.verifyLessThan(m.(name{1}).max_alt_err_m, 0.5, name{1});
                tc.verifyLessThan(m.(name{1}).final_alt_err_m, 0.03, name{1});
            end
            % Too much collective needs a downward (positive) correction.
            tc.verifyGreaterThan(m.hover_hi.final_integ_z, 0);
            tc.verifyLessThan(m.hover_lo.final_integ_z, 0);
        end

        function t14_windup(tc)
            % A 15 m step: speed-limited, acceleration-limited at the start.
            % With anti-windup off the integrator charges up during the
            % limited stretch and the position overshoots.
            m = struct();
            for name = {'windup', 'windup_noaw'}
                r = tc.getRun(name{1});
                x = r.truth.pos_n(:, 1);
                k = r.t >= 1;
                tt = r.t(k) - 1;
                out = find(abs(x(k) - 15) > 0.05*15, 1, 'last');
                m.(name{1}) = struct('overshoot_m', max(x) - 15, ...
                    'max_speed_mps', max(r.truth.vel_n(:, 1)), ...
                    'settle_5pct_s', tt(min(out + 1, numel(tt))), ...
                    'max_integ_x', max(r.status.integ(:, 1)), ...
                    'acc_limited_frac', mean(r.status.acc_limited(:, 1)));
            end
            tc.record('t14_windup', m);
            tc.verifyLessThan(m.windup.overshoot_m, 0.3);
            tc.verifyLessThan(m.windup.max_speed_mps, 1.05*5);
            tc.verifyLessThan(m.windup.overshoot_m, m.windup_noaw.overshoot_m);
            tc.verifyLessThan(m.windup.max_integ_x, m.windup_noaw.max_integ_x);
        end

        function t15_wind(tc)
            % 5 m/s north wind plus light Dryden turbulence, from t = 0 with
            % the vehicle at rest: the drag hits as a step.
            r = tc.getRun('wind');
            e = r.truth.pos_n - [0 0 tc.Z0];
            exy = hypot(e(:, 1), e(:, 2));
            k = r.t >= 8;
            m = struct('max_xy_err_m', max(exy), 'max_xy_err_after_8s_m', max(exy(k)), ...
                'rms_xy_err_after_8s_m', sqrt(mean(exy(k).^2)), ...
                'max_z_err_after_8s_m', max(abs(e(k, 3))), ...
                'final_integ_x', r.status.integ(end, 1), ...
                'mean_tilt_deg', rad2deg(mean(r.status.tilt_rad(r.status.t >= 8))));
            tc.record('t15_wind', m);
            tc.verifyLessThan(m.max_xy_err_m, 1.5);
            tc.verifyLessThan(m.max_xy_err_after_8s_m, 0.5);
            tc.verifyLessThan(m.max_z_err_after_8s_m, 0.3);
        end

        function t16_yaw_while_translating(tc)
            % 2 m/s east (velocity mode). Heading held 1-3 s, turned at
            % 0.5 rad/s for 3-6 s, then a heading setpoint of 0.5 rad.
            r = tc.getRun('yaw');
            e = tc.eulerTruth(r);
            psi = unwrap(e(:, 3));
            psi0 = psi(find(r.t >= 1, 1));
            kHold = r.t >= 1 & r.t < 3;
            kTurn = r.t >= 3.5 & r.t < 6;
            kv = r.t >= 3 & r.t < 7;
            [~, i6] = min(abs(r.t - 6.2));
            m = struct('hold_drift_deg', rad2deg(max(abs(psi(kHold) - psi0))), ...
                'turn_rate', mean(diff(psi(kTurn))./diff(r.t(kTurn))), ...
                'heading_after_turn_err_deg', rad2deg(abs(psi(i6) - (psi0 + 1.5))), ...
                'final_heading_err_deg', rad2deg(abs(angle(exp(1i*(psi(end) - 0.5))))), ...
                'max_vel_err_mps', max(hypot(r.truth.vel_n(kv, 1), r.truth.vel_n(kv, 2) - 2)), ...
                'max_alt_dev_m', max(abs(r.truth.pos_n(r.t >= 1, 3) - tc.Z0)));
            tc.record('t16_yaw', m);
            tc.verifyLessThan(m.hold_drift_deg, 1);
            tc.verifyEqual(m.turn_rate, 0.5, 'RelTol', 0.05);
            tc.verifyLessThan(m.heading_after_turn_err_deg, 5);
            tc.verifyLessThan(m.final_heading_err_deg, 1);
            tc.verifyLessThan(m.max_vel_err_mps, 0.2);
            tc.verifyLessThan(m.max_alt_dev_m, 0.15);
        end

        function t17_codegen(tc)
            gen = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            cfg = Simulink.fileGenControl('getConfig');
            Simulink.fileGenControl('set', 'CodeGenFolder', gen, 'CacheFolder', gen);
            cleanup = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg));
            tc.assumeTrue(logical(license('test', 'Real-Time_Workshop')), ...
                'Simulink Coder not licensed: code generation check skipped');
            ok = true;
            msg = '';
            mdl = 'fsw_pos_ctrl';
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
            tc.record('t17_codegen', m);
            tc.verifyTrue(m.codegen_ok, msg);
            tc.verifyEqual(m.double_tokens, 0);
        end

        function t18_step_on_estimate(tc)
            % The horizontal step with fsw_estimator in the loop (M3 preview).
            r = tc.getRun('step_est');
            sm = tc.stepMetrics(r, 1, 1, tc.StepXY, 7);
            k = r.t >= 1;
            m = sm;
            % Estimate vs truth, the estimate's altitude being relative to the start.
            m.max_est_pos_err_m = max(vecnorm(r.est.pos_n(k, :) - (r.truth.pos_n(k, :) - [0 0 tc.Z0]), 2, 2));
            m.final_true_x_m = r.truth.pos_n(end, 1);
            tc.record('t18_step_on_estimate', m);
            tc.verifyLessThan(abs(m.final_true_x_m - tc.StepXY), 0.2);
            tc.verifyLessThan(m.overshoot, 0.2);
            tc.verifyLessThan(m.cross_axis_m, 0.3);
        end
    end

    methods
        %% Unit-test helpers
        function v = sp(~, p, vel, acc, yaw, yaw_rate)
            v = struct('t_us', uint64(0), 'pos_n', single(p(:)), 'vel_n', single(vel(:)), ...
                'accel_n', single(acc(:)), 'yaw_rad', single(yaw), 'yaw_rate', single(yaw_rate), ...
                'hover_thrust', single(NaN));
        end

        function v = vs(~, q, p, vel, k)
            v = struct('t_us', uint64(k*20000), 'q_nb', single(q(:)), 'pos_n', single(p(:)), ...
                'vel_n', single(vel(:)), 'accel_n', single([0; 0; 0]), 'pos_valid', true, ...
                'vel_valid', true, 'alt_valid', true);
        end

        function v = mode(~, armed, flags)
            v = struct('t_us', uint64(0), 'mode', uint8(4), 'armed', armed, ...
                'flags', uint16(flags), 'failsafe_reason', uint8(0));
        end

        function [out, st] = stepOnce(tc, pos, sp, vs, flags)
            [~, out, st] = pos_ctrl_step(pos_ctrl_state_init(pos), sp, vs, tc.mode(true, flags), pos);
        end

        function [t, in] = randomInputs(~, T)
            % Wandering state, setpoint steps every 1 s with NaN axes,
            % feed-forwards, yaw holds and yaw steps, validity drops, mode
            % changes, and three bad inputs. 50 Hz, reproducible.
            rs = RandStream('mt19937ar', 'Seed', 83);
            t = (0:0.02:T).';
            n = numel(t);
            walk = cumsum(randn(rs, n, 9), 1)*0.05;
            p = [tanh(walk(:, 1:2)), -10 + 0.5*tanh(walk(:, 3))];
            v = 0.5*tanh(walk(:, 4:6));
            a = 2*tanh(walk(:, 7:9));
            eu = [0.3*sin(2*pi*0.2*t), 0.3*cos(2*pi*0.15*t), 3*tanh(cumsum(randn(rs, n, 1))*0.05)];
            q = zeros(n, 4);
            for k = 1:n
                q(k, :) = euler_to_quat(eu(k, 1), eu(k, 2), eu(k, 3)).';
            end
            nStep = ceil(n/50);
            pSp = repelem([2*(rand(rs, nStep, 2) - 0.5), -10 - (rand(rs, nStep, 1) - 0.5)], 50, 1);
            pSp = pSp(1:n, :);
            nanPos = repelem(rand(rs, nStep, 3) < 0.25, 50, 1);
            nanPos = nanPos(1:n, :);
            pSp(nanPos) = NaN;
            vSp = repelem(rand(rs, nStep, 3) - 0.5, 50, 1);
            vSp = vSp(1:n, :);
            nanVel = repelem(rand(rs, nStep, 3) < 0.4, 50, 1);
            vSp(nanVel(1:n, :) & ~nanPos) = NaN;
            aSp = sin(2*pi*[0.3 0.4 0.2].*t);
            aSp(t >= 4 & t < 6, :) = NaN;
            aSp(t >= 9 & t < 10, 1:2) = 20;          % big accelerations: tilt and thrust limits
            aSp(t >= 9 & t < 10, 3) = -30;
            yaw = repelem(pi*(2*rand(rs, nStep, 1) - 1), 50, 1);
            yaw = yaw(1:n);
            yaw(t >= 2 & t < 5 | t >= 12 & t < 15) = NaN;
            yawRate = 0.5*sin(2*pi*0.25*t);
            % Bad inputs: an axis with pos and vel both NaN, an Inf, a NaN state.
            pSp(t >= 7 & t < 7.01, 2) = NaN; vSp(t >= 7 & t < 7.01, 2) = NaN;
            vSp(t >= 8 & t < 8.01, 1) = Inf;
            p(t >= 11 & t < 11.01, 3) = NaN;
            in.sp.t_us = uint64(round(t*1e6));
            in.sp.pos_n = pSp; in.sp.vel_n = vSp; in.sp.accel_n = aSp;
            in.sp.yaw_rad = yaw; in.sp.yaw_rate = yawRate;
            % Mode logic's hover estimate: not given, then a usable value,
            % then one outside thrust_min..max (falls back to the parameter).
            hov = NaN(n, 1);
            hov(t >= 15 & t < 18) = 0.17;
            hov(t >= 18 & t < 19) = 0.9;
            in.sp.hover_thrust = hov;
            in.vs.t_us = uint64(round(t*1e6));
            in.vs.q_nb = q; in.vs.pos_n = p; in.vs.vel_n = v; in.vs.accel_n = a;
            in.vs.pos_valid = ~(t >= 13 & t < 14);
            in.vs.vel_valid = ~(t >= 13.5 & t < 14.5);
            in.vs.alt_valid = ~(t >= 16 & t < 16.5);
            armed = ~(t >= 3 & t < 3.5);
            flags = 15*ones(n, 1);
            flags(t >= 5.5 & t < 6) = 3;             % velocity control off
            flags(t >= 6.5 & t < 7) = 7;             % position control off
            flags(t >= 10 & t < 11) = 31;            % integrators frozen
            in.mode.t_us = uint64(round(t*1e6));
            in.mode.mode = 4*ones(n, 1);
            in.mode.armed = armed;
            in.mode.flags = flags;
            in.mode.failsafe_reason = zeros(n, 1);
        end

        function [sp, vs, mode] = inputsAt(~, in, k)
            sp = struct('t_us', in.sp.t_us(k), 'pos_n', single(in.sp.pos_n(k, :).'), ...
                'vel_n', single(in.sp.vel_n(k, :).'), 'accel_n', single(in.sp.accel_n(k, :).'), ...
                'yaw_rad', single(in.sp.yaw_rad(k)), 'yaw_rate', single(in.sp.yaw_rate(k)), ...
                'hover_thrust', single(in.sp.hover_thrust(k)));
            vs = struct('t_us', in.vs.t_us(k), 'q_nb', single(in.vs.q_nb(k, :).'), ...
                'pos_n', single(in.vs.pos_n(k, :).'), 'vel_n', single(in.vs.vel_n(k, :).'), ...
                'accel_n', single(in.vs.accel_n(k, :).'), 'pos_valid', in.vs.pos_valid(k), ...
                'vel_valid', in.vs.vel_valid(k), 'alt_valid', in.vs.alt_valid(k));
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

        function exportVectors(~, outDir, in, asp, status, pos)
            n = numel(in.sp.yaw_rad);
            streams = struct();
            streams.pos_sp = in.sp;
            streams.vehicle_state = in.vs;
            streams.flight_mode = in.mode;
            streams.att_sp = rmfield(asp, 't');
            streams.status = rmfield(status, 't');
            vectors = streams;
            vectors.pos = pos;
            vectors.description = ['fsw_pos_ctrl back-to-back vectors: 20 s of random ' ...
                'inputs at 50 Hz. See README.md.'];
            save(fullfile(outDir, 'random.mat'), '-struct', 'vectors');
            for name = fieldnames(streams).'
                s = streams.(name{1});
                cols = {}; fmts = {}; data = zeros(n, 0);
                for f = fieldnames(s).'
                    v = s.(f{1});
                    a = double(v);
                    if isinteger(v) || islogical(v) || any(strcmp(f{1}, {'mode', 'armed', 'flags', ...
                            'failsafe_reason', 'pos_valid', 'vel_valid', 'alt_valid', 'pos_ctrl', ...
                            'vel_limited', 'acc_limited', 'frozen', 'degraded', 'active', ...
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
            fid = fopen(fullfile(outDir, 'random_pos_params.json'), 'w');
            fprintf(fid, '%s\n', jsonencode(structfun(@double, pos, 'UniformOutput', false), ...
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
                tc.Harness = build_pos_ctrl_harness(tc.HarnessDir);
            end
            sp = sensor_params('ideal', true);
            sp.imu.aaf_enable = true;                 % keep the filter delay (ICD-001)
            sp = sensor_params_derive(sp);
            v = tc.vehicle();
            pos = pos_ctrl_params();
            useTruth = 1;
            hold = [0 0 tc.Z0];
            switch name
                case 'hover'
                    T = 11; pilot = @(t) tc.profile(t, hold);
                case 'steps'
                    T = 16; pilot = @(t) tc.profile(t, hold + [tc.StepXY*(t >= 2), 0*t, -tc.StepZ*(t >= 9)]);
                case 'diagonal'
                    T = 8; pilot = @(t) tc.profile(t, hold + [6 6 0].*(t >= 1));
                case 'vel_step'
                    T = 6; pilot = @(t) tc.profile(t, [NaN NaN tc.Z0], [2*(t >= 1), 0*t, NaN + 0*t]);
                case {'sweep_xy', 'sweep_z'}
                    a = 1 + 2*strcmp(name, 'sweep_z');
                    T = 9; pilot = @(t) tc.sweepProfile(t, a);
                case 'hover_hi'
                    T = 10; pilot = @(t) tc.profile(t, hold); pos.hover_thrust = 1.2*pos.hover_thrust;
                case 'hover_lo'
                    T = 10; pilot = @(t) tc.profile(t, hold); pos.hover_thrust = 0.8*pos.hover_thrust;
                case {'windup', 'windup_noaw'}
                    T = 10; pilot = @(t) tc.profile(t, hold + [15*(t >= 1), 0*t, 0*t]);
                    pos.vel_aw = single(strcmp(name, 'windup'));
                case 'wind'
                    T = 20; pilot = @(t) tc.profile(t, hold);
                    v.envp.wind.mean_n = [5; 0; 0];
                    v.envp.turb.enable = true;
                case 'yaw'
                    T = 9; pilot = @(t) tc.yawProfile(t);
                case 'step_est'
                    % The estimate's altitude starts at 0 (ICD-002): hold that.
                    T = 8; pilot = @(t) tc.profile(t, [tc.StepXY*(t >= 1), 0*t, 0*t]);
                    useTruth = 0;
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
            in = in.setVariable('pos', pos);
            in = in.setVariable('pos_x0', pos_ctrl_state_init(pos));
            in = in.setVariable('alloc', v.alloc);
            in = in.setVariable('alloc_x0', alloc_state_init(v.alloc));
            in = in.setVariable('act_delay_steps', 1);
            in = in.setVariable('use_truth', useTruth);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(T, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);
            r.truth = tc.busToStruct(so.yout.get('plant_truth').Values);
            r.vs = tc.busToStruct(so.yout.get('vehicle_state').Values);
            r.est = tc.busToStruct(so.yout.get('est_state').Values);
            r.att = tc.busToStruct(so.yout.get('att_sp').Values);
            r.demand = tc.busToStruct(so.yout.get('demand').Values);
            r.status = tc.busToStruct(so.yout.get('pos_status').Values);
            r.alloc = tc.busToStruct(so.yout.get('alloc_status').Values);
            r.t = r.demand.t;
            r.pilot = pilot(r.t);
            r.pilot_50 = pilot(r.status.t);
            % Truth sampled at the 1 kHz FSW steps
            r.truth.pos_n = interp1(r.truth.t, r.truth.pos_n, r.t, 'previous');
            r.truth.vel_n = interp1(r.truth.t, r.truth.vel_n, r.t, 'previous');
            r.q_true = interp1(r.truth.t, r.truth.q_nb, r.t, 'previous');
            r.truth.t = r.t;
            r.T = T;
            r.vehicle = v;
            tc.Runs(name) = r;
        end

        function v = vehicle(tc)
            % 7" quad placeholders hovering 50 m up, and the allocation
            % parameters that match them (same as test_fsw_attitude_ctrl).
            veh = plant_params('7in');
            pp = propulsion_params('quad_x_7in');
            envp = environment_params();
            veh.pos0_n = [0; 0; tc.Z0];
            rho = isa_troposphere(envp.home.alt_msl_m - tc.Z0, envp.isa, 0, envp.g);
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

        % Pilot vector: [pos_n(3) vel_n(3) accel_n(3) yaw_rad yaw_rate armed flags]
        function p = profile(tc, t, pos, vel, acc)
            % Position (and optional velocity/acceleration) setpoints, NaN
            % where not given; heading held (yaw_rad NaN, yaw_rate 0).
            n = numel(t);
            if nargin < 4
                vel = NaN(n, 3);
            end
            if nargin < 5
                acc = NaN(n, 3);
            end
            p = [pos.*ones(n, 3), vel.*ones(n, 3), acc.*ones(n, 3), NaN(n, 1), zeros(n, 1), ...
                ones(n, 1), tc.Flags*ones(n, 1)];
        end

        function p = sweepProfile(tc, t, axis)
            % Velocity mode, zero velocity setpoint, multisine acceleration
            % feed-forward on one axis from 1 s: Schroeder phases,
            % frequencies on the 0.125 Hz grid of the 8 s analysis window.
            p = tc.profile(t, [NaN NaN NaN], [0 0 0]);
            [f, amp] = tc.sweepFreqs();
            nf = numel(f);
            ph = -pi*(1:nf).*((1:nf) - 1)/nf;
            on = t >= 1;
            p(:, 6 + axis) = 0;
            p(on, 6 + axis) = sin(2*pi*(t(on) - 1)*f + ph)*amp(:);
        end

        function [f, amp] = sweepFreqs(~)
            f = [0.125 0.25 0.375 0.5 0.625 0.75 0.875 1 1.25 1.5 2 2.5 3 4 5 6 8];
            amp = 0.08*ones(size(f));                % m/s^2 each
        end

        function p = yawProfile(tc, t)
            p = tc.profile(t, [NaN NaN tc.Z0], [0*t, 2*(t >= 1), NaN + 0*t]);
            p(:, 11) = 0.5*(t >= 3 & t < 6);
            p(t >= 6.5, 10) = 0.5;
        end

        function e = eulerTruth(~, r)
            n = numel(r.t);
            e = zeros(n, 3);
            for k = 1:n
                e(k, :) = dcm_to_euler(quat_to_dcm(r.q_true(k, :).')).';
            end
        end

        function sm = stepMetrics(~, r, a, t0, A, hold)
            % Step of A on N axis a at t0, analysed for `hold` s.
            k = r.t >= t0 & r.t < t0 + hold;
            tt = r.t(k) - t0;
            k0 = find(k, 1) - 1;
            y = (r.truth.pos_n(k, a) - r.truth.pos_n(k0, a))/A;
            out = find(abs(y - 1) > 0.05, 1, 'last');
            other = setdiff(1:3, a);
            sm = struct('rise_s', tt(find(y >= 0.9, 1)) - tt(find(y >= 0.1, 1)), ...
                't90_s', tt(find(y >= 0.9, 1)), 'overshoot', max(y) - 1, ...
                'settle_5pct_s', tt(min(out + 1, numel(tt))), ...
                'final_err', abs(y(end) - 1), ...
                'cross_axis_m', max(abs(r.truth.pos_n(k, other) - r.truth.pos_n(k0, other)), [], 'all'));
        end

        function lr = loopResponse(tc, r, a)
            % Break the loop at the acceleration setpoint: the plant sees
            % u_p = u_c + inj (status.acc_sp, injection via accel_n), and
            % u_c = -L*u_p at each injected frequency. 50 Hz samples.
            [f, ~] = tc.sweepFreqs();
            ts = r.status.t;
            k = ts >= 1 - 1e-9 & ts < 9 - 1e-9;      % 8 s = whole periods of every f
            up = r.status.acc_sp(k, a);
            inj = r.pilot_50(k, 6 + a);
            uc = up - inj;
            tt = ts(k);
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
                'acc_limited_frac', mean(any(r.status.acc_limited(k, :), 2)));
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
