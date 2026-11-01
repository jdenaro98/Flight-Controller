classdef test_plant_propulsion < matlab.unittest.TestCase
    %TEST_PLANT_PROPULSION Checks for plant_propulsion.slx, alone and driving plant_6dof.
    %   Tests 1-6 drive plant_propulsion with constant ActuatorCommand/EnvState
    %   inputs and check closed-form answers. Tests 7-8 build a small harness
    %   (plant_propulsion -> plant_6dof, as Model blocks) in a temporary folder
    %   and fly it open loop. Key numbers are collected in Metrics and saved to
    %   results/plant_propulsion_test_metrics.mat (not tracked by git).
    %
    %   Run: results = runtests('test_plant_propulsion')
    %   or   run_plant_propulsion_tests  (also saves the results .mat)

    properties (Constant)
        Model = 'plant_propulsion'
        Harness = 'harness_propulsion_6dof'
        G0 = 9.80665
    end

    properties
        Metrics     % containers.Map shared by all test methods (handle)
        PlantDir
        HarnessDir
    end

    methods (TestClassSetup)
        function loadModel(tc)
            tc.PlantDir = fileparts(mfilename('fullpath'));
            addpath(fileparts(tc.PlantDir));
            setup_model_paths();
            define_buses();
            load_system(fullfile(tc.PlantDir, [tc.Model '.slx']));
            tc.Metrics = containers.Map();
            % The harness for tests 7-8 is saved here, not in the repo.
            tc.HarnessDir = tc.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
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
            resultsDir = fullfile(tc.PlantDir, 'results');
            if ~isfolder(resultsDir)
                mkdir(resultsDir);
            end
            save(fullfile(resultsDir, 'plant_propulsion_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        function t1_disarmed_spins_down(tc)
            pp = propulsion_params();
            u = [0.8*ones(4, 1); zeros(4, 1)];
            pp.sim.omega0 = tc.omegaSteady(pp, u, 4);
            out = tc.simulate(pp, 1, tc.cmd(u, 4, false));

            w = out.motor.omega.Data;
            t = out.motor.omega.Time;
            iTau = find(abs(t - pp.prop.tau_motor) < 1e-9);
            ratioAtTau = w(iTau, 1)/w(1, 1);
            F = out.wrench.force_b.Data(end, :).';
            M = out.wrench.moment_b.Data(end, :).';
            tc.record('t1_disarmed', struct('omega0', w(1, 1), ...
                'omega_end_max', max(w(end, :)), 'ratio_at_tau', ratioAtTau, ...
                'force_end', F, 'moment_end', M));

            tc.verifyEqual(ratioAtTau, exp(-1), 'RelTol', 1e-6);
            tc.verifyLessThan(max(w(end, :)), 1e-9);
            tc.verifyGreaterThanOrEqual(min(w(:)), 0);
            tc.verifyLessThan(norm([F; M]), 1e-12);
        end

        function t2_armed_zero_command_idles(tc)
            pp = propulsion_params();
            out = tc.simulate(pp, 1, tc.cmd(zeros(8, 1), 4, true));

            w = out.motor.omega.Data(end, :).';
            idleSpeed = pp.prop.idle*pp.prop.omega_max;
            tc.record('t2_idle', struct('omega_end', w(1:4), 'expected', idleSpeed));

            tc.verifyEqual(idleSpeed, 155, 'AbsTol', 1e-12);
            tc.verifyEqual(w(1:4), idleSpeed*ones(4, 1), 'AbsTol', 1e-6);
            tc.verifyEqual(w(5:8), zeros(4, 1));
        end

        function t3_step_response_time_constant(tc)
            % Start every motor settled at 0.3, then command motor 1 to 0.6.
            pp = propulsion_params();
            u0 = [0.3*ones(4, 1); zeros(4, 1)];
            u1 = u0; u1(1) = 0.6;
            pp.sim.omega0 = tc.omegaSteady(pp, u0, 4);
            wf = tc.omegaSteady(pp, u1, 4);
            out = tc.simulate(pp, 0.5, tc.cmd(u1, 4, true));

            t = out.motor.omega.Time;
            w = out.motor.omega.Data;
            frac = (w(:, 1) - w(1, 1))/(wf(1) - w(1, 1));
            iTau = find(abs(t - pp.prop.tau_motor) < 1e-9);
            tc.record('t3_step', struct('omega_start', w(1, 1), 'omega_final_expected', wf(1), ...
                'frac_at_tau', frac(iTau), 'max_frac', max(frac), ...
                'other_motors_max_change', max(max(abs(w(:, 2:4) - w(1, 2:4))))));

            tc.verifyEqual(frac(iTau), 1 - exp(-1), 'RelTol', 0.01);
            tc.verifyLessThanOrEqual(max(frac), 1);
            tc.verifyEqual(frac(end), 1, 'AbsTol', 1e-6);
            tc.verifyLessThan(max(max(abs(w(:, 2:4) - w(1, 2:4)))), 1e-9);
        end

        function t4_unused_slots_stay_off(tc)
            pp = propulsion_params();
            u = [0.5*ones(4, 1); ones(4, 1)];
            out = tc.simulate(pp, 0.5, tc.cmd(u, 4, true));
            ref = tc.simulate(pp, 0.5, tc.cmd([0.5*ones(4, 1); zeros(4, 1)], 4, true));

            w = out.motor.omega.Data;
            T = out.motor.thrust.Data;
            dWrench = max(abs([out.wrench.force_b.Data - ref.wrench.force_b.Data, ...
                out.wrench.moment_b.Data - ref.wrench.moment_b.Data]), [], 'all');
            tc.record('t4_unused_slots', struct('max_omega_5_8', max(w(:, 5:8), [], 'all'), ...
                'max_thrust_5_8', max(T(:, 5:8), [], 'all'), 'wrench_diff_vs_zero_cmd', dWrench));

            tc.verifyEqual(max(abs(w(:, 5:8)), [], 'all'), 0);
            tc.verifyEqual(max(abs(T(:, 5:8)), [], 'all'), 0);
            tc.verifyEqual(dWrench, 0);
        end

        function t5_diagonal_pair_yaw_sign(tc)
            % Motors 1 (front-right) and 2 (rear-left) are both CCW: their thrust
            % moments cancel and their reaction torque yaws the body positive.
            % num_motors = 2 masks motors 3 and 4 (armed, they would otherwise
            % idle and cancel part of the yaw); the frame still has all four.
            pp = propulsion_params();
            u = [0.5; 0.5; zeros(6, 1)];
            pp.sim.omega0 = tc.omegaSteady(pp, u, 2);
            out = tc.simulate(pp, 0.5, tc.cmd(u, 2, true));

            M = out.wrench.moment_b.Data(end, :).';
            w = out.motor.omega.Data(end, 1);
            expectedYaw = 2*pp.prop.kq*w^2;
            tc.record('t5_yaw_sign', struct('moment_b', M, 'expected_yaw', expectedYaw));

            tc.verifyLessThan(max(abs(M(1:2))), 1e-12);
            tc.verifyGreaterThan(M(3), 0);
            tc.verifyEqual(M(3), expectedYaw, 'RelTol', 1e-12);
            tc.verifyEqual(out.motor.omega.Data(end, 3:4), [0 0]);
        end

        function t6_hex_x_needs_no_model_edits(tc)
            quad = propulsion_params('quad_x');
            hex = propulsion_params('hex_x');
            u = 0.5*ones(8, 1);
            outQ = tc.simulate(quad, 0.3, tc.cmd(u, 4, true));
            outH = tc.simulate(hex, 0.3, tc.cmd(u, 6, true));

            Fq = outQ.wrench.force_b.Data(end, :).';
            Fh = outH.wrench.force_b.Data(end, :).';
            Mh = outH.wrench.moment_b.Data(end, :).';
            tc.record('t6_hex', struct('force_quad', Fq, 'force_hex', Fh, ...
                'moment_hex', Mh, 'thrust_ratio', Fh(3)/Fq(3)));

            tc.verifyLessThan(max(abs(Mh)), 1e-12);
            tc.verifyEqual(Fh(3)/Fq(3), 1.5, 'RelTol', 1e-12);
            tc.verifyLessThan(max(abs(Fh(1:2))), 1e-12);
        end

        function t7_open_loop_hover(tc)
            % Hover command from the actual density 10 m above home (ISA).
            rho = tc.rhoAtTestAltitude();
            [pp, veh, uHover, omegaHover] = tc.hoverSetup(rho);
            out = tc.simulateHarness(pp, veh, 5, ...
                tc.cmd([uHover*ones(4, 1); zeros(4, 1)], 4, true), rho);

            z = out.truth.pos_n.Data(:, 3);
            drift = max(abs(z - z(1)));
            rates = max(abs(out.truth.rate_b.Data), [], 'all');
            tc.record('t7_hover', struct('rho', rho, 'u_hover', uHover, ...
                'omega_hover', omegaHover, 'max_alt_drift_m', drift, 'max_rate', rates));

            % About 0.339 at sea-level density; a little higher in thinner air.
            tc.verifyGreaterThan(uHover, 0.3387);
            tc.verifyLessThan(uHover, 0.341);
            tc.verifyLessThan(drift, 0.01);
            tc.verifyFalse(any(out.truth.on_ground.Data));
        end

        function t8_open_loop_yaw(tc)
            rho = tc.rhoAtTestAltitude();
            [pp, veh, uHover] = tc.hoverSetup(rho);
            d = 0.05;
            u = [uHover + d; uHover + d; uHover - d; uHover - d; zeros(4, 1)];
            out = tc.simulateHarness(pp, veh, 1, tc.cmd(u, 4, true), rho);

            r = out.truth.rate_b.Data;
            tc.record('t8_yaw', struct('delta', d, 'yaw_rate_end', r(end, 3), ...
                'max_abs_roll_pitch_rate', max(abs(r(:, 1:2)), [], 'all')));

            tc.verifyGreaterThan(r(end, 3), 0.1);
            tc.verifyLessThan(max(abs(r(:, 1:2)), [], 'all'), 1e-9);
        end

        function t9_thrust_scales_with_density(tc)
            % Same command and speeds at sea level and at ISA 1000 m: thrust
            % and every wrench component scale by exactly rho/rho_ref, and the
            % motor speeds do not change.
            pp = propulsion_params();
            u = [0.6; 0.5; 0.4; 0.3; zeros(4, 1)];
            pp.sim.omega0 = tc.omegaSteady(pp, u, 4);
            rhoHigh = 1.111642500306;     % ISA 1000 m
            sea = tc.simulate(pp, 0.2, tc.cmd(u, 4, true), pp.sim.rho_ref);
            high = tc.simulate(pp, 0.2, tc.cmd(u, 4, true), rhoHigh);
            ratio = rhoHigh/pp.sim.rho_ref;
            Ts = sea.motor.thrust.Data(end, :);
            Th = high.motor.thrust.Data(end, :);
            Ws = [sea.wrench.force_b.Data(end, :) sea.wrench.moment_b.Data(end, :)];
            Wh = [high.wrench.force_b.Data(end, :) high.wrench.moment_b.Data(end, :)];
            tc.record('t9_rho_scaling', struct('ratio', ratio, ...
                'thrust_sea', Ts(1:4), 'thrust_1000m', Th(1:4), 'wrench_sea', Ws, 'wrench_1000m', Wh));

            tc.verifyEqual(Th, ratio*Ts, 'RelTol', 1e-14);
            tc.verifyEqual(Wh, ratio*Ws, 'AbsTol', 1e-14);
            tc.verifyEqual(high.motor.omega.Data, sea.motor.omega.Data);

            % Scaling off: density has no effect.
            pp.sim.rho_scaling = false;
            off = tc.simulate(pp, 0.2, tc.cmd(u, 4, true), rhoHigh);
            tc.verifyEqual(off.motor.thrust.Data(end, :), Ts);
        end
    end

    methods
        function out = simulate(tc, pp, tStop, cmd, rho)
            %SIMULATE Run plant_propulsion with constant inputs; return
            %   out.wrench.<field> and out.motor.<field> as timeseries.
            if nargin < 5
                rho = 1.225;
            end
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.cmdInput(cmd, tStop), 'actuator_cmd');
            ds = ds.addElement(tc.envInput(tStop, rho), 'env');

            in = Simulink.SimulationInput(tc.Model);
            in = in.setVariable('pp', pp);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(tStop, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);

            out.wrench = so.yout.get('wrench').Values;
            out.motor = so.yout.get('motor_state').Values;
            out.pp = pp;
        end

        function out = simulateHarness(tc, pp, veh, tStop, cmd, rho)
            %SIMULATEHARNESS Run plant_propulsion -> plant_6dof with constant
            %   air density rho; return out.truth.<field> (PlantTruth) and
            %   out.motor.<field>.
            tc.buildHarness();
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.cmdInput(cmd, tStop), 'actuator_cmd');
            ds = ds.addElement(tc.envInput(tStop, rho), 'env');

            in = Simulink.SimulationInput(tc.Harness);
            in = in.setVariable('pp', pp);
            in = in.setVariable('veh', veh);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(tStop, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);

            out.truth = so.yout.get('plant_truth').Values;
            out.motor = so.yout.get('motor_state').Values;
        end

        function buildHarness(tc)
            % actuator_cmd -> plant_propulsion -> wrench -> plant_6dof, with env
            % shared. Built once per class run, in HarnessDir.
            if bdIsLoaded(tc.Harness)
                return
            end
            load_system(fullfile(tc.PlantDir, 'plant_6dof.slx'));
            h = tc.Harness;
            new_system(h);
            set_param(h, 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
                'FixedStep', '0.25e-3', 'SaveOutput', 'on', 'OutputSaveName', 'yout', ...
                'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on', ...
                'LimitDataPoints', 'off');
            add_block('simulink/Sources/In1', [h '/actuator_cmd'], ...
                'Position', [30 53 60 67], 'OutDataTypeStr', 'Bus: ActuatorCommand', ...
                'Interpolate', 'off');
            add_block('simulink/Sources/In1', [h '/env'], ...
                'Position', [30 153 60 167], 'OutDataTypeStr', 'Bus: EnvState');
            add_block('simulink/Ports & Subsystems/Model', [h '/propulsion'], ...
                'ModelName', 'plant_propulsion', 'Position', [150 40 300 120]);
            add_block('simulink/Ports & Subsystems/Model', [h '/body'], ...
                'ModelName', 'plant_6dof', 'Position', [400 40 550 180]);
            add_block('simulink/Sinks/Out1', [h '/plant_truth'], ...
                'Position', [650 103 680 117], 'OutDataTypeStr', 'Bus: PlantTruth');
            add_block('simulink/Sinks/Out1', [h '/motor_state'], ...
                'Position', [400 233 430 247], 'OutDataTypeStr', 'Bus: MotorState');
            add_block('simulink/Sinks/Terminator', [h '/term_vstate'], 'Position', [650 50 670 70]);
            add_block('simulink/Sinks/Terminator', [h '/term_euler'], 'Position', [650 150 670 170]);
            % Name the lines: yout elements take the signal name.
            names = {'actuator_cmd/1', 'propulsion/1', 'actuator_cmd'
                     'env/1',          'propulsion/2', 'env'
                     'env/1',          'body/2',       'env'
                     'propulsion/1',   'body/1',       'wrench'
                     'propulsion/2',   'motor_state/1', 'motor_state'
                     'body/1',         'term_vstate/1', 'vehicle_state'
                     'body/2',         'plant_truth/1', 'plant_truth'
                     'body/3',         'term_euler/1',  'euler_deg'};
            for k = 1:size(names, 1)
                l = add_line(h, names{k, 1}, names{k, 2});
                set_param(l, 'Name', names{k, 3});
            end
            save_system(h, fullfile(tc.HarnessDir, [h '.slx']));
        end

        function [pp, veh, uHover, omegaHover] = hoverSetup(tc, rho)
            % Quad at z = -10 m in air of density rho, motors already at hover
            % speed, and the command that holds that speed (inverse of the ESC
            % idle map, curve e = 1). Thrust is (rho/rho_ref)*kt*omega^2.
            pp = propulsion_params();
            veh = plant_params();
            veh.pos0_n = [0; 0; -10];
            n = pp.frame.num_motors;
            kt = pp.prop.kt*rho/pp.sim.rho_ref;
            omegaHover = sqrt(veh.mass*tc.G0/(n*kt));
            uEsc = omegaHover/pp.prop.omega_max;
            uHover = (uEsc - pp.prop.idle)/(1 - pp.prop.idle);
            % The bus carries single: start the motors at the speed the plant
            % settles to for the rounded command, so they hold steady.
            u = [uHover*ones(n, 1); zeros(8 - n, 1)];
            pp.sim.omega0 = tc.omegaSteady(pp, u, n);
            uHover = double(single(uHover));
        end

        function rho = rhoAtTestAltitude(~)
            % ISA density 10 m above the default home (the hover tests' altitude).
            envp = environment_params();
            rho = isa_troposphere(envp.home.alt_msl_m + 10, envp.isa, ...
                envp.delta_isa_k, envp.g);
        end

        function w = omegaSteady(~, pp, u, numMotors)
            % Steady-state motor speeds for command u (same math as the model).
            u = double(single(u(:)));
            active = (1:8).' <= numMotors;
            uEsc = (pp.prop.idle + (1 - pp.prop.idle)*min(max(u, 0), 1)).*active;
            e = pp.prop.plant_thrust_curve;
            w = pp.prop.omega_max*sqrt((1 - e)*uEsc + e*uEsc.^2);
        end

        function c = cmd(~, motor, numMotors, armed)
            c.motor = motor(:);
            c.num_motors = numMotors;
            c.armed = armed;
        end

        function s = cmdInput(~, c, tStop)
            tt = [0; tStop];
            s.t_us = timeseries(uint64(tt*1e6), tt);
            s.motor = constTs(tt, single(c.motor));
            s.num_motors = constTs(tt, uint8(c.num_motors));
            s.armed = constTs(tt, logical(c.armed));
        end

        function s = envInput(tc, tStop, rho)
            tt = [0; tStop];
            s.g_n = constTs(tt, [0; 0; tc.G0]);
            s.wind_n = constTs(tt, zeros(3, 1));
            s.rho = constTs(tt, rho);
            s.pressure_pa = constTs(tt, 101325);
            s.temp_k = constTs(tt, 288.15);
            s.mag_n = constTs(tt, [0.2; 0; 0.4]);
        end

        function record(tc, name, value)
            tc.Metrics(name) = value;
            tc.log(1, sprintf('%s: %s', name, jsonencode(value)));
        end
    end
end

function ts = constTs(tt, value)
ts = timeseries(repmat(value(:).', numel(tt), 1), tt);
end
