classdef test_plant_6dof < matlab.unittest.TestCase
    %TEST_PLANT_6DOF Physics checks for plant_6dof.slx.
    %   Each test drives the model with constant BodyWrench/EnvState inputs and
    %   checks a closed-form answer or a conserved quantity. Key numbers are
    %   collected in Metrics and saved to results/plant_6dof_test_metrics.mat (not tracked by git).
    %
    %   Run: results = runtests('test_plant_6dof')
    %   or   run_plant_6dof_tests  (also saves the results .mat)

    properties (Constant)
        Model = 'plant_6dof'
        G0 = 9.80665
    end

    properties
        Metrics     % containers.Map shared by all test methods (handle)
        PlantDir
    end

    methods (TestClassSetup)
        function loadModel(tc)
            tc.PlantDir = fileparts(mfilename('fullpath'));
            addpath(fileparts(tc.PlantDir));
            setup_model_paths();
            define_buses();
            load_system(fullfile(tc.PlantDir, [tc.Model '.slx']));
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
            resultsDir = fullfile(tc.PlantDir, 'results');
            if ~isfolder(resultsDir)
                mkdir(resultsDir);
            end
            save(fullfile(resultsDir, 'plant_6dof_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        function t1_free_fall(tc)
            veh = plant_params();
            veh.pos0_n = [0; 0; -100];
            veh.drag_coeff = [0; 0; 0];   % pure free fall: no drag
            out = tc.simulate(veh, 2, zeros(3, 1), zeros(3, 1));

            v = out.truth.vel_n.Data(end, :).';
            p = out.truth.pos_n.Data(end, :).';
            sf = out.truth.specific_force_b.Data;
            tc.record('t1_free_fall', struct('vel_z', v(3), 'pos_z', p(3), ...
                'max_abs_specific_force', max(abs(sf(:)))));

            tc.verifyEqual(out.truth.t_s.Time(end), 2, 'AbsTol', 1e-12);
            tc.verifyEqual(v(3), 2*tc.G0, 'AbsTol', 1e-6);
            tc.verifyEqual(p(3), -100 + 0.5*tc.G0*2^2, 'AbsTol', 1e-6);
            tc.verifyEqual(v(1:2), [0; 0], 'AbsTol', 1e-12);
            tc.verifyLessThan(max(abs(sf(:))), 1e-9);
        end

        function t2_static_hover(tc)
            veh = plant_params();
            veh.pos0_n = [0; 0; -100];
            out = tc.simulate(veh, 10, [0; 0; -veh.mass*tc.G0], zeros(3, 1));

            speed = vecnorm(out.truth.vel_n.Data, 2, 2);
            sf = out.truth.specific_force_b.Data(end, :).';
            tc.record('t2_static_hover', struct('max_speed', max(speed), ...
                'specific_force_b', sf));

            tc.verifyLessThan(max(speed), 1e-9);
            tc.verifyEqual(sf, [0; 0; -tc.G0], 'AbsTol', 1e-9);
            tc.verifyFalse(any(out.truth.on_ground.Data));
        end

        function t3_yaw_spin_then_body_x_force_goes_east(tc)
            % Part 1: spin about body z (down) at 1 rad/s for pi/2 s.
            veh = plant_params();
            veh.pos0_n = [0; 0; -100];
            veh.omega0_b = [0; 0; 1];
            out = tc.simulate(veh, pi/2, zeros(3, 1), zeros(3, 1), [0; 0; 0]);

            % pi/2 is not a multiple of the 0.25 ms step, so the run ends on
            % the last step before it (1.57075 s). Check yaw against the time
            % the run actually ended, and that this is within one step of 90 deg.
            tEnd = out.euler_deg.Time(end);
            eul = out.euler_deg.Data(end, :).';
            tc.verifyLessThanOrEqual(pi/2 - tEnd, 0.25e-3);
            tc.verifyEqual(eul(3), rad2deg(tEnd), 'AbsTol', 1e-6);
            tc.verifyEqual(eul(3), 90, 'AbsTol', rad2deg(0.25e-3));
            tc.verifyEqual(eul(1:2), [0; 0], 'AbsTol', 1e-9);

            % Part 2: start from that attitude, not rotating, push along +x body.
            veh.q0_nb = out.truth.q_nb.Data(end, :).';
            veh.omega0_b = [0; 0; 0];
            veh.drag_coeff = [0; 0; 0];
            F = 1;
            out2 = tc.simulate(veh, 1, [F; 0; 0], zeros(3, 1), [0; 0; 0]);
            v = out2.truth.vel_n.Data(end, :).';
            tc.record('t3_yaw_spin', struct('t_end', tEnd, 'yaw_deg', eul(3), ...
                'vel_n_after_push', v));

            % Body +x now points (almost exactly) East: the velocity is F/m*1 s
            % along the yaw heading, and the East component dominates.
            yaw = deg2rad(eul(3));
            tc.verifyEqual(v, F/veh.mass*[cos(yaw); sin(yaw); 0], 'AbsTol', 1e-9);
            tc.verifyGreaterThan(v(2), 0.9999*norm(v));
        end

        function t4_moment_sign_per_axis(tc)
            M = 1e-3; T = 0.5;
            names = {'roll', 'pitch', 'yaw'};
            axes = 'xyz';
            veh = plant_params();
            veh.pos0_n = [0; 0; -100];
            J = diag(veh.inertia);
            m = struct();
            for axis = 1:3
                moment = zeros(3, 1);
                moment(axis) = M;
                out = tc.simulate(veh, T, zeros(3, 1), moment, [0; 0; 0]);
                eul = deg2rad(out.euler_deg.Data(end, :).');
                expected = 0.5*M/J(axis)*T^2;
                m.([names{axis} '_rad']) = eul(axis);
                m.([names{axis} '_expected_rad']) = expected;

                tc.verifyGreaterThan(eul(axis), 0, sprintf('+M%s should give +%s', ...
                    axes(axis), names{axis}));
                tc.verifyEqual(eul(axis), expected, 'RelTol', 1e-9);
                others = setdiff(1:3, axis);
                tc.verifyEqual(eul(others), [0; 0], 'AbsTol', 1e-12);
            end
            tc.record('t4_moment_signs', m);
        end

        function t5_torque_free_tumble(tc)
            out = tc.runTumble(0.25e-3);
            m = tc.tumbleMetrics(out);
            tc.record('t5_tumble', m);

            tc.verifyLessThan(m.max_quat_norm_error, 1e-6);
            tc.verifyLessThan(m.energy_rel_drift, 1e-6);
            tc.verifyLessThan(m.momentum_rel_drift, 1e-6);
            % It really tumbles: the intermediate-axis spin flips sign.
            tc.verifyLessThan(min(out.truth.rate_b.Data(:, 2)), -4);
        end

        function t6_drop_and_settle(tc)
            out = tc.runDrop(0.25e-3);
            m = tc.dropMetrics(out);
            tc.record('t6_drop', m);

            tc.verifyLessThan(m.max_rebound_m, 0.05);
            tc.verifyTrue(m.on_ground_final);
            tc.verifyLessThan(m.final_speed, 1e-4);
            tc.verifyLessThan(m.max_horiz_speed_last_10s, 1e-4);
            tc.verifyEqual(m.final_pos_z, m.static_penetration, 'AbsTol', 1e-6);
        end

        function t7_drag_terminal_speed(tc)
            veh = plant_params();
            veh.pos0_n = [0; 0; -100];
            F = 1;
            out = tc.simulate(veh, 20, [F; 0; -veh.mass*tc.G0], zeros(3, 1));
            v = out.truth.vel_n.Data(end, :).';
            vTerm = sqrt(F/veh.drag_coeff(1));
            tc.record('t7_drag', struct('final_vel_n', v, 'expected_terminal', vTerm, ...
                'rel_error', abs(v(1) - vTerm)/vTerm));

            tc.verifyEqual(v(1), vTerm, 'RelTol', 1e-3);
            tc.verifyEqual(v(2:3), [0; 0], 'AbsTol', 1e-9);
        end

        function t8_step_size_convergence(tc)
            coarse5 = tc.runTumble(0.25e-3);
            fine5 = tc.runTumble(0.125e-3);
            coarse6 = tc.runDrop(0.25e-3);
            fine6 = tc.runDrop(0.125e-3);

            % Tumble is smooth: compare the whole 60 s trajectory.
            d5 = tc.maxStateDiff(coarse5, fine5, @(t) true(size(t)));

            % The contact force switches on at touchdown, so ode4 drops to
            % first order across the ~10 ms impact and the two runs differ
            % there by O(h) (tenths of m/s in vel_z). Compare the free fall
            % before touchdown and everything after the vehicle has settled,
            % and record the impact-window difference for information only.
            m6c = tc.dropMetrics(coarse6); m6f = tc.dropMetrics(fine6);
            tTouch = min(m6c.first_contact_s, m6f.first_contact_s);
            d6Smooth = tc.maxStateDiff(coarse6, fine6, @(t) t < tTouch | t >= 5);
            d6Final = tc.maxStateDiff(coarse6, fine6, @(t) t == t(end));
            d6Full = tc.maxStateDiff(coarse6, fine6, @(t) true(size(t)));

            m5c = tc.tumbleMetrics(coarse5); m5f = tc.tumbleMetrics(fine5);
            tc.record('t8_convergence', struct('tumble_max_state_diff', d5, ...
                'tumble_energy_diff', abs(m5c.energy_final - m5f.energy_final), ...
                'drop_state_diff_outside_impact', d6Smooth, ...
                'drop_final_state_diff', d6Final, ...
                'drop_state_diff_during_impact_info_only', d6Full, ...
                'drop_rebound_diff_m', abs(m6c.max_rebound_m - m6f.max_rebound_m)));

            tc.verifyLessThan(d5, 1e-4);
            tc.verifyLessThan(d6Smooth, 1e-4);
            tc.verifyLessThan(d6Final, 1e-4);
            tc.verifyLessThan(abs(m6c.max_rebound_m - m6f.max_rebound_m), 1e-3);
        end

        function t9_kin_state_matches_truth(tc)
            % kin_state is the integrator outputs, so it must equal the truth
            % copies exactly while the vehicle moves on every axis.
            veh = plant_params();
            veh.pos0_n = [0; 0; -100];
            veh.omega0_b = [0.3; -0.2; 0.5];
            out = tc.simulate(veh, 2, [1; -0.5; -2], [1e-3; -2e-3; 5e-4]);
            pairs = {'pos_n', 'pos_n'; 'vel_n', 'vel_n'; 'q_nb', 'q_nb'; 'omega_b', 'rate_b'};
            for k = 1:size(pairs, 1)
                tc.verifyEqual(out.kin.(pairs{k, 1}).Data, out.truth.(pairs{k, 2}).Data, ...
                    sprintf('kin_state.%s', pairs{k, 1}));
            end
        end

        function t10_drag_scales_with_density(tc)
            % Same push as t7 in ISA air at 1000 m: drag scales by rho/rho_ref,
            % so terminal speed rises by sqrt(rho_ref/rho).
            veh = plant_params();
            veh.pos0_n = [0; 0; -100];
            F = 1;
            rho = 1.111642500306;     % ISA 1000 m
            out = tc.simulate(veh, 20, [F; 0; -veh.mass*tc.G0], zeros(3, 1), [], [], rho);
            v = out.truth.vel_n.Data(end, :).';
            vTerm = sqrt(F/(veh.drag_coeff(1)*rho/veh.rho_ref));
            tc.record('t10_drag_rho', struct('rho', rho, 'final_vel_n', v, ...
                'expected_terminal', vTerm, 'sea_level_terminal', sqrt(F/veh.drag_coeff(1)), ...
                'rel_error', abs(v(1) - vTerm)/vTerm));

            tc.verifyEqual(v(1), vTerm, 'RelTol', 1e-3);
            tc.verifyEqual(v(2:3), [0; 0], 'AbsTol', 1e-9);
        end
    end

    methods
        function out = simulate(tc, veh, tStop, force_b, moment_b, g_n, stepSize, rho)
            %SIMULATE Run the model with constant inputs; return the outputs as
            %   timeseries: out.vstate.<field>, out.truth.<field>, out.euler_deg.
            %   rho defaults to veh.rho_ref, where drag_coeff applies as is.
            if nargin < 6 || isempty(g_n)
                g_n = [0; 0; tc.G0];
            end
            if nargin < 7 || isempty(stepSize)
                stepSize = 0.25e-3;
            end
            if nargin < 8
                rho = veh.rho_ref;
            end
            tt = [0; tStop];
            wrench.force_b = constTs(tt, force_b);
            wrench.moment_b = constTs(tt, moment_b);
            env.g_n = constTs(tt, g_n);
            env.wind_n = constTs(tt, zeros(3, 1));
            env.rho = constTs(tt, rho);
            env.pressure_pa = constTs(tt, 101325);
            env.temp_k = constTs(tt, 288.15);
            env.mag_n = constTs(tt, [0.2; 0; 0.4]);

            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(wrench, 'wrench');
            ds = ds.addElement(env, 'env');

            in = Simulink.SimulationInput(tc.Model);
            in = in.setVariable('veh', veh);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(tStop, 17), ...
                'FixedStep', num2str(stepSize, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);

            out.vstate = so.yout.get('vehicle_state').Values;
            out.truth = so.yout.get('plant_truth').Values;
            out.kin = so.yout.get('kin_state').Values;
            % euler_deg is a 3x1 signal, logged as 3x1xN; reshape to Nx3 like
            % the bus fields.
            e = so.yout.get('euler_deg').Values;
            out.euler_deg = timeseries(reshape(e.Data, 3, []).', e.Time);
            out.veh = veh;
        end

        function out = runTumble(tc, stepSize)
            % Torque-free spin near the intermediate axis, no gravity.
            veh = plant_params();
            veh.inertia = diag([3 4 5]*1e-3);
            veh.pos0_n = [0; 0; -100];
            veh.omega0_b = [0.01; 5; 0.01];
            out = tc.simulate(veh, 60, zeros(3, 1), zeros(3, 1), [0; 0; 0], stepSize);
        end

        function m = tumbleMetrics(~, out)
            q = out.truth.q_nb.Data;
            w = out.truth.rate_b.Data;
            J = out.veh.inertia;
            n = size(q, 1);
            E = zeros(n, 1);
            H = zeros(n, 3);
            for k = 1:n
                wk = w(k, :).';
                E(k) = 0.5*wk.'*J*wk;
                H(k, :) = (quat_to_dcm(q(k, :).')*J*wk).';
            end
            m.max_quat_norm_error = max(abs(vecnorm(q, 2, 2) - 1));
            m.energy_initial = E(1);
            m.energy_final = E(end);
            m.energy_rel_drift = max(abs(E - E(1)))/E(1);
            m.momentum_rel_drift = max(vecnorm(H - H(1, :), 2, 2))/norm(H(1, :));
        end

        function out = runDrop(tc, stepSize)
            % Fall from 1 m with zero thrust onto the ground plane.
            veh = plant_params();
            veh.pos0_n = [0; 0; -1];
            out = tc.simulate(veh, 30, zeros(3, 1), zeros(3, 1), [], stepSize);
        end

        function m = dropMetrics(tc, out)
            t = out.truth.pos_n.Time;
            z = out.truth.pos_n.Data(:, 3);
            v = out.truth.vel_n.Data;
            ground = out.truth.on_ground.Data;
            firstContact = find(ground, 1);
            m.first_contact_s = t(firstContact);
            m.max_penetration_m = max(z);
            m.max_rebound_m = max(0, -min(z(firstContact:end)));
            m.on_ground_final = logical(ground(end));
            m.final_speed = norm(v(end, :));
            last10 = t >= t(end) - 10;
            m.max_horiz_speed_last_10s = max(vecnorm(v(last10, 1:2), 2, 2));
            m.final_pos_z = z(end);
            m.static_penetration = out.veh.mass*tc.G0/out.veh.contact.k;
        end

        function d = maxStateDiff(~, coarse, fine, window)
            % Max abs state difference on the coarse run's time grid, over the
            % samples where window(t) is true.
            tc_ = coarse.truth.pos_n.Time;
            keep = window(tc_);
            tc_ = tc_(keep);
            tf_ = fine.truth.pos_n.Time;
            [found, idx] = ismember(round(tc_*1e9), round(tf_*1e9));
            assert(all(found), 'fine time grid must contain the coarse one');
            fields = {'pos_n', 'vel_n', 'q_nb', 'rate_b'};
            d = 0;
            for k = 1:numel(fields)
                a = coarse.truth.(fields{k}).Data(keep, :);
                b = fine.truth.(fields{k}).Data(idx, :);
                d = max(d, max(abs(a(:) - b(:))));
            end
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
