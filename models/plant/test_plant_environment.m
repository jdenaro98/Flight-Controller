classdef test_plant_environment < matlab.unittest.TestCase
    %TEST_PLANT_ENVIRONMENT Checks for plant_environment.slx, alone and in a loop with the plant.
    %   Tests 1-4, 6, 7 drive plant_environment with a constant PlantTruth and
    %   check closed-form answers or statistics. Test 5 builds a small harness
    %   (plant_environment, plant_propulsion, plant_6dof as Model blocks) in a
    %   temporary folder and hovers in a mean wind. Key numbers are collected
    %   in Metrics and saved to results/plant_environment_test_metrics.mat
    %   (not tracked by git).
    %
    %   Run: results = runtests('test_plant_environment')
    %   or   run_plant_environment_tests  (also saves the results .mat)

    properties (Constant)
        Model = 'plant_environment'
        Harness = 'harness_environment_loop'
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
            % The harness for test 5 is saved here, not in the repo.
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
            save(fullfile(resultsDir, 'plant_environment_test_metrics.mat'), 'metrics');
        end
    end

    methods (Test)
        function t1_isa_atmosphere(tc)
            envp = environment_params();
            envp.home.alt_msl_m = 0;
            out0 = tc.simulate(envp, 0.01, tc.kin([0; 0; 0]));
            out1 = tc.simulate(envp, 0.01, tc.kin([0; 0; -1000]));
            e0 = tc.final(out0.env);
            e1 = tc.final(out1.env);
            tc.record('t1_isa', struct('h0', [e0.pressure_pa e0.temp_k e0.rho], ...
                'h1000', [e1.pressure_pa e1.temp_k e1.rho]));

            tc.verifyEqual(e0.pressure_pa, 101325, 'AbsTol', 1e-4);
            tc.verifyEqual(e0.temp_k, 288.15, 'AbsTol', 1e-4);
            tc.verifyEqual(e0.rho, 1.2250, 'AbsTol', 1e-4);
            tc.verifyEqual(e1.temp_k, 281.65, 'AbsTol', 1e-9);
            tc.verifyEqual(e1.pressure_pa, 89874.6, 'RelTol', 1e-3);
            tc.verifyEqual(e1.rho, 1.1116, 'RelTol', 1e-3);

            % Altitude is home altitude minus pos_n(3): home at 1000 m and
            % the vehicle on the ground reads the same as above.
            envp.home.alt_msl_m = 1000;
            out2 = tc.simulate(envp, 0.01, tc.kin([0; 0; 0]));
            e2 = tc.final(out2.env);
            tc.verifyEqual([e2.pressure_pa e2.temp_k e2.rho], ...
                [e1.pressure_pa e1.temp_k e1.rho], 'RelTol', 1e-12);

            % Default home (Seattle, 50 m MSL), vehicle on the ground there.
            home = environment_params();
            eh = tc.final(tc.simulate(home, 0.01, tc.kin([0; 0; 0])).env);
            tc.record('t1_isa_home', struct('alt_msl_m', home.home.alt_msl_m, ...
                'pressure_pa', eh.pressure_pa, 'temp_k', eh.temp_k, 'rho', eh.rho));
            tc.verifyEqual(eh.temp_k, 288.15 - 0.0065*home.home.alt_msl_m, 'AbsTol', 1e-9);
        end

        function t2_gravity_exact(tc)
            out = tc.simulate(environment_params(), 0.1, tc.kin([3; -2; -50]));
            g = out.env.g_n.Data;
            tc.verifyEqual(g, repmat([0 0 9.80665], size(g, 1), 1));
        end

        function t3_magnetic_field(tc)
            envp = environment_params();
            out = tc.simulate(envp, 0.1, tc.kin([0; 0; -5]));
            m = tc.final(out.env).mag_n;
            info = struct('mag_n', m, 'norm', norm(m));
            if license('test', 'Aerospace_Toolbox') && exist('wrldmagm', 'file')
                wmm = wrldmagm(envp.home.alt_m, rad2deg(envp.home.lat_rad), ...
                    rad2deg(envp.home.lon_rad), 2026.8137, '2025')/1e5;
                info.wmm = wmm;
                tc.verifyEqual(envp.mag_n, wmm, 'AbsTol', 1e-8);
                % home.alt_m is above the ellipsoid: MSL plus the geoid height
                tc.verifyEqual(envp.home.alt_m - envp.home.alt_msl_m, ...
                    geoidheight(rad2deg(envp.home.lat_rad), ...
                    mod(rad2deg(envp.home.lon_rad), 360), 'EGM96'), 'AbsTol', 0.01);
            end
            tc.record('t3_mag', info);

            tc.verifyEqual(m, envp.mag_n);
            tc.verifyGreaterThan(norm(m), 0.2);
            tc.verifyLessThan(norm(m), 0.7);
            tc.verifyGreaterThan(m(3), 0);   % northern hemisphere: field points down
        end

        function t4_turbulence_off_wind_is_mean(tc)
            envp = environment_params();
            envp.wind.mean_n = [3; -1; 0.5];
            out = tc.simulate(envp, 2, tc.kin([0; 0; -10], [5; 0; 0]));
            w = out.env.wind_n.Data;
            tc.verifyEqual(w, repmat(envp.wind.mean_n.', size(w, 1), 1));
        end

        function t5_hover_in_mean_wind(tc)
            % Hover at 10 m in a 5 m/s north wind. Body drag on the
            % air-relative velocity carries the vehicle downwind:
            %   m dv/dt = c (W - v)^2  ->  W - v = W/(1 + c W t/m)
            envp = environment_params();
            W = 5;
            envp.wind.mean_n = [W; 0; 0];
            out = tc.simulateHarness(envp, 30);

            v = out.truth.vel_n.Data;
            t = out.truth.vel_n.Time;
            veh = plant_params();
            % Drag scales with the density at the hover altitude.
            rho = isa_troposphere(envp.home.alt_msl_m + 10, envp.isa, 0, envp.g);
            c = veh.drag_coeff(1)*rho/veh.rho_ref;
            vExpected = W - W./(1 + c*W*t/veh.mass);
            tc.record('t5_wind_drift', struct('vel_n_end', v(end, :), ...
                'expected_vn_end', vExpected(end), ...
                'max_err_vs_closed_form', max(abs(v(:, 1) - vExpected)), ...
                'max_abs_ve', max(abs(v(:, 2))), 'max_abs_vd', max(abs(v(:, 3))), ...
                'rho_seen', tc.final(out.env).rho));

            tc.verifyGreaterThan(v(end, 1), 4.5);
            tc.verifyTrue(all(diff(v(:, 1)) >= 0));
            tc.verifyEqual(v(:, 1), vExpected, 'AbsTol', 1e-3);
            tc.verifyLessThan(max(abs(v(:, 2))), 1e-9);
            tc.verifyLessThan(max(abs(v(:, 3))), 1e-3);
        end

        function t8_isa_temperature_offset(tc)
            % ISA+dT at sea level: pressure stays standard, temperature
            % shifts, density follows the gas law.
            envp = environment_params();
            envp.home.alt_msl_m = 0;
            m = struct();
            for dT = [20 -20]
                envp.delta_isa_k = dT;
                e = tc.final(tc.simulate(envp, 0.01, tc.kin([0; 0; 0])).env);
                rhoExpected = 1.225*288.15/(288.15 + dT);
                m.(sprintf('dT_%s', strrep(num2str(dT), '-', 'minus'))) = ...
                    [e.pressure_pa e.temp_k e.rho rhoExpected];
                tc.verifyEqual(e.pressure_pa, 101325, 'AbsTol', 1e-6);
                tc.verifyEqual(e.temp_k, 288.15 + dT, 'AbsTol', 1e-9);
                tc.verifyEqual(e.rho, rhoExpected, 'RelTol', 1e-4);
            end
            tc.record('t8_isa_dT', m);
        end

        function t9_hot_day_hover_sinks(tc)
            % Hover command computed for sea-level density (1.225), flown at
            % home on a +20 K day: the thinner air gives less thrust and the
            % vehicle sinks at a = g (1 - rho/rho_ref) to start with.
            veh = plant_params();
            m = struct();
            for dT = [0 20]
                envp = environment_params();
                envp.delta_isa_k = dT;
                out = tc.simulateHarness(envp, 3, veh.rho_ref);
                t = out.truth.vel_n.Time;
                vd = out.truth.vel_n.Data(:, 3);
                z = out.truth.pos_n.Data(:, 3);
                rho = isa_troposphere(envp.home.alt_msl_m + 10, envp.isa, dT, envp.g);
                aExpected = envp.g*(1 - rho/veh.rho_ref);
                i = find(t >= 0.2, 1);
                aStart = vd(i)/t(i);
                key = sprintf('dT_%d', dT);
                m.(key) = struct('rho', rho, 'accel_down_expected', aExpected, ...
                    'accel_down_first_0p2s', aStart, 'sink_m_3s', z(end) - z(1), ...
                    'vel_down_3s', vd(end));
                tc.verifyEqual(aStart, aExpected, 'RelTol', 0.02);
                tc.verifyGreaterThan(z(end) - z(1), 0);
            end
            tc.record('t9_hot_day', m);
            % The hot day sinks much more than the standard day.
            tc.verifyGreaterThan(m.dT_20.sink_m_3s, 5*m.dT_0.sink_m_3s);
        end

        function t6_dryden_statistics(tc)
            % 10 m above home, 5 m/s airspeed, level: body axes = NED.
            % Drop the first 100 s (filters start at rest), then use 3600 s.
            % L_u/V is about 13 s, so 600 s holds only ~45 correlation times
            % and sigma_u, sigma_v scatter about 7% (1 sigma) between seeds;
            % 3600 s brings that to about 3% for a 15% tolerance.
            envp = environment_params();
            envp.turb.enable = true;
            h = 10; V = 5;
            out = tc.simulate(envp, 3700, tc.kin([0; 0; -h], [V; 0; 0]), 100);
            t = out.env.wind_n.Time;
            keep = t >= 100;
            w = out.env.wind_n.Data(keep, :);
            dt = t(2) - t(1);

            [sigma, L] = tc.drydenSpec(envp, h);
            % 1/e crossing of the autocorrelation: tau = L/V for u
            % (exponential); for v, w (1 - x/2) e^-x = e^-1 at x = 0.6243.
            xStar = fzero(@(x) (1 - x/2).*exp(-x) - exp(-1), 0.6);
            tauExpected = [1 xStar xStar].*L/V;
            s = std(w);
            tau = zeros(1, 3);
            for k = 1:3
                tau(k) = tc.efoldTime(w(:, k), dt);
            end
            tc.record('t6_dryden', struct('sigma_expected', sigma, 'sigma_measured', s, ...
                'L_m', L, 'tau_expected_s', tauExpected, 'tau_measured_s', tau, ...
                'tau_over_L_V', tau./(L/V)));

            tc.verifyEqual(s, sigma, 'RelTol', 0.15);
            tc.verifyLessThan(max(tau./tauExpected), 1.5);
            tc.verifyGreaterThan(min(tau./tauExpected), 1/1.5);
        end

        function t7_seed_repeatability(tc)
            envp = environment_params();
            envp.turb.enable = true;
            kin = tc.kin([0; 0; -10], [5; 0; 0]);
            a = tc.simulate(envp, 20, kin, 40);
            b = tc.simulate(envp, 20, kin, 40);
            envp.turb.seed = envp.turb.seed + 100;
            c = tc.simulate(envp, 20, kin, 40);
            dAB = max(abs(a.env.wind_n.Data - b.env.wind_n.Data), [], 'all');
            dAC = max(abs(a.env.wind_n.Data - c.env.wind_n.Data), [], 'all');
            tc.record('t7_seed', struct('same_seed_max_diff', dAB, 'other_seed_max_diff', dAC));

            tc.verifyEqual(dAB, 0);
            tc.verifyGreaterThan(dAC, 0.1);
        end
    end

    methods
        function out = simulate(tc, envp, tStop, kin, decimation)
            %SIMULATE Run plant_environment with a constant KinematicState; return
            %   out.env.<field> as timeseries and out.turb_b.
            if nargin < 5
                decimation = 1;
            end
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(tc.kinInput(kin, tStop), 'kin_state');

            in = Simulink.SimulationInput(tc.Model);
            in = in.setVariable('envp', envp);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(tStop, 17), ...
                'Decimation', num2str(decimation));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);

            out.env = so.yout.get('env').Values;
            out.envp = envp;
        end

        function out = simulateHarness(tc, envp, tStop, rhoCmd)
            %SIMULATEHARNESS Fly plant_propulsion + plant_6dof at 10 m with
            %   plant_environment closing the loop, on the hover command for
            %   air density rhoCmd (default: the actual ISA density there, so
            %   it holds altitude). Returns out.truth, out.env.
            if nargin < 4
                rhoCmd = isa_troposphere(envp.home.alt_msl_m + 10, envp.isa, ...
                    envp.delta_isa_k, envp.g);
            end
            tc.buildHarness();
            [pp, veh, uHover] = tc.hoverSetup(rhoCmd);

            tt = [0; tStop];
            cmd.t_us = timeseries(uint64(tt*1e6), tt);
            cmd.motor = constTs(tt, single([uHover*ones(4, 1); zeros(4, 1)]));
            cmd.num_motors = constTs(tt, uint8(4));
            cmd.armed = constTs(tt, true);
            ds = Simulink.SimulationData.Dataset;
            ds = ds.addElement(cmd, 'actuator_cmd');

            in = Simulink.SimulationInput(tc.Harness);
            in = in.setVariable('pp', pp);
            in = in.setVariable('veh', veh);
            in = in.setVariable('envp', envp);
            in = in.setExternalInput(ds);
            in = in.setModelParameter('StopTime', num2str(tStop, 17));
            so = sim(in);
            tc.assertEmpty(so.ErrorMessage);

            out.truth = so.yout.get('plant_truth').Values;
            out.env = so.yout.get('env').Values;
        end

        function buildHarness(tc)
            % actuator_cmd -> plant_propulsion -> wrench -> plant_6dof ->
            % kin_state -> plant_environment -> env, back into both plants.
            % kin_state has no feedthrough from env, so there is no algebraic
            % loop; the harness makes any algebraic loop an error to prove it.
            % rho reaches plant_propulsion here; its rho scaling stays off
            % unless pp.sim.rho_scaling is set.
            if bdIsLoaded(tc.Harness)
                return
            end
            load_system(fullfile(tc.PlantDir, 'plant_6dof.slx'));
            load_system(fullfile(tc.PlantDir, 'plant_propulsion.slx'));
            load_system(fullfile(tc.PlantDir, 'plant_environment.slx'));
            h = tc.Harness;
            new_system(h);
            set_param(h, 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
                'FixedStep', '0.25e-3', 'SaveOutput', 'on', 'OutputSaveName', 'yout', ...
                'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on', ...
                'LimitDataPoints', 'off', 'AlgebraicLoopMsg', 'error');
            add_block('simulink/Sources/In1', [h '/actuator_cmd'], ...
                'Position', [30 53 60 67], 'OutDataTypeStr', 'Bus: ActuatorCommand', ...
                'Interpolate', 'off');
            % The plants go in as plain subsystems holding a copy of each
            % model's contents, not as Model blocks. Simulink treats a Model
            % block as feeding every input through to every output if any
            % input feeds through to any output (plant_6dof's env -> plant_truth
            % does), so even the feedthrough-free kin_state port would close an
            % algebraic loop. Inside one flattened diagram it checks feedthrough
            % block by block and the integrators break the loop.
            addPlant(h, 'propulsion', 'plant_propulsion', [150 40 300 120]);
            addPlant(h, 'body', 'plant_6dof', [400 40 550 180]);
            addPlant(h, 'environment', 'plant_environment', [400 260 550 320]);
            add_block('simulink/Sinks/Out1', [h '/plant_truth'], ...
                'Position', [700 103 730 117], 'OutDataTypeStr', 'Bus: PlantTruth');
            add_block('simulink/Sinks/Out1', [h '/env'], ...
                'Position', [700 273 730 287], 'OutDataTypeStr', 'Bus: EnvState');
            add_block('simulink/Sinks/Terminator', [h '/term_motor'], 'Position', [400 200 420 220]);
            add_block('simulink/Sinks/Terminator', [h '/term_vstate'], 'Position', [650 50 670 70]);
            add_block('simulink/Sinks/Terminator', [h '/term_euler'], 'Position', [650 150 670 170]);
            add_block('simulink/Sinks/Terminator', [h '/term_turb'], 'Position', [650 300 670 320]);
            % Name the lines: yout elements take the signal name.
            names = {'actuator_cmd/1', 'propulsion/1',  'actuator_cmd'
                     'environment/1',  'propulsion/2',  'env'
                     'environment/1',  'body/2',        'env'
                     'environment/1',  'env/1',         'env'
                     'environment/2',  'term_turb/1',   'turb_b'
                     'propulsion/1',   'body/1',        'wrench'
                     'propulsion/2',   'term_motor/1',  'motor_state'
                     'body/1',         'term_vstate/1', 'vehicle_state'
                     'body/2',         'plant_truth/1', 'plant_truth'
                     'body/3',         'term_euler/1',  'euler_deg'
                     'body/4',         'environment/1', 'kin_state'};
            for k = 1:size(names, 1)
                l = add_line(h, names{k, 1}, names{k, 2});
                set_param(l, 'Name', names{k, 3});
            end
            save_system(h, fullfile(tc.HarnessDir, [h '.slx']));
        end

        function [pp, veh, uHover] = hoverSetup(~, rho)
            % Quad at z = -10 m, motors at the speed the hover command holds,
            % with the command computed for air density rho (same setup as
            % test_plant_propulsion t7).
            pp = propulsion_params();
            veh = plant_params();
            veh.pos0_n = [0; 0; -10];
            n = pp.frame.num_motors;
            g = environment_params().g;
            omegaHover = sqrt(veh.mass*g/(n*pp.prop.kt*rho/pp.sim.rho_ref));
            uHover = (omegaHover/pp.prop.omega_max - pp.prop.idle)/(1 - pp.prop.idle);
            uHover = double(single(uHover));
            uEsc = pp.prop.idle + (1 - pp.prop.idle)*uHover;
            pp.sim.omega0 = [pp.prop.omega_max*uEsc*ones(n, 1); zeros(8 - n, 1)];
        end

        function [sigma, L] = drydenSpec(~, envp, h_m)
            % MIL-F-8785C low-altitude sigmas and scale lengths [u v w], SI.
            ft = 0.3048;
            h_ft = h_m/ft;
            k = 0.177 + 0.000823*h_ft;
            sigma_w = 0.1*envp.turb.w20;
            sigma_uv = sigma_w/k^0.4;
            L_uv = h_ft/k^1.2*ft;
            sigma = [sigma_uv sigma_uv sigma_w];
            L = [L_uv L_uv h_m];
        end

        function tau = efoldTime(~, x, dt)
            % First lag where the normalized autocorrelation drops below 1/e.
            x = x - mean(x);
            n = numel(x);
            f = fft(x, 2^nextpow2(2*n));
            r = real(ifft(abs(f).^2));
            r = r(1:n)./(n - (0:n-1)');
            r = r/r(1);
            tau = (find(r < exp(-1), 1) - 1)*dt;
        end

        function k = kin(~, pos_n, vel_n)
            % Level, not rotating, at pos_n moving at vel_n.
            if nargin < 3
                vel_n = zeros(3, 1);
            end
            k.pos_n = pos_n;
            k.vel_n = vel_n;
            k.q_nb = [1; 0; 0; 0];
            k.omega_b = zeros(3, 1);
        end

        function s = kinInput(~, kin, tStop)
            tt = [0; tStop];
            s.pos_n = constTs(tt, kin.pos_n);
            s.vel_n = constTs(tt, kin.vel_n);
            s.q_nb = constTs(tt, kin.q_nb);
            s.omega_b = constTs(tt, kin.omega_b);
        end

        function e = final(~, env)
            names = fieldnames(env);
            for k = 1:numel(names)
                d = env.(names{k}).Data;
                e.(names{k}) = d(end, :).';
            end
        end

        function record(tc, name, value)
            tc.Metrics(name) = value;
            tc.log(1, sprintf('%s: %s', name, jsonencode(value)));
        end
    end
end

function addPlant(h, name, mdl, pos)
% Subsystem in harness h holding a copy of model mdl's contents (same ports,
% in the same order). mdl must be loaded.
blk = [h '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', blk, 'Position', pos);
Simulink.SubSystem.deleteContents(blk);
Simulink.BlockDiagram.copyContentsToSubsystem(mdl, blk);
end

function ts = constTs(tt, value)
ts = timeseries(repmat(value(:).', numel(tt), 1), tt);
end
