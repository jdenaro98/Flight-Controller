function buses = define_buses()
%DEFINE_BUSES Create the Simulink.Bus objects shared by the models and harnesses.
%   Assigns ActuatorCommand, AllocationStatus, AttitudeSetpoint, BaroSample,
%   BatteryStatus, BodyWrench, EnvState, FlightMode, GpsFix, HomePosition,
%   ImuSample, KinematicState, MagSample, MotorState, PlantTruth,
%   PositionSetpoint, RateSetpoint, RcInput, TorqueThrustDemand and
%   VehicleState in the base workspace (where Simulink resolves bus types)
%   and also returns them in a struct. Field names, units and frames follow
%   ICD-000 to ICD-004 and ICD-006.
%   Plant buses are double (plant precision) except time stamps and flags.
%   Flight-core buses (ActuatorCommand, ICD-001 sensors, VehicleState,
%   HomePosition, the ICD-003 control chain) are single, as the flight core
%   uses them.

% ICD-001 sensor messages, exactly as the flight core receives them (single,
% except lat/lon double and integer time stamps and counters).
buses.ImuSample = makeBus('IMU sample in body frame (ICD-001)', {
    el('t_us',       1, 'us',    'uint64')
    el('gyro_b',     3, 'rad/s', 'single')
    el('accel_b',    3, 'm/s^2', 'single')
    el('gyro_raw_b', 3, 'rad/s', 'single')
    el('temp_c',     1, 'degC',  'single')
    el('clip_count', 1, '',      'uint16')
    el('valid',      1, '',      'boolean')
    el('instance',   1, '',      'uint8')
    });

buses.MagSample = makeBus('Magnetometer sample in body frame (ICD-001)', {
    el('t_us',     1, 'us', 'uint64')
    el('field_b',  3, 'G',  'single')
    el('valid',    1, '',   'boolean')
    el('instance', 1, '',   'uint8')
    });

buses.BaroSample = makeBus('Barometer sample (ICD-001)', {
    el('t_us',        1, 'us',   'uint64')
    el('pressure_pa', 1, 'Pa',   'single')
    el('temp_c',      1, 'degC', 'single')
    el('valid',       1, '',     'boolean')
    });

buses.GpsFix = makeBus('GNSS fix (ICD-001)', {
    el('t_us',      1, 'us',  'uint64')
    el('lat_rad',   1, 'rad', 'double')
    el('lon_rad',   1, 'rad', 'double')
    el('alt_m',     1, 'm',   'single')
    el('vel_n',     3, 'm/s', 'single')
    el('h_acc_m',   1, 'm',   'single')
    el('v_acc_m',   1, 'm',   'single')
    el('s_acc_mps', 1, 'm/s', 'single')
    el('num_sats',  1, '',    'uint8')
    el('fix_type',  1, '',    'uint8')
    el('valid',     1, '',    'boolean')
    });

% Pilot input: channels -1..+1, throttle 0..1 (the driver maps it).
buses.RcInput = makeBus('RC receiver input, normalized (ICD-001)', {
    el('t_us',     1,  'us', 'uint64')
    el('channels', 16, '',   'single')
    el('rssi',     1,  '%',  'uint8')
    el('failsafe', 1,  '',   'boolean')
    el('valid',    1,  '',   'boolean')
    });

% NaN current = no current sensor.
buses.BatteryStatus = makeBus('Battery pack voltage and current (ICD-001)', {
    el('t_us',      1, 'us', 'uint64')
    el('voltage_v', 1, 'V',  'single')
    el('current_a', 1, 'A',  'single')
    el('valid',     1, '',   'boolean')
    });

% ICD-004 ActuatorCommand, as the flight core produces it (motor is f32).
buses.ActuatorCommand = makeBus('Normalized motor commands from allocation (ICD-004)', {
    el('t_us',       1, 'us', 'uint64')
    el('motor',      8, '',   'single')
    el('num_motors', 1, '',   'uint8')
    el('armed',      1, '',   'boolean')
    });

% ICD-003 control chain (single, as the flight core uses it).
buses.FlightMode = makeBus('Flight mode and controller enables (ICD-003)', {
    el('t_us',            1, 'us', 'uint64')
    el('mode',            1, '',   'uint8')
    el('armed',           1, '',   'boolean')
    el('flags',           1, '',   'uint16')
    el('failsafe_reason', 1, '',   'uint8')
    });

% NaN in a pos_n axis = not position-controlled; NaN vel_n/accel_n = no
% feed-forward; NaN yaw_rad = hold the heading (and integrate yaw_rate);
% NaN hover_thrust = use the pos.hover_thrust parameter.
buses.PositionSetpoint = makeBus('Position, velocity and heading setpoint (ICD-003)', {
    el('t_us',     1, 'us',    'uint64')
    el('pos_n',    3, 'm',     'single')
    el('vel_n',    3, 'm/s',   'single')
    el('accel_n',  3, 'm/s^2', 'single')
    el('yaw_rad',  1, 'rad',   'single')
    el('yaw_rate', 1, 'rad/s', 'single')
    el('hover_thrust', 1, '',  'single')
    });

buses.AttitudeSetpoint = makeBus('Attitude setpoint (ICD-003)', {
    el('t_us',        1, 'us',    'uint64')
    el('q_nb_sp',     4, '',      'single')
    el('yaw_rate_ff', 1, 'rad/s', 'single')
    el('thrust',      1, '',      'single')
    });

buses.RateSetpoint = makeBus('Body-rate setpoint (ICD-003)', {
    el('t_us',      1, 'us',    'uint64')
    el('rate_b_sp', 3, 'rad/s', 'single')
    el('thrust',    1, '',      'single')
    });

buses.TorqueThrustDemand = makeBus('Normalized torque and thrust demand to allocation (ICD-003)', {
    el('t_us',     1, 'us', 'uint64')
    el('torque_b', 3, '',   'single')
    el('thrust',   1, '',   'single')
    });

buses.AllocationStatus = makeBus('Saturation feedback from allocation (ICD-003)', {
    el('t_us',      1, 'us', 'uint64')
    el('saturated', 4, '',   'boolean')
    });

buses.BodyWrench = makeBus('Body-frame force and moment at the CG (ICD-006)', {
    el('force_b',  3, 'N')
    el('moment_b', 3, 'N*m')
    });

buses.EnvState = makeBus('Environment seen by the vehicle (ICD-006)', {
    el('g_n',         3, 'm/s^2')
    el('wind_n',      3, 'm/s')
    el('rho',         1, 'kg/m^3')
    el('pressure_pa', 1, 'Pa')
    el('temp_k',      1, 'K')
    el('mag_n',       3, 'G')
    });

% Integrator outputs of plant_6dof only, so this port has no direct
% feedthrough from the plant's inputs. plant_environment reads it, which lets
% the plant and the environment be wired in a loop without an algebraic loop.
buses.KinematicState = makeBus('Rigid-body states straight from plant_6dof''s integrators (ICD-006)', {
    el('pos_n',   3, 'm')
    el('vel_n',   3, 'm/s')
    el('q_nb',    4, '')
    el('omega_b', 3, 'rad/s')
    });

buses.MotorState = makeBus('Per-motor truth from plant_propulsion (ICD-006)', {
    el('omega',  8, 'rad/s')
    el('thrust', 8, 'N')
    el('batt_v', 1, 'V')
    });

buses.PlantTruth = makeBus('Truth signals for sensor models and tests (ICD-006)', {
    el('t_s',              1, 's')
    el('specific_force_b', 3, 'm/s^2')
    el('rate_b',           3, 'rad/s')
    el('ang_accel_b',      3, 'rad/s^2')
    el('q_nb',             4, '')
    el('pos_n',            3, 'm')
    el('vel_n',            3, 'm/s')
    el('on_ground',        1, '', 'boolean')
    });

% ICD-002 VehicleState, single as the flight core uses it. plant_6dof's truth
% copy is cast to single too, so the truth/estimate switch is a plain switch.
buses.VehicleState = makeBus('Vehicle state from the estimator or the plant truth (ICD-002)', {
    el('t_us',        1, 'us',      'uint64')
    el('q_nb',        4, '',        'single')
    el('rate_b',      3, 'rad/s',   'single')
    el('ang_accel_b', 3, 'rad/s^2', 'single')
    el('accel_n',     3, 'm/s^2',   'single')
    el('vel_n',       3, 'm/s',     'single')
    el('pos_n',       3, 'm',       'single')
    el('gyro_bias_b', 3, 'rad/s',   'single')
    el('att_valid',   1, '',        'boolean')
    el('vel_valid',   1, '',        'boolean')
    el('pos_valid',   1, '',        'boolean')
    el('alt_valid',   1, '',        'boolean')
    el('att_std_rad', 1, 'rad',     'single')
    el('pos_std_m',   3, 'm',       'single')
    el('on_ground',   1, '',        'boolean')
    });

buses.HomePosition = makeBus('Origin of the N frame (ICD-002)', {
    el('t_us',    1, 'us',  'uint64')
    el('lat_rad', 1, 'rad', 'double')
    el('lon_rad', 1, 'rad', 'double')
    el('alt_m',   1, 'm',   'single')
    el('valid',   1, '',    'boolean')
    });

names = fieldnames(buses);
for k = 1:numel(names)
    assignin('base', names{k}, buses.(names{k}));
end
end

function b = makeBus(description, elements)
b = Simulink.Bus;
b.Description = description;
b.Elements = vertcat(elements{:});
end

function e = el(name, dims, unit, dtype)
if nargin < 4
    dtype = 'double';
end
e = Simulink.BusElement;
e.Name = name;
e.Dimensions = dims;
e.DataType = dtype;
e.Unit = unit;
end
