function ml = mode_logic_params()
%MODE_LOGIC_PARAMS Tunable parameters for fsw_mode_logic (ICD-005 rc.*, batt.*, mode logic groups).
%   ml = mode_logic_params() returns the struct the model reads as the base
%   workspace variable `ml`. Everything numeric is single (flight core),
%   channel maps and mode slots are uint8.
%
%   RC channel conventions (ICD-001 RcInput after the driver's mapping):
%   roll +1 = right, pitch +1 = stick forward (nose down), yaw +1 = right
%   (clockwise seen from above), throttle 0..1, switches -1..+1.
s = @single;

%% RC (ICD-005 rc.*)
% Channel (1..16) for roll, pitch, yaw, throttle, arm switch, mode switch,
% nav switch. 0 = not used (only the nav switch may be unused). This
% default is AERT; the board's map comes from its build-time config.
ml.rc_map = uint8([1; 2; 3; 4; 5; 6; 7]);
% 3-position switches: low < -1/3, mid, high > 1/3. ICD-003 mode numbers:
% 1 ACRO, 2 ANGLE, 3 ALT_HOLD, 4 POS_HOLD, 5 RTL, 6 LAND. AUTOTUNE (8)
% flies as ALT_HOLD (ANGLE without an altitude estimate) and reports mode
% 8 while fsw_autotune excites the rate loop.
% Mode switch: the mode for each position (not RTL).
ml.mode_slots = uint8([2; 3; 4]);
% Nav switch: for each position 0 (the mode switch decides) or a mode
% that overrides the mode switch.
ml.nav_slots = uint8([0; 4; 5]);
ml.rc_deadband = s(0.02);             % roll/pitch/yaw stick deadband (fraction of full stick)
% Stick smoothing: two first-order low-passes in series at this corner
% (25 Hz: 10-90% in 21 ms), so a 50-150 Hz RC packet staircase doesn't reach
% the rate controller's feed-forward as steps.
ml.rc_smooth_hz = s(25);

%% Stick shaping
% ACRO: rate = max*((1-expo)*x + expo*x^3), per body axis (600/600/400 deg/s).
ml.acro_rate_max = s(deg2rad([600; 600; 400]));
ml.acro_expo = s([0.4; 0.4; 0.4]);
ml.angle_max = s(deg2rad(40));        % ANGLE: tilt at full roll/pitch stick (the stick vector's length)
% Yaw stick in ANGLE, ALT_HOLD and POS_HOLD: heading rate at full stick
% (fsw_attitude_ctrl clamps yaw rate at att.rate_limit(3) = 1.5 rad/s).
ml.yaw_rate_max = s(1.5);
ml.stick_expo = s(0.3);               % expo on the yaw stick outside ACRO
ml.yaw_err_max = s(0.5);              % rad, ANGLE heading setpoint kept within this of the heading
% Manual collective (ACRO, ANGLE): piecewise linear, throttle 0 -> 0, 0.5 ->
% hover_thrust, 1 -> thr_max, so mid-stick hovers.
ml.hover_thrust = s(0.154);           % = pos.hover_thrust (7" placeholders); also the estimator's start
ml.thr_max = s(1.0);
% ALT_HOLD and POS_HOLD: throttle within 0.5 +- thr_deadband holds the
% height, outside it is a climb/descent rate up to vel_max_up/down.
ml.thr_deadband = s(0.1);
ml.vel_max_up = s(3);                 % m/s (= pos.vel_max_up)
ml.vel_max_down = s(1.5);             % m/s (= pos.vel_max_down)
ml.vel_max_xy = s(5);                 % m/s, POS_HOLD speed at full stick (= pos.vel_max_xy)
% ALT_HOLD: full roll/pitch stick is an acceleration of g*tan(alt_tilt_max)
% (fsw_pos_ctrl then limits it to pos.acc_max_xy).
ml.alt_tilt_max = s(deg2rad(30));
% Sticks centred: brake with a zero velocity setpoint, then hold the
% position (or height) reached once the speed is below this.
ml.hold_latch_vel = s(0.3);           % m/s

%% Arming and disarming
ml.arm_thr_max = s(0.05);             % throttle must be below this to arm
ml.arm_tilt_max = s(deg2rad(30));     % and the vehicle within this of level
ml.disarm_thr = s(0.1);               % "throttle low" for the auto-disarm
ml.disarm_land_s = s(2);              % landed (and throttle low or an automatic mode) this long -> disarm
ml.disarm_preflight_s = s(10);        % armed, never took off, throttle low this long -> disarm

%% Land detector (replaces the estimator's on_ground placeholder)
ml.land_vz_max = s(0.3);              % m/s
ml.land_vxy_max = s(0.5);             % m/s
ml.land_rate_max = s(0.5);            % rad/s, every body axis
ml.land_thr_frac = s(0.6);            % manual modes: collective below this x hover_thrust
ml.land_time_s = s(1.0);              % all conditions this long -> landed
ml.land_contact_s = s(0.2);            % descent stalled this long -> stop steering horizontally
ml.takeoff_thr_frac = s(0.8);         % manual modes: collective above this x hover_thrust -> airborne
ml.takeoff_climb_m = s(0.3);          % or climbed this far above the landed height
ml.takeoff_vz = s(0.3);               % or climbing faster than this, m/s
ml.airmode = s(1);                    % FlightMode bit5 while airborne (1) or never (0)

%% LAND and RTL
ml.land_speed = s(0.7);               % m/s descent
ml.rtl_alt = s(15);                   % m above home: climb to this first if lower
ml.rtl_direct_radius = s(3);          % m from home: land straight away
ml.rtl_arrive_radius = s(1);          % m from home and
ml.rtl_arrive_vel = s(0.5);           % m/s: arrived
ml.rtl_settle_s = s(2);               % hover over home this long, then land

%% Failsafes
ml.fs_rc_timeout_s = s(0.5);          % RC bad this long -> RC-loss failsafe (shorter gaps hold the last sticks)
ml.batt_cells = s(6);                 % ICD-005 batt.cells (7" placeholders: 6S)
ml.batt_v_low = s(3.5);               % V/cell -> RTL (once per flight)
ml.batt_v_crit = s(3.3);              % V/cell -> LAND (once per flight)
ml.batt_tau_s = s(1);                 % s, low-pass on the cell voltage (sag on punches)
ml.batt_time_s = s(2);                % filtered voltage below a threshold this long
ml.fence_radius = s(300);             % m from home, 0 = no geofence -> RTL
ml.fence_alt = s(120);                % m above home -> RTL

%% Hover-thrust estimator (fed to fsw_pos_ctrl in PositionSetpoint.hover_thrust)
ml.hte_enable = s(1);                 % 0: send NaN, fsw_pos_ctrl uses pos.hover_thrust
ml.hte_tau_s = s(2);                  % s, low-pass time constant
ml.hte_airborne_s = s(1);             % start this long after takeoff
ml.hte_acc_max = s(2);                % m/s^2, only while |accel_n(3)| is below this
ml.hte_tilt_max = s(deg2rad(30));     % and the tilt below this
ml.hte_min = s(0.077);                % clamp, 0.5x
ml.hte_max = s(0.31);                 % and 2x the 7" hover_thrust

ml.dt = s(0.002);                     % s, 500 Hz (with the attitude controller)
end
