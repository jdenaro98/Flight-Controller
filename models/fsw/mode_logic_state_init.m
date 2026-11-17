function s = mode_logic_state_init(ml)
%MODE_LOGIC_STATE_INIT Initial mode logic state (all of it, in one struct).
%   s = mode_logic_state_init(ml). Numeric fields take the class of ml.dt
%   (single in the model, double in the numerics test). The model holds s
%   in one Unit Delay (bus ModeLogicState, made by mode_logic_buses.m).
z = zeros('like', ml.dt);

% Pilot input
s.rc_seen = false;                    % a good RC packet has arrived since boot
s.rc_bad_s = z;                       % s the RC input has been bad
s.raw = zeros(4, 1, 'like', ml.dt);    % roll, pitch, yaw, throttle as received (last good RC)
s.stick1 = zeros(4, 1, 'like', ml.dt); % first smoothing stage
s.stick2 = zeros(4, 1, 'like', ml.dt); % second stage (the sticks used)
s.arm_sw = false;                     % arm switch (last good RC)
s.arm_sw_prev = false;                % last step's, for the rising edge
s.arm_sw_low_seen = false;            % switch seen low since boot / the last disarm
s.req_mode = uint8(2);                % mode the switches ask for (ANGLE until RC arrives)
s.req_prev = uint8(2);
s.sw_pos = uint8(0);                  % mode + 3*(nav - 1) switch positions (1..9), 0 until RC arrives

% Arming, active mode, failsafe
s.armed = false;
s.mode = uint8(0);                    % active mode, last step (entry detection)
s.armed_s = z;                        % s since arming
s.fs_active = false;                  % a failsafe action holds until the pilot moves a switch
s.fs_mode = uint8(0);                 % its mode (RTL, LAND or FAILSAFE)
s.fs_reason = uint8(0);
s.fs_sw = uint8(0);                   % sw_pos when the failsafe started
s.low_latched = false;                % low/critical battery action taken this flight
s.crit_latched = false;

% Battery
s.batt_seen = false;
s.batt_v = z;                         % V/cell, filtered
s.low_s = z;
s.crit_s = z;

% Land detector
s.landed = true;
s.airborne_once = false;              % took off since arming
s.land_alt = z;                       % m, pos_n(3) when last landed
s.land_s = z;                         % s the landed conditions have held
s.air_s = z;                          % s since takeoff
s.disarm_s = z;                       % s the auto-disarm conditions have held

% Setpoint generation
s.psi = z;                            % rad, last good heading
s.psi_sp = z;                         % rad, ANGLE heading setpoint
s.xy_latched = false;                 % POS_HOLD/LAND horizontal hold
s.hold_xy = zeros(2, 1, 'like', ml.dt);
s.z_latched = false;                  % ALT_HOLD/POS_HOLD height hold
s.hold_z = z;
s.rtl_phase = uint8(0);               % 0 climb, 1 return, 2 settle over home, 3 done (land)
s.rtl_z = z;                          % m, pos_n(3) to return at
s.rtl_s = z;

s.hover_est = ml.hover_thrust;        % hover-thrust estimate (kept across flights)
s.nonfinite_count = uint32(0);        % steps with a non-finite input
end
