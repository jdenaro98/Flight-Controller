function [s, mode, pos_sp, att_sp, rate_sp, status] = mode_logic_step(s, rc, vs, batt, demand, ml)
%MODE_LOGIC_STEP One 500 Hz step of the flight mode logic.
%   [s, mode, pos_sp, att_sp, rate_sp, status] = mode_logic_step(s, rc, vs, batt, demand, ml)
%   s       mode logic state (mode_logic_state_init.m), returned updated
%   rc      ICD-001 RcInput (channels per ml.rc_map, failsafe, valid)
%   vs      ICD-002 VehicleState (q_nb, rate_b, accel_n, vel_n, pos_n,
%           validity flags, t_us)
%   batt    ICD-001 BatteryStatus (voltage_v, valid)
%   demand  ICD-003 TorqueThrustDemand of the previous step (its thrust
%           feeds the hover-thrust estimator)
%   ml      parameters (mode_logic_params.m)
%   mode    ICD-003 FlightMode: active mode, armed, controller enables,
%           integrators_frozen while landed, airmode while airborne,
%           failsafe reason
%   pos_sp  ICD-003 PositionSetpoint (ALT_HOLD, POS_HOLD, RTL, LAND,
%           FAILSAFE), with mode logic's hover-thrust estimate
%   att_sp  ICD-003 AttitudeSetpoint (ANGLE)
%   rate_sp ICD-003 RateSetpoint (ACRO)
%   status  ModeLogicStatus: requested mode, RC and battery state, failing
%           arming checks, land detector, holds, RTL phase
%   The scheduler feeds the attitude controller pos_ctrl's AttitudeSetpoint
%   when flags bit2 is set and att_sp otherwise, and the rate controller
%   the attitude controller's output when bit1 is set and rate_sp
%   otherwise (ICD-003). Outputs are for vs.t_us. Numeric outputs take the
%   class of ml.dt: single in the model, double in the numerics test.
%
%   Each step: RC and battery in; arming (switch rising edge, all checks
%   passing) and disarming (switch low, or landed for a while); failsafes
%   (RC loss, battery, geofence; they hold until the pilot moves the mode
%   or nav switch);
%   the active mode (the requested one, degraded to what the estimator
%   supports); its setpoints; the land detector; the hover-thrust
%   estimate.
%#codegen
dt = ml.dt;
c = @(v) cast(v, 'like', dt);
z = zeros('like', dt);
g = c(9.80665);

% ICD-003 mode numbers and failsafe reasons
ACRO = uint8(1); ANGLE = uint8(2); ALT_HOLD = uint8(3); POS_HOLD = uint8(4);
RTL = uint8(5); LAND = uint8(6); FAILSAFE = uint8(7);
FS_RC = uint8(1); FS_BATT = uint8(2); FS_EST = uint8(3); FS_FENCE = uint8(4);

%% Vehicle state
q = c(vs.q_nb);
p = c(vs.pos_n);
v = c(vs.vel_n);
a = c(vs.accel_n);
w = c(vs.rate_b);
nq = sqrt(q.'*q);
stateOk = all(isfinite([q; p; v; a; w])) && nq > c(0.5);
cosTilt = ones('like', dt);
if stateOk
    R = quat_to_dcm(q/nq);
    s.psi = atan2(R(2, 1), R(1, 1));
    cosTilt = R(3, 3);
else
    p = zeros(3, 1, 'like', dt); v = p; a = p; w = p;
end
psi = s.psi;
attOk = stateOk && vs.att_valid;
altOk = attOk && vs.alt_valid;
velOk = attOk && vs.vel_valid;
posOk = velOk && vs.pos_valid;

%% RC: validity, smoothed sticks, switches
ch = c(rc.channels);
used = [chanVal(ch, ml.rc_map(1)); chanVal(ch, ml.rc_map(2)); chanVal(ch, ml.rc_map(3))
        chanVal(ch, ml.rc_map(4)); chanVal(ch, ml.rc_map(5)); chanVal(ch, ml.rc_map(6))
        chanVal(ch, ml.rc_map(7))];
rcFinite = all(isfinite(used));
rcOk = rc.valid && ~rc.failsafe && rcFinite;
bad = (rc.valid && ~rcFinite) || ~stateOk;
if rcOk
    s.rc_bad_s = z;
    s.raw = [min(max(used(1:3), c(-1)), c(1)); min(max(used(4), z), c(1))];
    if ~s.rc_seen
        s.stick1 = s.raw;
        s.stick2 = s.raw;
        s.rc_seen = true;
    end
    k = dt/(dt + 1/(2*pi*ml.rc_smooth_hz));
    s.stick1 = s.stick1 + k*(s.raw - s.stick1);
    s.stick2 = s.stick2 + k*(s.stick1 - s.stick2);
    s.arm_sw = used(5) > c(0.5);
    % Mode switch picks a mode_slots entry; a nav switch position whose
    % nav_slots entry isn't 0 overrides it.
    modePos = swPos(used(6));
    navPos = uint8(1);
    if ml.rc_map(7) > 0
        navPos = swPos(used(7));
    end
    req = ml.mode_slots(modePos);
    if ml.nav_slots(navPos) > 0
        req = ml.nav_slots(navPos);
    end
    s.req_mode = req;
    s.sw_pos = modePos + 3*(navPos - 1);
else
    s.rc_bad_s = min(s.rc_bad_s + dt, c(1e3));
end
rcLost = ~s.rc_seen || (~rcOk && s.rc_bad_s >= ml.fs_rc_timeout_s - dt/2);
sticks = s.stick2;                    % held while the RC is bad
thr = sticks(4);
thrRaw = s.raw(4);                    % arming and disarming use the stick as it is
if ~s.arm_sw
    s.arm_sw_low_seen = true;
end
armRise = s.arm_sw && ~s.arm_sw_prev;
s.arm_sw_prev = s.arm_sw;
if s.req_mode ~= s.req_prev
    s.rtl_phase = uint8(0);           % a new request restarts RTL
end

%% Battery
volts = c(batt.voltage_v);
battOk = batt.valid && isfinite(volts) && volts > 0;
bad = bad || (batt.valid && ~isfinite(volts)) || ~isfinite(c(demand.thrust));
if bad
    s.nonfinite_count = s.nonfinite_count + 1;
end
if battOk
    vc = volts/ml.batt_cells;
    if ~s.batt_seen
        s.batt_v = vc;
        s.batt_seen = true;
    end
    s.batt_v = s.batt_v + dt/ml.batt_tau_s*(vc - s.batt_v);
    s.low_s = (s.low_s + dt)*c(s.batt_v < ml.batt_v_low);
    s.crit_s = (s.crit_s + dt)*c(s.batt_v < ml.batt_v_crit);
else
    s.low_s = z;
    s.crit_s = z;
end
% Timers compare against limit - dt/2, so single and double agree on the step.
battLow = s.low_s >= ml.batt_time_s - dt/2;
battCrit = s.crit_s >= ml.batt_time_s - dt/2;

%% Arming checks (bits, 0 = ready) and arming
req = s.req_mode;
reqNav = ~((req == ACRO) || (req == ANGLE && attOk) || (req == ALT_HOLD && altOk) || ...
           (req == POS_HOLD && posOk) || (req == uint8(8) && attOk));
checks = uint16(0);
if ~rcOk, checks = bitor(checks, uint16(1)); end
if thrRaw > ml.arm_thr_max, checks = bitor(checks, uint16(2)); end
if ~attOk, checks = bitor(checks, uint16(4)); end
if ~stateOk || cosTilt < cos(ml.arm_tilt_max), checks = bitor(checks, uint16(8)); end
if battOk && s.batt_v < ml.batt_v_low, checks = bitor(checks, uint16(16)); end
if reqNav, checks = bitor(checks, uint16(32)); end
if ~s.arm_sw_low_seen, checks = bitor(checks, uint16(64)); end

if ~s.armed
    if armRise && checks == 0
        s = armVehicle(s, p(3), psi);
    end
elseif rcOk && ~s.arm_sw
    s = disarmVehicle(s);             % arm switch low: kill, at any time
end

%% Failsafes (armed): RC loss, battery, geofence; nav loss during RTL
if s.armed
    s.armed_s = s.armed_s + dt;
    if rcLost
        if s.landed
            s = disarmVehicle(s);
        elseif s.fs_reason ~= FS_RC
            if posOk
                s = startFailsafe(s, RTL, FS_RC);
            else
                s = startFailsafe(s, FAILSAFE, FS_RC);
            end
        end
    end
end
if s.armed && ~s.landed
    if battCrit && ~s.crit_latched
        s.crit_latched = true;
        s = startFailsafe(s, LAND, FS_BATT);
    end
    if battLow && ~s.low_latched
        s.low_latched = true;
        if posOk && ~s.fs_active
            s = startFailsafe(s, RTL, FS_BATT);
        end
    end
    outside = hypot(p(1), p(2)) > ml.fence_radius || -p(3) > ml.fence_alt;
    if ml.fence_radius > 0 && posOk && outside && ~s.fs_active
        s = startFailsafe(s, RTL, FS_FENCE);
    end
    if s.fs_active && s.fs_mode == RTL && ~posOk
        s.fs_mode = FAILSAFE;
    end
end
if s.fs_active && rcOk && s.sw_pos ~= s.fs_sw
    s.fs_active = false;              % the pilot moved a switch: theirs again
    s.fs_reason = uint8(0);
end

%% Active mode
degraded = false;
eff = uint8(0);
if s.armed
    if s.fs_active
        eff = s.fs_mode;
    else
        if req == RTL && s.rtl_phase == 3
            eff = LAND;               % pilot-selected RTL has arrived: land, whatever the estimator says
        else
            [eff, degraded] = degrade(req, attOk, altOk, posOk);
        end
    end
    if eff == RTL && s.landed
        eff = LAND;                   % no RTL take-offs
    end
end
entering = eff ~= s.mode;
if entering && eff == RTL
    s.rtl_phase = uint8(0);
    s.rtl_s = z;
    s.hold_xy = p(1:2);
    s.rtl_z = min(p(3), -ml.rtl_alt);
    if hypot(p(1), p(2)) < ml.rtl_direct_radius
        s.rtl_phase = uint8(3);       % already home: land here
        eff = LAND;
        if s.fs_active
            s.fs_mode = LAND;
        end
    end
end
if eff ~= s.mode
    switch eff
        case ANGLE
            s.psi_sp = psi;
        case {LAND, FAILSAFE}
            s.hold_xy = p(1:2);
            s.xy_latched = posOk;
        otherwise
            s.xy_latched = false;
    end
    s.z_latched = false;
end
s.mode = eff;
reason = uint8(0);
if s.fs_active
    reason = s.fs_reason;
elseif degraded
    reason = FS_EST;
end

%% Setpoints for the active mode
nanv = c(NaN);
pos_sp.t_us = vs.t_us;
pos_sp.pos_n = [nanv; nanv; nanv];
pos_sp.vel_n = zeros(3, 1, 'like', dt);
pos_sp.accel_n = [nanv; nanv; nanv];
pos_sp.yaw_rad = nanv;
pos_sp.yaw_rate = z;
pos_sp.hover_thrust = nanv;              % set after the estimator update below
att_sp.t_us = vs.t_us;
att_sp.q_nb_sp = yawQuat(psi);
att_sp.yaw_rate_ff = z;
att_sp.thrust = z;
rate_sp.t_us = vs.t_us;
rate_sp.rate_b_sp = zeros(3, 1, 'like', dt);
rate_sp.thrust = z;

st = [deadband(sticks(1), ml.rc_deadband); deadband(sticks(2), ml.rc_deadband)
      deadband(sticks(3), ml.rc_deadband)];
collective = thrCurve(thr, ml);
yawRate = ml.yaw_rate_max*expo(st(3), ml.stick_expo);
if s.landed
    yawRate = z;                      % no spinning up on the ground
end
% Roll/pitch stick as a (forward, right) vector in the heading frame, length <= 1
fr = [st(2); st(1)];
nfr = sqrt(fr.'*fr);
if nfr > 1
    fr = fr/nfr;
    nfr = ones('like', dt);
end
Rpsi = [cos(psi), -sin(psi); sin(psi), cos(psi)];
zDown = z;                            % descent rate commanded (land detector)

switch eff
    case ACRO
        r = ml.acro_rate_max.*[expo(st(1), ml.acro_expo(1)); expo(st(2), ml.acro_expo(2))
                                expo(st(3), ml.acro_expo(3))];
        rate_sp.rate_b_sp = [r(1); -r(2); r(3)];   % stick forward = nose down
        rate_sp.thrust = collective;
    case ANGLE
        if s.landed
            s.psi_sp = psi;
        else
            e = wrapPi(s.psi_sp + yawRate*dt - psi);
            s.psi_sp = wrapPi(psi + min(max(e, -ml.yaw_err_max), ml.yaw_err_max));
        end
        rv = ml.angle_max*[fr(2); -fr(1); z]; % rotation vector: right = +roll, forward = -pitch
        ang = sqrt(rv.'*rv);
        qt = [ones('like', dt); zeros(3, 1, 'like', dt)];
        if ang > c(1e-9)
            qt = [cos(ang/2); sin(ang/2)*rv/ang];
        end
        att_sp.q_nb_sp = quat_mul(yawQuat(s.psi_sp), qt);
        att_sp.yaw_rate_ff = yawRate;
        att_sp.thrust = collective;
    case {ALT_HOLD, POS_HOLD}
        [s, pos_sp, zDown] = heightHold(s, pos_sp, thr, p(3), v(3), ml);
        pos_sp.yaw_rate = yawRate;
        if eff == ALT_HOLD
            % Stick -> horizontal acceleration; velocity setpoint = the
            % measured velocity, so the velocity loop adds nothing.
            if ~s.landed && nfr > 0
                acc = g*tan(nfr*ml.alt_tilt_max)*(Rpsi*fr)/nfr;
                pos_sp.accel_n(1:2) = acc;
            else
                pos_sp.accel_n(1:2) = zeros(2, 1, 'like', dt);
            end
            if ~s.landed && velOk
                pos_sp.vel_n(1:2) = v(1:2);
            end
        elseif s.landed
            s.xy_latched = false;
        elseif nfr > 0
            s.xy_latched = false;
            pos_sp.vel_n(1:2) = ml.vel_max_xy*(Rpsi*fr);
        else
            if ~s.xy_latched && hypot(v(1), v(2)) < ml.hold_latch_vel
                s.xy_latched = true;
                s.hold_xy = p(1:2);
            end
            if s.xy_latched
                pos_sp.pos_n(1:2) = s.hold_xy;
                pos_sp.vel_n(1:2) = [nanv; nanv];
            end
        end
    case RTL
        if s.rtl_phase == 0
            pos_sp.pos_n = [s.hold_xy; s.rtl_z];
            if p(3) <= s.rtl_z + c(0.5)
                s.rtl_phase = uint8(1);
            end
        else
            pos_sp.pos_n = [z; z; s.rtl_z];
            if s.rtl_phase == 1 && hypot(p(1), p(2)) < ml.rtl_arrive_radius && ...
                    hypot(v(1), v(2)) < ml.rtl_arrive_vel
                s.rtl_phase = uint8(2);
                s.rtl_s = z;
            elseif s.rtl_phase == 2
                s.rtl_s = s.rtl_s + dt;
                if s.rtl_s >= ml.rtl_settle_s - dt/2
                    s.rtl_phase = uint8(3);
                    if s.fs_active
                        s.fs_mode = LAND;
                    end
                end
            end
        end
        pos_sp.vel_n = [nanv; nanv; nanv];
    case {LAND, FAILSAFE}
        if eff == LAND && s.xy_latched && posOk
            pos_sp.pos_n(1:2) = s.hold_xy;
            pos_sp.vel_n(1:2) = [nanv; nanv];
        end
        pos_sp.vel_n(3) = ml.land_speed;
        zDown = ml.land_speed;
end
% Ground contact: the descent has stalled (the land detector's timer, last
% step's value). The vehicle can't translate any more and the collective is
% low, so a position error would become a large tilt. Stop steering it.
if zDown > z && s.land_s >= ml.land_contact_s - dt/2 && velOk
    pos_sp.pos_n(1:2) = [nanv; nanv];
    pos_sp.vel_n(1:2) = v(1:2);
end

%% Land detector
manual = eff == ACRO || eff == ANGLE;
if s.armed
    if s.landed
        takeoff = (stateOk && (s.land_alt - p(3) > ml.takeoff_climb_m || -v(3) > ml.takeoff_vz)) || ...
            (manual && collective >= ml.takeoff_thr_frac*ml.hover_thrust);
        if takeoff
            s.landed = false;
            s.airborne_once = true;
            s.land_s = z;
            s.air_s = z;
        end
    else
        s.air_s = s.air_s + dt;
        still = abs(v(3)) < ml.land_vz_max && hypot(v(1), v(2)) < ml.land_vxy_max && ...
            max(abs(w)) < ml.land_rate_max;
        if manual
            cond = still && collective < ml.land_thr_frac*ml.hover_thrust;
        else
            % Descending commanded but not happening: on the ground.
            cond = still && zDown > c(0.1) && v(3) < c(0.3)*zDown;
        end
        s.land_s = (s.land_s + dt)*c(cond && stateOk);
        if s.land_s >= ml.land_time_s - dt/2
            s.landed = true;
            s.land_alt = p(3);
            s.disarm_s = z;
        end
    end
    % Auto-disarm: landed with the throttle low (or in an automatic mode)
    autoMode = eff == RTL || eff == LAND || eff == FAILSAFE;
    cond = s.landed && (autoMode || thrRaw < ml.disarm_thr || ~rcOk);
    s.disarm_s = (s.disarm_s + dt)*c(cond);
    limit = ml.disarm_preflight_s;
    if s.airborne_once
        limit = ml.disarm_land_s;
    end
    if s.disarm_s >= limit - dt/2
        s = disarmVehicle(s);
        eff = uint8(0);
        s.mode = eff;
        reason = uint8(0);
    end
end

%% Hover-thrust estimate: the collective that gives zero vertical acceleration
th = c(demand.thrust);
if s.armed && ~s.landed && s.land_s <= z && s.air_s >= ml.hte_airborne_s - dt/2 && stateOk && isfinite(th) && ...
        th > c(0.02) && th < c(0.95) && abs(a(3)) < ml.hte_acc_max && ...
        cosTilt > cos(ml.hte_tilt_max)
    hm = th*cosTilt*g/(g - a(3));
    s.hover_est = min(max(s.hover_est + dt/ml.hte_tau_s*(hm - s.hover_est), ...
        ml.hte_min), ml.hte_max);
end

if ml.hte_enable > 0
    pos_sp.hover_thrust = s.hover_est;
end

%% FlightMode
flags = uint16(0);
switch eff
    case ACRO
        flags = uint16(1);
    case ANGLE
        flags = uint16(3);
    case {ALT_HOLD, POS_HOLD, RTL, LAND, FAILSAFE}
        flags = uint16(15);
end
if s.armed
    if s.landed
        flags = bitor(flags, uint16(16));   % integrators frozen
    elseif ml.airmode > 0
        flags = bitor(flags, uint16(32));   % airmode
    end
end
mode.t_us = vs.t_us;
mode.mode = eff;
if s.armed && ~s.fs_active && req == uint8(8)
    mode.mode = uint8(8);             % flies as eff; fsw_autotune keys on this
end
mode.armed = s.armed;
mode.flags = flags;
mode.failsafe_reason = reason;
s.req_prev = s.req_mode;

status.t_us = vs.t_us;
status.mode_requested = s.req_mode;
status.rc_ok = rcOk;
status.rc_lost = rcLost;
status.arm_checks = checks;
status.landed = s.landed;
status.batt_v_cell = s.batt_v;
status.batt_low = battLow;
status.batt_crit = battCrit;
status.hover_thrust = s.hover_est;
status.xy_hold = s.xy_latched;
status.z_hold = s.z_latched;
status.rtl_phase = s.rtl_phase;
status.sticks = sticks;
status.nonfinite_count = s.nonfinite_count;
end

function [s, sp, zDown] = heightHold(s, sp, thr, pd, vd, ml)
% ALT_HOLD/POS_HOLD vertical: throttle mid-band holds (brake, then latch
% the height), outside it a climb/descent rate. Landed: climb only when
% the throttle is above the band, else press down (collective at minimum).
dt = ml.dt;
z = zeros('like', dt);
x = thr - cast(0.5, 'like', dt);
db = ml.thr_deadband;
span = cast(0.5, 'like', dt) - db;
vz = z;
if x > db
    vz = -(x - db)/span*ml.vel_max_up;
elseif x < -db
    vz = (-x - db)/span*ml.vel_max_down;
end
zDown = max(vz, z);
if s.landed
    s.z_latched = false;
    if x > db
        sp.vel_n(3) = vz;
    else
        sp.vel_n(3) = ml.vel_max_down;
    end
elseif abs(x) <= db
    if ~s.z_latched && abs(vd) < ml.hold_latch_vel
        s.z_latched = true;
        s.hold_z = pd;
    end
    if s.z_latched
        sp.pos_n(3) = s.hold_z;
        sp.vel_n(3) = cast(NaN, 'like', dt);
    else
        sp.vel_n(3) = z;
    end
else
    s.z_latched = false;
    sp.vel_n(3) = vz;
end
end

function [eff, degraded] = degrade(req, attOk, altOk, posOk)
% The requested mode, or the best one below it the estimator supports.
eff = uint8(2);                       % ANGLE
switch req
    case uint8(1)
        eff = uint8(1);
    case {uint8(4), uint8(5)}
        if posOk
            eff = req;
        elseif altOk
            eff = uint8(3);
        end
    case uint8(8)                     % AUTOTUNE: the rate-loop test flown in ALT_HOLD
        if altOk
            eff = uint8(3);
        end
    case uint8(3)
        if altOk
            eff = uint8(3);
        end
    case uint8(6)
        eff = uint8(6);
end
degraded = (req ~= uint8(1) && ~attOk) || ...
    ((req == uint8(4) || req == uint8(5)) && ~posOk) || ...
    ((req == uint8(3) || req == uint8(8)) && ~altOk);
end

function s = armVehicle(s, pd, psi)
z = zeros('like', s.batt_v);
s.armed = true;
s.armed_s = z;
s.landed = true;
s.airborne_once = false;
s.land_alt = pd;
s.land_s = z;
s.air_s = z;
s.disarm_s = z;
s.psi_sp = psi;
s.fs_active = false;
s.fs_mode = uint8(0);
s.fs_reason = uint8(0);
s.low_latched = false;
s.crit_latched = false;
s.rtl_phase = uint8(0);
s.mode = uint8(0);
end

function s = disarmVehicle(s)
s.armed = false;
s.fs_active = false;
s.fs_mode = uint8(0);
s.fs_reason = uint8(0);
s.landed = true;
s.xy_latched = false;
s.z_latched = false;
s.rtl_phase = uint8(0);
s.arm_sw_low_seen = false;            % switch must go low before the next arm
end

function s = startFailsafe(s, m, reason)
% Start a failsafe action, or escalate the running one (LAND/FAILSAFE
% outrank RTL). An RC loss always becomes the reason.
sev = @(x) double(x == uint8(5)) + 2*double(x == uint8(6) || x == uint8(7));
if ~s.fs_active
    s.fs_sw = s.sw_pos;
    s.fs_mode = m;
    s.fs_reason = reason;
elseif sev(m) > sev(s.fs_mode)
    s.fs_mode = m;
end
if reason == uint8(1)
    s.fs_reason = reason;
end
s.fs_active = true;
end

function k = swPos(x)
% 3-position switch: 1 low (< -1/3), 2 mid, 3 high (> 1/3).
k = uint8(2);
if x < -1/3
    k = uint8(1);
elseif x > 1/3
    k = uint8(3);
end
end

function x = chanVal(ch, idx)
% Channel idx (1..16) of the RC input, 0 when not mapped.
x = zeros('like', ch);
if idx >= 1 && idx <= 16
    x = ch(idx);
end
end

function y = deadband(x, db)
y = sign(x)*max(abs(x) - db, zeros('like', x))/(1 - db);
end

function y = expo(x, e)
y = (1 - e)*x + e*x^3;
end

function t = thrCurve(x, ml)
% Manual collective: 0 -> 0, 0.5 -> hover_thrust, 1 -> thr_max.
if x <= 0.5
    t = 2*x*ml.hover_thrust;
else
    t = ml.hover_thrust + (2*x - 1)*(ml.thr_max - ml.hover_thrust);
end
end

function q = yawQuat(psi)
q = [cos(psi/2); zeros(2, 1, 'like', psi); sin(psi/2)];
end

function a = wrapPi(a)
a = mod(a + pi, 2*pi) - pi;
end
