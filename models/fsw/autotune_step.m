function [s, out, gains, status] = autotune_step(s, demand, vs, mode, mlst, alog, at)
%AUTOTUNE_STEP One 1 kHz step of the rate-loop autotune.
%   [s, out, gains, status] = autotune_step(s, demand, vs, mode, mlst, alog, at)
%   s      autotune state (autotune_state_init.m), returned updated
%   demand ICD-003 TorqueThrustDemand from the rate controller
%   vs     ICD-002 VehicleState (uses rate_b, q_nb, t_us)
%   mode   ICD-003 FlightMode (uses mode, armed)
%   mlst   ModeLogicStatus (uses landed, sticks)
%   alog   AllocLog of the previous step (uses achieved: what allocation
%          delivered, so a clipped sine is measured as it was)
%   at     parameters (autotune_params.m)
%   out    demand with the excitation added; demand itself outside a run
%   gains  RateGains: the new gains, for the parameter store to commit at
%          disarm. Nothing in the flight core reads them in flight.
%   status AutotuneStatus: progress, identified plant, predicted margins
%   Numeric outputs take the class of at.dt: single in the model, double
%   when the numerics test runs this file in double.
%
%   In mode 8 (AUTOTUNE), armed, airborne, quiet: for each axis in turn, a
%   sine at each frequency of at.periods goes on the torque demand. After
%   a settling time, Fourier sums over a whole number of periods give
%   G(jw) = Y/U from the delivered torque to the body rate. Both are taken
%   at the injected frequency only, so the closed loop, the pilot's small
%   corrections and turbulence don't bias it. autotune_fit.m fits
%   K/s/(tau*s + 1)*exp(-s*Td) to the points, autotune_design.m turns that
%   into gains. A point whose two half-windows disagree is flown again.
%   Anything out of the ordinary aborts: the excitation stops at once, the
%   gains stay invalid and the flying gains are untouched.
%#codegen
IDLE = uint8(0); WAIT = uint8(1); RUN = uint8(2); DONE = uint8(3); ABORTED = uint8(4);
AB_MODE = uint8(1); AB_STICK = uint8(2); AB_ATT = uint8(3); AB_NAN = uint8(4);
AB_POINT = uint8(5); AB_FIT = uint8(6);
dt = at.dt;
c = @(v) cast(v, 'like', dt);
nf = uint8(numel(at.periods));

out.t_us = demand.t_us;
out.torque_b = c(demand.torque_b);
out.thrust = c(demand.thrust);

%% Inputs
w = c(vs.rate_b);
q = c(vs.q_nb);
sticks = c(mlst.sticks(1:3));
u = c(alog.achieved(2:4));            % roll, pitch, yaw delivered last step
nq = sqrt(q.'*q);
finite = all(isfinite([w; q; sticks; u; out.torque_b])) && nq > c(0.5);
cosTilt = zeros('like', dt);
if finite
    q = q/nq;
    cosTilt = q(1)^2 - q(2)^2 - q(3)^2 + q(4)^2;
elseif s.state == RUN || s.state == WAIT
    s.nonfinite_count = s.nonfinite_count + uint32(1);
end
wanted = mode.armed && mode.mode == uint8(8);
stick = max(abs(sticks));
rateMax = max(abs(w));

%% State machine
injecting = false;
inj = zeros('like', dt);
switch s.state
    case IDLE
        if wanted
            s.state = WAIT;
            s.quiet_n = uint32(0);
            s.abort_reason = uint8(0);
        end
    case WAIT
        quiet = finite && ~mlst.landed && stick < at.stick_quiet && ...
            abs(c(mlst.sticks(4)) - c(0.5)) < at.thr_quiet && ...
            rateMax < at.rate_quiet && cosTilt > cos(at.tilt_quiet);
        if ~wanted
            s.state = IDLE;
        elseif quiet
            s.quiet_n = s.quiet_n + uint32(1);
            if s.quiet_n >= at.n_wait
                % A new run: whatever the last one found is gone.
                x0 = autotune_state_init(at);
                nc = s.nonfinite_count;
                s = x0;
                s.nonfinite_count = nc;
                s.state = RUN;
            end
        else
            s.quiet_n = uint32(0);
        end
    case RUN
        reason = uint8(0);
        if ~wanted
            reason = AB_MODE;
        elseif ~finite
            reason = AB_NAN;
        elseif stick > at.stick_abort
            reason = AB_STICK;
        elseif rateMax > at.rate_abort || cosTilt < cos(at.tilt_abort)
            reason = AB_ATT;
        end
        if reason == 0
            [s, reason, inj, injecting] = run(s, w, u, at);
        end
        if reason ~= 0
            s.state = ABORTED;
            s.abort_reason = reason;
            s.gains_valid = false;
            inj = zeros('like', dt);
            injecting = false;
        end
    otherwise                         % DONE, ABORTED: until the mode is left
        if ~wanted
            s.state = IDLE;
        end
end
if s.state == RUN && s.fi > nf        % the last axis was finished this step
    s.fi = nf;
    s.state = DONE;
    s.gains_valid = true;
end
s.gyro_prev = w;

if injecting
    out.torque_b(s.axis) = out.torque_b(s.axis) + inj;
end

%% Outputs
gains.t_us = vs.t_us;
gains.kp = s.kp;
gains.ki = s.ki;
gains.kd = s.kd;
gains.kff = s.kd;
gains.valid = s.gains_valid;

status.t_us = vs.t_us;
status.state = s.state;
status.axis = uint8(0);
status.freq_index = uint8(0);
if s.state == RUN
    status.axis = s.axis;
    status.freq_index = s.fi;
end
status.injecting = injecting;
status.abort_reason = s.abort_reason;
status.retries = s.retries;
status.spread = s.spread;
status.K = s.K;
status.tau = s.tau;
status.td = s.td;
status.fit_err = s.fit_err;
status.fc_pred = s.fc_pred;
status.pm_pred = s.pm_pred;
status.gm_pred = s.gm_pred;
status.nonfinite_count = s.nonfinite_count;
end

function [s, reason, inj, injecting] = run(s, w, u, at)
% One step of the stepped sine. On return s.fi > numel(at.periods) means
% the last axis has just finished.
dt = at.dt;
c = @(v) cast(v, 'like', dt);
reason = uint8(0);
inj = zeros('like', dt);
injecting = false;
if s.gap_n > 0
    s.gap_n = s.gap_n - uint32(1);
    return
end
P = uint32(at.periods(s.fi));
a = s.axis;
ns = wholePeriods(at.n_settle, P);
nh = wholePeriods(at.n_half, P);

% Last step's sample: the torque it delivered and the rate it was computed
% from, both for time index s.n - 1.
if s.sine_prev
    k = s.n - uint32(1);
    if k >= ns
        th = c(2*pi)*c(mod(k, P))/c(P);
        cs = cos(th);
        sn = sin(th);
        x = [u(a)*cs; u(a)*sn; s.gyro_prev(a)*cs; s.gyro_prev(a)*sn];
        if k < ns + nh
            s.sum1 = s.sum1 + x;
        else
            s.sum2 = s.sum2 + x;
        end
    end
end

if s.n >= ns + uint32(2)*nh
    [s, reason] = finishPoint(s, nh, at);
    s.n = uint32(0);
    s.sine_prev = false;
    s.sum1 = zeros(4, 1, 'like', dt);
    s.sum2 = zeros(4, 1, 'like', dt);
    if s.gap_n > 0 || reason ~= 0 || s.fi > uint8(numel(at.periods))
        return
    end
    P = uint32(at.periods(s.fi));
end

% The sine for this step
inj = at.amp(s.axis)*at.amp_scale(s.fi)*sin(c(2*pi)*c(mod(s.n, P))/c(P));
injecting = true;
s.sine_prev = true;
s.n = s.n + uint32(1);
end

function [s, reason] = finishPoint(s, nh, at)
% Frequency response at this point from the two half-windows. A window
% that disagrees with itself (a gust, a stick input) is flown again.
reason = uint8(0);
dt = at.dt;
c = @(v) cast(v, 'like', dt);
s1 = s.sum1;
s2 = s.sum2;
% Fourier coefficients: X = (2/N)*sum(x.*exp(-j*th)), so U is in torque units
scale = 2/c(nh);
[g1re, g1im] = cdiv(s1(3), -s1(4), s1(1), -s1(2));
[g2re, g2im] = cdiv(s2(3), -s2(4), s2(1), -s2(2));
s12 = s1 + s2;
[gre, gim] = cdiv(s12(3), -s12(4), s12(1), -s12(2));
g = hypot(gre, gim);
uAmp = min(hypot(s1(1), s1(2)), hypot(s2(1), s2(2)))*scale;
s.spread = hypot(g1re - g2re, g1im - g2im)/g;
good = uAmp > at.u_min && g > 0 && isfinite(g) && s.spread <= at.spread_max;
if ~good
    s.retries = s.retries + uint8(1);
    if s.retries > at.max_retries
        reason = uint8(5);            % AB_POINT
    end
    return
end
s.g_re(s.fi) = gre;
s.g_im(s.fi) = gim;
s.fi = s.fi + uint8(1);
if s.fi <= uint8(numel(at.periods))
    return
end

% Axis done: fit, design, next axis
a = s.axis;
[K, tau, td, err, ok] = autotune_fit(s.g_re, s.g_im, at);
s.K(a) = K;
s.tau(a) = tau;
s.td(a) = td;
s.fit_err(a) = err;
if ~ok
    reason = uint8(6);                % AB_FIT
    return
end
[kp, ki, kd, fc, pm, gm, ok] = autotune_design(K, tau, td, a, at);
s.fc_pred(a) = fc;
s.pm_pred(a) = pm;
s.gm_pred(a) = gm;
if ~ok
    reason = uint8(6);
    return
end
s.kp(a) = kp;
s.ki(a) = ki;
s.kd(a) = kd;
if a < uint8(3)
    s.axis = a + uint8(1);
    s.fi = uint8(1);
    s.retries = uint8(0);
    s.gap_n = at.n_gap;
end
end

function n = wholePeriods(minSamples, P)
% The smallest whole number of periods that is at least minSamples.
n = idivide(minSamples + P - uint32(1), P, 'floor')*P;
end

function [re, im] = cdiv(are, aim, bre, bim)
% (are + j*aim)/(bre + j*bim)
d = bre*bre + bim*bim;
if d > 0
    re = (are*bre + aim*bim)/d;
    im = (aim*bre - are*bim)/d;
else
    re = zeros('like', are);
    im = zeros('like', are);
end
end
