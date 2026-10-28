function x = est_horizontal_update(x, a_ne, new_gps, gps_p, gps_v, delay_s, est)
%EST_HORIZONTAL_UPDATE GPS + accel N/E position and velocity with latency compensation.
%   Predict every 1 ms with the gravity-free N/E acceleration and store the
%   prediction in the ring buffer. On a new fix (gps_p, gps_v in N, valid at
%   now - delay_s), compare it with the buffered prediction at the fix time,
%   correct that past state with first-order gains (dt_gps/tau), and carry
%   the correction forward to now: dv is added to v, dp + dv*age to p (and to
%   every buffered state after the fix). With est.gps_delay_comp off the fix
%   is compared with the current state instead.
%#codegen
dt = est.dt;
n = size(x.buf, 2);
if x.hor_ok
    x.p_ne = x.p_ne + x.v_ne*dt + 0.5*a_ne*dt^2;
    x.v_ne = x.v_ne + a_ne*dt;
end
if new_gps
    if ~x.hor_ok
        x.p_ne = gps_p;
        x.v_ne = gps_v;
        x.hor_ok = true;
        x.buf(:, :) = repmat([x.p_ne; x.v_ne], 1, n);
    else
        % Column mod(buf_k, n) + 1 holds the state one step ago (t - dt), so
        % the state at t - j*dt is in column mod(buf_k - j + 1, n) + 1.
        steps = 0;
        if est.gps_delay_comp && delay_s <= est.gps_max_delay_s
            steps = min(round(double(delay_s/dt)), n - 1);
        end
        past = [x.p_ne; x.v_ne];
        if steps > 0
            past = x.buf(:, mod(double(x.buf_k) - steps + 1, n) + 1);
        end
        dp = (x.gps_dt/est.hor_tau_p)*(gps_p - past(1:2));
        dv = (x.gps_dt/est.hor_tau_v)*(gps_v - past(3:4));
        for j = 1:steps
            age = cast(steps - j, 'like', dt)*dt;
            i = mod(double(x.buf_k) - j + 1, n) + 1;
            x.buf(:, i) = x.buf(:, i) + [dp + dv*age; dv];
        end
        x.p_ne = x.p_ne + dp + dv*cast(steps, 'like', dt)*dt;
        x.v_ne = x.v_ne + dv;
    end
end
x.buf_k = x.buf_k + 1;
x.buf(:, mod(double(x.buf_k), n) + 1) = [x.p_ne; x.v_ne];
end
