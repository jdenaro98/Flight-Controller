function [kp, ki, kd, fc, pm, gm, ok] = autotune_design(K, tau, td, a, at)
%AUTOTUNE_DESIGN Rate gains for an identified axis.
%   [kp, ki, kd, fc, pm, gm, ok] = autotune_design(K, tau, td, a, at)
%   K, tau, td  identified plant of axis a (autotune_fit.m)
%   kp, ki, kd  gains (kff = kd)
%   fc, pm, gm  predicted crossover (Hz), phase margin (rad), gain margin (dB)
%   ok          margins hold and kp is within at.gain_ratio of the flying one
%
%   D axes (roll, pitch): kd = kp*tau, so the PD zero cancels the motor
%   pole and L = kp*K/s*exp(-s*Td) around crossover: the hand tuning in
%   rate_ctrl_params.m as a rule. The crossover starts at fc_hz and comes
%   down 20% at a time until the predicted margins hold.
%   Other axes (yaw): PI only. The crossover is where the phase margin is
%   pm_target, capped at fc_hz. Solved by bisection on the phase.
%   Margins are read off the model loop C(jw)*G(jw) on a fixed 48-point
%   grid, with the rate controller's D-term filter.
%#codegen
dt = at.dt;
c = @(v) cast(v, 'like', dt);
wd = c(2*pi)*at.dterm_lpf_hz;
wc = c(2*pi)*at.fc_hz(a);
useD = at.use_d(a) > 0;
if ~useD
    % atan(w*tau) + w*td = pi/2 - pm_target - atan(1/ki_ratio)
    budget = c(pi/2) - at.pm_target - atan(1/at.ki_ratio(a));
    lo = zeros('like', dt);
    hi = wc;
    for i = 1:24
        m = (lo + hi)/2;
        if atan(m*tau) + m*td > budget
            hi = m;
        else
            lo = m;
        end
    end
    wc = lo;
end

kp = zeros('like', dt);
ki = zeros('like', dt);
kd = zeros('like', dt);
fc = zeros('like', dt);
pm = zeros('like', dt);
gm = zeros('like', dt);
ok = false;
if ~(wc > 0)
    return
end
for i = 1:8
    % Shape of the controller, scaled so |L(jwc)| = 1
    r = 1/at.ki_ratio(a);
    wi = r*wc;
    kdr = zeros('like', dt);
    if useD
        kdr = tau;
    end
    [mag, ~] = loop(c(1), wi, kdr, K, tau, td, wd, wc);
    kp = 1/mag;
    ki = kp*wi;
    kd = kp*kdr;
    [fc, pm, gm] = margins(kp, ki, kd, K, tau, td, wd);
    if ~useD || (pm >= at.pm_min && gm >= at.gm_min_db)
        break
    end
    wc = c(0.8)*wc;
end
ok = pm >= at.pm_min && gm >= at.gm_min_db && ...
    kp >= at.kp0(a)/at.gain_ratio && kp <= at.kp0(a)*at.gain_ratio;
end

function [mag, ph] = loop(kp, ki, kd, K, tau, td, wd, w)
% |L(jw)| and its unwrapped phase, C = kp + ki/s + kd*s/(1 + s/wd)
den = 1 + (w/wd)^2;
re = kp + kd*w*w/wd/den;
im = -ki/w + kd*w/den;
mag = sqrt(re*re + im*im)*K/(w*sqrt(1 + (w*tau)^2));
ph = atan2(im, re) - pi/2 - atan(w*tau) - w*td;
end

function [fc, pm, gm] = margins(kp, ki, kd, K, tau, td, wd)
% First |L| = 1 crossing and first -180 deg crossing, log-interpolated.
dt = kp;
c = @(v) cast(v, 'like', dt);
n = 48;
lw0 = log(c(2*pi*0.5));
step = (log(c(2*pi*450)) - lw0)/c(n - 1);
fc = zeros('like', dt);
pm = c(-pi);
gm = zeros('like', dt);
gmFound = false;
fcFound = false;
lmPrev = zeros('like', dt);
phPrev = zeros('like', dt);
for i = 1:n
    lw = lw0 + c(i - 1)*step;
    [m, ph] = loop(kp, ki, kd, K, tau, td, wd, exp(lw));
    lm = log(m);
    if i > 1
        if ~fcFound && lmPrev >= 0 && lm < 0
            x = lmPrev/(lmPrev - lm);
            fc = exp(lw - step + x*step)/c(2*pi);
            pm = c(pi) + phPrev + x*(ph - phPrev);
            fcFound = true;
        end
        if ~gmFound && phPrev > -pi && ph <= -pi
            x = (phPrev + c(pi))/(phPrev - ph);
            gm = -(lmPrev + x*(lm - lmPrev))*c(20/log(10));
            gmFound = true;
        end
    end
    lmPrev = lm;
    phPrev = ph;
end
if ~gmFound
    gm = c(60);                       % no -180 deg crossing in the band
end
end
