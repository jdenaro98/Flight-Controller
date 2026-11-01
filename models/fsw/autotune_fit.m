function [K, tau, td, err, ok] = autotune_fit(gre, gim, at)
%AUTOTUNE_FIT Fit K/s/(tau*s + 1)*exp(-s*Td) to measured frequency points.
%   [K, tau, td, err, ok] = autotune_fit(gre, gim, at)
%   gre, gim  G(jw) from torque to body rate at the frequencies at.periods
%   K         rad/s^2 per unit normalized torque (tau_max/J, ICD-003)
%   tau       s, motor lag
%   td        s, delay from the torque sample to the rate sample
%   err       RMS relative error of the fit over the points
%   ok        the fit is plausible (at.tau_*, at.td_max, at.fit_err_max)
%
%   Magnitude first: 1/|jw*G|^2 = (1 + (w*tau)^2)/K^2 is linear in 1/K^2 and
%   (tau/K)^2, solved by least squares on the relative error. Then the
%   delay from the phase left over after the motor lag, also linear. No
%   iteration, so it costs the same on every run.
%#codegen
dt = at.dt;
c = @(v) cast(v, 'like', dt);
n = numel(at.periods);
w = c(2*pi)./(c(at.periods)*dt);
wr = w(n);                            % scales w^2 to 1 at the top, for the 2x2 solve

K = zeros('like', dt);
tau = zeros('like', dt);
td = zeros('like', dt);
err = c(Inf);
ok = false;

mag = sqrt(gre.*gre + gim.*gim);
if ~all(isfinite(mag)) || any(mag <= 0)
    return
end
y = 1./(w.*mag).^2;
x = (w/wr).^2;
p1 = 1./y;
p2 = x./y;
% Scaled so the sums stay near 1 in single precision
sc = max(p1);
p1 = p1/sc;
p2 = p2/sc;
a11 = p1.'*p1;
a12 = p1.'*p2;
a22 = p2.'*p2;
b1 = sum(p1);
b2 = sum(p2);
det = a11*a22 - a12*a12;
if det <= 0
    return
end
a = (a22*b1 - a12*b2)/det/sc;
b = (a11*b2 - a12*b1)/det/sc;
if a <= 0 || b <= 0
    return
end
K = 1/sqrt(a);
tau = sqrt(b/a)/wr;

% Phase of jw*G: -atan(w*tau) - w*td
ph = atan2(gre, -gim);
atn = atan(w*tau);
td = sum(w.*(-ph - atn))/(w.'*w);

% Relative complex error at each point
lm = log(mag.*w/K.*sqrt(1 + (w*tau).^2));
dp = ph + atn + w*td;
err = sqrt(sum(lm.*lm + dp.*dp)/c(n));

ok = isfinite(K) && tau >= at.tau_min && tau <= at.tau_max && ...
    td >= 0 && td <= at.td_max && err <= at.fit_err_max;
end
