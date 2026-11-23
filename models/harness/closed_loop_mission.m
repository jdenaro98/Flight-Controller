function mission = closed_loop_mission(varargin)
%CLOSED_LOOP_MISSION Scripted pilot for harness_closed_loop.
%   mission = closed_loop_mission() returns the standard mission, the same
%   sticks for every vehicle: arm, takeoff, hover, step inputs in each mode
%   and axis, RTL, landing, auto-disarm.
%
%     10 s  arm, ALT_HOLD on the ground (the estimator has had time to align)
%     11 s  climb, 14.5 s centred
%     16 s  POS_HOLD, hover
%     19 s  ANGLE: roll step, pitch step, yaw step (sticks at 0.3, 0.3, 0.5)
%     26 s  POS_HOLD: north step, east step, yaw step, climb step
%     40 s  nav switch high (RTL): back to home at rtl_alt, land, disarm
%
%   mission = closed_loop_mission(T, ev) flies events ev for T seconds, and
%   mission = closed_loop_mission(T, ev, batt) also scripts the battery.
%   ev is a cell array {t, field, value} (roll, pitch, yaw, thr, arm, mode,
%   nav, valid), each value holding until the next one for that field; batt
%   is {t, voltage, ...}. Mode switch: -1 ANGLE, 0 ALT_HOLD, 1 POS_HOLD;
%   nav switch: -1 off, 0 POS_HOLD, 1 RTL (default ml slots).
%
%   Fields: T; t (1 kHz, exact k*1 ms: the root inports hold, not
%   interpolate); rc (18 columns); batt (2 columns); rtl_alt (m); name.
ANGLE = -1; ALT_HOLD = 0; POS_HOLD = 1;
if nargin == 0
    T = 72;
    ev = {0, 'mode', ALT_HOLD; 10, 'arm', 1; 11, 'thr', 0.8; 14.5, 'thr', 0.5
          16, 'mode', POS_HOLD
          19, 'mode', ANGLE; 20, 'roll', 0.3; 21, 'roll', 0; 22, 'pitch', 0.3; 23, 'pitch', 0
          24, 'yaw', 0.5; 25, 'yaw', 0
          26, 'mode', POS_HOLD; 27, 'pitch', 0.6; 29, 'pitch', 0; 31, 'roll', 0.6; 33, 'roll', 0
          35, 'yaw', 0.5; 37, 'yaw', 0; 37.5, 'thr', 0.8; 38.5, 'thr', 0.5
          40, 'nav', 1};
    batt = {};
    mission.name = 'standard';
else
    T = varargin{1};
    ev = varargin{2};
    batt = {};
    if nargin > 2
        batt = varargin{3};
    end
    mission.name = 'custom';
end
mission.T = T;
mission.t = (0:round(T*1000)).'*1e-3;
mission.rc = rcScript(mission.t, ev);
mission.batt = battScript(mission.t, batt);
mission.rtl_alt = 6;
end

function x = rcScript(t, ev)
% [channels(16) failsafe valid] at times t.
idx = struct('roll', 1, 'pitch', 2, 'yaw', 3, 'thr', 4, 'arm', 5, 'mode', 6, 'nav', 7, 'valid', 18);
x = zeros(numel(t), 18);
x(:, 5) = -1; x(:, 7) = -1; x(:, 18) = 1;
[~, order] = sort(cell2mat(ev(:, 1)));
for k = order.'
    x(t >= ev{k, 1} - 1e-9, idx.(ev{k, 2})) = ev{k, 3};
end
end

function x = battScript(t, ev)
% 4.0 V/cell, 6S unless scripted.
x = [24*ones(numel(t), 1), ones(numel(t), 1)];
for k = 1:2:numel(ev)
    x(t >= ev{k} - 1e-9, 1) = ev{k + 1};
end
end
