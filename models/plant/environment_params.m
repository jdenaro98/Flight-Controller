function envp = environment_params()
%ENVIRONMENT_PARAMS Default parameters for plant_environment.
%   envp = environment_params() returns the struct the model reads as the
%   base workspace variable `envp`. Tests copy it, change fields, and pass it
%   back with Simulink.SimulationInput/setVariable.

% Home (origin of pos_n and the ground plane): Seattle, WA.
% LLA per ICD-000/ICD-002 HomePosition: radians, and alt_m above the WGS-84
% ellipsoid. The atmosphere needs altitude above mean sea level instead, so
% both are stored: alt_m = alt_msl_m + geoid_n_m, where geoid_n_m is the
% EGM96 geoid undulation at home (geoidheight(47.6062, -122.3321, 'EGM96')).
envp.home.lat_rad = deg2rad(47.6062);     % rad, geodetic
envp.home.lon_rad = deg2rad(-122.3321);   % rad
envp.home.alt_msl_m = 50;                 % m above mean sea level (ISA uses this)
envp.home.geoid_n_m = -22.41;             % m, geoid height above the ellipsoid
envp.home.alt_m = envp.home.alt_msl_m + envp.home.geoid_n_m;  % m above WGS-84 ellipsoid

envp.g = 9.80665;                         % m/s^2, constant, along +z NED

% ISA troposphere (valid to 11 km)
envp.isa.T0 = 288.15;                     % K at sea level
envp.isa.P0 = 101325;                     % Pa at sea level
envp.isa.lapse = 0.0065;                  % K/m
envp.isa.R = 287.05287;                   % J/(kg*K), dry air
% Temperature offset from ISA (hot/cold day). ISA+dT: pressure keeps the
% standard profile, temperature shifts by this much, density follows from
% the gas law. +20 K is a hot summer day, -20 K a cold winter one.
envp.delta_isa_k = 0;                     % K

% Earth magnetic field at home, NED, gauss. WMM2025 at home, epoch
% 2026.8137 (2026-10-25), computed once with
%   wrldmagm(envp.home.alt_m, 47.6062, -122.3321, 2026.8137, '2025')/1e5   (nT -> G)
% and hard-coded so the model does not need Aerospace Toolbox at run time.
% Recompute it with that call when the home location changes, and every year
% or so because the field drifts slowly.
envp.mag_n = [18425.3257; 4890.9210; 49013.4580]/1e5;

% Wind: constant mean (NED) plus optional Dryden turbulence (MIL-F-8785C,
% low altitude). Turbulence is generated in body axes and rotated to NED.
envp.wind.mean_n = [0; 0; 0];             % m/s
envp.turb.enable = false;
envp.turb.w20 = 7.72;                     % m/s, wind speed at 20 ft: 7.7 light, 15.4 moderate, 23.2 severe
envp.turb.seed = [23341; 23342; 23343];   % noise seeds for u, v, w
envp.turb.noise_ts = 1e-3;                % s, white-noise sample time
envp.turb.v_min = 1;                      % m/s, airspeed floor for the filters (hover)
envp.turb.h_min_m = 10*0.3048;            % m, the spec's low-altitude model starts at 10 ft
envp.turb.h_max_m = 1000*0.3048;          % m, and ends at 1000 ft
end
