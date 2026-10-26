function setup_model_paths()
%SETUP_MODEL_PATHS Put the shared model folders on the MATLAB path.
%   models/common (bus definitions), models/lib/quat (quaternion helpers),
%   models/lib/geometry (motor geometry helpers) and models/plant. Models call this from their load callbacks; scripts and tests
%   call it before loading a model.
modelsDir = fileparts(mfilename('fullpath'));
addpath(fullfile(modelsDir, 'common'), ...
    fullfile(modelsDir, 'lib', 'quat'), ...
    fullfile(modelsDir, 'lib', 'geometry'), ...
    fullfile(modelsDir, 'plant'));
end
