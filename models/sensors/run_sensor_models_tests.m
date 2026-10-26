%RUN_SENSOR_MODELS_TESTS Run the sensor_models tests and save results.
%   Saves results/sensor_models_test_results.mat (the TestResult array and
%   a summary table). The tests themselves save the key numbers to
%   results/sensor_models_test_metrics.mat. results/ is not tracked.

sensDir = fileparts(mfilename('fullpath'));
addpath(fileparts(sensDir));
setup_model_paths();

runner = matlab.unittest.TestRunner.withTextOutput( ...
    'Verbosity', matlab.unittest.Verbosity.Detailed);
suite = matlab.unittest.TestSuite.fromFile( ...
    fullfile(sensDir, 'test_sensor_models.m'));
results = runner.run(suite);

summary = table(results);
disp(summary);
if ~isfolder(fullfile(sensDir, 'results'))
    mkdir(fullfile(sensDir, 'results'));
end
save(fullfile(sensDir, 'results', 'sensor_models_test_results.mat'), 'results', 'summary');
