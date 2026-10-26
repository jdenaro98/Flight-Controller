%RUN_PLANT_ENVIRONMENT_TESTS Run the plant_environment tests and save results.
%   Saves results/plant_environment_test_results.mat (the TestResult array and
%   a summary table). The tests themselves save the key numbers to
%   results/plant_environment_test_metrics.mat. results/ is not tracked.

plantDir = fileparts(mfilename('fullpath'));
addpath(fileparts(plantDir));
setup_model_paths();

runner = matlab.unittest.TestRunner.withTextOutput( ...
    'Verbosity', matlab.unittest.Verbosity.Detailed);
suite = matlab.unittest.TestSuite.fromFile( ...
    fullfile(plantDir, 'test_plant_environment.m'));
results = runner.run(suite);

summary = table(results);
disp(summary);
if ~isfolder(fullfile(plantDir, 'results'))
    mkdir(fullfile(plantDir, 'results'));
end
save(fullfile(plantDir, 'results', 'plant_environment_test_results.mat'), 'results', 'summary');
