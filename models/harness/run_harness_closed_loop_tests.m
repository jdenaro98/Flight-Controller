%RUN_HARNESS_CLOSED_LOOP_TESTS Run the harness_closed_loop tests and save results.
%   Saves results/harness_closed_loop_test_results.mat (the TestResult array
%   and a summary table). The tests themselves save the key numbers to
%   results/harness_closed_loop_test_metrics.mat. results/ is not tracked.

harnessDir = fileparts(mfilename('fullpath'));
addpath(fileparts(harnessDir));
setup_model_paths();

runner = matlab.unittest.TestRunner.withTextOutput( ...
    'Verbosity', matlab.unittest.Verbosity.Detailed);
suite = matlab.unittest.TestSuite.fromFile( ...
    fullfile(harnessDir, 'test_harness_closed_loop.m'));
results = runner.run(suite);

summary = table(results);
disp(summary);
if ~isfolder(fullfile(harnessDir, 'results'))
    mkdir(fullfile(harnessDir, 'results'));
end
save(fullfile(harnessDir, 'results', 'harness_closed_loop_test_results.mat'), 'results', 'summary');
