%RUN_FSW_RATE_CTRL_TESTS Run the fsw_allocation tests and save results.
%   Saves results/fsw_allocation_test_results.mat (the TestResult array and
%   a summary table). The tests themselves save the key numbers to
%   results/fsw_allocation_test_metrics.mat. results/ is not tracked.

fswDir = fileparts(mfilename('fullpath'));
addpath(fileparts(fswDir));
setup_model_paths();
addpath(fswDir);

runner = matlab.unittest.TestRunner.withTextOutput( ...
    'Verbosity', matlab.unittest.Verbosity.Detailed);
suite = matlab.unittest.TestSuite.fromFile( ...
    fullfile(fswDir, 'test_fsw_allocation.m'));
results = runner.run(suite);

summary = table(results);
disp(summary);
if ~isfolder(fullfile(fswDir, 'results'))
    mkdir(fullfile(fswDir, 'results'));
end
save(fullfile(fswDir, 'results', 'fsw_allocation_test_results.mat'), 'results', 'summary');
