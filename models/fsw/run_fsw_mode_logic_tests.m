%RUN_FSW_MODE_LOGIC_TESTS Run the fsw_mode_logic tests and save results.
%   Saves results/fsw_mode_logic_test_results.mat (the TestResult array and
%   a summary table). The tests themselves save the key numbers to
%   results/fsw_mode_logic_test_metrics.mat. results/ is not tracked.

fswDir = fileparts(mfilename('fullpath'));
addpath(fileparts(fswDir));
setup_model_paths();
addpath(fswDir);

runner = matlab.unittest.TestRunner.withTextOutput( ...
    'Verbosity', matlab.unittest.Verbosity.Detailed);
suite = matlab.unittest.TestSuite.fromFile( ...
    fullfile(fswDir, 'test_fsw_mode_logic.m'));
results = runner.run(suite);

summary = table(results);
disp(summary);
if ~isfolder(fullfile(fswDir, 'results'))
    mkdir(fullfile(fswDir, 'results'));
end
save(fullfile(fswDir, 'results', 'fsw_mode_logic_test_results.mat'), 'results', 'summary');
