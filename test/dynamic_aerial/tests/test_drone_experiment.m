function tests = test_drone_experiment
% Run from the repository root after addpath(genpath(pwd)).
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root, ...
    'IncludingSubfolders', true));
folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
testCase.TestData.Workspace = folder.Folder;
end

function testMilpReturnsValidatedTwoTreeFamily(testCase)
assumeOptimizationToolbox(testCase);
G = graph([1 1 2], [2 3 3], [1 1 1], 3);
result = cobra_maximally_disjoint_ilp(G, 1, 3, 2);
verifyEqual(testCase, result.status, 'optimal');
verifyEqual(testCase, result.full_trees, 2);
verifyTrue(testCase, result.validation.valid);
verifyTrue(testCase, result.validation.directed_arc_disjoint);
end

function testDroneRunProducesSharedSessionsAndValidatedIlp(testCase)
assumeOptimizationToolbox(testCase);
args = {'Repetitions', 1, 'Duration', 0.2, 'Seed', 123, ...
    'Algorithms', ["MDP-partial", "MDP", "Cobra-ILP"], ...
    'RequestedTrees', 2, 'SessionSizes', 1, 'MaxAttempts', 3, ...
    'Progress', false};
data = runInFolder(fullfile(testCase.TestData.Workspace, 'serial'), ...
    @run_dynamic_network_continuous, args);
for i = 1:numel(data)
    verifyEqual(testCase, height(data{i}.sessionResults), 1);
    verifyEqual(testCase, data{i}.metadata.mobilityModel, "gauss-markov-3d");
    verifyEqual(testCase, numel(data{i}.pathsMat_complete), 2);
    verifyEqual(testCase, width(data{i}.pathsMat_complete{2}), 15);
    verifyGreaterThan(testCase, height(data{i}.pathsMat_complete{2}), 0);
    verifyEqual(testCase, data{i}.sessionResults.Src, data{1}.sessionResults.Src);
    verifyEqual(testCase, data{i}.sessionResults.Dsts, data{1}.sessionResults.Dsts);
end
row = data{3}.pathsMat_complete{2}(1,:);
% The MILP already validates each incumbent against its topology snapshot.
% Here the saved schema, tree count, and observation/censoring are checked.
verifyGreaterThan(testCase, row.FullTrees, 0);
verifyTrue(testCase, row.RightCensored);
verifyGreaterThan(testCase, row.Lifetime{1}, 0);
end

function testParallelDroneRunMatchesSerial(testCase)
assumeTrue(testCase, ~isempty(ver('parallel')) && ...
    license('test', 'Distrib_Computing_Toolbox'), ...
    'Parallel Computing Toolbox is required.');
pool = gcp('nocreate');
assumeTrue(testCase, isempty(pool) || ~isa(pool, 'parallel.ThreadPool'), ...
    'A process pool is required.');
args = {'Repetitions', 1, 'Duration', 0.2, 'Seed', 91, ...
    'Algorithms', ["MDP-partial", "MDP"], 'RequestedTrees', 2, ...
    'SessionSizes', [1 2], 'MaxAttempts', 3, 'Progress', false};
serial = runInFolder(fullfile(testCase.TestData.Workspace, 'parallel-baseline'), ...
    @run_dynamic_network_continuous, args);
parallel = runInFolder(fullfile(testCase.TestData.Workspace, 'parallel-run'), ...
    @run_dynamic_network_continuous_parallel, ...
    [args, {'NumWorkers', 2}]);
for i = 1:numel(serial)
    verifyTrue(testCase, isequaln(serial{i}.sessionResults, ...
        parallel{i}.sessionResults));
    a = serial{i}.pathsMat_complete{2};
    b = parallel{i}.pathsMat_complete{2};
    verifyGreaterThan(testCase, height(a), 0);
    verifyTrue(testCase, all(isfinite(b.time_to_solve)));
    a.time_to_solve = [];
    b.time_to_solve = [];
    verifyTrue(testCase, isequaln(a, b));
end
end

function data = runInFolder(folder, runner, args)
mkdir(folder);
previous = pwd;
restore = onCleanup(@() cd(previous)); %#ok<NASGU>
cd(folder);
files = runner('drone', args{:});
data = cell(numel(files), 1);
for i = 1:numel(files)
    data{i} = load(fullfile(folder, files(i)));
end
end

function assumeOptimizationToolbox(testCase)
assumeTrue(testCase, license('test', 'Optimization_Toolbox') && ...
    exist('intlinprog', 'file') == 2, ...
    'Optimization Toolbox is required for the MILP.');
end
