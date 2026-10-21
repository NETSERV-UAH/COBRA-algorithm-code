function resultFile = run_dynamic_network_continuous_parallel(scenarioName, varargin)
%RUN_DYNAMIC_NETWORK_CONTINUOUS_PARALLEL Run independent tasks with PARFOR.
% Accepts all sequential-runner options plus NumWorkers (optional upper bound).
% Requires Parallel Computing Toolbox and a process-based pool. Debug plots
% are disabled in parallel. Output filenames and pathsMat_complete are the
% same as in the sequential runner: back up earlier results before running.
%
% Example, from the Repo-codigo-publicado root after addpath(genpath(pwd)):
%   run_dynamic_network_continuous_parallel("drone", ...
%       "Repetitions", 5, "Duration", 10, ...
%       "Algorithms", ["MDP-partial", "MDP", "Cobra-ILP"], ...
%       "RequestedTrees", [2,3,4], "MaxDestinations", 50, ...
%       "MaxAttempts", 10, "NumWorkers", 4)
%
% Scientific outputs use the same seeds and engine as the sequential runner.
% Wall-clock time_to_solve and metadata.createdAt necessarily differ.
resultFile = dynamic_network_continuous_runner(true, scenarioName, varargin{:});
end
