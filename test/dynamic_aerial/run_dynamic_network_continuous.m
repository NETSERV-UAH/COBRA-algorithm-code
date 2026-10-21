function resultFile = run_dynamic_network_continuous(scenarioName, varargin)
%RUN_DYNAMIC_NETWORK_CONTINUOUS Run the dynamic simulation sequentially.
% The shared engine preserves the original options, seeds, row order and MAT
% schema. See run_dynamic_network_continuous_parallel for parallel execution.
% Example:
%   run_dynamic_network_continuous("drone", "Repetitions", 1, "Duration", 60)
resultFile = dynamic_network_continuous_runner(false, scenarioName, varargin{:});
end
