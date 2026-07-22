function results = SetCalc(G, algorithm, varargin)
%SETCALC Runs reproducible static samples for MDTA or Cobra.
% Inputs:
%   G         - Undirected MATLAB graph with numeric edge weights.
%   algorithm - "MDTA" or "Cobra".
%   varargin  - Name-value options: NumSessions, NumTrees, Seed, and MaxDestinations.
% Outputs:
%   results   - Table containing one algorithm result per generated session.
p = inputParser;
p.addRequired('G', @(x) isa(x, 'graph'));
p.addRequired('algorithm', @(x) ismember(string(x), ["MDTA", "Cobra"]));
p.addParameter('NumSessions', 20, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('NumTrees', 2, @(x) isnumeric(x) && isscalar(x) && x >= 1);
p.addParameter('Seed', 123, @(x) isnumeric(x) && isscalar(x));
p.addParameter('MaxDestinations', min(10, numnodes(G)-1), @(x) isnumeric(x) && isscalar(x));
p.parse(G, algorithm, varargin{:});
rng(p.Results.Seed);
rows = cell(p.Results.NumSessions, 1);
nodes = 1:numnodes(G);
for i = 1:p.Results.NumSessions
    src = nodes(randi(numel(nodes)));
    maxDst = min(p.Results.MaxDestinations, numel(nodes)-1);
    nDst = randi([1, maxDst]);
    candidate_nodes = nodes(nodes ~= src);
    dst = candidate_nodes(randperm(numel(candidate_nodes), nDst));
    rows{i} = RunMDTAorCobra(G, src, dst, algorithm, p.Results.NumTrees, 'PextBase', p.Results.NumTrees);
    rows{i}.Rep = i;
end
results = vertcat(rows{:});
end
