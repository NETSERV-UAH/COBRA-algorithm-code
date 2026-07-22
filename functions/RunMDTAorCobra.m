function [pathsMat, netCostMatrixUpdated] = RunMDTAorCobra(G, src, dst, algorithm, nTrees, varargin)
%RUNMDTAORCOBRA Executes the exploration and construction phases for MDTA or Cobra.
% Inputs:
%   G         - Undirected MATLAB graph with numeric edge weights.
%   src       - Source node index.
%   dst       - Vector of destination node indices.
%   algorithm - "MDTA" or "Cobra".
%   nTrees    - Number of trees to construct.
%   varargin  - Name-value options: PextBase and Weights.
% Outputs:
%   pathsMat             - Result table with paths, costs, and success metrics.
%   netCostMatrixUpdated - Cost planes after tree construction.

p = inputParser;
p.addRequired('G', @(x) isa(x, 'graph'));
p.addRequired('src', @(x) isnumeric(x) && isscalar(x));
p.addRequired('dst', @(x) isnumeric(x) && isvector(x));
p.addRequired('algorithm', @(x) ismember(string(x), ["MDTA", "Cobra"]));
p.addRequired('nTrees', @(x) isnumeric(x) && isscalar(x) && x >= 1);
p.addParameter('PextBase', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x)));
p.addParameter('Weights', [1, 0], @(x) isnumeric(x) && isequal(size(x), [1, 2]));
p.parse(G, src, dst, algorithm, nTrees, varargin{:});

if p.Results.algorithm == "MDTA"
    disjointMode = "full-disjoint";
else
    disjointMode = "arc-disjoint";
end

nn = numnodes(G);
[s, t] = findedge(G);
A = sparse(s, t, G.Edges.Weight, nn, nn);
costMatrix = full(A + A.' - diag(diag(A)));
costMatrix(costMatrix == 0) = Inf;

tic;
[lowCostTree, viaHops] = ExplorationPhase(costMatrix, src);
[linkPaths, netCostMatrixUpdated, trees] = ConstructionPhase( ...
    lowCostTree, viaHops, src, dst(:)', nTrees, disjointMode, p.Results.Weights);
solveTime = toc;

emptyPaths = cellfun(@(x) cellfun(@isempty, x(:)), linkPaths, 'UniformOutput', false);
foundPaths = sum(~cell2mat(emptyPaths), 1);
if isempty(p.Results.PextBase)
    pextBase = nTrees;
else
    pextBase = p.Results.PextBase;
end
success = arrayfun(@(k) mean(foundPaths >= k), 1:pextBase);
treeCosts = cellfun(@(tree) treeCost(costMatrix, tree), trees);
treeCosts(treeCosts == 0) = NaN;
route_lengths = cellfun(@(routes) cellfun(@length, routes(:)), ...
    linkPaths, 'UniformOutput', false);
lengths = cell2mat(route_lengths);
fullTrees = sum(cellfun(@(tree) ~isempty(tree) && all(ismember(dst, tree)), trees));

pathsMat = table(length(dst), 1, {treeCosts}, {foundPaths}, {lengths}, ...
    {aux_TreeCostCalc(linkPaths, costMatrix, nTrees)}, {trees}, src, {dst(:)'}, ...
    {success}, fullTrees, solveTime, true, ...
    'VariableNames', {'Group','Rep','AvrCost','Npaths','LongCaminos','MtrxCost', ...
    'Paths','Src','Dsts','SuccessProb_dst','FullTrees','time_to_solve','Its_main_tree'});
end

function cost = treeCost(costMatrix, tree)
%TREECOST Returns the total cost of the edges in one constructed tree.
% Inputs:
%   costMatrix - Edge-cost matrix.
%   tree       - N-by-2 matrix of tree edges.
% Outputs:
%   cost       - Sum of the selected edge costs, or zero for an empty tree.
if isempty(tree)
    cost = 0;
else
    cost = sum(costMatrix(sub2ind(size(costMatrix), tree(:,1), tree(:,2))));
end
end
