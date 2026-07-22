%S_DYNAMIC_RWP Runs a continuous Random Waypoint experiment for Cobra or MDTA.
% Inputs:
%   algorithm - Set below to "Cobra" or "MDTA".
%   seed      - Random-number generator seed.
%   numTrees  - Vector of multicast tree counts to evaluate.
%   simulation_time_override - Optional simulation duration in seconds.
%   num_trees_override       - Optional vector of multicast tree counts.
% Outputs:
%   MAT files in test/dynamic_rwp/results containing pathsMatComplete and metadata.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
algorithm = "Cobra";
seed = 123;
numTrees = [2, 3, 4];
if exist('num_trees_override', 'var') && ~isempty(num_trees_override)
    numTrees = num_trees_override;
end
rng(seed);
models = networkModels_cont();
outDir = fullfile(root, 'test', 'dynamic_rwp', 'results');
if ~isfolder(outDir), mkdir(outDir); end

for model = models
    if exist('simulation_time_override', 'var') && ~isempty(simulation_time_override)
        model.simTime = min(model.simTime, simulation_time_override);
    end
    pathsMatComplete = cell(numel(numTrees), 1);
    for treeIdx = 1:numel(numTrees)
        pathsMatComplete{treeIdx} = runModel(model, algorithm, numTrees(treeIdx));
    end
    save(fullfile(outDir, algorithm + "_rwp_" + model.name + ".mat"), ...
        'pathsMatComplete', 'algorithm', 'seed', 'numTrees', 'model');
end

function records = runModel(model, algorithm, nTrees)
%RUNMODEL Simulates one mobility model for one algorithm and tree count.
% Inputs:
%   model     - DynamicModel_cont object defining the RWP scenario.
%   algorithm - "Cobra" or "MDTA".
%   nTrees    - Number of multicast trees to construct per session.
% Outputs:
%   records   - Result table augmented with per-tree lifetime measurements.
nodes = string(1:model.numNodes)';
position = model.netWidth * rand(model.numNodes, 2);
target = model.netWidth * rand(model.numNodes, 2);
src = []; dst = []; latest = table(); alive = [];
records = table();
for time = 0:model.timeDelta:(model.simTime-model.timeDelta)
    delta = target - position;
    distance = sqrt(sum(delta.^2, 2));
    reached = distance <= model.speed * model.timeDelta;
    direction = zeros(size(delta));
    moving = distance > 0;
    direction(moving,:) = delta(moving,:) ./ distance(moving);
    position = position + direction * model.speed * model.timeDelta;
    position(reached,:) = target(reached,:);
    target(reached,:) = model.netWidth * rand(nnz(reached), 2);
    G = graph(adjacencyFromPositions(position, model.range), ...
        table(nodes, position(:,1), position(:,2), 'VariableNames', {'Name','Xpoint','Ypoint'}));

    treeAlive = ~isempty(alive) && all(cellfun(@(p) isAlive(p, G), latest.Paths{1}));
    if ~treeAlive
        if ~isempty(latest)
            latest.Lifetime = {alive * model.timeDelta};
            records = [records; latest];
        end
        [src, dst] = session(G);
        latest = RunMDTAorCobra(G, src, dst, algorithm, nTrees, 'PextBase', nTrees, 'Weights', [0.7, 0.3]);
        latest.Lifetime = {zeros(1, nTrees)};
        alive = zeros(1, nTrees);
    else
        alive = alive + 1;
    end
end
if ~isempty(latest)
    latest.Lifetime = {alive * model.timeDelta};
    records = [records; latest];
end
end

function A = adjacencyFromPositions(position, range)
%ADJACENCYFROMPOSITIONS Builds a weighted adjacency matrix from node positions.
% Inputs:
%   position - N-by-2 matrix of node coordinates.
%   range    - Maximum communication range.
% Outputs:
%   A        - Symmetric distance-weighted adjacency matrix.
n = size(position,1); A = zeros(n);
for i = 1:n-1
    for j = i+1:n
        d = norm(position(i,:) - position(j,:));
        if d > 0 && d < range, A(i,j) = d; A(j,i) = d; end
    end
end
end

function [src, dst] = session(G)
%SESSION Draws a connected source and a non-empty set of reachable destinations.
% Inputs:
%   G   - Current connectivity graph.
% Outputs:
%   src - Randomly selected source node index.
%   dst - Random vector of reachable destination node indices.
nodes = 1:numnodes(G);
while true
    src = nodes(randi(numel(nodes)));
    reachable = dfsearch(G, src)';
    reachable(reachable == src) = [];
    if ~isempty(reachable)
        num_destinations = randi([1, min(10, numel(reachable))]);
        dst = reachable(randperm(numel(reachable), num_destinations));
        return;
    end
end
end

function ok = isAlive(path, G)
%ISALIVE Tests whether every edge of a route remains available in a graph.
% Inputs:
%   path - N-by-2 route edge list.
%   G    - Current connectivity graph.
% Outputs:
%   ok   - True when all route edges exist in G.
if isempty(path), ok = false; return; end
ok = all(arrayfun(@(i) findedge(G, path(i,1), path(i,2)) > 0, 1:size(path,1)));
end
