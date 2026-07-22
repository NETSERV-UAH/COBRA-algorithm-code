%S_STATIC_TEST Runs reproducible static experiments for Usnet and Rand.
% Inputs:
%   topologies  - Topology names configured below.
%   algorithms  - "MDTA" and "Cobra".
%   numTrees    - Vector of multicast tree counts to evaluate.
%   numSessions - Number of random sessions per experiment.
%   seed        - Random-number generator seed.
% Outputs:
%   MAT files in test/static/results containing a results table per experiment.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
topologies = ["Usnet", "Rand"];
algorithms = ["MDTA", "Cobra"];
numTrees = [2, 3, 4];
numSessions = 50;
seed = 123;
outDir = fullfile(root, 'test', 'static', 'results');
if ~isfolder(outDir), mkdir(outDir); end

for topology = topologies
    [~, ~, G] = load_graph(fullfile(root, 'topologies', topology), ...
        '/MatlabFileEdges.txt', '/MatlabFileNodes.txt');
    for algorithm = algorithms
        for nTrees = numTrees
            results = SetCalc(G, algorithm, 'NumTrees', nTrees, ...
                'NumSessions', numSessions, 'Seed', seed);
            save(fullfile(outDir, topology + "_" + algorithm + "_" + nTrees + ".mat"), 'results');
        end
    end
end
