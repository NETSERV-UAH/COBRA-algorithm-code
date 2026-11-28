function tests = test_single_parent
%TEST_SINGLE_PARENT Structural checks for the reviewer 3, comment 1 variant.
% From the repository root:
%   addpath(genpath(pwd));
%   results = runtests('test/single_parent');
%   assertSuccess(results);
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
testCase.TestData.Root = root;
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root, ...
    'IncludingSubfolders', true));
end

function testSharedBranchIsReused(testCase)
G = graph([1 2 2 3], [2 3 4 5], [1 1 1 1], 5);
[routes,costs,trees] = construct(G,1,[5 4 3],1,"arc-disjoint");
verifyEqual(testCase,routes{1}{1},[1 2 3 5]);
verifyEqual(testCase,routes{2}{1},[1 2 4]);
verifyEqual(testCase,routes{3}{1},[1 2 3]);
verifyFamily(testCase,G,1,[5 4 3],routes,costs,trees,"arc-disjoint");
end

function testCobraPreservesAcceptedReverseArcs(testCase)
% Completing both trees requires 2->3 in one and 3->2 in the other.
G = graph([1 1 2], [2 3 3], [1 2 1], 3);
[routes,costs,trees] = construct(G,1,[2 3 2],2,"arc-disjoint");
verifyEqual(testCase,sortrows(trees{1}),[1 2; 2 3]);
verifyEqual(testCase,sortrows(trees{2}),[1 3; 3 2]);
verifyFamily(testCase,G,1,[2 3 2],routes,costs,trees,"arc-disjoint");
end

function testMdtaKeepsPhysicalLinksDisjoint(testCase)
G = graph([1 1 2], [2 3 3], [1 2 1], 3);
[routes,costs,trees] = construct(G,1,[2 3],2,"full-disjoint");
verifyEmpty(testCase,routes{2}{1});
verifyFamily(testCase,G,1,[2 3],routes,costs,trees,"full-disjoint");
end

function testFailedDestinationDoesNotReserveParents(testCase)
% Vertex 5 is isolated; its failed search precedes two reachable destinations.
G = graph([1 2 2], [2 3 4], [1 1 1], 5);
[routes,costs,trees] = construct(G,1,[5 3 4],2,"arc-disjoint");
[expected,~,expectedTrees] = construct(G,1,[3 4],2,"arc-disjoint");
verifyTrue(testCase,all(cellfun(@isempty,routes{1})));
verifyEqual(testCase,routes(2:end),expected);
verifyEqual(testCase,trees,expectedTrees);
verifyFamily(testCase,G,1,[5 3 4],routes,costs,trees,"arc-disjoint");
end

function testParentsPersistAcrossDestinationPrefixes(testCase)
G = graph([1 1 2 2 3 3 4 5], [2 3 3 4 4 5 6 6], ...
    [1 2 1 3 1 2 2 1], 6);
destinations = [5 4 6 2 3];
for mode = ["arc-disjoint", "full-disjoint"]
    previousRoutes = cell(1,0);
    previousTrees = cell(3,1);
    for count = 1:numel(destinations)
        dst = destinations(1:count);
        [routes,costs,trees] = construct(G,1,dst,3,mode);
        verifyEqual(testCase,routes(1:count-1),previousRoutes);
        for treeIndex = 1:3
            if ~isempty(previousTrees{treeIndex})
                verifyTrue(testCase,all(ismember( ...
                    previousTrees{treeIndex},trees{treeIndex},'rows')));
            end
        end
        verifyFamily(testCase,G,1,dst,routes,costs,trees,mode);
        previousRoutes = routes;
        previousTrees = trees;
    end
end
end

function testUsnetTreeInvariants(testCase)
verifyStaticTopology(testCase,'Usnet',[1 12]);
end

function testRandTreeInvariants(testCase)
verifyStaticTopology(testCase,'Rand',[1 50]);
end

function testPublicEntryPointContract(testCase)
G = graph([1 1 2], [2 3 3], [1 2 1], 3);
for algorithm = ["Cobra", "MDTA"]
    [result,costs] = RunMDTAorCobra(G,1,[2 3],algorithm,2);
    verifyEqual(testCase,result.Properties.VariableNames, ...
        {'Group','Rep','AvrCost','Npaths','LongCaminos','MtrxCost', ...
        'Paths','Src','Dsts','SuccessProb_dst','FullTrees','time_to_solve','Its_main_tree'});
    verifyEqual(testCase,height(result),1);
    verifySize(testCase,costs,[3 3 2]);
    verifyEqual(testCase,numel(result.Paths{1}),2);
end
end

function verifyStaticTopology(testCase,name,roots)
[~,~,G] = load_graph(fullfile(testCase.TestData.Root,'topologies',name), ...
    '/MatlabFileEdges.txt','/MatlabFileNodes.txt');
for src = roots
    remaining = setdiff(1:numnodes(G),src);
    for reverseOrder = [false true]
        dst = remaining;
        if reverseOrder
            dst = fliplr(dst);
        end
        for numTrees = 2:4
            for mode = ["arc-disjoint", "full-disjoint"]
                [routes,costs,trees] = construct(G,src,dst,numTrees,mode);
                verifyFamily(testCase,G,src,dst,routes,costs,trees,mode);
            end
        end
    end
end
end

function [routes,costs,trees] = construct(G,src,dst,numTrees,mode)
adj = full(adjacency(G,'weighted'));
adj(adj == 0) = Inf;
[base,hops] = ExplorationPhase(adj,src);
[routes,costs,trees] = ConstructionPhase(base,hops,src,dst,numTrees,mode,[1 0]);
end

function verifyFamily(testCase,G,src,dst,routes,costs,trees,mode)
% Independent checks on returned edge lists, rather than internal parent maps.
n = numnodes(G);
allArcs = zeros(0,2);
allLinks = zeros(0,2);
for treeIndex = 1:numel(trees)
    edges = trees{treeIndex};
    if ~isempty(edges)
        verifyEqual(testCase,size(unique(edges,'rows'),1),size(edges,1));
        verifyTrue(testCase,all(findedge(G,edges(:,1),edges(:,2)) > 0));
        treeGraph = digraph(edges(:,1),edges(:,2),[],n);
        degree = indegree(treeGraph);
        verifyEqual(testCase,degree(src),0);
        included = unique(edges(:));
        verifyEqual(testCase,degree(setdiff(included,src)), ...
            ones(numel(setdiff(included,src)),1));
        verifyTrue(testCase,isdag(treeGraph));
        verifyTrue(testCase,all(isfinite(distances(treeGraph,src,included))));
        indexes = sub2ind([n n numel(trees)],edges(:,1),edges(:,2), ...
            repmat(treeIndex,size(edges,1),1));
        verifyTrue(testCase,all(isfinite(costs(indexes))));
        allArcs = [allArcs;edges]; %#ok<AGROW>
        allLinks = [allLinks;sort(edges,2)]; %#ok<AGROW>
    end
    for destinationIndex = 1:numel(dst)
        route = routes{destinationIndex}{treeIndex};
        if isempty(route)
            continue;
        end
        verifyEqual(testCase,route(1),src);
        verifyEqual(testCase,route(end),dst(destinationIndex));
        verifyEqual(testCase,numel(unique(route)),numel(route));
        routeEdges = [route(1:end-1)',route(2:end)'];
        verifyTrue(testCase,all(ismember(routeEdges,edges,'rows')));
    end
end
verifyEqual(testCase,size(unique(allArcs,'rows'),1),size(allArcs,1));
if mode == "full-disjoint"
    verifyEqual(testCase,size(unique(allLinks,'rows'),1),size(allLinks,1));
end
end
