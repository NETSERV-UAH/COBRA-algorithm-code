function [G, edges] = dynamicConnectivityGraph(position, radioRange)
%DYNAMICCONNECTIVITYGRAPH Builds the undirected proximity graph in 2D or 3D.
n = size(position, 1);
delta = permute(position, [1 3 2]) - permute(position, [3 1 2]);
edges = sqrt(sum(delta.^2, 3));
edges(edges >= radioRange | edges == 0) = 0;
names = string((1:n)');
nodes = table(names, position(:,1), position(:,2), 'VariableNames', ...
    ["Name", "Xpoint", "Ypoint"]);
if size(position,2) == 3
    nodes.Zpoint = position(:,3);
end
G = graph(edges, nodes);
end
