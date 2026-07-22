function [nodes,links,graph_data]=load_graph(folderRoute,linksfile,nodesfile,varargin)
%LOAD_GRAPH Loads topology files and constructs a MATLAB graph or digraph.
% Inputs:
%   folderRoute - Directory containing the topology files.
%   linksfile   - Edge-file name, relative to folderRoute.
%   nodesfile   - Node-file name, relative to folderRoute.
%   varargin    - Name-value option: type, either "graph" or "digraph".
% Outputs:
%   nodes       - Numeric node data loaded from nodesfile.
%   links       - Numeric edge data loaded from linksfile and normalized if needed.
%   graph_data  - MATLAB graph or digraph with node coordinates and edge weights.

p = inputParser;
p.addParameter('type', "graph", @(s) (s == "graph") || s == "digraph" );
p.parse(varargin{:});
graphType = p.Results.type;

nodes=load(sprintf('%s%s',folderRoute,nodesfile));
links=load(sprintf('%s%s',folderRoute,linksfile));

if not(all(size(nodes(:,1))==size(unique([unique(links(:,1)); unique(links(:,2))]))))
    disp("There is an incosistency in nodes: they are more used than defined")
    links(not(all(ismember(links(:,[1,2]),nodes(:,1)),2)),:)=[];
elseif not(all(boundaries(nodes(:,1)))==boundaries(unique([unique(links(:,1)); unique(links(:,2))])))
    disp("There is an incosistency in nodes: they are shifted")
    links(:,[1,2])=links(:,[1,2])-1;

end

num_nodos=length(nodes(:,1));
nodes_fixed_char=cell(size(nodes(:,1)));
nodes_fixed_string=string(nodes(:,1));
for i=1:num_nodos
    nodes_fixed_char{i,1}=char(nodes_fixed_string(i,1));
end

switch graphType
    case "graph"
        weight=links(:,3)*0+links(:,4)*1;
        nodos=table(nodes_fixed_char,nodes(:,2),nodes(:,3),'VariableNames',{'Name';'Xpoint';'Ypoint'});

        enlaces=table(links(:,1:2),weight,'VariableNames',{'EndNodes'; 'Weight'});
        graph_data=graph(enlaces,nodos);

    case "digraph"
        weight=links(:,3)*0+links(:,4)*1;
        weight = repmat(weight,2,1);
        nodos=table(nodes_fixed_char,nodes(:,2),nodes(:,3),'VariableNames',{'Name';'Xpoint';'Ypoint'});
        linksDigraph = vertcat(links(:,1:2),fliplr(links(:,1:2)));
        enlaces=table(linksDigraph,weight,'VariableNames',{'EndNodes'; 'Weight'});
        graph_data=digraph(enlaces,nodos);


end




end

function [minval,maxval]=boundaries(vals)
%BOUNDARIES Returns the minimum and maximum values in a numeric vector.
% Inputs:
%   vals   - Numeric vector or array.
% Outputs:
%   minval - Minimum value in vals.
%   maxval - Maximum value in vals.
minval=min(vals);
maxval=max(vals);
end
