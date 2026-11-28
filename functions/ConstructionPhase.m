function [routes_by_destination,updated_cost_matrix,multicast_trees] = ConstructionPhase(base_cost_matrix, hop_planes, src, dst, num_trees, disjoint_mode, weight)
%CONSTRUCTIONPHASE Builds single-parent multicast trees from exploration data.
% Reviewer 3, comment 1 variant; not the implementation used for the article results.
% Inputs:
%   base_cost_matrix - N-by-N-by-K adjacency cost matrix.
%   hop_planes       - Hop-count matrix returned by ExplorationPhase.
%   src              - Source node index.
%   dst              - Vector of destination node indices.
%   num_trees        - Number of multicast trees to construct.
%   disjoint_mode    - "full-disjoint" for MDTA or "arc-disjoint" for Cobra.
%   weight           - Two-element vector weighting edge cost and hop count.
% Outputs:
%   routes_by_destination - Routes found for each destination.
%   updated_cost_matrix   - Cost planes after construction.
%   multicast_trees       - Edge lists for the constructed multicast trees.

num_nodes=size(base_cost_matrix,1);
updated_cost_matrix=base_cost_matrix;
updated_hop_planes = hop_planes;
num_destinations=length(dst);
routes_by_destination=cell(1,num_destinations);


bypass_availability=inf(num_nodes,num_nodes,num_trees);
parent=zeros(num_nodes,num_trees); % Accepted parents persist across destinations.
for i=1:num_destinations
    [destination_routes,updated_cost_matrix,updated_hop_planes,bypass_availability,parent] = ...
        LinkMode(updated_cost_matrix,updated_hop_planes,src,dst(i),num_trees, ...
        disjoint_mode,bypass_availability,i,base_cost_matrix,weight,parent);
    if isempty(destination_routes)
        routes_by_destination(1,i)={[]};
    else
        routes_by_destination(1,i)=destination_routes;
    end
end






multicast_trees=cell(num_trees,1);
all_destination_routes=[routes_by_destination{:,:}];
counters = cell2mat(cellfun(@(cell) cellfun(@numel, cell), routes_by_destination, 'UniformOutput', false));
counters=counters-(counters~=0);
adders=(counters~=0);
idx=adders;
while(any(counters~=0,"all"))
    route_edge_list=cellfun(@RouteEdgeAt,all_destination_routes,num2cell(double(idx)),'UniformOutput',false);
    route_edge_list=cell2mat(reshape(route_edge_list',[],1));
    route_edge_list = mat2cell(route_edge_list, repmat(size(route_edge_list, 1)/num_trees, 1, num_trees), size(route_edge_list, 2));
    multicast_trees = cellfun(@AppendUniqueTreeEdges,route_edge_list,multicast_trees,'UniformOutput',false);
    counters=counters-adders;
    adders=(counters~=0);
    idx=(idx+adders).*adders;
end


end
function [routes_by_destination, updated_cost_planes,updated_hop_planes,bypass_availability,parent]=LinkMode(cost_planes,hop_planes,src,dst,num_trees,disjoint_mode,bypass_availability,~,base_cost_matrix,weight,parent)
%LINKMODE Constructs routes consistent with each tree's accepted parent map.
% Inputs:
%   cost_planes, hop_planes - Current cost and hop-count planes.
%   src, dst               - Source and current destination node indices.
%   num_trees              - Number of candidate multicast trees.
%   disjoint_mode          - Selected MDTA or Cobra disjointness policy.
%   bypass_availability    - Bypass-edge availability planes.
%   base_cost_matrix       - Original edge-cost matrix.
%   weight                 - Cost and hop weighting vector.
%   parent                 - Accepted parent of each vertex in each tree.
% Outputs:
%   routes_by_destination, updated_cost_planes, updated_hop_planes, bypass_availability, parent - Updated route state.

routes_by_destination=cell(1,1);
num_tree_planes=size(cost_planes,3);
if(num_tree_planes==1)
    num_tree_planes=num_trees;
    updated_cost_planes=ones(size(cost_planes,1),size(cost_planes,2),num_tree_planes);
    updated_cost_planes=updated_cost_planes.*cost_planes;

    updated_hop_planes = ones(size(hop_planes,1),size(hop_planes,2),num_tree_planes);
    updated_hop_planes=updated_hop_planes.*hop_planes;
else
    updated_cost_planes=cost_planes;
    updated_hop_planes=hop_planes;
end

m = (0-1)/(max(updated_hop_planes(updated_hop_planes~=inf))-min(updated_hop_planes(updated_hop_planes~=0)));
if (~isempty(m))
    y0 = 1-min(updated_hop_planes(updated_hop_planes~=0))*m;
    updated_hop_planes = m*updated_hop_planes+y0;
    updated_hop_planes(abs(updated_hop_planes)==Inf) = Inf;
end


for i=1:num_tree_planes

    other_trees=setdiff(1:num_tree_planes,i);
    working_cost_planes=updated_cost_planes;
    working_hop_planes = updated_hop_planes;
    
    % alpha weights the edge cost obtained during the exploration phase.
    % beta weights the number of hops. The default weights [1, 0] use edge cost only.
    alpha = weight(1);
    beta = weight(2);
        
    cost_bound = max(working_cost_planes(working_cost_planes ~= inf),[],"all");
    hops_bound = max(working_hop_planes(working_hop_planes ~= inf),[],"all");
    
    if ~isempty(cost_bound) && ~isempty(hops_bound)
        criteria = alpha * (working_cost_planes(:,:,i)./cost_bound) + beta * (working_hop_planes(:,:,i));
    else
        criteria = working_cost_planes(:,:,i);
    end
   


    [sorted_dist,nodes]=sort(criteria,1,'ascend');

    nodes(sorted_dist==inf | isnan(sorted_dist))=nan;
    available_nodes=nodes;


    candidate_route=[dst];
    next_hop=dst;
    rollback_edges=zeros(0,2);
    last_chance = true;
    bypass_edges=zeros(0,2);
    while (next_hop~=src && ~isnan(next_hop))
        if parent(next_hop,i) ~= 0
            % Join the existing tree at its first encountered vertex.
            % Earlier vertices in this backward search are new to this tree.
            while next_hop ~= src
                next_hop=parent(next_hop,i);
                candidate_route(end+1)=next_hop; %#ok<AGROW>
            end
        else
            [previous_hop,next_hop,available_nodes]=GetNextNode(next_hop,available_nodes);
            if(previous_hop==dst && isnan(next_hop))
                if (disjoint_mode == "arc-disjoint" && last_chance)
                    prior_hop = previous_hop;
                    [previous_hop,next_hop,bypass_availability]=GetNextNodeInBypass(rollback_edges,bypass_availability,previous_hop,i);
                    if (~isnan(next_hop))
                        last_chance = true;
                        bypass_edges=[bypass_edges;[previous_hop,next_hop]];
                        if(previous_hop ~= prior_hop)
                            idx = find(sum(rollback_edges == previous_hop,2));
                            candidate_route = [candidate_route,flip(rollback_edges(idx(end):end,1)')];
                        end
                    else
                        last_chance = false;
                    end
                else
                    break;
                end
            end

            if((next_hop==dst) || isnan(next_hop) || ismember(next_hop,candidate_route) || ...
                    ~ArcAvailable(next_hop,previous_hop,i,other_trees,parent,disjoint_mode))
                [next_hop,candidate_route,rollback_edges]=CheckHopBack(previous_hop, candidate_route, available_nodes,rollback_edges);
            else
                rollback_edges=[];
                candidate_route=[candidate_route next_hop];
            end
        end

        if(next_hop==src)





            candidate_route=flip(candidate_route);
            [working_cost_planes,candidate_route]=CorrectLoopInPath(candidate_route,cost_planes,working_cost_planes);
            reverse_candidate_route=flip(candidate_route); % Reserve only retained arcs.
            route_edges=[reverse_candidate_route(1:end-1)',reverse_candidate_route(2:end)'];

            % Commit only a complete path; failed searches never assign parents.
            for ix=1:size(route_edges,1)
                parent(route_edges(ix,1),i)=route_edges(ix,2);
            end

            ordinary_route_edges = route_edges(~ismember(route_edges,bypass_edges,"rows"),:);


            used_bypass_edges = bypass_edges(ismember(bypass_edges,route_edges,'rows'),:);
            unused_bypass_edges = bypass_edges(~ismember(bypass_edges,route_edges,'rows'),:);

            for ix=1:size(ordinary_route_edges,1)
                if ~any(parent(ordinary_route_edges(ix,2),:) == ordinary_route_edges(ix,1))
                    bypass_availability(ordinary_route_edges(ix,1),ordinary_route_edges(ix,2),other_trees)=base_cost_matrix(ordinary_route_edges(ix,1),ordinary_route_edges(ix,2));
                end
                [working_cost_planes]= UpdateMtrxCost(ordinary_route_edges(ix,2),ordinary_route_edges(ix,1), working_cost_planes,i,base_cost_matrix,parent);
            end
            for ix = 1:size(used_bypass_edges,1)
                working_cost_planes(used_bypass_edges(ix,2),used_bypass_edges(ix,1),i) = base_cost_matrix(used_bypass_edges(ix,2),used_bypass_edges(ix,1));
            end
            bypass_availability = RestoreNotUsedCrossedLinks(unused_bypass_edges,bypass_availability,base_cost_matrix,parent);
            updated_hop_planes=working_hop_planes;

            updated_cost_planes=working_cost_planes;
            routes_by_destination{1,1}{end+1,1}=(candidate_route);
        end
    end
    if(next_hop~=src)
        routes_by_destination{1,1}{end+1,1}=[];
        bypass_availability = RestoreNotUsedCrossedLinks(bypass_edges,bypass_availability,base_cost_matrix,parent);
    end
end
end

function bypass_availability = RestoreNotUsedCrossedLinks(bypass_edges,bypass_availability,base_cost_matrix,parent)
%RESTORENOTUSEDCROSSEDLINKS Restores bypass costs for unused bypass edges.
% Inputs:
%   bypass_edges        - Candidate bypass edges.
%   bypass_availability - Bypass-edge availability planes.
%   base_cost_matrix     - Original edge-cost matrix.
%   parent              - Accepted parents used to protect reserved arcs.
% Outputs:
%   bypass_availability - Restored bypass-edge availability planes.
for link_idx = 1:size(bypass_edges,1)
    if ~any(parent(bypass_edges(link_idx,1),:) == bypass_edges(link_idx,2))
        bypass_availability(bypass_edges(link_idx,2),bypass_edges(link_idx,1),:) = base_cost_matrix(bypass_edges(link_idx,2),bypass_edges(link_idx,1));
    end
end
end

function available = ArcAvailable(tail,head,tree_index,other_trees,parent,disjoint_mode)
%ARCAVAILABLE Checks parent consistency and reservations across trees.
available=(parent(head,tree_index) == 0 || parent(head,tree_index) == tail) && ...
    ~any(parent(head,other_trees) == tail);
if disjoint_mode == "full-disjoint"
    available=available && ~any(parent(tail,other_trees) == head);
end
end

function [previous_node, next_node, end_costs]= GetNextNode(current_node,costs)
%GETNEXTNODE Selects the next available predecessor and removes the reverse choice.
% Inputs:
%   current_node - Node whose next predecessor is requested.
%   costs        - Ordered predecessor candidates by node.
% Outputs:
%   previous_node, next_node - Current node and selected predecessor.
%   end_costs    - Candidate matrix after removing the selected reverse edge.
previous_node=current_node;

next_node=costs(1,current_node);

costs(:,previous_node)=[costs(2:end,previous_node); nan];

if(~isnan(next_node))
    [row,~,~]=find(costs(:,next_node)==previous_node);
    costs(row:end,next_node)=[costs(row+1:end,next_node);nan];
end
end_costs=costs;

end

function [previous_hop,next_hop,bypass_availability]=GetNextNodeInBypass(rollback_edges,bypass_availability,previous_hop,i)
%GETNEXTNODEINBYPASS Finds an eligible bypass edge for arc-disjoint construction.
% Inputs:
%   rollback_edges       - Recorded route rollback edges.
%   bypass_availability  - Bypass-edge availability planes.
%   previous_hop         - Current route node.
%   i                    - Current multicast tree index.
% Outputs:
%   previous_hop, next_hop - Reconstructed node and selected bypass predecessor.
%   bypass_availability     - Updated bypass-edge availability planes.

reconstruction_node = previous_hop;
bypass_node = NaN;
tree_bypass_availability = bypass_availability(:,:,i);
tree_bypass_availability(unique(rollback_edges),:) = Inf;
[sorted,nodes] = sort(tree_bypass_availability(:,:),1,"ascend");
nodes(isinf(sorted)) = NaN;
if ~isempty(rollback_edges)
    rollback_nodes = [rollback_edges(:,1)',rollback_edges(end,2)];
    rollback_index = 1;

    while(isnan(bypass_node) && rollback_index ~= size(rollback_nodes,2) + 1)
        available_node = nodes(1,rollback_nodes(rollback_index));
        if(isnan(available_node))
            rollback_index = rollback_index + 1;
            if(rollback_index > size(rollback_nodes,2)+1)

                bypass_availability(rollback_nodes(rollback_index),rollback_nodes(rollback_index-1),:) = Inf;
            end
        else
            bypass_node = available_node;
            reconstruction_node = rollback_nodes(rollback_index);
        end

    end
else
    available_node = nodes(1,previous_hop);
    if(~isnan(available_node))
        bypass_node=available_node;
    end
end



if(~isnan(bypass_node) && ~isnan(reconstruction_node))
    bypass_availability(bypass_node,reconstruction_node,:) = inf;
end
next_hop = bypass_node;
previous_hop = reconstruction_node;

end

function [next_node,candidate_route,rollback_edges]=CheckHopBack(previous_hop, candidate_route, nodes_list,rollback_edges)
%CHECKHOPBACK Rolls back a candidate route after a repeated node or unavailable predecessor.
% Inputs:
%   previous_hop    - Node where the failed extension occurred.
%   candidate_route - Current destination-to-source node sequence.
%   nodes_list      - Remaining predecessor candidates.
%   rollback_edges  - Recorded rollback edges.
% Outputs:
%   next_node, candidate_route, rollback_edges - Updated rollback state.
duplicate=find(candidate_route==previous_hop);
if(previous_hop~=candidate_route(duplicate(end)))
    rollback_edges = [rollback_edges;previous_hop,candidate_route(duplicate(end))];
end
if(isnan(nodes_list(1,candidate_route(duplicate(end)))))
    duplicate=duplicate-1;
    if((duplicate ~= 0) && previous_hop~=candidate_route(duplicate(end)))
        rollback_edges= [rollback_edges;previous_hop,candidate_route(duplicate(end))];
    end

end

if(duplicate(end)==0)
    previous_node=candidate_route(1);
    candidate_route=candidate_route(1);
else
    previous_node=candidate_route(duplicate(end));
    candidate_route=candidate_route(1:duplicate(end));
end

next_node=previous_node;

end

function [cost_planes]= UpdateMtrxCost(next_hop,previous_node, cost_planes, tree_index,base_cost_matrix,parent)
%UPDATEMTRXCOST Updates cost planes after accepting a link in one multicast tree.
% Inputs:
%   next_hop, previous_node - Endpoints of the accepted edge.
%   cost_planes             - Current cost planes.
%   tree_index              - Current multicast tree index.
%   base_cost_matrix        - Original edge-cost matrix.
%   parent                  - Accepted parents used to preserve reverse arcs.
% Outputs:
%   cost_planes - Cost planes with disallowed edge uses set to Inf.
max_cost = max(base_cost_matrix(~isinf(base_cost_matrix)),[],"all");

cost_planes(next_hop,previous_node,tree_index)= cost_planes(next_hop,previous_node,tree_index)/(max_cost*10^4);
cost_planes(previous_node,next_hop,tree_index)= inf;

other_trees=setdiff(1:size(cost_planes,3),tree_index);
reverse_assigned=parent(next_hop,other_trees) == previous_node;
cost_planes(next_hop,previous_node,other_trees) = inf;
cost_planes(previous_node,next_hop,other_trees(~reverse_assigned)) = inf;
end

function [modified_cost_planes,cycle_free_route]=CorrectLoopInPath(candidate_route,original_cost_planes,modified_cost_planes)
%CORRECTLOOPINPATH Removes cycles and restores their affected edge costs.
% Inputs:
%   candidate_route      - Candidate source-to-destination node sequence.
%   original_cost_planes - Original cost planes.
%   modified_cost_planes - Current modified cost planes.
% Outputs:
%   modified_cost_planes - Cost planes after restoring removed cycle edges.
%   cycle_free_route     - Candidate route with cycles removed.

[~,order1]=unique(candidate_route,'first');
[~,order2]=unique(candidate_route,'last');
loops_detected=[setdiff(order1,order2,'stable'), setdiff(order2,order1,'stable')];
if(~isempty(loops_detected))
    length_of_the_loop=loops_detected(:,2)-loops_detected(:,1);
    [~,dim_max_loop]=max(length_of_the_loop);
    ranges2remove=~((loops_detected(:,1)>loops_detected(dim_max_loop,1) & loops_detected(:,1)<loops_detected(dim_max_loop,2)) | (loops_detected(:,2)>loops_detected(dim_max_loop,1) & loops_detected(:,2)<loops_detected(dim_max_loop,2)));
    loops_2_delete=loops_detected(ranges2remove,:);
    loops_2_delete(:,2)=loops_2_delete(:,2)+1;
    loops_2_delete=sortrows(loops_2_delete,2);

    removed_nodes=cell(size(loops_2_delete,1));
    for i=1:size(loops_2_delete,1)
        if(i==1)
            cycle_free_route=candidate_route(1:loops_2_delete(i,1));
        else
            cycle_free_route=[cycle_free_route,candidate_route(loops_2_delete(i-1,2):loops_2_delete(i,1))];
        end
        removed_nodes{i}=candidate_route(loops_2_delete(i,1):loops_2_delete(i,2)-1);
    end
    cycle_free_route=[cycle_free_route,candidate_route(loops_2_delete(i,2):end)];

    for i=1:length(removed_nodes)
        for j=1:length(removed_nodes{i})-1
            x=removed_nodes{i}(j);
            y=removed_nodes{i}(j+1);
            modified_cost_planes(x,y,:)=original_cost_planes(x,y,:);
            modified_cost_planes(y,x,:)=original_cost_planes(y,x,:);
        end
    end
else
    cycle_free_route=candidate_route;
end
end

function route_edge=RouteEdgeAt(route_nodes,idx)
%ROUTEEDGEAT Returns one adjacent edge pair from a node route.
% Inputs:
%   route_nodes - Node sequence.
%   idx - Start index of the requested edge.
% Outputs:
%   route_edge - Two-node edge, or [0, 0] when idx is zero.
route_edge=[0,0];
if(idx~=0)
    route_edge=route_nodes(idx:idx+1);
end
end

function multicast_tree_edges=AppendUniqueTreeEdges(route_edge_list,multicast_tree_edges)
%APPENDUNIQUETREEEDGES Adds unique non-empty edges to a multicast tree.
% Inputs:
%   route_edge_list - Candidate edge list.
%   multicast_tree_edges - Existing multicast tree edge list.
% Outputs:
%   multicast_tree_edges - Tree edge list containing unique non-empty edges.
route_edge_list=unique(route_edge_list,"rows");
if(isempty(multicast_tree_edges))
    multicast_tree_edges=zeros(0,2) ;
end
if(any(~ismember(route_edge_list,multicast_tree_edges,"rows") & ~ all(route_edge_list==0,2)))
    multicast_tree_edges=[multicast_tree_edges;route_edge_list(~ismember(route_edge_list,multicast_tree_edges,"rows") & ~ all(route_edge_list==0,2),:)];
end

end
