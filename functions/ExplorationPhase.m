function [distance2source,hops2source] = ExplorationPhase(netCostMatrix,s)
%EXPLORATIONPHASE Computes source-rooted distance and hop matrices for each cost plane.
% Inputs:
%   netCostMatrix - N-by-N-by-K adjacency cost matrix with Inf for missing edges.
%   s             - Source node index.
% Outputs:
%   distance2source - Candidate path costs from the source for each cost plane.
%   hops2source     - Candidate hop counts from the source for each cost plane.
netHopsMatrix = Inf(size(netCostMatrix));
netHopsMatrix(netCostMatrix~=Inf) = 1;

hops2source = Inf(size(netHopsMatrix));
distance2source = Inf(size(netCostMatrix));

for j=1:size(netCostMatrix,3)

    netCostMatrix_aux=netCostMatrix(:,:,j);
    netHopsMatrix_aux=netHopsMatrix(:,:,j);

    n = size(netCostMatrix_aux,1);
    visited(1:n) = false;

    
    distance = inf(n,1);
    hops = inf(n,1);

    hops2source_aux = Inf(size(netHopsMatrix_aux));
    distance2source_aux = Inf(size(netCostMatrix_aux));

    parent(1:n) = 0;
    
    distance(s) = 0;
    hops(s) = 0;

    for i = 1:n

        CostStack = Inf(n,1);
        CostStack(~visited) = distance(~visited);

        [~, u] = min(CostStack);
        visited(u) = true;

        for v = 1:n
            if(v~=s)
                if(parent(u) ~= v)
                    if ( ( netCostMatrix_aux(u, v) + distance(u)) < distance(v) )
                        
                        distance(v) = distance(u) + netCostMatrix_aux(u,v);
                        hops(v) = hops(u) + netHopsMatrix_aux(u,v);
                        
                        parent(v) = u;
                    end
                end
                hops2source_aux(u,v) = hops(u) + netHopsMatrix_aux(u,v);
                distance2source_aux(u,v)= distance(u) + netCostMatrix_aux(u,v);
            end
        end
    end
    hops2source(:,:,j)=hops2source_aux;
    distance2source(:,:,j)=distance2source_aux;
end
end
