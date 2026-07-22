function coste = aux_TreeCostCalc(link_paths,netCostMatrix,n_paths)
%AUX_TREECOSTCALC Computes route costs for each destination and tree plane.
% Inputs:
%   link_paths    - Destination routes grouped by tree plane.
%   netCostMatrix - Edge-cost matrix.
%   n_paths       - Maximum number of tree planes to evaluate.
% Outputs:
%   coste         - Destination-by-tree matrix of route costs.
coste = nan(size(link_paths, 2), 2);

for i = 1:size(link_paths, 2)
    if (~isempty(link_paths{i}))
        for j = 1:min([size(link_paths{i}, 1) n_paths])
            rows = link_paths{i}{j}(1:end-1);
            cols = link_paths{i}{j}(2:end);
            if (isempty(rows) || isempty(cols))
                coste(i, j) = nan;
            else
                coste(i, j) = sum(netCostMatrix(sub2ind(size(netCostMatrix), rows, cols)));
            end
        end
    end
end

end
