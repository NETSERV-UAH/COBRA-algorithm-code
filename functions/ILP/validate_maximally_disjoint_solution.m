function report = validate_maximally_disjoint_solution( ...
    G, root, destinations, trees)
%VALIDATE_MAXIMALLY_DISJOINT_SOLUTION Independently validate an ILP family.
%
% The validator does not inspect solver variables. It checks only the graph
% and returned arc lists: arc existence, rooted reachability, acyclicity,
% unique parents, destination coverage, directed-arc disjointness, and the
% bounded reverse-use rule (at most two opposite arcs per physical link).

    if ~(isa(G, 'graph') || isa(G, 'digraph'))
        error('cobraILP:InvalidGraph', 'G must be a graph or digraph.');
    end
    if ~iscell(trees)
        error('cobraILP:InvalidTrees', 'trees must be a cell array.');
    end

    n = numnodes(G);
    destinations = destinations(:)';
    numberOfTrees = numel(trees);
    report.tree_active = false(numberOfTrees, 1);
    report.tree_valid = false(numberOfTrees, 1);
    report.reasons = repmat({''}, numberOfTrees, 1);
    allArcs = zeros(0, 2);
    allTreeIds = zeros(0, 1);

    [availableTail, availableHead] = availableArcs(G);
    available = [availableTail, availableHead];

    for k = 1:numberOfTrees
        edges = trees{k};
        if isempty(edges)
            report.reasons{k} = 'inactive';
            continue;
        end

        report.tree_active(k) = true;
        reason = validateTree(edges, available, n, root, destinations);
        report.reasons{k} = reason;
        report.tree_valid(k) = isempty(reason);

        if isnumeric(edges) && size(edges, 2) == 2
            allArcs = [allArcs; edges]; %#ok<AGROW>
            allTreeIds = [allTreeIds; repmat(k, size(edges, 1), 1)]; %#ok<AGROW>
        end
    end

    report.complete_trees = sum(report.tree_valid & report.tree_active);
    report.directed_arc_disjoint = true;
    report.bounded_reverse_reuse = true;
    report.relaxed_physical_link_count = 0;
    report.relaxed_physical_links = zeros(0, 2);
    report.physical_link_counts = table;

    if ~isempty(allArcs)
        report.directed_arc_disjoint = ...
            size(unique(allArcs, 'rows'), 1) == size(allArcs, 1);

        physical = sort(allArcs, 2);
        [pairs, ~, group] = unique(physical, 'rows', 'stable');
        counts = accumarray(group, 1);
        report.bounded_reverse_reuse = all(counts <= 2);

        relaxed = counts == 2;
        report.relaxed_physical_links = pairs(relaxed, :);
        report.relaxed_physical_link_count = sum(relaxed);
        report.physical_link_counts = table(pairs(:, 1), pairs(:, 2), ...
            counts, 'VariableNames', {'NodeA', 'NodeB', 'UseCount'});

        % A twice-used physical link must use opposite directions in two
        % different trees. Repeated directed arcs are already forbidden.
        relaxedGroups = find(relaxed)';
        for groupId = relaxedGroups
            rows = find(group == groupId);
            opposite = size(rows, 1) == 2 && ...
                isequal(allArcs(rows(1), :), fliplr(allArcs(rows(2), :)));
            differentTrees = numel(unique(allTreeIds(rows))) == 2;
            if ~(opposite && differentTrees)
                report.bounded_reverse_reuse = false;
            end
        end
    end

    activeTreesAreValid = all(report.tree_valid(report.tree_active));
    report.valid = activeTreesAreValid && ...
        report.directed_arc_disjoint && report.bounded_reverse_reuse;
end

function reason = validateTree(edges, available, n, root, destinations)
    reason = '';
    if ~isnumeric(edges) || size(edges, 2) ~= 2 || ...
            any(~isfinite(edges(:))) || any(edges(:) ~= fix(edges(:))) || ...
            any(edges(:) < 1) || any(edges(:) > n) || ...
            any(edges(:, 1) == edges(:, 2))
        reason = 'malformed_arc';
        return;
    end
    if size(unique(edges, 'rows'), 1) ~= size(edges, 1)
        reason = 'duplicate_arc';
        return;
    end
    if any(~ismember(edges, available, 'rows'))
        reason = 'arc_absent_from_snapshot';
        return;
    end

    tree = digraph(edges(:, 1), edges(:, 2), ...
        ones(size(edges, 1), 1), n);
    if ~isdag(tree)
        reason = 'cycle';
        return;
    end
    if indegree(tree, root) ~= 0
        reason = 'root_has_parent';
        return;
    end
    nonRoot = setdiff(1:n, root);
    if any(indegree(tree, nonRoot) > 1)
        reason = 'multiple_parents';
        return;
    end

    usedNodes = unique(edges(:));
    if ~all(isfinite(distances(tree, root, usedNodes)))
        reason = 'disconnected_component';
        return;
    end
    if ~all(isfinite(distances(tree, root, destinations)))
        reason = 'destination_unreached';
    end
end

function [tail, head] = availableArcs(G)
    [edgeTail, edgeHead] = findedge(G);
    edgeTail = edgeTail(:);
    edgeHead = edgeHead(:);
    if isa(G, 'digraph')
        tail = edgeTail;
        head = edgeHead;
    else
        tail = [edgeTail; edgeHead];
        head = [edgeHead; edgeTail];
    end
end
