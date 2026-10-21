function result = cobra_maximally_disjoint_ilp(G, root, destinations, maxTrees, varargin)
%COBRA_MAXIMALLY_DISJOINT_ILP Reference solver for COBRA tree packing.
%
% RESULT = COBRA_MAXIMALLY_DISJOINT_ILP(G, ROOT, DESTINATIONS, MAXTREES)
% computes up to MAXTREES rooted directed Steiner arborescences. The model
% is solved lexicographically:
%   1. maximize the number of complete trees;
%   2. minimize physical links reused in opposite directions;
%   3. minimize normalized arc cost and hop count.
%
% G can be a graph or digraph. Each undirected graph edge is represented by
% two directed arcs. A digraph is preserved exactly. Parallel arcs and
% self-loops are rejected because their physical-link semantics would be
% ambiguous in this reference implementation.
%
% Name-value options:
%   CostWeight            nonnegative secondary cost weight (default 1)
%   HopWeight             nonnegative secondary hop weight (default 0)
%   MaxTime               time limit in seconds for each stage (default Inf)
%   SolutionMode          'exact' (default) or 'gap'. In gap mode, validated
%                         feasible incumbents are retained if a later stage
%                         cannot prove its objective.
%   RelativeGapTolerance  maximum accepted relative gap for the final cost
%                         stage in gap mode (default 0). The solver uses the
%                         same limit; exact mode always requests zero gap.
%   Display                intlinprog display mode (default 'off')
%   ProgressFcn            optional callback for model and solver stages
%
% The function requires Optimization Toolbox. result.status distinguishes
% exact optima, bounded-cost results, and validated feasible incumbents.

    parser = inputParser;
    parser.FunctionName = mfilename;
    addParameter(parser, 'CostWeight', 1, @isNonnegativeScalar);
    addParameter(parser, 'HopWeight', 0, @isNonnegativeScalar);
    addParameter(parser, 'MaxTime', Inf, @isPositiveScalarOrInf);
    addParameter(parser, 'SolutionMode', 'exact', @isSolutionMode);
    addParameter(parser, 'RelativeGapTolerance', 0, @isUnitIntervalScalar);
    addParameter(parser, 'Display', 'off', @(x) ischar(x) || isstring(x));
    addParameter(parser, 'ProgressFcn', [], ...
        @(x) isempty(x) || isa(x, 'function_handle'));
    parse(parser, varargin{:});
    options = parser.Results;
    options.SolutionMode = lower(string(options.SolutionMode));

    if options.SolutionMode == "gap" && options.RelativeGapTolerance <= 0
        error('cobraILP:InvalidGap', ...
            'Gap mode requires RelativeGapTolerance greater than zero.');
    end

    if options.CostWeight == 0 && options.HopWeight == 0
        error('cobraILP:ZeroSecondaryObjective', ...
            'CostWeight and HopWeight cannot both be zero.');
    end

    validateGraphAndTerminals(G, root, destinations, maxTrees);
    destinations = destinations(:);
    n = numnodes(G);
    [arcTail, arcHead, arcCost] = directedArcList(G);
    m = numel(arcTail);
    reportProgress(options, 'model_start');

    if m == 0
        error('cobraILP:EmptyArcSet', ...
            'The graph must contain at least one usable arc.');
    end
    if size(unique([arcTail, arcHead], 'rows'), 1) ~= m
        error('cobraILP:ParallelArcs', ...
            'Parallel arcs are not supported by this reference model.');
    end

    physicalArcPairs = sort([arcTail, arcHead], 2);
    [physicalLinks, ~, physicalLinkId] = unique(physicalArcPairs, ...
        'rows', 'stable');
    numberOfPhysicalLinks = size(physicalLinks, 1);

    incoming = sparse(arcHead, 1:m, 1, n, m);
    outgoing = sparse(arcTail, 1:m, 1, n, m);
    flowBalance = outgoing - incoming;

    treeActive = optimvar('treeActive', maxTrees, 1, ...
        'Type', 'integer', 'LowerBound', 0, 'UpperBound', 1);
    arcSelected = optimvar('arcSelected', m, maxTrees, ...
        'Type', 'integer', 'LowerBound', 0, 'UpperBound', 1);
    flow = optimvar('flow', m, maxTrees, ...
        'LowerBound', 0, 'UpperBound', numel(destinations));
    level = optimvar('level', n, maxTrees, ...
        'LowerBound', 0, 'UpperBound', n - 1);
    reverseReuse = optimvar('reverseReuse', numberOfPhysicalLinks, 1, ...
        'Type', 'integer', 'LowerBound', 0, 'UpperBound', 1);

    problem = optimproblem('ObjectiveSense', 'minimize');

    supply = zeros(n, 1);
    supply(root) = numel(destinations);
    supply(destinations) = -1;
    nonRoot = setdiff((1:n)', root);

    for k = 1:maxTrees
        suffix = sprintf('_%d', k);
        problem.Constraints.(['inactiveHasNoArcs', suffix]) = ...
            arcSelected(:, k) <= ones(m, 1) * treeActive(k);
        problem.Constraints.(['rootHasNoParent', suffix]) = ...
            incoming(root, :) * arcSelected(:, k) == 0;
        problem.Constraints.(['uniqueParent', suffix]) = ...
            incoming(nonRoot, :) * arcSelected(:, k) <= ...
            ones(numel(nonRoot), 1) * treeActive(k);
        problem.Constraints.(['flowConservation', suffix]) = ...
            flowBalance * flow(:, k) == supply * treeActive(k);
        problem.Constraints.(['selectedArcCarriesFlow', suffix]) = ...
            arcSelected(:, k) <= flow(:, k);
        problem.Constraints.(['flowCapacity', suffix]) = ...
            flow(:, k) <= numel(destinations) * arcSelected(:, k);
        problem.Constraints.(['rootLevel', suffix]) = level(root, k) == 0;
        problem.Constraints.(['acyclicOrder', suffix]) = ...
            level(arcHead, k) - level(arcTail, k) + ...
            n * (1 - arcSelected(:, k)) >= ones(m, 1);
    end

    if maxTrees > 1
        problem.Constraints.activeTreeOrder = ...
            treeActive(1:(end - 1)) >= treeActive(2:end);
    end

    % A directed arc can be assigned to at most one tree.
    problem.Constraints.directedArcDisjoint = sum(arcSelected, 2) <= 1;

    lowToHighUse = optimexpr(numberOfPhysicalLinks, 1);
    highToLowUse = optimexpr(numberOfPhysicalLinks, 1);
    for ell = 1:numberOfPhysicalLinks
        lowNode = physicalLinks(ell, 1);
        highNode = physicalLinks(ell, 2);
        lowToHighArc = find(arcTail == lowNode & arcHead == highNode);
        highToLowArc = find(arcTail == highNode & arcHead == lowNode);

        if isempty(lowToHighArc)
            lowToHighUse(ell) = 0;
        else
            lowToHighUse(ell) = sum(arcSelected(lowToHighArc, :));
        end
        if isempty(highToLowArc)
            highToLowUse(ell) = 0;
        else
            highToLowUse(ell) = sum(arcSelected(highToLowArc, :));
        end
    end

    physicalUse = lowToHighUse + highToLowUse;
    problem.Constraints.reverseReuseLower = ...
        reverseReuse >= physicalUse - 1;
    problem.Constraints.reverseReuseUpperForward = ...
        reverseReuse <= lowToHighUse;
    problem.Constraints.reverseReuseUpperReverse = ...
        reverseReuse <= highToLowUse;
    problem.Constraints.boundedPhysicalReuse = ...
        physicalUse <= 1 + reverseReuse;

    treeCount = sum(treeActive);
    relaxationCount = sum(reverseReuse);
    normalizedCost = arcCost / max(arcCost);
    secondaryArcCoefficient = ...
        options.CostWeight * normalizedCost + options.HopWeight;
    integerCostObjective = all(abs(secondaryArcCoefficient - ...
        round(secondaryArcCoefficient)) <= 1e-12);
    integerOptimalityTolerance = 1 - 1e-6;
    exactStageOptions = makeSolverOptions(options, 0, ...
        integerOptimalityTolerance);
    costStageGap = 0;
    if options.SolutionMode == "gap"
        costStageGap = options.RelativeGapTolerance;
    end
    costStageAbsoluteGap = 0;
    if integerCostObjective
        costStageAbsoluteGap = integerOptimalityTolerance;
    end
    costStageOptions = makeSolverOptions(options, costStageGap, ...
        costStageAbsoluteGap);
    reportProgress(options, 'model_ready');

    stage1 = stageRecord('maximum-cardinality', NaN, NaN, struct);
    stage2 = stageRecord('minimum-reverse-reuse', NaN, NaN, struct);
    stage3 = stageRecord('minimum-secondary-cost', NaN, NaN, struct);

    % Stage 1: maximum number of complete trees.
    problem.Objective = -treeCount;
    reportProgress(options, 'stage1_start');
    [solution1, objective1, exitflag1, output1] = solve(problem, ...
        'Solver', 'intlinprog', 'Options', exactStageOptions);
    reportProgress(options, 'stage1_end');
    stage1 = stageRecord('maximum-cardinality', objective1, exitflag1, output1);
    candidate1 = validatedCandidate(solution1, G, root, destinations, ...
        maxTrees, arcTail, arcHead, arcCost, secondaryArcCoefficient);
    if isempty(candidate1)
        error('cobraILP:NoValidatedIncumbent', ...
            'The maximum-cardinality stage found no validated tree family.');
    end
    chosen = candidate1;
    stage1ObjectiveMatches = objectiveMatches(objective1, ...
        -candidate1.full_trees);
    cardinalityOptimal = candidate1.full_trees == maxTrees || ...
        (stage1ObjectiveMatches && objectiveProven(exitflag1, output1, true));
    if options.SolutionMode == "exact" && ~cardinalityOptimal
        optimalityError(output1, 'maximum-cardinality stage');
    end
    problem.Constraints.fixMaximumTreeCount = ...
        treeCount == candidate1.full_trees;

    % Stage 2: among maximum-cardinality families, minimize reverse reuse.
    problem.Objective = relaxationCount;
    reportProgress(options, 'stage2_start');
    [solution2, objective2, exitflag2, output2] = solve(problem, solution1, ...
        'Solver', 'intlinprog', 'Options', exactStageOptions);
    reportProgress(options, 'stage2_end');
    stage2 = stageRecord('minimum-reverse-reuse', objective2, exitflag2, output2);
    candidate2 = validatedCandidate(solution2, G, root, destinations, ...
        maxTrees, arcTail, arcHead, arcCost, secondaryArcCoefficient);
    reuseOptimal = false;
    if ~isempty(candidate2)
        chosen = betterCandidate(chosen, candidate2);
        reuseOptimal = candidate2.full_trees == candidate1.full_trees && ...
            objectiveMatches(objective2, ...
            candidate2.relaxed_physical_link_count) && ...
            objectiveProven(exitflag2, output2, true) && ...
            chosen.relaxed_physical_link_count == ...
            candidate2.relaxed_physical_link_count;
    end
    if options.SolutionMode == "exact" && ~reuseOptimal
        optimalityError(output2, 'reverse-relaxation stage');
    end
    if isempty(candidate2)
        result = assembleResult(chosen, root, destinations, options, ...
            stage1, stage2, stage3, ...
            cardinalityOptimal, false, false, false, ...
            physicalLinkId, arcTail, arcHead, arcCost);
        return;
    end
    problem.Constraints.fixMinimumRelaxation = ...
        relaxationCount == chosen.relaxed_physical_link_count;

    % Stage 3: among equally disjoint families, minimize cost and hops.
    problem.Objective = sum(sum(arcSelected .* ...
        (secondaryArcCoefficient * ones(1, maxTrees))));
    reportProgress(options, 'stage3_start');
    [solution3, objective3, exitflag3, output3] = solve(problem, chosen.solution, ...
        'Solver', 'intlinprog', 'Options', costStageOptions);
    reportProgress(options, 'stage3_end');
    stage3 = stageRecord('minimum-secondary-cost', objective3, exitflag3, output3);
    candidate3 = validatedCandidate(solution3, G, root, destinations, ...
        maxTrees, arcTail, arcHead, arcCost, secondaryArcCoefficient);
    costOptimal = false;
    costWithinGap = false;
    if ~isempty(candidate3)
        chosen = betterCandidate(chosen, candidate3);
        chosenIsStage3 = candidate3.full_trees == candidate1.full_trees && ...
            objectiveMatches(objective3, ...
            candidate3.secondary_objective) && ...
            abs(chosen.secondary_objective - ...
            candidate3.secondary_objective) <= 1e-9 && ...
            chosen.relaxed_physical_link_count == ...
            candidate3.relaxed_physical_link_count;
        costOptimal = chosenIsStage3 && ...
            objectiveProven(exitflag3, output3, integerCostObjective);
        costWithinGap = chosenIsStage3 && ...
            double(exitflag3) >= 1 && double(exitflag3) <= 2 && ...
            reportedRelativeGapWithin(output3, ...
            candidate3.secondary_objective, options.RelativeGapTolerance);
    end
    if options.SolutionMode == "exact" && ~costOptimal
        optimalityError(output3, 'secondary-cost stage');
    end
    result = assembleResult(chosen, root, destinations, options, ...
        stage1, stage2, stage3, ...
        cardinalityOptimal, reuseOptimal, costOptimal, costWithinGap, ...
        physicalLinkId, arcTail, arcHead, arcCost);
end

function reportProgress(options, phase)
    if ~isempty(options.ProgressFcn)
        options.ProgressFcn(phase);
    end
end

function validateGraphAndTerminals(G, root, destinations, maxTrees)
    if ~(isa(G, 'graph') || isa(G, 'digraph'))
        error('cobraILP:InvalidGraph', 'G must be a graph or digraph.');
    end
    n = numnodes(G);
    validateattributes(root, {'numeric'}, ...
        {'scalar', 'integer', '>=', 1, '<=', n}, mfilename, 'root');
    validateattributes(destinations, {'numeric'}, ...
        {'vector', 'integer', '>=', 1, '<=', n, 'nonempty'}, ...
        mfilename, 'destinations');
    validateattributes(maxTrees, {'numeric'}, ...
        {'scalar', 'integer', 'positive'}, mfilename, 'maxTrees');
    if numel(unique(destinations)) ~= numel(destinations)
        error('cobraILP:DuplicateDestination', ...
            'destinations must not contain duplicates.');
    end
    if ismember(root, destinations)
        error('cobraILP:RootIsDestination', ...
            'The root cannot also be a destination.');
    end
end

function [tail, head, cost] = directedArcList(G)
    [edgeTail, edgeHead] = findedge(G);
    if ismember('Weight', G.Edges.Properties.VariableNames)
        edgeCost = G.Edges.Weight;
    else
        edgeCost = ones(numedges(G), 1);
    end
    edgeTail = edgeTail(:);
    edgeHead = edgeHead(:);
    edgeCost = edgeCost(:);

    if isa(G, 'digraph')
        tail = edgeTail;
        head = edgeHead;
        cost = edgeCost;
    else
        tail = [edgeTail; edgeHead];
        head = [edgeHead; edgeTail];
        cost = [edgeCost; edgeCost];
    end

    if any(tail == head)
        error('cobraILP:SelfLoop', ...
            'Self-loops are not supported by the arborescence model.');
    end
    if any(~isfinite(cost) | cost <= 0)
        error('cobraILP:InvalidArcCost', ...
            'All arc costs must be finite and strictly positive.');
    end
end

function solverOptions = makeSolverOptions(options, relativeGap, absoluteGap)
    solverOptions = optimoptions('intlinprog', ...
        'Display', char(options.Display), 'MaxTime', options.MaxTime);
    solverOptions = setFirstAvailableOption(solverOptions, ...
        {'TolGapRel', 'RelativeGapTolerance'}, ...
        relativeGap);
    solverOptions = setFirstAvailableOption(solverOptions, ...
        {'TolGapAbs', 'AbsoluteGapTolerance'}, absoluteGap);
end

function optionObject = setFirstAvailableOption(optionObject, names, value)
    for index = 1:numel(names)
        if isprop(optionObject, names{index})
            optionObject.(names{index}) = value;
            return;
        end
    end
    error('cobraILP:UnsupportedSolverOption', ...
        'This MATLAB version does not expose the required intlinprog option %s.', ...
        strjoin(names, '/'));
end

function proven = objectiveProven(exitflag, output, integerObjective)
    proven = false;
    relativeGap = getOutputField(output, 'relativegap', NaN);
    absoluteGap = getOutputField(output, 'absolutegap', NaN);
    gapTolerance = 1e-12;
    validAbsolute = isnumeric(absoluteGap) && isscalar(absoluteGap) && ...
        isfinite(absoluteGap) && absoluteGap >= -gapTolerance;
    validRelative = isnumeric(relativeGap) && isscalar(relativeGap) && ...
        isfinite(relativeGap) && relativeGap >= -gapTolerance;
    if double(exitflag) == 1 && validAbsolute && validRelative && ...
            absoluteGap <= gapTolerance && relativeGap <= gapTolerance
        proven = true;
    elseif integerObjective && any(double(exitflag) == [1, 2]) && ...
            validAbsolute && absoluteGap < 1 - 1e-8
        % An integer incumbent and a valid bound less than one unit apart
        % certify the same optimum even when the reported gap is nonzero.
        proven = true;
    end
end

function matches = objectiveMatches(reported, computed)
    matches = isnumeric(reported) && isscalar(reported) && ...
        isfinite(reported) && abs(reported - computed) <= ...
        1e-6 * max(1, abs(computed));
end

function within = reportedRelativeGapWithin(output, objective, limit)
    absoluteGap = getOutputField(output, 'absolutegap', NaN);
    within = isnumeric(absoluteGap) && isscalar(absoluteGap) && ...
        isfinite(absoluteGap) && absoluteGap >= 0 && ...
        isfinite(objective) && objective > 0 && ...
        absoluteGap / objective <= limit + 1e-12;
    % R2024b reports relativegap as a fraction for HiGHS but as a
    % percentage with a different denominator for the legacy algorithm.
    % The absolute bound gap divided by the validated incumbent's positive
    % objective has one consistent, conservative meaning for both.
end

function optimalityError(output, stageName)
    detail = getOutputField(output, 'message', ...
        'No solver message was returned.');
    error('cobraILP:OptimalityNotProven', ...
        ['The %s did not prove the optimum (relative gap %.16g, ', ...
         'absolute gap %.16g): %s'], stageName, ...
        getOutputField(output, 'relativegap', NaN), ...
        getOutputField(output, 'absolutegap', NaN), detail);
end

function candidate = validatedCandidate(solution, G, root, destinations, ...
        maxTrees, arcTail, arcHead, arcCost, secondaryArcCoefficient)
    candidate = [];
    required = {'treeActive', 'arcSelected', 'reverseReuse'};
    if ~isstruct(solution) || ...
            ~all(isfield(solution, required)) || ...
            isempty(solution.arcSelected)
        return;
    end
    selected = solution.arcSelected;
    active = solution.treeActive;
    reused = solution.reverseReuse;
    if ~isequal(size(selected), [numel(arcTail), maxTrees]) || ...
            ~isequal(size(active), [maxTrees, 1]) || ...
            any(~isfinite(selected(:))) || any(~isfinite(active(:))) || ...
            any(~isfinite(reused(:))) || ...
            any(abs(selected(:) - round(selected(:))) > 1e-5) || ...
            any(abs(active(:) - round(active(:))) > 1e-5) || ...
            any(abs(reused(:) - round(reused(:))) > 1e-5) || ...
            any(active(:) < -1e-5 | active(:) > 1 + 1e-5) || ...
            any(reused(:) < -1e-5 | reused(:) > 1 + 1e-5)
        error('cobraILP:InternalValidationFailed', ...
            'The returned integer variables are malformed.');
    end
    selected = round(selected);
    active = logical(round(active));
    reused = logical(round(reused));
    trees = cell(maxTrees, 1);
    for k = 1:maxTrees
        arcs = find(selected(:, k) == 1);
        trees{k} = [arcTail(arcs), arcHead(arcs)];
    end
    validation = validate_maximally_disjoint_solution( ...
        G, root, destinations, trees);
    if ~validation.valid || validation.complete_trees < 1 || ...
            validation.complete_trees ~= nnz(active) || ...
            ~isequal(validation.tree_active, active) || ...
            validation.relaxed_physical_link_count ~= nnz(reused) || ...
            any(selected(:) < 0 | selected(:) > 1)
        error('cobraILP:InternalValidationFailed', ...
            'The solver incumbent failed independent tree validation.');
    end
    candidate = struct('solution', solution, 'selected', selected, ...
        'active', active, 'trees', {trees}, 'validation', validation, ...
        'full_trees', validation.complete_trees, ...
        'relaxed_physical_link_count', ...
        validation.relaxed_physical_link_count, ...
        'total_cost', sum(arcCost .* sum(selected, 2)), ...
        'total_hops', nnz(selected), ...
        'secondary_objective', sum(secondaryArcCoefficient .* ...
        sum(selected, 2)));
end

function chosen = betterCandidate(first, second)
    chosen = first;
    if second.full_trees > first.full_trees || ...
            (second.full_trees == first.full_trees && ...
            second.relaxed_physical_link_count < ...
            first.relaxed_physical_link_count) || ...
            (second.full_trees == first.full_trees && ...
            second.relaxed_physical_link_count == ...
            first.relaxed_physical_link_count && ...
            second.secondary_objective < first.secondary_objective - 1e-9)
        chosen = second;
    end
end

function result = assembleResult(candidate, root, destinations, options, ...
        stage1, stage2, stage3, ...
        cardinalityOptimal, reuseOptimal, costOptimal, costWithinGap, ...
        physicalLinkId, arcTail, arcHead, arcCost)
    if cardinalityOptimal && reuseOptimal && costOptimal
        status = 'optimal';
    elseif cardinalityOptimal && reuseOptimal && costWithinGap
        status = 'cost_gap';
    else
        status = 'feasible_unproven';
    end
    result = struct;
    result.status = status;
    result.optimal = strcmp(status, 'optimal');
    result.root = root;
    result.destinations = destinations;
    result.requested_trees = numel(candidate.trees);
    result.full_trees = candidate.full_trees;
    result.trees = candidate.trees;
    result.active_trees = candidate.active;
    result.relaxed_physical_link_count = ...
        candidate.relaxed_physical_link_count;
    result.relaxed_physical_links = ...
        candidate.validation.relaxed_physical_links;
    result.total_cost = candidate.total_cost;
    result.total_hops = candidate.total_hops;
    result.secondary_objective = candidate.secondary_objective;
    result.validation = candidate.validation;
    result.arc_table = table((1:numel(arcTail))', arcTail, arcHead, ...
        arcCost, physicalLinkId, 'VariableNames', ...
        {'ArcId', 'Tail', 'Head', 'Cost', 'PhysicalLinkId'});
    result.options = options;
    result.quality = struct('cardinality_optimal', cardinalityOptimal, ...
        'reverse_reuse_optimal', reuseOptimal, ...
        'cost_optimal', costOptimal, ...
        'cost_within_gap', costWithinGap, ...
        'accepted_relative_gap', options.RelativeGapTolerance);
    result.quality.cost_bound_relative_gap = NaN;
    if costOptimal || costWithinGap
        result.quality.cost_bound_relative_gap = ...
            stage3.absolute_gap / candidate.secondary_objective;
    end
    result.solver = struct('stage1', stage1, 'stage2', stage2, ...
        'stage3', stage3);
end

function record = stageRecord(name, objective, exitflag, output)
    record = struct;
    record.name = name;
    record.objective = objective;
    record.exitflag = double(exitflag);
    if isnumeric(exitflag) && isscalar(exitflag) && isnan(exitflag)
        record.exitflag_name = 'not_run';
    else
        record.exitflag_name = char(string(exitflag));
    end
    record.relative_gap = getOutputField(output, 'relativegap', NaN);
    record.absolute_gap = getOutputField(output, 'absolutegap', NaN);
    record.algorithm = getOutputField(output, 'algorithm', '');
    record.nodes = getOutputField(output, 'numnodes', NaN);
    record.feasible_points = getOutputField(output, 'numfeaspoints', NaN);
    record.constraint_violation = ...
        getOutputField(output, 'constrviolation', NaN);
    record.message = getOutputField(output, 'message', '');
end

function value = getOutputField(output, fieldName, defaultValue)
    if isfield(output, fieldName)
        value = output.(fieldName);
    else
        value = defaultValue;
    end
end

function valid = isNonnegativeScalar(value)
    valid = isnumeric(value) && isscalar(value) && isfinite(value) && value >= 0;
end

function valid = isUnitIntervalScalar(value)
    valid = isnumeric(value) && isscalar(value) && isfinite(value) && ...
        value >= 0 && value <= 1;
end

function valid = isSolutionMode(value)
    valid = (ischar(value) || (isstring(value) && isscalar(value))) && ...
        any(strcmpi(string(value), ["exact", "gap"]));
end

function valid = isPositiveScalarOrInf(value)
    valid = isnumeric(value) && isscalar(value) && value > 0 && ...
        (isfinite(value) || isinf(value));
end
