function resultFile = dynamic_network_continuous_runner(useParallel, scenarioName, varargin)
%DYNAMIC_NETWORK_CONTINUOUS_RUNNER Shared serial/parallel simulation engine.
% Examples:
%   run_dynamic_network_continuous("article")
%   run_dynamic_network_continuous("drone", "Repetitions", 1, "Duration", 60)
%   run_dynamic_network_continuous("drone", "ProgressInterval", 15)
%
% "article" retains the historical movement code but executes the manuscript
% schedule: ten independent one-hour repetitions. "drone" uses 3D
% Gauss--Markov mobility with boundary steering (see models/README.md).
% Progress uses simulated snapshots as its denominator. An individual ILP
% solve blocks progress output until the solver returns.

p = inputParser;
addParameter(p, 'Repetitions', 10, @(x) isnumeric(x) && isscalar(x) && isfinite(x) && x >= 1 && x == floor(x));
addParameter(p, 'Duration', [], @(x) isempty(x) || (isscalar(x) && x > 0));
addParameter(p, 'Seed', 123, @(x) isscalar(x) && x >= 0);
addParameter(p, 'Debug', false, @(x) islogical(x) && isscalar(x));
addParameter(p, 'Algorithms', ["MDP-partial", "MDP", "Cobra-ILP"], @(x) ~isempty(x));
addParameter(p, 'RequestedTrees', [1,2, 3, 4], @(x) isnumeric(x) && ~isempty(x) && all(x >= 1 & x == floor(x)));
addParameter(p, 'MaxAttempts', 1000, @(x) isscalar(x) && x >= 1 && x == floor(x));
addParameter(p, 'MaxDestinations', Inf, @(x) isscalar(x) && x >= 1 && (isinf(x) || x == floor(x)));
addParameter(p, 'SessionSizes', [], @(x) isempty(x) || ...
    (isnumeric(x) && isvector(x) && all(x >= 1 & x == floor(x))));
addParameter(p, 'RequireFullTrees', false, @(x) islogical(x) && isscalar(x));
addParameter(p, 'Progress', true, @(x) islogical(x) && isscalar(x));
addParameter(p, 'ProgressInterval', 15, @(x) isnumeric(x) && isscalar(x) && isfinite(x) && x > 0);
addParameter(p, 'ProgressSteps', 4, @(x) isnumeric(x) && isscalar(x) && isfinite(x) && x >= 1 && x == floor(x));
addParameter(p, 'ILPDisplay', "off", @(x) isscalar(string(x)) && ...
    ismember(lower(string(x)), ["off", "iter", "final"]));
if useParallel
    addParameter(p, 'NumWorkers', [], @(x) isempty(x) || ...
        (isnumeric(x) && isscalar(x) && isfinite(x) && x >= 1 && x == floor(x)));
end
parse(p, varargin{:});
options = p.Results;

models = dynamicNetworkModels();
switch lower(string(scenarioName))
    case {"article", "highspeed", "legacy"}
        netModel = models([models.name] == "HighSpeed");
    case {"drone", "drone3dgaussmarkov"}
        netModel = models([models.name] == "Drone3DGaussMarkov");
    otherwise
        error("Unknown scenario '%s'. Use article or drone.", scenarioName);
end
if ~isempty(options.Duration)
    netModel.simTime = options.Duration;
end
if netModel.simTime < netModel.timeDelta
    error('COBRA:InvalidDuration', 'Duration must be at least one mobility step (%.3g s).', netModel.timeDelta);
end

requestedTrees = unique(options.RequestedTrees, 'sorted');
if isempty(options.SessionSizes)
    sessionSizes = 1:min(netModel.numNodes-1, options.MaxDestinations);
else
    sessionSizes = unique(options.SessionSizes, 'sorted');
    if any(sessionSizes >= netModel.numNodes) || any(sessionSizes > options.MaxDestinations)
        error('COBRA:InvalidSessionSizes', ...
            'SessionSizes must be below the node count and no larger than MaxDestinations.');
    end
end
outputDir = fullfile('test', 'dynamic_network', 'results');
if ~isfolder(outputDir)
    mkdir(outputDir);
end
algorithms = string(options.Algorithms);
resultFile = strings(numel(algorithms), 1);
snapshotsPerRun = numel(0:netModel.timeDelta:netModel.simTime-netModel.timeDelta);
snapshotsPerTask = snapshotsPerRun * numel(sessionSizes);
totalSnapshots = snapshotsPerTask * options.Repetitions * numel(requestedTrees) * numel(algorithms);
progress = struct('Enabled', options.Progress, ...
    'Interval', options.ProgressInterval, 'Timer', tic, 'LastReportAt', 0, ...
    'TotalSnapshots', totalSnapshots, 'SnapshotsPerRun', snapshotsPerTask, ...
    'BaseSnapshots', snapshotsPerRun, ...
    'SnapshotReportStep', max(1, ceil(snapshotsPerTask/options.ProgressSteps)), ...
    'CompletedBefore', 0, ...
    'AlgorithmCount', numel(algorithms), 'RepetitionCount', options.Repetitions, ...
    'TreeCount', numel(requestedTrees));
if progress.Enabled
    fprintf('[sim] Escenario=%s | algoritmos=%d | replicas=%d | valores de k=%d | tamanos de sesion=%d | pasos totales=%d\n', ...
        char(netModel.name), numel(algorithms), options.Repetitions, ...
        numel(requestedTrees), numel(sessionSizes), totalSnapshots);
end

if useParallel
    [taskResults, taskSummaries, workerCount, chunkCount] = runParallelTasks(netModel, options, ...
        algorithms, requestedTrees, sessionSizes, progress);
end

for algorithmIdx = 1:numel(algorithms)
    algorithm = algorithms(algorithmIdx);
    pathsMat_complete = repmat({emptyPathsTable()}, max(requestedTrees), 1);
    sessionResults = emptySessionResults();
    metadata = struct('scenario', netModel.name, 'mobilityModel', netModel.mobilityModel, ...
        'algorithm', algorithm, 'model', netModel, 'requestedTrees', requestedTrees, ...
        'sessionSizes', sessionSizes, ...
        'repetitions', options.Repetitions, 'seedBase', options.Seed, ...
        'maxAttempts', options.MaxAttempts, 'maxDestinations', options.MaxDestinations, ...
        'requireFullTrees', options.RequireFullTrees, ...
        'durationPerRepetition', netModel.simTime, 'timeDelta', netModel.timeDelta, ...
        'mobilitySeeds', options.Seed + (0:options.Repetitions-1), ...
        'sessionSeedRule', 'seedBase + 100000*repetition + 1000*sessionSize', ...
        'progressEnabled', options.Progress, 'progressIntervalSeconds', options.ProgressInterval, ...
        'progressStepsPerTask', options.ProgressSteps, ...
        'ilpDisplay', string(options.ILPDisplay), ...
        'createdAt', datetime('now'));

    if useParallel
        metadata.executionMode = 'parallel';
        metadata.numWorkers = workerCount;
        for repetition = 1:options.Repetitions
            for treeIdx = 1:numel(requestedTrees)
                k = requestedTrees(treeIdx);
                baseTaskIndex = ((algorithmIdx-1) * options.Repetitions + repetition-1) * ...
                    numel(requestedTrees) + treeIdx;
                for chunkIdx = 1:chunkCount
                    taskIndex = (baseTaskIndex-1) * chunkCount + chunkIdx;
                    pathsMat_complete{k} = [pathsMat_complete{k}; taskResults{taskIndex}]; %#ok<AGROW>
                    sessionResults = [sessionResults; taskSummaries{taskIndex}]; %#ok<AGROW>
                end
            end
        end
    else
        for repetition = 1:options.Repetitions
            % The mobility trace is independent of algorithm and k.
            if progress.Enabled
                fprintf('[sim] Generando traza | escenario=%s | algoritmo=%s | replica=%d/%d\n', ...
                    char(netModel.name), char(algorithm), repetition, options.Repetitions);
            end
            rng(options.Seed + repetition - 1, 'twister');
            trace = generateTrace(netModel);
            for treeIdx = 1:numel(requestedTrees)
                k = requestedTrees(treeIdx);
                taskIndex = ((algorithmIdx-1) * options.Repetitions + repetition-1) * ...
                    numel(requestedTrees) + treeIdx;
                progress.CompletedBefore = (taskIndex-1) * snapshotsPerTask;
                if progress.Enabled
                    reportProgress(progress, netModel, algorithm, algorithmIdx, ...
                        repetition, k, treeIdx, 0, 'inicio', NaN);
                    progress.LastReportAt = toc(progress.Timer);
                end
                [oneRun, oneSummary, progress] = evaluateTrace(trace, netModel, k, repetition, algorithm, ...
                    options.Seed, options.MaxAttempts, sessionSizes, ...
                    options.RequireFullTrees, options.Debug, string(options.ILPDisplay), ...
                    progress, algorithmIdx, treeIdx);
                pathsMat_complete{k} = [pathsMat_complete{k}; oneRun]; %#ok<AGROW>
                sessionResults = [sessionResults; oneSummary]; %#ok<AGROW>
            end
        end
    end
    resultFile(algorithmIdx) = fullfile(outputDir, algorithm + "_dinNet_" + netModel.name + ".mat");
    save(resultFile(algorithmIdx), 'pathsMat_complete', 'sessionResults', 'metadata', '-v7.3');
    if progress.Enabled
        fprintf('[sim] Guardado: %s\n', char(resultFile(algorithmIdx)));
    end
end
if progress.Enabled
    fprintf('[sim] Finalizado | tiempo real=%s | 100.0%% completado\n', ...
        formatDuration(toc(progress.Timer)));
end
end

function [taskResults, taskSummaries, workerCount, chunkCount] = runParallelTasks(netModel, options, algorithms, requestedTrees, sessionSizes, progress)
if isempty(ver('parallel')) || ~license('test', 'Distrib_Computing_Toolbox')
    error('COBRA:MissingParallelToolbox', ...
        'Parallel Computing Toolbox is required. Use run_dynamic_network_continuous for serial execution.');
end
if options.Debug
    warning('COBRA:ParallelDebugDisabled', ...
        'Debug plots are disabled in parallel; use the sequential runner to animate the topology.');
    options.Debug = false;
end

algorithmCount = numel(algorithms);
treeCount = numel(requestedTrees);
baseTaskCount = algorithmCount * options.Repetitions * treeCount;
workerLimit = baseTaskCount * numel(sessionSizes);
if ~isempty(options.NumWorkers)
    workerLimit = min(workerLimit, options.NumWorkers);
end
pool = gcp('nocreate');
if isempty(pool)
    cluster = parcluster('local');
    pool = parpool(cluster, min(workerLimit, cluster.NumWorkers));
elseif isa(pool, 'parallel.ThreadPool')
    error('COBRA:ThreadPoolNotSupported', ...
        'Use a process-based pool for the graph algorithms and intlinprog. Close the thread pool first.');
end
workerCount = min(workerLimit, pool.NumWorkers);
% Split session sizes only when the algorithm/repetition/k tasks do not
% already occupy the available workers. Each chunk regenerates one trace.
chunkCount = min(numel(sessionSizes), ceil(workerCount / baseTaskCount));
taskCount = baseTaskCount * chunkCount;
chunkEdges = floor((0:chunkCount) * numel(sessionSizes) / chunkCount);
chunkLengths = diff(chunkEdges);
taskSnapshotCounts = repmat(chunkLengths(:) * progress.BaseSnapshots, baseTaskCount, 1);
if progress.Enabled
    fprintf('[par] Trabajadores=%d | tareas=%d | instantaneas por tarea=%d-%d\n', ...
        workerCount, taskCount, min(taskSnapshotCounts), max(taskSnapshotCounts));
end

% Each task owns its trace and RNG. Regeneration from the replica seed avoids
% broadcasting every trace to every worker (large one-hour campaigns).
% Keep the original task IDs and concatenate by these IDs, not finish order.
taskResults = cell(taskCount, 1);
taskSummaries = cell(taskCount, 1);
completedSnapshots = zeros(taskCount, 1);
queue = [];
if progress.Enabled
    queue = parallel.pool.DataQueue;
    afterEach(queue, @receiveProgress);
end
parfor (taskIndex = 1:taskCount, workerCount)
    baseTaskIdx = floor((taskIndex-1) / chunkCount);
    chunkIdx = mod(taskIndex-1, chunkCount) + 1;
    algorithmIdx = floor(baseTaskIdx / (options.Repetitions*treeCount)) + 1;
    repetition = mod(floor(baseTaskIdx / treeCount), options.Repetitions) + 1;
    treeIdx = mod(baseTaskIdx, treeCount) + 1;
    k = requestedTrees(treeIdx);
    algorithm = algorithms(algorithmIdx);
    assignedSessionSizes = sessionSizes(chunkEdges(chunkIdx)+1:chunkEdges(chunkIdx+1));
    taskProgress = progress;
    taskProgress.Timer = tic;
    taskProgress.LastReportAt = 0;
    taskProgress.TaskIndex = taskIndex;
    taskProgress.Queue = queue;
    taskProgress.SnapshotsPerRun = taskSnapshotCounts(taskIndex);
    taskProgress.SnapshotReportStep = max(1, ceil(taskProgress.SnapshotsPerRun/options.ProgressSteps));
    if taskProgress.Enabled
        reportProgress(taskProgress, netModel, algorithm, algorithmIdx, ...
            repetition, k, treeIdx, 0, 'generando traza', NaN);
    end
    rng(options.Seed + repetition - 1, 'twister');
    trace = generateTrace(netModel);
    [oneRun, oneSummary] = evaluateTrace(trace, netModel, k, repetition, algorithm, ...
        options.Seed, options.MaxAttempts, assignedSessionSizes, ...
        options.RequireFullTrees, false, string(options.ILPDisplay), ...
        taskProgress, algorithmIdx, treeIdx);
    taskResults{taskIndex} = oneRun;
    taskSummaries{taskIndex} = oneSummary;
end
% Process queued progress messages before leaving the callback's workspace.
drawnow;

    function receiveProgress(event)
        taskIdx = event.TaskIndex;
        baseTaskIdx = floor((taskIdx-1) / chunkCount);
        algIdx = floor(baseTaskIdx / (options.Repetitions*treeCount)) + 1;
        rep = mod(floor(baseTaskIdx / treeCount), options.Repetitions) + 1;
        kIdx = mod(baseTaskIdx, treeCount) + 1;
        if strcmp(event.Type, 'summary')
            fprintf('[par] Resumen %s | replica=%d | k=%d | destinos=%d | instalaciones=%d | pasos sin sesion=%d\n', ...
                char(algorithms(algIdx)), rep, requestedTrees(kIdx), event.SessionSize, ...
                event.Installations, event.SkippedSnapshots);
            return;
        end
        % Events from different workers can arrive in any order. Absolute
        % per-task counters make the global percentage monotonic and exact.
        completedSnapshots(taskIdx) = max(completedSnapshots(taskIdx), event.Snapshot);
        percentage = 100 * sum(completedSnapshots) / progress.TotalSnapshots;
        finished = sum(completedSnapshots >= taskSnapshotCounts);
        fullTrees = '-';
        if ~isnan(event.FullTrees)
            fullTrees = sprintf('%d', event.FullTrees);
        end
        if event.Snapshot == 0
            simulatedTime = 0;
        else
            simulatedTime = (mod(event.Snapshot-1, progress.BaseSnapshots)+1) * netModel.timeDelta;
        end
        fprintf(['[par] %s | escenario=%s | algoritmo=%s | replica=%d/%d | k=%d | ', ...
            'tarea=%d/%d | tareas completadas=%d/%d | t=%.1f/%.1f s | ', ...
            'ultimo conjunto completo=%s/%d | total=%.1f%% | pendiente=%.1f%% | real=%s\n'], ...
            event.Phase, char(netModel.name), char(algorithms(algIdx)), rep, ...
            options.Repetitions, requestedTrees(kIdx), taskIdx, taskCount, finished, taskCount, ...
            simulatedTime, netModel.simTime, fullTrees, ...
            requestedTrees(kIdx), percentage, max(0, 100-percentage), ...
            formatDuration(toc(progress.Timer)));
    end
end

function trace = generateTrace(netModel)
timestamps = 0:netModel.timeDelta:netModel.simTime-netModel.timeDelta;
state = initializeMobilityState(netModel);
trace = zeros(netModel.numNodes, netModel.dimensions, numel(timestamps));
for i = 1:numel(timestamps)
    state = advanceMobilityState(state, netModel);
    trace(:,:,i) = state.position;
end
end

function [pathsMat, sessionResults, progress] = evaluateTrace(trace, netModel, requestedTrees, repetition, algorithm, seedBase, maxAttempts, sessionSizes, requireFullTrees, debug, ilpDisplay, progress, algorithmIdx, treeIdx)
template = emptyPathsTable();
pathsMat = template([],:);
sessionResults = emptySessionResults();
for sessionIdx = 1:numel(sessionSizes)
    [oneSession, oneSummary, progress] = evaluateSession(trace, netModel, requestedTrees, ...
        repetition, algorithm, seedBase, maxAttempts, sessionSizes(sessionIdx), ...
        requireFullTrees, debug, ilpDisplay, progress, algorithmIdx, treeIdx, ...
        (sessionIdx-1)*size(trace,3));
    pathsMat = [pathsMat; oneSession]; %#ok<AGROW>
    sessionResults = [sessionResults; oneSummary]; %#ok<AGROW>
end
end

function [pathsMat, summary, progress] = evaluateSession(trace, netModel, requestedTrees, repetition, algorithm, seedBase, maxAttempts, sessionSize, requireFullTrees, debug, ilpDisplay, progress, algorithmIdx, treeIdx, snapshotOffset)
template = emptyPathsTable();
pathsMat = template([],:);
[initialGraph, ~] = dynamicConnectivityGraph(trace(:,:,1), netModel.range);
[src, dst, hasSession] = selectSharedSession(initialGraph, ...
    seedBase + 100000*repetition + 1000*sessionSize, maxAttempts, sessionSize);
active = false;
timeAlive = 0;
current = table();
installations = 0;
skippedSnapshots = 0;
constructionAttempts = 0;
firstFullTrees = NaN;
firstInstalled = false;
lastFullTrees = NaN;

for i = 1:size(trace,3)
    [G, edges] = dynamicConnectivityGraph(trace(:,:,i), netModel.range);
    if active
        active = treeSetAlive(current.Paths{1}, current.Dsts{1}, current.Src(1), edges);
    end
    if ~active
        if ~isempty(current)
            pathsMat.Lifetime(end) = {timeAlive * netModel.timeDelta};
            current = table();
            timeAlive = 0;
        end
        if progress.Enabled && toc(progress.Timer)-progress.LastReportAt >= progress.Interval
            reportProgress(progress, netModel, algorithm, algorithmIdx, repetition, ...
                requestedTrees, treeIdx, snapshotOffset+i-1, 'calculando arboles', lastFullTrees);
            progress.LastReportAt = toc(progress.Timer);
        end
        found = false;
        if hasSession
            [candidate, found, attempted] = buildTreeSet(G, src, dst, requestedTrees, ...
                requireFullTrees, algorithm, ilpDisplay);
            constructionAttempts = constructionAttempts + attempted;
            if i == 1
                firstInstalled = found;
                if ~isempty(candidate)
                    firstFullTrees = candidate.FullTrees(1);
                end
            end
        end
        if ~found
            % No admissible session in this topology snapshot. This is a
            % skipped setup opportunity, not a simulation failure.
            skippedSnapshots = skippedSnapshots + 1;
            progress = maybeReportProgress(progress, netModel, algorithm, ...
                algorithmIdx, repetition, requestedTrees, treeIdx, snapshotOffset+i, lastFullTrees);
            continue;
        end
        current = candidate;
        active = true;
        current.Lifetime = {NaN}; % right-censored until it fails or the run ends
        current.RightCensored = false;
        current.Rep = repetition;
        pathsMat = [pathsMat; current]; %#ok<AGROW>
        installations = installations + 1;
        lastFullTrees = current.FullTrees(1);
        timeAlive = 1;
    else
        timeAlive = timeAlive + 1;
    end
    if debug
        plotDynamicTopology(G, trace(:,:,i), netModel, (i-1)*netModel.timeDelta);
        drawnow;
    end
    progress = maybeReportProgress(progress, netModel, algorithm, ...
        algorithmIdx, repetition, requestedTrees, treeIdx, snapshotOffset+i, lastFullTrees);
end
% The last observation is right-censored; retain its observed lifetime rather
% than silently discarding it. Analysis must decide how to treat censoring.
if ~isempty(pathsMat)
    pathsMat.Lifetime(end) = {timeAlive * netModel.timeDelta};
    pathsMat.RightCensored(end) = true;
end
summary = table(repetition, sessionSize, requestedTrees, src, {dst}, ...
    hasSession, firstFullTrees, firstInstalled, installations > 0, ...
    installations, skippedSnapshots, constructionAttempts, ...
    'VariableNames', {'Rep','Group','RequestedTrees','Src','Dsts', ...
    'SessionAvailable','FirstFullTrees','FirstInstalled','EverInstalled', ...
    'Installations','FailedSteps','ConstructionAttempts'});
if progress.Enabled && isfield(progress, 'Queue')
    send(progress.Queue, struct('Type', 'summary', 'TaskIndex', progress.TaskIndex, ...
        'Installations', installations, 'SkippedSnapshots', skippedSnapshots, ...
        'SessionSize', sessionSize));
elseif progress.Enabled
    fprintf('[sim] Resumen %s | replica=%d | k=%d | destinos=%d | instalaciones=%d | pasos sin sesion=%d\n', ...
        char(algorithm), repetition, requestedTrees, sessionSize, installations, skippedSnapshots);
end
end

function progress = maybeReportProgress(progress, netModel, algorithm, algorithmIdx, repetition, requestedTrees, treeIdx, snapshotIdx, lastFullTrees)
if ~progress.Enabled
    return;
end
elapsed = toc(progress.Timer);
if snapshotIdx ~= progress.SnapshotsPerRun && ...
        mod(snapshotIdx, progress.SnapshotReportStep) ~= 0 && ...
        elapsed-progress.LastReportAt < progress.Interval
    return;
end
reportProgress(progress, netModel, algorithm, algorithmIdx, repetition, ...
    requestedTrees, treeIdx, snapshotIdx, 'avance', lastFullTrees);
progress.LastReportAt = elapsed;
end

function reportProgress(progress, netModel, algorithm, algorithmIdx, repetition, requestedTrees, treeIdx, snapshotIdx, phase, lastFullTrees)
if isfield(progress, 'Queue')
    send(progress.Queue, struct('Type', 'progress', 'TaskIndex', progress.TaskIndex, ...
        'Snapshot', snapshotIdx, 'Phase', phase, 'FullTrees', lastFullTrees));
    return;
end
completed = progress.CompletedBefore + snapshotIdx;
percentage = 100 * completed / progress.TotalSnapshots;
remaining = max(0, 100-percentage);
if snapshotIdx == 0
    simulatedTime = 0;
else
    simulatedTime = (mod(snapshotIdx-1, progress.BaseSnapshots)+1) * netModel.timeDelta;
end
taskIndex = progress.CompletedBefore / progress.SnapshotsPerRun + 1;
totalTasks = progress.AlgorithmCount * progress.RepetitionCount * progress.TreeCount;
if isnan(lastFullTrees)
    completeText = '-';
else
    completeText = sprintf('%d', lastFullTrees);
end
fprintf(['[sim] %s | escenario=%s | algoritmo=%s (%d/%d) | replica=%d/%d | ', ...
    'k=%d (%d/%d) | tarea=%d/%d | t=%.1f/%.1f s | ultimo conjunto completo=%s/%d | ', ...
    'total=%.1f%% | pendiente=%.1f%% | real=%s\n'], ...
    phase, char(netModel.name), char(algorithm), algorithmIdx, progress.AlgorithmCount, ...
    repetition, progress.RepetitionCount, requestedTrees, treeIdx, progress.TreeCount, ...
    taskIndex, totalTasks, ...
    simulatedTime, netModel.simTime, completeText, requestedTrees, ...
    percentage, remaining, formatDuration(toc(progress.Timer)));
end

function result = formatDuration(totalSeconds)
totalSeconds = floor(totalSeconds);
hours = floor(totalSeconds/3600);
minutes = floor(mod(totalSeconds,3600)/60);
seconds = mod(totalSeconds,60);
result = sprintf('%02d:%02d:%02d', hours, minutes, seconds);
end

function [src, dst, found] = selectSharedSession(G, selectionSeed, maxAttempts, sessionSize)
% Select once per repetition and session size. The seed does not depend on
% the algorithm or requested tree count, so every run uses the same session.
src = NaN;
dst = [];
found = false;
nodes = (1:numnodes(G))';
rng(selectionSeed, 'twister');
for attempt = 1:maxAttempts
    candidateSrc = nodes(randi(numel(nodes)));
    reachable = dfsearch(G, candidateSrc);
    reachable(reachable == candidateSrc) = [];
    if numel(reachable) < sessionSize
        continue;
    end
    src = candidateSrc;
    dst = reachable(randperm(numel(reachable), sessionSize));
    dst = dst(:)';
    found = true;
    return;
end
% A low MaxAttempts must not silently remove a feasible session size.
components = conncomp(G);
componentSizes = accumarray(components(:), 1);
eligible = nodes(componentSizes(components(:)) >= sessionSize+1);
if ~isempty(eligible)
    src = eligible(randi(numel(eligible)));
    reachable = dfsearch(G, src);
    reachable(reachable == src) = [];
    dst = reachable(randperm(numel(reachable), sessionSize));
    dst = dst(:)';
    found = true;
end
end

function [result, success, attempted] = buildTreeSet(G, src, dst, requestedTrees, requireFullTrees, algorithm, ilpDisplay)
result = emptyPathsTable();
success = false;
attempted = false;
if ~all(ismember(dst, dfsearch(G, src)))
    return;
end
attempted = true;
try
    result = runAlgorithm(G, src, dst, requestedTrees, algorithm, ilpDisplay);
    if requireFullTrees
        success = result.FullTrees(1) >= requestedTrees;
    else
        success = result.FullTrees(1) > 0;
    end
catch exception
    if strcmp(exception.identifier, 'COBRA:MissingILP')
        rethrow(exception);
    end
    warning('COBRA:DynamicCalculation', 'Tree calculation failed: %s', exception.message);
end
end

function result = runAlgorithm(G, src, dst, requestedTrees, algorithm, ilpDisplay)
switch algorithm
    case "MDP-partial"
        result = RunMDTAorCobra(G, src, dst, "Cobra", requestedTrees, ...
            'PextBase', requestedTrees, 'Weights', [1, 0]);
        result.Dsts = {dst(:)};
    case "MDP"
        result = RunMDTAorCobra(G, src, dst, "MDTA", requestedTrees, ...
            'PextBase', requestedTrees, 'Weights', [1, 0]);
        result.Dsts = {dst(:)};
    case "Cobra-ILP"
        if exist('cobra_maximally_disjoint_ilp', 'file') ~= 2
            error('COBRA:MissingILP', ['cobra_maximally_disjoint_ilp is not on the MATLAB path. ' ...
                'Add the new ILP implementation before selecting Cobra-ILP.']);
        end
        if exist('validate_maximally_disjoint_solution', 'file') ~= 2
            error('COBRA:MissingILP', ['validate_maximally_disjoint_solution is not on the MATLAB path. ' ...
                'Copy the ILP validator before selecting Cobra-ILP.']);
        end
        started = tic;
        ilpResult = cobra_maximally_disjoint_ilp(G, src, dst, requestedTrees, ...
            "CostWeight", 1, "HopWeight", 0, "Display", ilpDisplay);
        result = ilpResultToPathsMat(G, ilpResult, src, dst, requestedTrees, toc(started));
    otherwise
        error('COBRA:UnknownAlgorithm', 'Unknown algorithm: %s', algorithm);
end
end

function row = ilpResultToPathsMat(G, result, src, dst, requestedTrees, elapsed)
% Adapter shared with the static quick test. It normalizes the new ILP output
% to the table schema consumed by the dynamic lifetime analysis.
nNodes = numnodes(G);
trees = result.trees';
treeCosts = zeros(1, requestedTrees);
pathLengths = zeros(numel(dst), requestedTrees);
reached = false(numel(dst), requestedTrees);

for treeIdx = 1:requestedTrees
    arcs = trees{treeIdx};
    if isempty(arcs)
        continue;
    end
    edgeIds = findedge(G, arcs(:,1), arcs(:,2));
    edgeIds = edgeIds(edgeIds > 0);
    treeCosts(treeIdx) = sum(G.Edges.Weight(edgeIds));
    treeGraph = digraph(arcs(:,1), arcs(:,2), ones(size(arcs,1),1), nNodes);
    distancesToDestinations = distances(treeGraph, src, dst);
    reached(:,treeIdx) = isfinite(distancesToDestinations(:));
    pathLengths(:,treeIdx) = distancesToDestinations(:);
    pathLengths(~isfinite(pathLengths(:,treeIdx)),treeIdx) = 0;
end

numberOfPaths = sum(reached, 2);
successRate = mean(numberOfPaths >= (1:requestedTrees), 1);
row = table(numel(dst), 1, {treeCosts}, {numberOfPaths}, {pathLengths}, ...
    {treeCosts}, {trees}, src, {dst}, {successRate}, result.full_trees, elapsed, true, ...
    'VariableNames', {'Group','Rep','AvrCost','Npaths','LongCaminos', ...
    'MtrxCost','Paths','Src','Dsts','SuccessProb_dst','FullTrees', ...
    'time_to_solve','Its_main_tree'});
end

function alive = treeSetAlive(trees, dst, src, adjacency)
if ~iscell(trees)
    trees = {trees};
end
reached = false(size(trees,1), numel(dst));
for idx = 1:size(trees,1)
    tree = trees{idx};
    if isempty(tree)
        continue;
    end
    kept = tree(adjacency(sub2ind(size(adjacency), tree(:,1), tree(:,2))) > 0,:);
    A = sparse(size(adjacency,1), size(adjacency,2));
    if ~isempty(kept)
        A(sub2ind(size(adjacency), kept(:,1), kept(:,2))) = 1;
    end
    A = A | A';
    reached(idx,:) = ismember(dst, bfsReachable(A, src));
end
alive = all(any(reached,1));
end

function reachable = bfsReachable(A, src)
visited = false(1, size(A,1));
frontier = visited;
visited(src) = true;
frontier(src) = true;
while any(frontier)
    next = (frontier * A) ~= 0;
    next = next & ~visited;
    visited = visited | next;
    frontier = next;
end
reachable = find(visited);
end

function tableTemplate = emptyPathsTable()
tableTemplate = table('Size', [0, 15], ...
    'VariableTypes', {'double','double','cell','cell','cell','cell','cell', ...
    'double','cell','cell','double','double','logical','cell','logical'}, ...
    'VariableNames', {'Group','Rep','AvrCost','Npaths','LongCaminos','MtrxCost', ...
    'Paths','Src','Dsts','SuccessProb_dst','FullTrees','time_to_solve', ...
    'Its_main_tree','Lifetime','RightCensored'});
end

function tableTemplate = emptySessionResults()
% One row per repetition, requested tree count and session size, including
% sessions where no tree set was ever installed.
tableTemplate = table('Size', [0, 12], ...
    'VariableTypes', {'double','double','double','double','cell', ...
    'logical','double','logical','logical','double','double','double'}, ...
    'VariableNames', {'Rep','Group','RequestedTrees','Src','Dsts', ...
    'SessionAvailable','FirstFullTrees','FirstInstalled','EverInstalled', ...
    'Installations','FailedSteps','ConstructionAttempts'});
end

function plotDynamicTopology(G, position, netModel, timestamp)
clf;
plot(G, 'XData', position(:,1), 'YData', position(:,2));
xlim([0, netModel.netWidth]); ylim([0, netModel.netHeight]);
title(sprintf('%s, t = %.1f s', netModel.name, timestamp));
end
