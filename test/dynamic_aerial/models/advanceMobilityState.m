function state = advanceMobilityState(state, netModel)
%ADVANCEMOBILITYSTATE Advances one time step without changing the RNG policy.
% "article-rwp-legacy" retains the historical 2D move/pause mechanism.
% "gauss-markov-3d" implements correlated speed, heading, and pitch updates.

switch state.model
    case "article-rwp-legacy"
        state = advanceArticleRwp(state, netModel);
    case "gauss-markov-3d"
        state = advanceGaussMarkov3d(state, netModel);
    otherwise
        error("Unsupported mobility model: %s", state.model);
end
end

function state = advanceArticleRwp(state, netModel)
% This is the state transition used by the article simulation, factored out
% verbatim in behaviour so its topology process remains reproducible.
needNewState = (state.nextEvent == 0);
state.nextEvent(needNewState) = randi([0, netModel.interstateTime], ...
    nnz(needNewState), 1) / netModel.timeDelta;
state.nextEvent(state.nextEvent ~= 0) = state.nextEvent(state.nextEvent ~= 0) - 1;

differences = state.target - state.position;
norms = sqrt(sum(differences.^2, 2));
direction = zeros(size(differences));
nonzero = norms > 0;
direction(nonzero, :) = differences(nonzero, :) ./ norms(nonzero);
direction = direction .* state.nodeState;

distanceMoved = netModel.timeDelta * netModel.speed;
reached = norms <= distanceMoved;
needNewState = (state.nodeState & reached) | (~state.nodeState & needNewState);
state.nodeState(needNewState) = randi([0, 1], nnz(needNewState), 1);

state.position(reached, :) = state.target(reached, :);
state.position(~reached, :) = state.position(~reached, :) + ...
    direction(~reached, :) * distanceMoved;
state.target(needNewState, :) = netModel.netWidth * rand(nnz(needNewState), 2);
state.velocity = [direction * netModel.speed, zeros(netModel.numNodes, 1)];
end

function state = advanceGaussMarkov3d(state, netModel)
% Broyles et al. (2010), Eq. 5--6: AR(1) updates for speed, heading and
% pitch, then conversion to Cartesian velocity. Boundary steering follows
% Alenazi et al. (2012): use a mean direction pointing towards the volume
% centre while a node is in its configurable buffer zone.
alpha = netModel.gaussMarkovAlpha;
if alpha < 0 || alpha >= 1
    error("gaussMarkovAlpha must be in [0,1).");
end
noiseScale = sqrt(1-alpha^2);
centre = [netModel.netWidth/2, netModel.netHeight/2, ...
          (netModel.altitudeMin + netModel.altitudeMax)/2];
buffer = min([netModel.netWidth, netModel.netHeight, ...
    netModel.altitudeMax-netModel.altitudeMin]) / 10;
predictedPosition = state.position + netModel.timeDelta * state.velocity;
nearBoundary = predictedPosition(:,1) < buffer | ...
    predictedPosition(:,1) > netModel.netWidth-buffer | ...
    predictedPosition(:,2) < buffer | ...
    predictedPosition(:,2) > netModel.netHeight-buffer | ...
    predictedPosition(:,3) < netModel.altitudeMin+buffer | ...
    predictedPosition(:,3) > netModel.altitudeMax-buffer;

toCentre = centre - state.position;
centreHeading = atan2(toCentre(:,2), toCentre(:,1));
centrePitch = atan2(toCentre(:,3), hypot(toCentre(:,1), toCentre(:,2)));
meanHeading = netModel.meanHeading * ones(netModel.numNodes, 1);
meanPitch = netModel.meanClimb * ones(netModel.numNodes, 1);
meanHeading(nearBoundary) = centreHeading(nearBoundary);
meanPitch(nearBoundary) = centrePitch(nearBoundary);

state.speed = alpha*state.speed + (1-alpha)*netModel.meanSpeed + ...
    noiseScale*netModel.speedStd*randn(netModel.numNodes,1);
state.heading = alpha*state.heading + (1-alpha)*meanHeading + ...
    noiseScale*netModel.headingStd*randn(netModel.numNodes,1);
state.pitch = alpha*state.pitch + (1-alpha)*meanPitch + ...
    noiseScale*netModel.climbStd*randn(netModel.numNodes,1);
state.velocity = state.speed .* [cos(state.heading).*cos(state.pitch), ...
    sin(state.heading).*cos(state.pitch), sin(state.pitch)];
state.position = state.position + netModel.timeDelta * state.velocity;

% Reflect only numerical oversteps. Directional steering above prevents the
% repeated hard rebounds characteristic of unconstrained random walks.
state.position(:,1) = reflect(state.position(:,1), 0, netModel.netWidth);
state.position(:,2) = reflect(state.position(:,2), 0, netModel.netHeight);
state.position(:,3) = reflect(state.position(:,3), netModel.altitudeMin, netModel.altitudeMax);
end

function x = reflect(x, lower, upper)
width = upper-lower;
x = lower + abs(mod(x-lower, 2*width));
above = x > upper;
x(above) = 2*upper-x(above);
end
