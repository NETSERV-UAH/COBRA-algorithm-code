function state = initializeMobilityState(netModel)
%INITIALIZEMOBILITYSTATE Initializes one deterministic mobility realization.
% The random-number stream must be seeded by the caller before this function.

n = netModel.numNodes;
state.model = netModel.mobilityModel;

switch state.model
    case "article-rwp-legacy"
        state.position = netModel.netWidth * rand(n, 2);
        % Preserve the historical RNG-call order: position, event, waypoint,
        % state. This matters when comparing a single legacy trajectory.
        state.nextEvent = randi([0, netModel.interstateTime], n, 1);
        state.target = netModel.netWidth * rand(n, 2);
        state.nodeState = randi([0, 1], n, 1); % 0 pause, 1 movement

    case "gauss-markov-3d"
        state.position = [netModel.netWidth * rand(n, 2), ...
            netModel.altitudeMin + (netModel.altitudeMax-netModel.altitudeMin) * rand(n, 1)];
        % Broyles et al. initialise the Gauss--Markov state at its mean.
        state.speed = netModel.meanSpeed * ones(n, 1);
        state.heading = netModel.meanHeading * ones(n, 1);
        state.pitch = netModel.meanClimb * ones(n, 1);
        state.velocity = velocityFromAngles(state.speed, state.heading, state.pitch);

    otherwise
        error("Unsupported mobility model: %s", state.model);
end
end

function velocity = velocityFromAngles(speed, heading, pitch)
velocity = speed .* [cos(heading).*cos(pitch), ...
                     sin(heading).*cos(pitch), sin(pitch)];
end
