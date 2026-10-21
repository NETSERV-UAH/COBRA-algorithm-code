function tests = test_mobility_models
% Run from Repo-codigo-publicado after addpath(genpath(pwd)):
% results = runtests('test/dynamic_network/tests/test_mobility_models.m')
tests = functiontests(localfunctions);
end

function testArticleLegacyIsDeterministic(testCase)
models = dynamicNetworkModels();
model = models([models.name] == "HighSpeed");
rng(123, 'twister');
a = initializeMobilityState(model);
for i = 1:20
    a = advanceMobilityState(a, model);
end
rng(123, 'twister');
b = initializeMobilityState(model);
for i = 1:20
    b = advanceMobilityState(b, model);
end
verifyEqual(testCase, a.position, b.position, 'AbsTol', 0);
end

function testArticleLegacyPreservesHistoricalRngOrder(testCase)
models = dynamicNetworkModels();
model = models([models.name] == "HighSpeed");
rng(123, 'twister');
expectedPosition = model.netWidth * rand(model.numNodes, 2);
expectedEvent = randi([0, model.interstateTime], model.numNodes, 1);
expectedTarget = model.netWidth * rand(model.numNodes, 2);
expectedState = randi([0, 1], model.numNodes, 1);
rng(123, 'twister');
actual = initializeMobilityState(model);
verifyEqual(testCase, actual.position, expectedPosition, 'AbsTol', 0);
verifyEqual(testCase, actual.nextEvent, expectedEvent);
verifyEqual(testCase, actual.target, expectedTarget, 'AbsTol', 0);
verifyEqual(testCase, actual.nodeState, expectedState);
end

function testDroneHasThreeBoundedCoordinates(testCase)
models = dynamicNetworkModels();
model = models([models.name] == "Drone3DGaussMarkov");
rng(91, 'twister');
state = initializeMobilityState(model);
for i = 1:500
    state = advanceMobilityState(state, model);
    verifyGreaterThanOrEqual(testCase, min(state.position(:,1)), 0);
    verifyLessThanOrEqual(testCase, max(state.position(:,1)), model.netWidth);
    verifyGreaterThanOrEqual(testCase, min(state.position(:,2)), 0);
    verifyLessThanOrEqual(testCase, max(state.position(:,2)), model.netHeight);
    verifyGreaterThanOrEqual(testCase, min(state.position(:,3)), model.altitudeMin);
    verifyLessThanOrEqual(testCase, max(state.position(:,3)), model.altitudeMax);
end
end

function testDroneInitialStateUsesGaussMarkovMeans(testCase)
models = dynamicNetworkModels();
model = models([models.name] == "Drone3DGaussMarkov");
rng(7, 'twister');
state = initializeMobilityState(model);
verifyEqual(testCase, state.speed, model.meanSpeed * ones(model.numNodes,1));
verifyEqual(testCase, state.heading, model.meanHeading * ones(model.numNodes,1));
verifyEqual(testCase, state.pitch, model.meanClimb * ones(model.numNodes,1));
end

function testDroneVelocityMatchesGaussMarkovAngles(testCase)
models = dynamicNetworkModels();
model = models([models.name] == "Drone3DGaussMarkov");
rng(17, 'twister');
state = advanceMobilityState(initializeMobilityState(model), model);
verifyEqual(testCase, sqrt(sum(state.velocity.^2,2)), abs(state.speed), 'AbsTol', 1e-12);
end

function testDroneConnectivityUsesThreeDimensions(testCase)
position = [0 0 50; 0 0 250];
[G, ~] = dynamicConnectivityGraph(position, 140);
verifyEqual(testCase, numedges(G), 0);
end
