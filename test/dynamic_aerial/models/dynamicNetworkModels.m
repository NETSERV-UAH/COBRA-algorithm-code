function models = dynamicNetworkModels()
%DYNAMICNETWORKMODELS Parameters used by the original continuous campaign.
% The RWP experiment in test/dynamic_rwp is a separate, simpler experiment.

article = DynamicModel_cont;
article.netHeight = 700;
article.netWidth = article.netHeight;
article.range = 140;
article.speed = 40;
article.numNodes = 50;
article.interstateTime = 5;
article.timeDelta = 0.1;
article.simTime = 3600;
article.name = "HighSpeed";
article.mobilityModel = "article-rwp-legacy";
article.dimensions = 2;

drone = DynamicModel_cont;
drone.netHeight = 700;
drone.netWidth = 700;
drone.range = 140;
drone.speed = 20;
drone.meanSpeed = 20;
drone.speedStd = 4;
drone.numNodes = 50;
drone.timeDelta = 0.1;
drone.simTime = 3600;
drone.name = "Drone3DGaussMarkov";
drone.mobilityModel = "gauss-markov-3d";
drone.dimensions = 3;
drone.altitudeMin = 50;
drone.altitudeMax = 150;
drone.gaussMarkovAlpha = 0.85;
drone.meanHeading = 0;
drone.headingStd = pi/8;
drone.meanClimb = 0;
drone.climbStd = 0.15;

models = [article, drone];
end
