function netModels = networkModels_cont()
%NETWORKMODELS_CONT Defines the default continuous Random Waypoint scenario.
% Inputs:
%   None.
% Outputs:
%   netModels - DynamicModel_cont object with the experiment parameters.
model = DynamicModel_cont;
model.netHeight = 700;
model.netWidth = 700;
model.range = 140;
model.speed = 40;
model.numNodes = 50;
model.interstateTime = 5;
model.timeDelta = 0.1;
model.simTime = 3600;
model.name = "HighSpeed";
netModels = model;
end
