%DYNAMICMODEL_CONT Stores parameters for a continuous mobility simulation.
% Properties:
%   speed, range, numNodes, netHeight, netWidth, simTime, timeDelta,
%   interstateTime, and name define one simulation scenario.
classdef DynamicModel_cont
    properties
        speed {mustBeNumeric} = 0;
        netHeight {mustBeNumeric} = 0;
        netWidth {mustBeNumeric} = 0;
        range {mustBeNumeric} = 0;
        numNodes {mustBeNumeric} = 1;
        timeDelta {mustBeNumeric} = 1;
        simTime {mustBeNumeric} = 1;
        interstateTime {mustBeNumeric} = 0;
        name {mustBeText} = "UnnamedModel";
        mobilityModel {mustBeText} = "article-rwp-legacy";
        dimensions {mustBeNumeric} = 2;
        altitudeMin {mustBeNumeric} = 0;
        altitudeMax {mustBeNumeric} = 0;
        gaussMarkovAlpha {mustBeNumeric} = 0;
        meanSpeed {mustBeNumeric} = 0;
        speedStd {mustBeNumeric} = 0;
        meanHeading {mustBeNumeric} = 0;
        headingStd {mustBeNumeric} = 0;
        meanClimb {mustBeNumeric} = 0;
        climbStd {mustBeNumeric} = 0;
    end
    
    methods
        function obj = DynamicModel_cont(speed, range,numnodes, netHeight, netWidth, simTime, timeDelta,interstateTime,name)
            %DYNAMICMODEL_CONT Creates a mobility-model parameter object.
            % Inputs:
            %   speed, range         - Node speed and communication range.
            %   numnodes             - Number of simulated nodes.
            %   netHeight, netWidth  - Simulation-area dimensions.
            %   simTime, timeDelta   - Simulation duration and time step.
            %   interstateTime       - Maximum interval between state changes.
            %   name                 - Scenario name.
            % Outputs:
            %   obj                  - Configured DynamicModel_cont object.
            if nargin > 0
                obj.speed = speed;
                obj.range = range;
                obj.numNodes =  numnodes;
                obj.netHeight = netHeight;
                obj.netWidth = netWidth;
                obj.simTime = simTime;
                obj.timeDelta = timeDelta;
                obj.interstateTime = interstateTime;
                obj.name = name;
            end
        end
    end
end
