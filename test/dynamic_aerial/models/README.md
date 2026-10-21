# Continuous mobility models

`dynamicNetworkModels` defines the same `HighSpeed` and `Drone3DGaussMarkov` scenarios used by the executed project. `HighSpeed` retains the historical 2D move/pause transition. It is separate from the simpler example in `test/dynamic_rwp`.

For the drone scenario, `initializeMobilityState` draws uniform 3D positions and starts each node at the mean speed, heading, and pitch. At each 0.1 s step, `advanceMobilityState` applies the same correlated update to speed, heading, and pitch:

```text
q[t] = alpha*q[t-1] + (1-alpha)*q_mean + sqrt(1-alpha^2)*sigma_q*N(0,1)
```

Here `alpha = 0.85`, mean speed is 20 m/s, and the speed, heading, and pitch standard deviations are 4 m/s, pi/8 rad, and 0.15 rad. Cartesian velocity is `speed*[cos(heading)*cos(pitch), sin(heading)*cos(pitch), sin(pitch)]`. Within a boundary buffer, the mean heading and pitch steer toward the centre of the 700 m by 700 m by 50–150 m volume. Numerical overshoots are reflected. `dynamicConnectivityGraph` uses Euclidean distance in all three coordinates and creates a radio link when that distance is strictly below 140 m.

The simulation generates one mobility trace per repetition seed. All algorithms, requested tree counts, and session sizes in that repetition use the same trace. The source and destinations for a session size also use an algorithm-independent seed. Existing trees are checked against each new topology snapshot; a failed tree family is recalculated for the same session. A lifetime still active at the final snapshot is marked `RightCensored=true`.

The model follows the 3D Gauss--Markov update used in the source project. Boundary steering and reflection are explicit extensions of that update. It does not impose acceleration, turn-rate, or climb-rate limits. The source project documents the model against Broyles, Jabbar and Sterbenz (ITC 2010), Alenazi, Sahin and Sterbenz (ITC 2012), and the ns-3 Gauss--Markov implementation.
