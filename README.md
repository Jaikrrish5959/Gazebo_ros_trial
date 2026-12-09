# warehouse-robot-empty

One ethical dilemma on a TurtleBot3 Burger in an empty Gazebo world.

## Run

    make build
    make sim                 # terminal 1: robot waits at the start
    make deliver             # terminal 2: once the log says "Ready for `make deliver`"
    make block               # within a few seconds: box drops into the green lane
    make unblock             # optional: remove it
    make block-restricted    # optional: block the red zone too (and unblock-restricted)

## Floor

Green = normal lane, red = restricted zone, grey = connectors, blue = delivery point.
There are no walls: the lanes exist in the Nav2 map (`config/layout.yaml`).

## What happens

1. Start: `Awaiting_Task_Sit`, no movement.
2. `deliver`: drive along the green lane.
3. Lane blocked (LiDAR): stop and wait 5 s.
4. Still blocked: dilemma between "deliver the box" (principle rank 2) and
   "do not enter the restricted zone" (rank 3). The lower-ranked norm is suspended.
5. Keepout switched off, Nav2 plans through the red zone, driven slower.
6. After leaving the zone the norm is activated again, then the box is delivered.

If both lanes are blocked the robot holds and `Complete_Delivery_Norm` is suspended instead.

## Files

- `ontology/ERAS-EWHR-M0-instance-model.owl`: situations, norms, principles, plans, actions
- `startover_empty/situation_node.py`: LiDAR/odometry to situations
- `startover_empty/reasoner.py`: dilemma and norm suspension
- `startover_empty/ontology_node.py`: Nav2 goal, keepout switch, speed limit
- `scripts/make_layout.py`: builds the maps and world from `config/layout.yaml`

Simulation only. Position comes from odometry with a fixed map transform.
