## ADDED Requirements

### Requirement: Marks in the obstacle maps are erased only by evidence
In free driving (no lanes, MPPI) a mark in the local and the global costmap SHALL be erased only where
a scan ray passed through its cell or where the rover's body stands. The safety margin SHALL NOT erase
marks: `footprint_padding` SHALL be 0 in both costmaps, and the margin SHALL be a cost (inflation).
A `/map` of another size SHALL NOT erase marks: the global costmap SHALL be a rolling window of a fixed
size. The controller SHALL check the body outline against the costmap.

Limit: an object nearer to the body than 2.5 cm can lose the part of its mark that shares a cell with
the body's edge (5 cm cells), and the body can then run into it.

#### Scenario: An object close beside the body
- **WHEN** the rover drives up beside an object it has seen, 2.5 to 4 cm from the body, and the object leaves the camera's view
- **THEN** the object SHALL stay marked in both costmaps, the planner SHALL still give a plan for the next goal, and the body SHALL pass the object without running into it

#### Scenario: The map grows
- **WHEN** RTAB-Map publishes a larger `/map` while an object stands beside the rover, out of the camera's view
- **THEN** the object SHALL stay marked in the global costmap

#### Scenario: A false mark under the rover
- **WHEN** a mark lies in a cell that the body stands on
- **THEN** it SHALL be erased and SHALL NOT stop the planner

#### Scenario: Lanes keep the margin in the footprint
- **WHEN** the stack starts with lanes (a route graph), with `rpp` or with another parameter file
- **THEN** the free-driving parameters SHALL NOT be loaded

### Requirement: The free-driving recovery keeps what stands around the rover
The recovery of the trees `navigate_to_pose_forward_only.xml` and `navigate_to_pose_reversible.xml`
SHALL clear the costmaps only outside the square of 1.0 m side around `base_link`.

#### Scenario: Stuck beside an object
- **WHEN** a goal needs a recovery while an object outside the camera's view stands beside the rover
- **THEN** the object SHALL still be marked after the costmaps were cleared
