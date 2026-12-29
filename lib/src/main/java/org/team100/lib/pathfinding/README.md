# Pathfinding

Contains a very simple [Theta-Star](https://en.wikipedia.org/wiki/Theta*) implementation.

Theta-star is an [any-angle planner](https://en.wikipedia.org/wiki/Any-angle_path_planning),
like A-star, except that a node's parent can be far away, as long as it is 
"visible".

Occlusion occurs when the line between cell centers overlaps an occupied
cell, so there is no provision for "width" of the path.

To correctly model the robot-obstacle interaction, then, you need the
obstacles to be bigger, by half the robot size.

Consider a gap, 1.2 meters wide, into which a robot, 0.8 meters wide, must fit --
this is the 2026 "trench" scenario.

The center position leaves 0.2 meters of tolerance on either side, so the grid
spacing needs to be 0.2 meters or less.

The edges of the gap need to grow by 0.4 meters each, leaving 0.4 meters of
trench width, i.e. 2 cells.

