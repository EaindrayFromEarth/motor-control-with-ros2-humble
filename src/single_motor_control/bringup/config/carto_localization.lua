-- Cartographer PURE LOCALIZATION on a frozen .pbstream.
-- Used by nav_carto_bringup.launch.py (cartographer_node is started with
-- -load_state_filename pointing at e.g. maps/carto_final.pbstream).
--
-- Inherits every robot/sensor/tuning setting from carto.lua. The
-- pure_localization_trimmer keeps only the 3 newest live submaps, so the
-- map never grows: incoming scans are matched against the FROZEN pose
-- graph instead, yielding drift-free localization (typically tighter than
-- AMCL on the rendered .pgm).
--
-- OPERATIONAL REQUIREMENT: start the robot at (or near) the pose where the
-- mapping run began. The new trajectory starts at the frozen map's origin;
-- global relocalization (constraint min score 0.7 from carto.lua) then only
-- has to make small corrections. Starting far from the origin works
-- eventually but can take a while to snap in.

include "carto.lua"

TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}

-- Optimize frequently so pose corrections land quickly while driving.
POSE_GRAPH.optimize_every_n_nodes = 20

return options
