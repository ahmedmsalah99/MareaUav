The parsed list MUST be called "list.txt" and MUST be of the form of "list_example.txt"

Land task, "platform" field:
  platform=0  simple landing below the current position (no pad, no vision)
  platform=1  land on the pad (vision, the full landing state machine)
Only platform=1 needs the pad: the /mission/ready check asks for it only then.

list_mocap.txt       mocap lab: take off, go straight to the landing start point, land on the pad.
                     The move is absolute (no target): (x, y) = the pad position + 0.8 m
                     (INIT_START_POINT_XY_DIST_M) towards the take-off side along the pad axis, so
                     the landing starts where the drone already is instead of flying over the pad
                     and back. Mocap sim: pad at (0, -1.49) -> (0, -0.7). In the lab, set x, y from
                     where the pad stands (ENU, mocap frame).
list_mocap_home.txt  mocap lab, no pad: take off, go to (0, 0, 2 m) in the lab frame (absolute move,
                     no target), land below that point (platform=0).

Move task: with no "target", x/y/z are local lab coordinates (ENU, m). With target=platform
on the real drone, x/y are read as longitude/latitude relative to home_lon/home_lat (GPS
missions), so don't use it for mocap points.
Pick the file with: ros2 launch load_nodes ros2_mocap.launch.py mission_list:=list_mocap_home.txt
