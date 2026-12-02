The parsed list MUST be called "list.txt" and MUST be of the form of "list_example.txt"

Land task, "platform" field:
  platform=0  simple landing below the current position (no pad, no vision)
  platform=1  land on the pad (vision, the full landing state machine)
  platform=2  simple landing back at the take-off point (no pad, no vision)
Only platform=1 needs the pad: the /mission/ready check asks for it only then.

list_mocap.txt       mocap lab: take off, go above the pad, land on it.
list_mocap_home.txt  mocap lab: take off, go to the same point, land back where it took off.
Pick the file with: ros2 launch load_nodes ros2_mocap.launch.py mission_list:=list_mocap_home.txt
