"""Regenerate demo/demo.rviz from the Panda moveit.rviz.

Run inside the demo image:
  docker run --rm --entrypoint python3 -v $PWD/demo:/d vegam-moveit-demo /d/make_rviz.py 2.0 0.6 0.45 > demo/demo.rviz
Arguments: camera distance, yaw and pitch.
"""
import yaml, sys
src = "/opt/ros/jazzy/share/moveit_resources_panda_moveit_config/launch/moveit.rviz"
c = yaml.safe_load(open(src))
c["Panels"] = [p for p in c["Panels"] if p["Class"] in ("rviz_common/Displays",)]
c["Panels"][0]["Tree Height"] = 180
vm = c["Visualization Manager"]
keep = []
for d in vm["Displays"]:
    cls = d["Class"]
    if cls.endswith("MarkerArray") or cls == "moveit_rviz_plugin/PlanningScene":
        continue
    if cls == "moveit_rviz_plugin/Trajectory":
        d.update({"Show Robot Visual": True, "Show Trail": True, "Trail Step Size": 45,
                  "Robot Alpha": 0.22, "Robot Color": "110; 150; 255", "Color Enabled": True,
                  "State Display Time": "REALTIME", "Interrupt Display": True,
                  "Name": "Planned path (Vegam)"})
    if cls == "moveit_rviz_plugin/MotionPlanning":
        d["Planned Path"].update({"Show Robot Visual": False, "Show Trail": False})
        d["Planning Request"].update({"Query Goal State": False, "Query Start State": False})
        d["Velocity_Scaling_Factor"] = 1.0
        d["Acceleration_Scaling_Factor"] = 1.0
    if cls == "moveit_rviz_plugin/MotionPlanning":
        d["Scene Geometry"]["Scene Color"] = "235; 170; 60"
    keep.append(d)
vm["Displays"] = keep
vm["Global Options"]["Background Color"] = "38; 40; 46"
v = vm["Views"]["Current"]
v.update({"Distance": float(sys.argv[1]), "Yaw": float(sys.argv[2]), "Pitch": float(sys.argv[3]),
          "Focal Point": {"X": 0.25, "Y": 0.0, "Z": 0.38}})
c["Window Geometry"] = {"Displays": {"collapsed": False}, "MotionPlanning": {"collapsed": False},
    "Height": 900, "Width": 1600, "X": 0, "Y": 0, "Hide Left Dock": True, "Hide Right Dock": True}
vm["Tools"] = [t for t in vm["Tools"] if t["Class"] in ("rviz_default_plugins/Interact", "rviz_default_plugins/MoveCamera", "rviz_default_plugins/FocusCamera")]
print("# RViz layout for the vegam_moveit demo recording (generated from the Panda moveit.rviz).")
print(yaml.safe_dump(c, sort_keys=False))
