"""Regenerate demo/demo.rviz from the Panda moveit.rviz.

Run inside the demo image:
  docker run --rm --entrypoint python3 -v $PWD/demo:/d vegam-moveit-demo /d/make_rviz.py 2.25 0.6 0.45 > demo/demo.rviz
Arguments: camera distance, yaw and pitch.
"""
import sys
import yaml

src = "/opt/ros/jazzy/share/moveit_resources_panda_moveit_config/launch/moveit.rviz"
c = yaml.safe_load(open(src))
c["Panels"] = []
vm = c["Visualization Manager"]
keep = []
for d in vm["Displays"]:
    cls = d["Class"]
    if cls.endswith("MarkerArray") or cls == "moveit_rviz_plugin/PlanningScene":
        continue
    if cls == "moveit_rviz_plugin/Trajectory":
        d.update({
            "Enabled": False,
            "Show Robot Visual": False,
            "Show Trail": False,
            "Value": False,
            "Name": "Planned path (Vegam)",
        })
    if cls == "moveit_rviz_plugin/MotionPlanning":
        d["Planned Path"].update({"Show Robot Visual": False, "Show Trail": False})
        d["Planning Request"].update({"Query Goal State": False, "Query Start State": False})
        d["Velocity_Scaling_Factor"] = 1.0
        d["Acceleration_Scaling_Factor"] = 1.0
        d["Scene Geometry"]["Scene Color"] = "235; 170; 60"
    keep.append(d)

keep.append({
    "Class": "rviz_default_plugins/MarkerArray",
    "Enabled": True,
    "Name": "End-effector path",
    "Namespaces": {},
    "Topic": {
        "Depth": 5,
        "Durability Policy": "Transient Local",
        "History Policy": "Keep Last",
        "Reliability Policy": "Reliable",
        "Value": "/ee_path",
    },
    "Value": True,
})

vm["Displays"] = keep
vm["Global Options"]["Background Color"] = "38; 40; 46"
v = vm["Views"]["Current"]
v.update({
    "Distance": float(sys.argv[1]),
    "Yaw": float(sys.argv[2]),
    "Pitch": float(sys.argv[3]),
    "Focal Point": {"X": 0.22, "Y": 0.0, "Z": 0.40},
})
c["Window Geometry"] = {
    "Height": 900,
    "Width": 940,
    "X": 0,
    "Y": 0,
    "Hide Left Dock": True,
    "Hide Right Dock": True,
}
vm["Tools"] = [
    t for t in vm["Tools"]
    if t["Class"] in (
        "rviz_default_plugins/Interact",
        "rviz_default_plugins/MoveCamera",
        "rviz_default_plugins/FocusCamera",
    )
]
print("# RViz layout for the vegam_moveit demo recording (generated from the Panda moveit.rviz).")
print(yaml.safe_dump(c, sort_keys=False))
