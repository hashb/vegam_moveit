#!/usr/bin/env python3
"""Run the MoveIt 2 parameterizer benchmark inside Docker and generate plots."""
import os
import subprocess
import sys
import tempfile

import yaml
from moveit_configs_utils import MoveItConfigsBuilder


def clean_for_yaml(obj):
    if isinstance(obj, dict):
        out = {}
        for k, v in obj.items():
            cleaned = clean_for_yaml(v)
            if cleaned is not None:
                out[k] = cleaned
        return out
    if isinstance(obj, (list, tuple)):
        return [clean_for_yaml(x) for x in obj]
    return obj


def main():
    out_dir = os.environ.get("OUT_DIR", "/out")
    ompl_seed = int(os.environ.get("OMPL_SEED", "42"))
    sample_period = float(os.environ.get("SAMPLE_PERIOD", "0.004"))
    blend_tolerance = float(os.environ.get("BLEND_TOLERANCE", "0.01"))
    os.makedirs(out_dir, exist_ok=True)

    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .robot_description_semantic(file_path="config/panda.srdf")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    params = clean_for_yaml(moveit_config.to_dict())
    params["output_json"] = os.path.join(out_dir, "results.json")
    params["ompl_seed"] = ompl_seed
    params["sample_period"] = sample_period
    params["blend_tolerance"] = blend_tolerance

    # Strip controller configs not needed by our standalone benchmark node.
    params.pop("moveit_controller_manager", None)
    params.pop("moveit_simple_controller_manager", None)

    params_doc = {"compare_parameterizers": {"ros__parameters": params}}

    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tf:
        yaml.safe_dump(params_doc, tf, default_flow_style=False, sort_keys=False)
        params_path = tf.name

    try:
        cmd = [
            "ros2",
            "run",
            "vegam_moveit_comparison",
            "compare_parameterizers",
            "--ros-args",
            "--params-file",
            params_path,
        ]
        print("Running:", " ".join(cmd), flush=True)
        subprocess.run(cmd, check=True)
    finally:
        if os.path.exists(params_path):
            os.unlink(params_path)

    plot_cmd = [
        sys.executable,
        "/comparison/plot_results.py",
        os.path.join(out_dir, "results.json"),
        out_dir,
    ]
    print("Running:", " ".join(plot_cmd), flush=True)
    subprocess.run(plot_cmd, check=True)


if __name__ == "__main__":
    main()
