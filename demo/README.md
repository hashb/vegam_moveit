# RViz demo recording

Records the video on [moveit.vegam.fyi](https://moveit.vegam.fyi): the Panda arm
in MoveIt 2 Jazzy, OMPL (RRTConnect) planning around a pillar and then to two
random collision-free goals, `vegam_moveit` timing each path with every joint's
jerk limited to 50 rad/s³ (`DEMO_MAX_JERK`), and mock `ros2_control` hardware
executing it. RViz runs on Xvfb with Mesa software rendering, so only Docker is
needed (Apple Silicon or x86_64).

```bash
./demo/record.sh
```

The script fetches [vegam](https://github.com/hashb/vegam) (`v0.0.2`) from
GitHub automatically and writes `docs/media/demo.mp4`, `demo-poster.jpg` and
`trajectories.json` (used by the page's velocity chart). To test a different
version or local checkout, pass `VEGAM_REF=main ./demo/record.sh`,
`VEGAM_SRC=../vegam ./demo/record.sh`, or `./demo/record.sh ../vegam`.

| File | Role |
| --- | --- |
| `Dockerfile` | ROS 2 Jazzy + MoveIt + RViz + Xvfb/ffmpeg; builds vegam and `vegam_moveit` |
| `demo.launch.py` | Panda `move_group`, RViz, mock `ros2_control`; OMPL response adapters set to vegam |
| `plan_demo.py` | Adds the pillar, plans and executes the moves (random goals use `DEMO_SEED`), saves the trajectories |
| `run_demo.sh` | Container entry point: Xvfb, launch, screen recording |
| `finish.sh` | Trims and captions the video, makes the poster, slims the JSON |
| `demo.rviz`, `make_rviz.py` | RViz layout and the script that generates it |

With the pillar in the scene, some OMPL paths fail vegam's collision check even
after the blend retries (`Blended path still in collision`); `plan_demo.py`
plans again, as you would press **Plan** again in RViz.
