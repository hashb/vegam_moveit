#!/usr/bin/env bash
# Turn /out/demo_raw.mp4 + trajectories.json into the site's media in /site:
# demo.mp4 (trimmed, captioned), demo-poster.jpg and a slim trajectories.json.
set -euo pipefail
cd /out
python3 - <<'PY'
import json
import os
moves = json.load(open("trajectories.json"))
trim = max(0.0, moves[0]["wall_start"] - 2.0)
font = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def write_text(path, text):
    # drawtext drops as many trailing characters as the text has extra UTF-8
    # bytes, so pad with that many spaces.
    open(path, "w", encoding="utf-8").write(text + " " * (len(text.encode()) - len(text)))


filters = [f"drawtext=fontfile={font}:textfile=/out/title.txt:x=24:y=h-84:fontsize=26:"
           "fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=12"]
write_text("title.txt", "MoveIt 2 Jazzy  ·  OMPL RRTConnect  →  vegam_moveit (jerk-limited)")
for i, m in enumerate(moves):
    a = m["wall_start"] - trim
    b = (moves[i + 1]["wall_start"] - trim) if i + 1 < len(moves) else a + 99
    write_text(f"cap{i}.txt", f"{m['name']}   {m['t'][-1]:.2f} s")
    filters.append(f"drawtext=fontfile={font}:textfile=/out/cap{i}.txt:x=24:y=86:fontsize=32:"
                   f"fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=12:"
                   f"enable='between(t,{a:.2f},{b:.2f})'")
open("filters.txt", "w").write(",".join(filters + ["scale=1280:-2"]))
open("trim.txt", "w").write(f"{trim:.2f}")
r = lambda xs: [round(x, 4) for x in xs]
idx = lambda n: list(range(n))  # every 4 ms sample, so short jerk ramps show


def jerk(m):
    # Forward differences of the 4 ms accelerations; the last sample repeats.
    t, a = m["t"], m["qdd"]
    out = [[(a[i + 1][k] - a[i][k]) / (t[i + 1] - t[i]) for k in range(len(a[i]))]
           for i in range(len(t) - 1)]
    return out + out[-1:]


# The page charts the two swings over the pillar.
keep = os.environ.get("CHART_MOVES", "left → right,right → left").split(",")
slim = []
for m in moves:
    if m["name"] not in keep:
        continue
    ks, j = idx(len(m["t"])), jerk(m)
    slim.append({
        "name": m["name"], "joint_names": m["joint_names"], "duration": round(m["t"][-1], 4),
        "t": [round(m["t"][k], 4) for k in ks],
        "qd": [r(m["qd"][k]) for k in ks],
        "qdd": [r(m["qdd"][k]) for k in ks],
        "qddd": [[round(v, 1) for v in j[k]] for k in ks],
        "peak": {key: [round(max(abs(row[c]) for row in rows), 4) for c in range(len(rows[0]))]
                 for key, rows in (("qd", m["qd"]), ("qdd", m["qdd"]), ("qddd", j))},
    })
json.dump(slim, open("/site/trajectories.json", "w"), separators=(",", ":"), ensure_ascii=False)
PY
ffmpeg -y -loglevel error -ss "$(cat trim.txt)" -i demo_raw.mp4 -filter_script:v filters.txt \
  -r 30 -c:v libx264 -preset slow -crf 27 -pix_fmt yuv420p -movflags +faststart -an /site/demo.mp4
ffmpeg -y -loglevel error -ss "${POSTER_AT:-6.3}" -i /site/demo.mp4 -frames:v 1 -q:v 3 /site/demo-poster.jpg
ls -la /site
