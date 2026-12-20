#!/usr/bin/env python3
"""Generate Markdown summary tables and comparison plots from benchmark JSON."""
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

STYLE = {
    # Tier 1: MoveIt 2 default tolerance (0.1 rad)
    "totg_default": {
        "label": "TOTG (tol=0.1, dt=0.1)",
        "short": "TOTG\n0.1/0.1",
        "color": "#6e6e6e",
        "ls": "--",
        "lw": 1.6,
        "zorder": 2,
    },
    "totg_01_250hz": {
        "label": "TOTG (tol=0.1, dt=0.004)",
        "short": "TOTG\n0.1/4ms",
        "color": "#0072B2",
        "ls": "-.",
        "lw": 1.5,
        "zorder": 3,
    },
    "totg_default_ruckig": {
        "label": "TOTG (tol=0.1, dt=0.1) + Ruckig",
        "short": "TOTG+R\n0.1/0.1",
        "color": "#E69F00",
        "ls": ":",
        "lw": 1.9,
        "zorder": 4,
    },
    "totg_01_ruckig": {
        "label": "TOTG (tol=0.1, dt=0.004) + Ruckig",
        "short": "TOTG+R\n0.1/4ms",
        "color": "#D55E00",
        "ls": "-",
        "lw": 1.3,
        "alpha": 0.85,
        "zorder": 4,
    },
    "vegam_toppra_01": {
        "label": "vegam TOPPRA (tol=0.1, col=0.05)",
        "short": "TOPPRA\n0.1",
        "color": "#CC79A7",
        "ls": "-",
        "lw": 1.7,
        "zorder": 5,
    },
    "vegam_toppra3_01": {
        "label": "vegam TOPPRA3 (tol=0.1, col=0.05)",
        "short": "TOPPRA3\n0.1",
        "color": "#1B7837",
        "ls": "-",
        "lw": 2.1,
        "zorder": 6,
    },
    "vegam_toppra3_01_smooth": {
        "label": "vegam TOPPRA3 (tol=0.1, smooth=0.05)",
        "short": "TOPPRA3\n0.1 sm",
        "color": "#009E73",
        "ls": "-",
        "lw": 2.3,
        "zorder": 7,
    },
    # Tier 2: Tight path tolerance (0.01 rad)
    "totg_tight": {
        "label": "TOTG (tol=0.01, dt=0.004)",
        "short": "TOTG\n0.01",
        "color": "#56B4E9",
        "ls": "--",
        "lw": 1.5,
        "zorder": 3,
    },
    "totg_tight_ruckig": {
        "label": "TOTG (tol=0.01, dt=0.004) + Ruckig",
        "short": "TOTG+R\n0.01",
        "color": "#A63603",
        "ls": ":",
        "lw": 1.6,
        "zorder": 4,
    },
    "vegam_toppra_tight_raw": {
        "label": "vegam TOPPRA (tol=0.01, col=1e-6)",
        "short": "TOPPRA\n0.01 raw",
        "color": "#E899B8",
        "ls": "-",
        "lw": 1.3,
        "zorder": 2,
    },
    "vegam_toppra3_tight_raw": {
        "label": "vegam TOPPRA3 (tol=0.01, col=1e-6)",
        "short": "TOPPRA3\n0.01 raw",
        "color": "#999999",
        "ls": "-",
        "lw": 1.3,
        "zorder": 2,
    },
    "vegam_toppra_tight_col": {
        "label": "vegam TOPPRA (tol=0.01, col=0.005)",
        "short": "TOPPRA\n0.01 col",
        "color": "#7B3294",
        "ls": "-.",
        "lw": 1.7,
        "zorder": 5,
    },
    "vegam_toppra3_tight_col": {
        "label": "vegam TOPPRA3 (tol=0.01, col=0.005)",
        "short": "TOPPRA3\n0.01 col",
        "color": "#2166AC",
        "ls": "-.",
        "lw": 1.9,
        "zorder": 5,
    },
    "vegam_toppra_tight_smooth": {
        "label": "vegam TOPPRA (tol=0.01, smooth=0.005)",
        "short": "TOPPRA\n0.01 sm",
        "color": "#9E0142",
        "ls": "-",
        "lw": 2.1,
        "zorder": 6,
    },
    "vegam_toppra3_tight_smooth": {
        "label": "vegam TOPPRA3 (tol=0.01, smooth=0.005)",
        "short": "TOPPRA3\n0.01 sm",
        "color": "#006837",
        "ls": "-",
        "lw": 2.2,
        "zorder": 6,
    },
}

PLAN6_ORDER = [
    "totg_default",
    "totg_01_250hz",
    "totg_default_ruckig",
    "totg_01_ruckig",
    "vegam_toppra_01",
    "vegam_toppra3_01",
]

PILLAR_ORDER = [
    "totg_default",
    "totg_01_250hz",
    "totg_01_ruckig",
    "vegam_toppra_01",
    "vegam_toppra3_01",
    "vegam_toppra3_01_smooth",
]

PLAN4_ORDER = [
    "totg_01_250hz",
    "totg_tight",
    "totg_tight_ruckig",
    "vegam_toppra3_tight_col",
    "vegam_toppra3_01",
    "vegam_toppra3_01_smooth",
]

SUMMARY_ORDER = [
    "totg_default",
    "totg_01_250hz",
    "totg_default_ruckig",
    "totg_01_ruckig",
    "vegam_toppra3_01",
    "vegam_toppra3_01_smooth",
]


def fmt_bool(v):
    return "yes" if v else "NO"


def fmt_num(v, decimals=3):
    if v is None:
        return "n/a"
    return f"{v:.{decimals}f}"


def write_summary_md(data, out_path):
    meta = data["metadata"]
    lines = []
    lines.append("# MoveIt 2 Time Parameterization Benchmark Summary\n")
    lines.append(
        f"- **Robot / Group**: `{meta['robot']}` / `{meta['group']}` (tip `{meta['tip_link']}`)"
    )
    lines.append(
        f"- **OMPL Seed**: `{meta['ompl_seed']}` | "
        f"**Matched Sample Period**: `{meta['sample_period']} s` | "
        f"**Matched Blend Tolerance**: `{meta['blend_tolerance']} rad`"
    )
    lines.append(f"- **Timing**: median of `{meta['timed_runs']}` warm runs (after 1 warmup)\n")

    lines.append(
        "Unmodified `moveit_resources_panda_moveit_config/config/joint_limits.yaml` limits:\n"
    )
    lines.append("| Joint | max_vel (rad/s) | max_acc (rad/s^2) | max_jerk (rad/s^3) |")
    lines.append("|---|---:|---:|---:|")
    for j in meta["joints"]:
        lim = meta["joint_limits"][j]
        lines.append(
            f"| `{j}` | {lim['max_velocity']:.4g} | {lim['max_acceleration']:.4g} | "
            f"{lim['max_jerk']:.4g} |"
        )
    lines.append("")

    for sc in data["scenarios"]:
        lines.append(f"## {sc['title']} (`{sc['id']}`)\n")
        lines.append(f"- **Source**: `{sc['source']}`")
        chord_dev = sc.get("max_raw_chord_dev_rad")
        chord_str = f" | **Max raw chord dev**: {chord_dev:.4f} rad" if chord_dev is not None else ""
        lines.append(f"- **Raw waypoints**: {sc['raw_waypoints_count']}{chord_str}")
        if sc["cartesian_fraction"] >= 0:
            lines.append(f"- **Cartesian fraction achieved**: {sc['cartesian_fraction'] * 100:.2f}%")
        lines.append(
            f"- **Scaling factors**: vel={sc['vel_scale']}, acc={sc['acc_scale']}"
        )
        lines.append(f"- {sc['description']}\n")
        lines.append(
            "| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | "
            "Uniform dt (int/all) | Start/End \\|v\\| (rad/s) | Start/End \\|a\\| (rad/s^2) | "
            "Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | "
            "RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | "
            "Scene Valid (wp/dense col) |"
        )
        lines.append(
            "|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"
        )
        for m in sc["methods"]:
            if not m["success"]:
                error = str(m["error"]).replace("|", "\\|")
                lines.append(f"| {m['label']} | FAIL: `{error}` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |")
                continue
            dt_str = f"{m['dt_min']*1e3:.2f}/{m['dt_max']*1e3:.2f}"
            uni_str = f"{fmt_bool(m['dt_uniform_interior'])}/{fmt_bool(m['dt_uniform_all'])}"
            se_v = f"{m['start_max_vel']:.2e}/{m['end_max_vel']:.2e}"
            se_a = f"{m['start_max_acc']:.2e}/{m['end_max_acc']:.2e}"
            vel_pct = f"{m['max_vel_ratio_reported']*100:.1f}%/{m['max_vel_ratio_fd']*100:.1f}%"
            acc_pct = f"{m['max_acc_ratio_reported']*100:.1f}%/{m['max_acc_ratio_fd']*100:.1f}%"
            jerk_str = f"{m['max_jerk_fd']:.1f} ({m['max_jerk_ratio_fd']*100:.0f}%)"
            val_str = f"{fmt_bool(m['scene_valid_waypoints'])}/{fmt_bool(m['scene_valid_collision_dense'])}"
            lines.append(
                f"| {m['label']} | OK | {m['duration_s']:.3f} | {m['num_points']} | "
                f"{m['solve_time_ms']:.2f} | {dt_str} | {uni_str} | {se_v} | {se_a} | "
                f"{vel_pct} | {acc_pct} | {jerk_str} | {m['rms_jerk_fd']:.1f} | "
                f"{m['max_joint_path_dev_rad']:.4f} | {m['max_eef_path_dev_mm']:.2f} | {val_str} |"
            )
        lines.append("")

    text = "\n".join(lines)
    with open(out_path, "w") as f:
        f.write(text)
    print(text)


def pick_joint_for_plot(scenario, joints, joint_limits):
    """Pick the joint with the highest acceleration or jerk peak in TOTG."""
    best_j = 0
    best_score = -1.0
    methods_by_name = {m["name"]: m for m in scenario["methods"] if m["success"]}
    for ref_name in ("totg_01_250hz", "totg_tight", "totg_default"):
        if ref_name not in methods_by_name:
            continue
        m = methods_by_name[ref_name]
        qdd = np.asarray(m["qdd"], dtype=float)
        qddd = np.asarray(m["qddd_fd"], dtype=float)
        for j, jname in enumerate(joints):
            amax = joint_limits[jname]["max_acceleration"] * scenario["acc_scale"]
            jmax = joint_limits[jname]["max_jerk"] or 300.0
            score = np.max(np.abs(qdd[:, j])) / amax + 0.5 * np.max(np.abs(qddd[:, j])) / jmax
            if score > best_score:
                best_score = score
                best_j = j
    return best_j


def plot_scenario_profiles(scenario, meta, out_path, order=None):
    if order is None:
        order = PLAN6_ORDER
    joints = meta["joints"]
    limits = meta["joint_limits"]
    j_idx = pick_joint_for_plot(scenario, joints, limits)
    jname = joints[j_idx]
    vmax = limits[jname]["max_velocity"] * scenario["vel_scale"]
    amax = limits[jname]["max_acceleration"] * scenario["acc_scale"]
    jmax = limits[jname]["max_jerk"] or 300.0

    methods_by_name = {m["name"]: m for m in scenario["methods"] if m["success"]}

    fig, axes = plt.subplots(3, 1, figsize=(11.5, 9.2), sharex=True)
    fig.subplots_adjust(hspace=0.18, top=0.79, bottom=0.075, left=0.09, right=0.97)

    max_abs_acc = amax
    max_abs_jerk = jmax

    for name in order:
        if name not in methods_by_name:
            continue
        m = methods_by_name[name]
        st = STYLE[name]
        t = np.asarray(m["t"], dtype=float)
        qd = np.asarray(m["qd"], dtype=float)[:, j_idx]
        qdd = np.asarray(m["qdd"], dtype=float)[:, j_idx]
        qddd = np.asarray(m["qddd_fd"], dtype=float)[:, j_idx]

        max_abs_acc = max(max_abs_acc, float(np.max(np.abs(qdd))))
        if len(t) > 1:
            max_abs_jerk = max(max_abs_jerk, float(np.max(np.abs(qddd[1:]))))

        lbl = (
            f"{st['label']}  "
            f"(T={m['duration_s']:.2f}s, "
            f"a_max={np.max(np.abs(qdd))/amax*100:.0f}%, "
            f"j_max={np.max(np.abs(qddd[1:]))/jmax*100:.0f}%)"
        )
        kw = dict(
            label=lbl,
            color=st["color"],
            linestyle=st["ls"],
            linewidth=st["lw"],
            alpha=st.get("alpha", 1.0),
            zorder=st["zorder"],
        )
        axes[0].plot(t, qd, **kw)
        axes[1].plot(t, qdd, **kw)
        if len(t) > 1:
            axes[2].plot(t[1:], qddd[1:], **kw)

    # Limit lines
    for ax, lim, label in (
        (axes[0], vmax, f"Limit (+/-{vmax:.3g} rad/s)"),
        (axes[1], amax, f"Limit (+/-{amax:.3g} rad/s^2)"),
        (axes[2], jmax, f"Limit (+/-{jmax:.0f} rad/s^3)"),
    ):
        ax.axhline(lim, color="#b00020", linestyle=":", linewidth=1.2, zorder=1)
        ax.axhline(-lim, color="#b00020", linestyle=":", linewidth=1.2, zorder=1, label=label)
        ax.grid(True, alpha=0.25, linewidth=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    axes[0].set_ylabel("Velocity\n(rad/s)", fontsize=10)
    axes[1].set_ylabel("Reported Accel\n(rad/s^2)", fontsize=10)
    axes[2].set_ylabel("FD Jerk dqdd/dt\n(rad/s^3)", fontsize=10)
    axes[2].set_xlabel("Time (s)", fontsize=10)

    if max_abs_acc > 3.0 * amax:
        axes[1].set_yscale("symlog", linthresh=amax, linscale=1.0)
        axes[1].set_ylabel("Reported Accel\n(rad/s^2, symlog)", fontsize=10)
    if max_abs_jerk > 2.5 * jmax:
        axes[2].set_yscale("symlog", linthresh=jmax, linscale=1.0)
        axes[2].set_ylabel("FD Jerk dqdd/dt\n(rad/s^3, symlog)", fontsize=10)

    fig.suptitle(
        f"{scenario['title']} — {jname}",
        fontsize=13,
        fontweight="bold",
        y=0.97,
    )
    fig.text(
        0.5,
        0.925,
        f"Source: {scenario['source']}  |  "
        f"{scenario['raw_waypoints_count']} raw geometric waypoints  |  "
        f"vel_scale={scenario['vel_scale']}, acc_scale={scenario['acc_scale']}",
        ha="center",
        fontsize=8.8,
        color="#444444",
    )

    handles, labels = axes[0].get_legend_handles_labels()
    # Add the limit label once from axes[2] note
    fig.legend(
        handles,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.90),
        ncol=2,
        fontsize=8.0,
        frameon=True,
        facecolor="#fafafa",
        edgecolor="#dddddd",
    )

    fig.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"Wrote {out_path}")


def plot_plan4_smoothing(scenario, meta, out_path, title, series):
    """Focused 4-curve before/after plot on Plan 4 (panda_joint7)."""
    joints = meta["joints"]
    limits = meta["joint_limits"]
    j_idx = joints.index("panda_joint7") if "panda_joint7" in joints else pick_joint_for_plot(scenario, joints, limits)
    jname = joints[j_idx]
    vmax = limits[jname]["max_velocity"] * scenario["vel_scale"]
    amax = limits[jname]["max_acceleration"] * scenario["acc_scale"]
    jmax = limits[jname]["max_jerk"] or 300.0
    methods_by_name = {m["name"]: m for m in scenario["methods"] if m["success"]}

    fig, axes = plt.subplots(3, 1, figsize=(11.5, 9.6), sharex=True)
    fig.subplots_adjust(hspace=0.18, top=0.75, bottom=0.07, left=0.09, right=0.97)

    max_abs_acc = amax
    max_abs_jerk = jmax

    for name, custom_label, color, ls, lw, alpha, zorder in series:
        if name not in methods_by_name:
            continue
        m = methods_by_name[name]
        t = np.asarray(m["t"], dtype=float)
        qd = np.asarray(m["qd"], dtype=float)[:, j_idx]
        qdd = np.asarray(m["qdd"], dtype=float)[:, j_idx]
        qddd = np.asarray(m["qddd_fd"], dtype=float)[:, j_idx]
        max_abs_acc = max(max_abs_acc, float(np.max(np.abs(qdd))))
        if len(t) > 1:
            max_abs_jerk = max(max_abs_jerk, float(np.max(np.abs(qddd[1:]))))
        lbl = (
            f"{custom_label}  "
            f"(T={m['duration_s']:.2f}s, "
            f"a_max={np.max(np.abs(qdd))/amax*100:.0f}%, "
            f"j_max={np.max(np.abs(qddd[1:]))/jmax*100:.0f}%, "
            f"rms_j={m['rms_jerk_fd']:.1f})"
        )
        kw = dict(label=lbl, color=color, linestyle=ls, linewidth=lw, alpha=alpha, zorder=zorder)
        axes[0].plot(t, qd, **kw)
        axes[1].plot(t, qdd, **kw)
        if len(t) > 1:
            axes[2].plot(t[1:], qddd[1:], **kw)

    for ax, lim, label in (
        (axes[0], vmax, f"Limit (+/-{vmax:.3g} rad/s)"),
        (axes[1], amax, f"Limit (+/-{amax:.3g} rad/s^2)"),
        (axes[2], jmax, f"Limit (+/-{jmax:.0f} rad/s^3)"),
    ):
        ax.axhline(lim, color="#b00020", linestyle=":", linewidth=1.2, zorder=1)
        ax.axhline(-lim, color="#b00020", linestyle=":", linewidth=1.2, zorder=1, label=label)
        ax.grid(True, alpha=0.25, linewidth=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    axes[0].set_ylabel("Velocity\n(rad/s)", fontsize=10)
    axes[1].set_ylabel("Reported Accel\n(rad/s^2)", fontsize=10)
    axes[2].set_ylabel("FD Jerk dqdd/dt\n(rad/s^3)", fontsize=10)
    axes[2].set_xlabel("Time (s)", fontsize=10)

    if max_abs_acc > 3.0 * amax:
        axes[1].set_yscale("symlog", linthresh=amax, linscale=1.0)
        axes[1].set_ylabel("Reported Accel\n(rad/s^2, symlog)", fontsize=10)
    if max_abs_jerk > 2.5 * jmax:
        axes[2].set_yscale("symlog", linthresh=jmax, linscale=1.0)
        axes[2].set_ylabel("FD Jerk dqdd/dt\n(rad/s^3, symlog)", fontsize=10)

    fig.suptitle(f"{title} — {jname}", fontsize=13, fontweight="bold", y=0.97)
    fig.text(
        0.5,
        0.925,
        f"Source: move_group_interface_tutorial.cpp (Plan 4)  |  "
        f"{scenario['raw_waypoints_count']} raw waypoints  |  "
        f"0.01 rad total per-joint deviation budget",
        ha="center",
        fontsize=8.4,
        color="#444444",
    )
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.912),
        ncol=1,
        fontsize=8.1,
        frameon=True,
        facecolor="#fafafa",
        edgecolor="#dddddd",
    )
    fig.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"Wrote {out_path}")


def plot_summary(data, out_path):
    scenarios = data["scenarios"]
    n_sc = len(scenarios)
    n_m = len(SUMMARY_ORDER)

    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.2))
    fig.subplots_adjust(hspace=0.36, wspace=0.22, top=0.79, bottom=0.10, left=0.07, right=0.97)

    sc_short = {
        "plan6_ompl_obstacle": "Plan 6: OMPL\n(scale=1.0)",
        "plan6_ompl_scaled_05": "Plan 6: OMPL\n(scale=0.5)",
        "plan4_cartesian_triangle": "Plan 4: Cartesian\nTriangle",
        "ompl_pillar_avoidance": "OMPL Pillar\nAvoidance",
        "issue2600_reversal": "180-deg Reversal\n(cf. #2600)",
    }
    x = np.arange(n_sc)
    width = 0.13

    panels = [
        (axes[0, 0], "max_acc_ratio_fd", 100.0, "Peak Realized Accel (dqd/dt, % of limit)", "auto", 100.0),
        (axes[0, 1], "max_jerk_ratio_fd", 100.0, "Peak Realized Jerk (dqdd/dt, % of 300 rad/s^3)", True, 100.0),
        (axes[1, 0], "duration_s", 1.0, "Trajectory Duration (s)", False, None),
        (axes[1, 1], "max_joint_path_dev_rad", 1.0, "Max Joint-Space Path Deviation (rad)", True, None),
    ]

    for ax, key, scale, title, use_log_mode, ref_line in panels:
        all_vals = []
        for mname in SUMMARY_ORDER:
            for sc in scenarios:
                found = next((m for m in sc["methods"] if m["name"] == mname and m["success"]), None)
                if found:
                    all_vals.append(found[key] * scale)
        max_finite = max(all_vals) if all_vals else 100.0
        use_log = (max_finite > 300.0) if use_log_mode == "auto" else bool(use_log_mode)
        for mi, mname in enumerate(SUMMARY_ORDER):
            st = STYLE[mname]
            vals = []
            for sc in scenarios:
                found = next((m for m in sc["methods"] if m["name"] == mname and m["success"]), None)
                vals.append(found[key] * scale if found else np.nan)
            offset = (mi - (n_m - 1) / 2.0) * width
            bars = ax.bar(
                x + offset,
                vals,
                width=width * 0.92,
                color=st["color"],
                label=st["label"],
                edgecolor="white",
                linewidth=0.4,
                zorder=3,
            )
            if key == "max_acc_ratio_fd":
                for b, v in zip(bars, vals):
                    if np.isfinite(v) and v > 105:
                        y_txt = v * 1.08 if use_log else v + 2.0
                        ax.text(
                            b.get_x() + b.get_width() / 2.0,
                            y_txt,
                            f"{v:.0f}%",
                            ha="center",
                            va="bottom",
                            fontsize=6.2,
                            color="#b00020",
                            fontweight="bold",
                            rotation=90,
                        )
        # Mark missing bars explicitly as FAIL (e.g. TOTG rejecting 180-deg reversals).
        for si, sc in enumerate(scenarios):
            failed_totg = all(
                not next((m for m in sc["methods"] if m["name"] == mn), {"success": False})["success"]
                for mn in SUMMARY_ORDER[:4]
            )
            if failed_totg:
                y_pos = 1e-4 if key == "max_joint_path_dev_rad" else (
                    5.0 if key == "max_jerk_ratio_fd" else (
                        (120.0 if use_log else 108.0) if key == "max_acc_ratio_fd" else 0.15
                    )
                )
                ax.text(
                    si - 0.13,
                    y_pos,
                    "TOTG\nFAIL",
                    ha="center",
                    va="bottom",
                    fontsize=6.5,
                    color="#b00020",
                    fontweight="bold",
                    alpha=0.9,
                )
        if key == "max_acc_ratio_fd":
            if use_log:
                ax.set_ylim(50, max_finite * 3.2)
            else:
                ax.set_ylim(0, max(145.0, max_finite * 1.22))
        if key == "max_joint_path_dev_rad":
            ax.set_ylim(1e-5, 2.5e-1)
            ax.axhline(0.1, color="#555555", linestyle="--", linewidth=1.0, zorder=4)
            ax.text(
                n_sc - 0.45,
                0.115,
                "0.1 rad tol",
                color="#555555",
                fontsize=7.3,
                ha="right",
                va="bottom",
            )
            for si, sc in enumerate(scenarios):
                if sc.get("max_raw_chord_dev_rad", 0.0) < 1e-4 or sc["id"] == "issue2600_reversal":
                    ax.text(
                        si + (0.2 if sc["id"] == "issue2600_reversal" else 0.0),
                        1.4e-5,
                        "~0\n(collinear)",
                        ha="center",
                        va="bottom",
                        fontsize=6.2,
                        color="#555555",
                    )
        if ref_line is not None:
            ax.axhline(ref_line, color="#b00020", linestyle="--", linewidth=1.2, zorder=4)
            ax.text(
                n_sc - 0.45,
                ref_line * (1.10 if use_log else 1.0) + (0 if use_log else 2.5),
                "100% limit",
                color="#b00020",
                fontsize=7.5,
                ha="right",
                va="bottom",
            )
        if use_log:
            ax.set_yscale("log")
        ax.set_xticks(x)
        ax.set_xticklabels([sc_short.get(sc["id"], sc["id"]) for sc in scenarios], fontsize=8.5)
        ax.set_title(title, fontsize=10.5, fontweight="bold", pad=8)
        ax.grid(True, axis="y", alpha=0.28, linewidth=0.7, zorder=0)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    fig.suptitle(
        "MoveIt 2 Default Tolerance (0.1 rad): TOTG vs TOTG+Ruckig vs vegam (Panda)",
        fontsize=13.2,
        fontweight="bold",
        y=0.96,
    )
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.915),
        ncol=3,
        fontsize=8.2,
        frameon=True,
        facecolor="#fafafa",
        edgecolor="#dddddd",
    )

    fig.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"Wrote {out_path}")


def main():
    json_path = sys.argv[1] if len(sys.argv) > 1 else "/out/results.json"
    out_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(json_path)
    os.makedirs(out_dir, exist_ok=True)

    with open(json_path) as f:
        data = json.load(f)

    write_summary_md(data, os.path.join(out_dir, "summary.md"))

    sc_by_id = {sc["id"]: sc for sc in data["scenarios"]}
    if "plan6_ompl_obstacle" in sc_by_id:
        plot_scenario_profiles(
            sc_by_id["plan6_ompl_obstacle"],
            data["metadata"],
            os.path.join(out_dir, "plan6_ompl_profiles.png"),
            order=PLAN6_ORDER,
        )
    if "plan4_cartesian_triangle" in sc_by_id:
        p4 = sc_by_id["plan4_cartesian_triangle"]
        plot_scenario_profiles(
            p4,
            data["metadata"],
            os.path.join(out_dir, "plan4_cartesian_profiles.png"),
            order=PLAN4_ORDER,
        )
        plot_plan4_smoothing(
            p4,
            data["metadata"],
            os.path.join(out_dir, "plan4_smoothing_toppra3.png"),
            "Plan 4 Cartesian Triangle: vegam TOPPRA3 Before vs After Smoothing (0.01 rad)",
            [
                ("totg_tight", "TOTG (tol=0.01, dt=0.004)", "#0072B2", "--", 1.5, 0.9, 3),
                ("vegam_toppra3_tight_raw", "vegam TOPPRA3 — blended (col=1e-6) [before]", "#999999", "-", 1.3, 0.85, 2),
                ("vegam_toppra3_tight_col", "vegam TOPPRA3 — blended (col=0.005)", "#1B7837", "-.", 1.7, 0.95, 5),
                ("vegam_toppra3_tight_smooth", "vegam TOPPRA3 — blended + smoothPath (0.005+0.005)", "#009E73", "-", 2.3, 1.0, 6),
            ],
        )
        plot_plan4_smoothing(
            p4,
            data["metadata"],
            os.path.join(out_dir, "plan4_smoothing_toppra.png"),
            "Plan 4 Cartesian Triangle: vegam TOPPRA (2nd-order) Before vs After Smoothing (0.01 rad)",
            [
                ("totg_tight", "TOTG (tol=0.01, dt=0.004)", "#0072B2", "--", 1.5, 0.9, 3),
                ("vegam_toppra_tight_raw", "vegam TOPPRA — blended (col=1e-6) [before]", "#E899B8", "-", 1.2, 0.85, 2),
                ("vegam_toppra_tight_col", "vegam TOPPRA — blended (col=0.005)", "#7B3294", "-.", 1.7, 0.9, 5),
                ("vegam_toppra_tight_smooth", "vegam TOPPRA — blended + smoothPath (0.005+0.005)", "#9E0142", "-", 2.2, 1.0, 6),
            ],
        )
    if "ompl_pillar_avoidance" in sc_by_id:
        plot_scenario_profiles(
            sc_by_id["ompl_pillar_avoidance"],
            data["metadata"],
            os.path.join(out_dir, "ompl_pillar_profiles.png"),
            order=PILLAR_ORDER,
        )
    plot_summary(data, os.path.join(out_dir, "summary_comparison.png"))


if __name__ == "__main__":
    main()
