"""Static, exportable plots for the motion-dependent localization experiment."""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot(output, frames, measurements, pairs, events, origin_ns):
    tf_color, gazebo_color = "#3b5ea7", "#c25530"
    phase_colors = {"slow_rotation": "#d8e6f6", "normal_rotation": "#c3d8ef",
                    "slow_translation": "#f6e1b6", "return_navigation": "#d5e8d4"}
    times = [row["time_s"] for row in frames]
    sample_times = [row["time_s"] for row in measurements]
    fig, axes = plt.subplots(4, 1, figsize=(13, 9), sharex=True, layout="constrained")
    for event in events:
        if event["phase"] in phase_colors:
            interval = [(event[key] - origin_ns) / 1e9 for key in ("begin_ns", "end_ns")]
            for axis in axes:
                axis.axvspan(*interval, color=phase_colors[event["phase"]], alpha=.5, linewidth=0)
    axes[0].plot(times, [r["linear_m_s"] for r in frames], color=tf_color, label="Linear speed")
    axes[0].plot(times, [r["angular_rad_s"] for r in frames], color=gazebo_color, label="Angular velocity")
    axes[0].set_ylabel("m/s or rad/s")
    axes[0].legend(loc="upper right", ncol=2)
    axes[1].plot(times, [r["camera_xy_m"] for r in frames], color=tf_color, label="Camera XY")
    angle_axis = axes[1].twinx()
    angle_axis.plot(times, [r["camera_rotation_deg"] for r in frames], color=gazebo_color,
                    label="Camera rotation")
    axes[1].set_ylabel("Camera XY (m)", color=tf_color)
    angle_axis.set_ylabel("Camera rotation (°)", color=gazebo_color)
    for ax, key, title in zip(axes[2:], ("radial_m", "transverse_m"),
                              ("Radial error (m)", "Transverse error (m)")):
        for mode, color in (("TF", tf_color), ("Gazebo", gazebo_color)):
            ax.scatter(sample_times, [r[mode][key] for r in measurements],
                       s=8, alpha=.58, color=color, label=mode)
        ax.axhline(0, color="#222222", lw=.7)
        ax.set_ylabel(title)
    axes[2].axhline(1., color="#222222", linewidth=1, linestyle="--", label="Historical outward bias")
    axes[2].legend(loc="upper right", ncol=3)
    axes[-1].set_xlabel("Simulated seconds since the first recorded frame")
    fig.suptitle("Motion and localization over the diagnostic trial")
    fig.savefig(output / "timeline.png", dpi=170)
    plt.close(fig)

    if not measurements:
        return
    phases = [mode for mode in ("stationary", "rotation", "translation")
              if any(r["motion"] == mode for r in measurements)]
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.3), layout="constrained")
    for ax, key, title in zip(axes, ("radial_m", "transverse_m", "xy_error_m"),
                              ("Radial error", "Transverse error", "XY error")):
        for mode, color, offset in (("TF", tf_color, -.16), ("Gazebo", gazebo_color, .16)):
            samples = [[r[mode][key] for r in measurements if r["motion"] == phase] for phase in phases]
            plot_result = ax.boxplot(samples, positions=np.arange(len(phases)) + offset,
                                     widths=.26, patch_artist=True, manage_ticks=False,
                                     medianprops={"color": "white"}, showfliers=True)
            for box in plot_result["boxes"]:
                box.set_facecolor(color)
            ax.scatter([], [], color=color, label=mode)
        ax.set_xticks(range(len(phases)), [
            f"{p}\n(n={sum(r['motion'] == p for r in measurements)})" for p in phases])
        ax.set_ylabel("Metres")
        ax.set_title(title)
    axes[0].legend()
    fig.suptitle("Projection errors grouped by measured robot motion")
    fig.savefig(output / "phase-errors.png", dpi=170)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(10, 8), layout="constrained")
    for ax, (key, label) in zip(axes.flat, (("linear_m_s", "Linear speed (m/s)"),
                                           ("angular_rad_s", "|Angular velocity| (rad/s)"),
                                           ("viewing_range_m", "True planar range (m)"),
                                           ("camera_xy_m", "Camera XY discrepancy (m)"))):
        valid = [r for r in measurements if r[key] is not None]
        x = [abs(r[key]) for r in valid]
        for mode, color in (("TF", tf_color), ("Gazebo", gazebo_color)):
            y = [r[mode]["radial_m"] for r in valid]
            correlation = np.corrcoef(x, y)[0, 1] if len(x) > 1 and np.std(x) and np.std(y) else np.nan
            legend = f"{mode} (r={correlation:+.2f})"
            ax.scatter(x, y, color=color, s=10, alpha=.45, label=legend)
        ax.axhline(0, color="#222222", linewidth=.7)
        ax.set_xlabel(label)
        ax.set_ylabel("Radial error (m)")
        ax.legend(loc="best")
    fig.suptitle("Radial error versus motion, viewing range and pose discrepancy")
    fig.savefig(output / "error-relationships.png", dpi=170)
    plt.close(fig)

    if pairs:
        fig, axes = plt.subplots(1, 2, figsize=(10, 4.3), layout="constrained")
        for mode, color in (("TF", tf_color), ("Gazebo", gazebo_color)):
            common = [r[mode]["common_xy_m"] for r in pairs]
            axes[0].scatter(*np.asarray(common).T, s=13, color=color, alpha=.55, label=mode)
            axes[1].scatter([r["time_s"] for r in pairs],
                            [r[mode]["common_norm_m"] for r in pairs],
                            s=13, color=color, alpha=.55, label=mode)
        axes[0].set(xlabel="Common X error (m)", ylabel="Common Y error (m)", aspect="equal")
        axes[1].set(xlabel="Simulated seconds", ylabel="Common displacement (m)")
        axes[0].legend()
        fig.suptitle("Common displacement when both people were measured in one frame")
        fig.savefig(output / "common-displacement.png", dpi=170)
        plt.close(fig)
