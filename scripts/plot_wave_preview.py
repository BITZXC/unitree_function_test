#!/usr/bin/env python3
"""Validate and plot remote_control --preview-wave output."""

import argparse
import csv
import hashlib
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


CONTROL_DT = 0.02
TIMESTAMP_TOLERANCE = 0.001
RESET_MAX_SPEED_RAD_S = 0.5
ARM_JOINTS = (
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
)
JOINT_LABELS_EN = (
    "Shoulder pitch",
    "Shoulder roll",
    "Shoulder yaw",
    "Elbow",
    "Wrist roll",
    "Wrist pitch",
    "Wrist yaw",
)
JOINT_LABELS_ZH = ("肩 Pitch", "肩 Roll", "肩 Yaw", "肘", "腕 Roll", "腕 Pitch", "腕 Yaw")
GROUP_LABELS_EN = ("Left arm", "Right arm", "Waist")
GROUP_LABELS_ZH = ("左臂", "右臂", "腰部")
PHASE_LABELS_EN = ("Reset", "Playback", "Return")
PHASE_LABELS_ZH = ("复位", "播放", "回位")


def read_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as csv_file:
        reader = csv.DictReader(csv_file)
        if not reader.fieldnames:
            raise ValueError(f"Missing CSV header: {path}")
        rows = list(reader)
    if not rows:
        raise ValueError(f"CSV contains no samples: {path}")
    return reader.fieldnames, rows


def values(rows, field, path):
    try:
        result = np.asarray([float(row[field]) for row in rows], dtype=float)
    except (KeyError, ValueError) as error:
        raise ValueError(f"Invalid or missing column {field!r} in {path}") from error
    if not np.isfinite(result).all():
        raise ValueError(f"Non-finite values in column {field!r} in {path}")
    return result


def matrix(rows, fields, path):
    return np.column_stack([values(rows, field, path) for field in fields])


def transition_steps(degrees):
    distance_rad = math.radians(float(np.max(np.abs(degrees))))
    duration = max(2.0, 1.875 * distance_rad / RESET_MAX_SPEED_RAD_S)
    return math.ceil(duration / CONTROL_DT)


def cjk_font_available():
    for family in (
        "Noto Sans CJK SC",
        "Noto Sans CJK JP",
        "Microsoft YaHei",
        "WenQuanYi Zen Hei",
        "Droid Sans Fallback",
    ):
        try:
            font_path = font_manager.findfont(family, fallback_to_default=False)
        except ValueError:
            continue
        charmap = font_manager.ft2font.FT2Font(font_path).get_charmap()
        if ord("A") not in charmap or ord("左") not in charmap:
            continue
        font_manager.fontManager.addfont(font_path)
        font = font_manager.FontProperties(fname=font_path).get_name()
        plt.rcParams["font.family"] = font
        plt.rcParams["axes.unicode_minus"] = False
        return True
    return False


def validate_preview(directory, source_fields, source_rows):
    angle_candidates = sorted(directory.glob("wave_target_angles_*.csv"))
    if len(angle_candidates) != 1:
        raise ValueError(f"Expected one wave_target_angles_*.csv in {directory}, found {len(angle_candidates)}")
    angle_path = angle_candidates[0]
    stamp = angle_path.stem[len("wave_target_angles_") :]
    speed_path = directory / f"wave_target_angular_velocity_{stamp}.csv"
    if not speed_path.is_file():
        raise ValueError(f"Missing matching angular-velocity CSV: {speed_path}")

    angle_fields, angle_rows = read_csv(angle_path)
    speed_fields, speed_rows = read_csv(speed_path)
    if len(angle_rows) != len(speed_rows):
        raise ValueError("Angle and angular-velocity CSVs have different sample counts")

    joint_angle_fields = tuple(f"{joint}_deg" for joint in ARM_JOINTS)
    joint_speed_fields = tuple(f"{joint}_deg_s" for joint in ARM_JOINTS)
    required_source_fields = tuple(f"{joint}_deg" for joint in ARM_JOINTS)
    for field in ("time_s", *required_source_fields):
        if field not in source_fields:
            raise ValueError(f"Missing source trajectory column: {field}")
    for field in ("time_s", *joint_angle_fields):
        if field not in angle_fields:
            raise ValueError(f"Missing preview angle column: {field}")
    for field in ("time_s", *joint_speed_fields):
        if field not in speed_fields:
            raise ValueError(f"Missing preview velocity column: {field}")

    source_time = values(source_rows, "time_s", "trajectory.csv")
    expected_source_time = np.arange(len(source_rows), dtype=float) * CONTROL_DT
    if abs(source_time[0]) > 1e-6 or not np.allclose(
        source_time, expected_source_time, atol=TIMESTAMP_TOLERANCE, rtol=0
    ):
        raise ValueError("Source time_s must start at zero and stay within 1 ms of a 20 ms grid")
    source_positions = matrix(source_rows, required_source_fields, "trajectory.csv")

    angle_time = values(angle_rows, "time_s", angle_path)
    speed_time = values(speed_rows, "time_s", speed_path)
    expected_preview_time = np.arange(len(angle_rows), dtype=float) * CONTROL_DT
    if not np.allclose(angle_time, expected_preview_time, atol=1e-6, rtol=0):
        raise ValueError("Preview timestamps must advance in 20 ms steps")
    if not np.array_equal(angle_time, speed_time):
        raise ValueError("Angle and angular-velocity timestamps do not match")
    positions = matrix(angle_rows, joint_angle_fields, angle_path)
    velocities = matrix(speed_rows, joint_speed_fields, speed_path)

    reset_steps = transition_steps(source_positions[0])
    playback_end_index = reset_steps + len(source_positions) - 1
    return_steps = transition_steps(source_positions[-1] - source_positions[0])
    expected_sample_count = playback_end_index + return_steps + 1
    if len(angle_rows) != expected_sample_count:
        raise ValueError(
            f"Preview sample count {len(angle_rows)} does not match expected {expected_sample_count}"
        )

    expected_playback = source_positions
    actual_playback = positions[reset_steps : playback_end_index + 1]
    if not np.allclose(actual_playback, expected_playback, atol=1e-5, rtol=0):
        raise ValueError("Preview playback angles differ from the source trajectory")
    expected_velocities = (positions[2:] - positions[:-2]) / (2 * CONTROL_DT)
    if not np.allclose(velocities[1:-1], expected_velocities, atol=4e-4, rtol=0):
        raise ValueError("Preview angular velocities differ from 20 ms central differences")
    if not np.allclose(velocities[[0, -1]], 0, atol=1e-9, rtol=0):
        raise ValueError("Preview endpoint angular velocities must be zero")

    return {
        "stamp": stamp,
        "angle_path": angle_path,
        "speed_path": speed_path,
        "source_time": source_time,
        "source_positions": source_positions,
        "angle_time": angle_time,
        "positions": positions,
        "velocities": velocities,
        "joint_angle_fields": joint_angle_fields,
        "reset_steps": reset_steps,
        "playback_end_index": playback_end_index,
        "return_steps": return_steps,
    }


def create_plot(data, directory, language, kind):
    time = data["angle_time"]
    playback_start = time[data["reset_steps"]]
    playback_end = time[data["playback_end_index"]]
    phases = (
        (language["phases"][0], 0, playback_start, "#f1f3f5"),
        (language["phases"][1], playback_start, playback_end, "#f0f7fc"),
        (language["phases"][2], playback_end, time[-1], "#faf4ea"),
    )
    groups = (
        (language["groups"][0], range(0, 7), language["joints"]),
        (language["groups"][1], range(7, 14), language["joints"]),
        (language["groups"][2], range(14, 17), language["waist"]),
    )
    if kind == "angles":
        samples = data["positions"]
        unit = "deg"
        title = language["angle_title"]
        subtitle = language["offline"] + f" · 20 ms · {data['source_time'][-1]:.2f} s"
        file_suffix = "angles"
    else:
        samples = data["velocities"]
        unit = "deg/s"
        title = language["speed_title"]
        subtitle = language["offline"] + f" · 20 ms · {data['source_time'][-1]:.2f} s · {language['central_difference']}"
        file_suffix = "angular_velocity"

    colors = ("#0068a2", "#ae4219", "#128062", "#81378a", "#a46b00", "#c43463", "#344e5c")
    line_styles = ("-", "--", "-", "-", "-.", "--", ":")
    figure, axes = plt.subplots(
        3,
        1,
        figsize=(12, 8.3),
        sharex=True,
        gridspec_kw={"height_ratios": [1, 1, 0.8]},
    )
    figure.subplots_adjust(left=0.11, right=0.84, top=0.86, bottom=0.088, hspace=0.42)
    figure.suptitle(title, x=0.11, y=0.975, ha="left", fontsize=21)
    figure.text(0.11, 0.923, subtitle, color="#475569", fontsize=10)

    for axis, (group_name, joint_indices, joint_labels) in zip(axes, groups):
        for phase, start, end, background in phases:
            axis.axvspan(start, end, color=background, zorder=0)
            if axis is axes[0]:
                axis.text(
                    (start + end) / 2,
                    1.035,
                    phase,
                    transform=axis.get_xaxis_transform(),
                    ha="center",
                    va="bottom",
                    color="#475569",
                    fontsize=10,
                )
        for boundary in (playback_start, playback_end):
            axis.axvline(boundary, color="#6b7280", linestyle="--", linewidth=0.85, zorder=2)
        axis.axhline(0, color="#9ca3af", linewidth=0.7, zorder=1)
        for color, line_style, index, label in zip(colors, line_styles, joint_indices, joint_labels):
            axis.plot(time, samples[:, index], label=label, color=color, linestyle=line_style, linewidth=1.35)
        axis.set_ylabel(f"{group_name} ({unit})", labelpad=8)
        axis.grid(axis="y", color="#d6dde4", linewidth=0.55)
        axis.spines[["left", "bottom"]].set_color("#9ca3af")
        axis.legend(
            loc="center left",
            bbox_to_anchor=(1.015, 0.5),
            frameon=False,
            fontsize=10,
            handlelength=2.7,
        )
        axis.set_xlim(0, time[-1])

    axes[-1].set_xlabel(language["time_axis"])
    ticks = sorted(
        set([0, int(playback_start), int(playback_end), int(time[-1]), *range(5, int(time[-1]), 5)])
    )
    axes[-1].set_xticks(ticks)
    axes[-1].set_xticklabels([f"{tick:g}" for tick in ticks])
    output = directory / f"wave_target_{file_suffix}_{data['stamp']}.png"
    figure.savefig(output, dpi=170, facecolor="white")
    plt.close(figure)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_directory", type=Path)
    args = parser.parse_args()
    directory = args.result_directory.resolve()
    source_path = directory / "trajectory.csv"
    if not source_path.is_file():
        parser.error(f"{source_path} does not exist")

    source_fields, source_rows = read_csv(source_path)
    data = validate_preview(directory, source_fields, source_rows)
    if cjk_font_available():
        language = {
            "phases": PHASE_LABELS_ZH,
            "groups": GROUP_LABELS_ZH,
            "joints": JOINT_LABELS_ZH,
            "waist": ("腰 Yaw", "腰 Roll", "腰 Pitch"),
            "angle_title": "G1 关节角 · 轨迹",
            "speed_title": "G1 角速度 · 轨迹",
            "offline": "离线预览",
            "central_difference": "目标角中心差分",
            "time_axis": "时间 (s)",
        }
    else:
        language = {
            "phases": PHASE_LABELS_EN,
            "groups": GROUP_LABELS_EN,
            "joints": JOINT_LABELS_EN,
            "waist": ("Yaw", "Roll", "Pitch"),
            "angle_title": "G1 Joint Angles · Trajectory",
            "speed_title": "G1 Angular Velocities · Trajectory",
            "offline": "Offline preview",
            "central_difference": "target-angle central differences",
            "time_axis": "Time (s)",
        }

    angle_plot = create_plot(data, directory, language, "angles")
    speed_plot = create_plot(data, directory, language, "velocities")
    playback_start = data["angle_time"][data["reset_steps"]]
    playback_end = data["angle_time"][data["playback_end_index"]]
    peak_index = np.unravel_index(np.argmax(np.abs(data["velocities"])), data["velocities"].shape)
    peak_speed = data["velocities"][peak_index]
    peak_joint_field = data["joint_angle_fields"][peak_index[1]]
    peak_joint = peak_joint_field[: -len("_deg")]
    source_hash = hashlib.sha256(source_path.read_bytes()).hexdigest()
    summary = (
        "Trajectory offline test summary\n"
        f"Input snapshot: {source_path.name}\n"
        f"Input SHA-256: {source_hash}\n"
        f"Input samples: {len(data['source_time'])}\n"
        f"Input playback duration: {data['source_time'][-1]:.2f} s\n"
        f"Input sample period: {CONTROL_DT:.3f} s\n"
        f"Reset duration: {playback_start:.2f} s\n"
        f"Playback duration: {playback_end - playback_start:.2f} s\n"
        f"Return duration: {data['angle_time'][-1] - playback_end:.2f} s\n"
        f"Total preview duration: {data['angle_time'][-1]:.2f} s\n"
        f"Preview samples: {len(data['angle_time'])}\n"
        f"Peak absolute target speed: {abs(peak_speed):.6f} deg/s\n"
        f"Signed target speed at peak: {peak_speed:.6f} deg/s\n"
        f"Peak-speed joint: {peak_joint}\n"
        f"Peak-speed time: {data['angle_time'][peak_index[0]]:.2f} s\n"
        "Validation: source timestamps, playback angles and central-difference velocities passed\n"
        "Execution: offline preview, no robot connection\n"
    )
    summary_path = directory / "test_summary.txt"
    summary_path.write_text(summary, encoding="utf-8")
    print(summary, end="")
    print(f"Angle plot: {angle_plot}")
    print(f"Velocity plot: {speed_plot}")
    print(f"Summary: {summary_path}")


if __name__ == "__main__":
    main()
