#!/usr/bin/env python3
"""Patch Panther Nav2 to rotate before driving and bound reverse motion.

The script intentionally edits the deployed vendor files in place only after
the caller confirms with --apply. Dry-run is the default.
"""

import argparse
import re
import shutil
from pathlib import Path


ROTATION_SHIM = "nav2_rotation_shim_controller::RotationShimController"
MPPI_CONTROLLER = "nav2_mppi_controller::MPPIController"
FOLLOW_PATH_VX_MIN = "-0.10"
PREFER_FORWARD_CRITIC = "PreferForwardCritic"
LATTICE_PLANNER = "GridBased_SmacPlannerLattice"
STRAIGHT_LINE_PLANNER = "GridBased_StraightLinePlanner"
DEFAULT_PLANNER_2D = "GridBased_SmacPlanner2D_Planner"
POSITION_PLANNER_COST_MULTIPLIER = "4.0"
PATH_ALIGN_COST_WEIGHT = "15.0"
PATH_ALIGN_OFFSET = "15"
GOAL_XY_TOLERANCE = "0.15"

ROTATION_SETTINGS = (
    ("primary_controller", f'"{MPPI_CONTROLLER}"'),
    ("rotate_to_goal_heading", "false"),
    ("angular_dist_threshold", "0.02"),
    ("angular_disengage_threshold", "0.02"),
    ("forward_sampling_distance", "0.15"),
    ("rotate_to_heading_angular_vel", "0.8"),
    ("max_angular_accel", "2.0"),
    ("simulate_ahead_time", "1.0"),
)

LATERAL_SETTINGS = (
    ("vy_max", "0.15"),
    ("vy_min", "-0.15"),
    ("vy_std", "0.02"),
    ("ay_max", "0.3"),
    ("ay_min", "-0.3"),
)

ROBOT_RADIUS = "0.395"
INFLATION_RADIUS = "0.47"
CLEARANCE_LAYER = "clearance_layer"
CLEARANCE_INFLATION_RADIUS = "0.90"
CLEARANCE_COST_SCALING_FACTOR = "1.5"
LOCAL_FOOTPRINT = "[ [0.225, 0.325], [0.225, -0.325], [-0.225, -0.325], [-0.225, 0.325] ]"
GLOBAL_FOOTPRINT = "[]"


def _indent(line):
    return len(line) - len(line.lstrip(" "))


def _value_line(key, value, indent=6):
    return " " * indent + f"{key}: {value}\n"


def _find_controller_follow_path(lines):
    controller_start = None
    follow_start = None
    for index, line in enumerate(lines):
        stripped = line.strip()
        if not stripped:
            continue
        if _indent(line) == 0 and stripped == "controller_server:":
            controller_start = index
            continue
        if controller_start is None:
            continue
        if _indent(line) <= 0 and index > controller_start:
            break
        if _indent(line) == 4 and stripped == "FollowPath:":
            follow_start = index
            break
    if controller_start is None:
        raise ValueError("controller_server section was not found")
    if follow_start is None:
        raise ValueError("controller_server FollowPath section was not found")

    follow_end = len(lines)
    for index in range(follow_start + 1, len(lines)):
        line = lines[index]
        if line.strip() and _indent(line) <= 4:
            follow_end = index
            break
    return follow_start, follow_end


def _find_section(lines, header, indent, start=0, end=None):
    """Find a YAML block by header text and exact indentation."""
    if end is None:
        end = len(lines)
    section_start = next(
        (index for index in range(start, end)
         if _indent(lines[index]) == indent
         and lines[index].strip() == header),
        None,
    )
    if section_start is None:
        raise ValueError(f"{header} section was not found")
    section_end = end
    for index in range(section_start + 1, end):
        if lines[index].strip() and _indent(lines[index]) <= indent:
            section_end = index
            break
    return section_start, section_end


def _set_direct_parameter(lines, section_start, section_end, key, value,
                          indent):
    """Set or insert a direct child parameter in a YAML section."""
    existing = next(
        (index for index in range(section_start + 1, section_end)
         if _indent(lines[index]) == indent
         and lines[index].strip().startswith(f"{key}:")),
        None,
    )
    if existing is not None:
        lines[existing] = _value_line(key, value, indent)
    else:
        lines.insert(section_start + 1, _value_line(key, value, indent))


def _set_nested_parameter(lines, sections, key, value):
    """Set one parameter under an indentation-qualified section path."""
    start, end = 0, len(lines)
    for indent, header in sections:
        start, end = _find_section(lines, header, indent, start, end)
    _set_direct_parameter(lines, start, end, key, value, sections[-1][0] + 2)


def _ensure_nested_section(lines, sections, header, indent):
    """Return an existing nested section or append one inside its parent."""
    target_header = header if header.endswith(":") else f"{header}:"
    start, end = 0, len(lines)
    for section_indent, parent_header in sections:
        start, end = _find_section(
            lines, parent_header, section_indent, start, end)
    existing = next(
        (index for index in range(start + 1, end)
         if _indent(lines[index]) == indent
         and lines[index].strip() == target_header),
        None,
    )
    if existing is not None:
        return _find_section(lines, target_header, indent, start, end)
    lines.insert(end, " " * indent + f"{target_header}\n")
    return end, end + 1


def _ensure_global_costmap_plugin(lines, plugin_name):
    """Append one layer name to global_costmap.ros__parameters.plugins."""
    sections = (
        (0, "global_costmap:"),
        (2, "global_costmap:"),
        (4, "ros__parameters:"),
    )
    start, end = 0, len(lines)
    for section_indent, header in sections:
        start, end = _find_section(lines, header, section_indent, start, end)
    plugins_index = next(
        (index for index in range(start + 1, end)
         if _indent(lines[index]) == 6
         and lines[index].strip().startswith("plugins:")),
        None,
    )
    names = []
    if plugins_index is not None:
        names = re.findall(r'"([^"]+)"', lines[plugins_index])
    if plugin_name not in names:
        names.append(plugin_name)
    value = "[" + ", ".join(f'"{name}"' for name in names) + "]"
    if plugins_index is None:
        _set_direct_parameter(lines, start, end, "plugins", value, 6)
    else:
        lines[plugins_index] = _value_line("plugins", value, 6)


def patch_params(text):
    """Return params text with path-first rotation and bounded reverse speed."""
    text, footprint_count = re.subn(
        r'(?m)^([ \t]*)#?[ \t]*footprint:[ \t]*[^\r\n]*',
        rf'\g<1>footprint: "{LOCAL_FOOTPRINT}"',
        text,
    )
    if footprint_count < 2:
        raise ValueError("local and global footprint entries were not found")

    text, robot_count = re.subn(
        r'(?m)^([ \t]*)robot_radius:[ \t]*[^\r\n]*',
        rf'\g<1>robot_radius: {ROBOT_RADIUS}',
        text,
    )
    if robot_count == 0:
        raise ValueError("no robot_radius entries were found")

    text, inflation_count = re.subn(
        r'(?m)^([ \t]*)inflation_radius:[ \t]*[^\r\n]*',
        rf'\g<1>inflation_radius: {INFLATION_RADIUS}',
        text,
    )
    if inflation_count == 0:
        raise ValueError("no inflation_radius entries were found")

    lines = text.splitlines(keepends=True)
    planner_line = next(
        (index for index, line in enumerate(lines)
         if _indent(line) == 4 and line.strip().startswith("planner_plugins:")),
        None,
    )
    if planner_line is not None:
        planner_text = lines[planner_line]
        names = re.findall(r'"([^"]+)"', planner_text)
        names = [
            name for name in names
            if name not in (LATTICE_PLANNER, STRAIGHT_LINE_PLANNER)
        ]
        if DEFAULT_PLANNER_2D not in names:
            names.insert(0, DEFAULT_PLANNER_2D)
        lines[planner_line] = (
            f'{lines[planner_line][:4]}planner_plugins: ['
            + ", ".join(f'"{name}"' for name in names)
            + "]\n"
        )

    lattice_start = next(
        (index for index, line in enumerate(lines)
         if _indent(line) == 4
         and line.strip() == f"{LATTICE_PLANNER}:"),
        None,
    )
    if lattice_start is not None:
        lattice_end = next(
            (index for index in range(lattice_start + 1, len(lines))
             if lines[index].strip() and _indent(lines[index]) <= 4),
            len(lines),
        )
        _set_direct_parameter(
            lines,
            lattice_start,
            lattice_end,
            "allow_unknown",
            "false",
            6,
        )

    path_2d_start = next(
        (index for index, line in enumerate(lines)
         if _indent(line) == 4
         and line.strip() == f"{DEFAULT_PLANNER_2D}:"),
        None,
    )
    if path_2d_start is not None:
        path_2d_end = len(lines)
        for index in range(path_2d_start + 1, len(lines)):
            if lines[index].strip() and _indent(lines[index]) <= 4:
                path_2d_end = index
                break
        multiplier_index = next(
            (index for index in range(path_2d_start + 1, path_2d_end)
             if _indent(lines[index]) == 6
             and lines[index].strip().startswith("cost_travel_multiplier:")),
            None,
        )
        if multiplier_index is None:
            lines.insert(
                path_2d_start + 1,
                _value_line("cost_travel_multiplier",
                            POSITION_PLANNER_COST_MULTIPLIER, 6),
            )
        else:
            lines[multiplier_index] = _value_line(
                "cost_travel_multiplier",
                POSITION_PLANNER_COST_MULTIPLIER,
                6,
            )
        _set_direct_parameter(
            lines,
            path_2d_start,
            path_2d_end,
            "allow_unknown",
            "false",
            6,
        )

    _set_nested_parameter(
        lines,
        (
            (0, "global_costmap:"),
            (2, "global_costmap:"),
            (4, "ros__parameters:"),
        ),
        "footprint",
        f'"{GLOBAL_FOOTPRINT}"',
    )
    _set_nested_parameter(
        lines,
        (
            (0, "global_costmap:"),
            (2, "global_costmap:"),
            (4, "ros__parameters:"),
        ),
        "footprint_padding",
        "0.0",
    )
    _set_nested_parameter(
        lines,
        (
            (0, "local_costmap:"),
            (2, "local_costmap:"),
            (4, "ros__parameters:"),
        ),
        "footprint_padding",
        "0.0",
    )
    _set_nested_parameter(
        lines,
        (
            (0, "global_costmap:"),
            (2, "global_costmap:"),
            (4, "ros__parameters:"),
        ),
        "track_unknown_space",
        "true",
    )
    global_costmap_sections = (
        (0, "global_costmap:"),
        (2, "global_costmap:"),
        (4, "ros__parameters:"),
    )
    _ensure_global_costmap_plugin(lines, CLEARANCE_LAYER)
    _ensure_nested_section(
        lines, global_costmap_sections, CLEARANCE_LAYER, 6)
    clearance_sections = global_costmap_sections + (
        (6, f"{CLEARANCE_LAYER}:"),
    )
    for key, value in (
            ("plugin", '"nav2_costmap_2d::InflationLayer"'),
            ("enabled", "true"),
            ("inflation_radius", CLEARANCE_INFLATION_RADIUS),
            ("cost_scaling_factor", CLEARANCE_COST_SCALING_FACTOR),
            ("inflate_unknown", "false")):
        _set_nested_parameter(lines, clearance_sections, key, value)
    _set_nested_parameter(
        lines,
        (
            (0, "local_costmap:"),
            (2, "local_costmap:"),
            (4, "ros__parameters:"),
        ),
        "track_unknown_space",
        "true",
    )
    _set_nested_parameter(
        lines,
        (
            (0, "controller_server:"),
            (2, "ros__parameters:"),
            (4, "general_goal_checker:"),
        ),
        "xy_goal_tolerance",
        GOAL_XY_TOLERANCE,
    )

    follow_start, follow_end = _find_controller_follow_path(lines)
    follow = lines[follow_start:follow_end]

    plugin_index = next(
        (index for index, line in enumerate(follow)
         if _indent(line) == 6 and line.strip().startswith("plugin:")),
        None,
    )
    if plugin_index is None:
        raise ValueError("FollowPath.plugin was not found")
    follow[plugin_index] = _value_line("plugin", f'"{ROTATION_SHIM}"')

    insert_at = plugin_index + 1
    for key, value in ROTATION_SETTINGS:
        existing = next(
            (index for index, line in enumerate(follow)
             if _indent(line) == 6 and line.strip().startswith(f"{key}:")),
            None,
        )
        if existing is None:
            follow.insert(insert_at, _value_line(key, value))
            insert_at += 1
        else:
            follow[existing] = _value_line(key, value)

    critics_index = next(
        (index for index, line in enumerate(follow)
         if _indent(line) == 6 and line.strip().startswith("critics:")),
        None,
    )
    if critics_index is not None:
        critics_line = follow[critics_index]
        if PREFER_FORWARD_CRITIC not in critics_line:
            if '"TwirlingCritic"' in critics_line:
                critics_line = critics_line.replace(
                    '"TwirlingCritic"',
                    f'"{PREFER_FORWARD_CRITIC}", "TwirlingCritic"',
                )
            elif "]" in critics_line:
                critics_line = critics_line.replace(
                    "]",
                    f', "{PREFER_FORWARD_CRITIC}"]',
                    1,
                )
            follow[critics_index] = critics_line

        prefer_start = next(
            (index for index, line in enumerate(follow)
             if _indent(line) == 6
             and line.strip() == f"{PREFER_FORWARD_CRITIC}:"),
            None,
        )
        if prefer_start is None:
            twirling_start = next(
                (index for index, line in enumerate(follow)
                 if _indent(line) == 6 and line.strip() == "TwirlingCritic:"),
                None,
            )
            insert_at = twirling_start if twirling_start is not None else len(follow)
            follow[insert_at:insert_at] = [
                f"      {PREFER_FORWARD_CRITIC}:\n",
                "        enabled: true\n",
                "        cost_power: 1\n",
                "        cost_weight: 20.0\n",
                "        threshold_to_consider: 0.5\n",
            ]
        else:
            prefer_end = len(follow)
            for index in range(prefer_start + 1, len(follow)):
                if follow[index].strip() and _indent(follow[index]) <= 6:
                    prefer_end = index
                    break
            weight_index = next(
                (index for index in range(prefer_start + 1, prefer_end)
                 if _indent(follow[index]) == 8
                 and follow[index].strip().startswith("cost_weight:")),
                None,
            )
            if weight_index is None:
                follow.insert(prefer_start + 1, _value_line("cost_weight", "20.0", 8))
            else:
                follow[weight_index] = _value_line("cost_weight", "20.0", 8)

    vx_index = next(
        (index for index, line in enumerate(follow)
         if _indent(line) == 6 and line.strip().startswith("vx_min:")),
        None,
    )
    if vx_index is None:
        raise ValueError("FollowPath.vx_min was not found")
    follow[vx_index] = _value_line("vx_min", FOLLOW_PATH_VX_MIN)
    for key, value in LATERAL_SETTINGS:
        existing = next(
            (index for index, line in enumerate(follow)
             if _indent(line) == 6 and line.strip().startswith(f"{key}:")),
            None,
        )
        if existing is None:
            raise ValueError(f"FollowPath.{key} was not found")
        follow[existing] = _value_line(key, value)

    cost_start = next(
        (index for index, line in enumerate(follow)
         if _indent(line) == 6 and line.strip() == "CostCritic:"),
        None,
    )
    if cost_start is None:
        raise ValueError("FollowPath.CostCritic was not found")
    cost_end = len(follow)
    for index in range(cost_start + 1, len(follow)):
        line = follow[index]
        if line.strip() and _indent(line) <= 6:
            cost_end = index
            break
    footprint_index = next(
        (index for index in range(cost_start + 1, cost_end)
         if _indent(follow[index]) == 8
         and follow[index].strip().startswith("consider_footprint:")),
        None,
    )
    if footprint_index is None:
        raise ValueError("FollowPath.CostCritic.consider_footprint was not found")
    follow[footprint_index] = _value_line("consider_footprint", "true", 8)

    path_align_start = next(
        (index for index, line in enumerate(follow)
         if _indent(line) == 6 and line.strip() == "PathAlignCritic:"),
        None,
    )
    if path_align_start is not None:
        path_align_end = len(follow)
        for index in range(path_align_start + 1, len(follow)):
            if follow[index].strip() and _indent(follow[index]) <= 6:
                path_align_end = index
                break
        orientation_index = next(
            (index for index in range(path_align_start + 1, path_align_end)
             if _indent(follow[index]) == 8
             and follow[index].strip().startswith("use_path_orientations:")),
            None,
        )
        if orientation_index is None:
            follow.insert(
                path_align_start + 1,
                _value_line("use_path_orientations", "true", 8),
            )
        else:
            follow[orientation_index] = _value_line(
                "use_path_orientations", "true", 8)
        for key, value in (
                ("cost_weight", PATH_ALIGN_COST_WEIGHT),
                ("offset_from_furthest", PATH_ALIGN_OFFSET)):
            path_align_end = next(
                (index for index in range(path_align_start + 1, len(follow))
                 if follow[index].strip() and _indent(follow[index]) <= 6),
                len(follow),
            )
            parameter_index = next(
                (index for index in range(path_align_start + 1, path_align_end)
                 if _indent(follow[index]) == 8
                 and follow[index].strip().startswith(f"{key}:")),
                None,
            )
            if parameter_index is None:
                follow.insert(
                    path_align_start + 1,
                    _value_line(key, value, 8),
                )
            else:
                follow[parameter_index] = _value_line(key, value, 8)

    return "".join(lines[:follow_start] + follow + lines[follow_end:])


def patch_behavior_tree(text):
    """Remove reverse recovery and use one collision-checked 360-degree search."""
    patched, wrapped_count = re.subn(
        r'(?ms)^[ \t]*<Sequence name="BackUpRecoveryWithChineseLog">'
        r'.*?</Sequence>[ \t]*(?:\r?\n)?',
        "",
        text,
    )
    patched, standalone_count = re.subn(
        r"(?m)^[ \t]*<BackUp\b[^>]*/>[ \t]*(?:\r?\n)?",
        "",
        patched,
    )
    for name in (
        "SpinRecoveryWithChineseLog",
        "SpinSearchQuarter[^\"]*",
        "RecoverySpin360WithLog",
        "ClearingActionsWithChineseLog",
        "WaitRecoveryWithChineseLog",
    ):
        patched = re.sub(
            rf'(?ms)^[ \t]*<Sequence name="{name}">'
            r'.*?</Sequence>[ \t]*(?:\r?\n)?',
            "",
            patched,
        )

    patched, retry_count = re.subn(
        r'number_of_retries="[0-9]+" name="NavigateRecovery"',
        'number_of_retries="1" name="NavigateRecovery"',
        patched,
        count=1,
    )
    if retry_count != 1:
        raise ValueError("NavigateRecovery retry count was not found")

    round_robin = re.search(
        r'(?m)^(?P<indent>[ \t]*)<RoundRobin name="RecoveryActions">[ \t]*\r?\n',
        patched,
    )
    if round_robin is None:
        raise ValueError("RecoveryActions RoundRobin was not found")
    child_indent = round_robin.group("indent") + "  "
    recovery = (
        f'{child_indent}<Sequence name="RecoverySpin360WithLog">\n',
        f'{child_indent}  <UnixRecoveryLog message="Recovery search: clear '
        'costmaps, rotate 360 degrees in place, then retry planning" level="warn"/>\n',
        f'{child_indent}  <ClearEntireCostmap name="ClearLocalCostmap-360" '
        'service_name="local_costmap/clear_entirely_local_costmap"/>\n',
        f'{child_indent}  <ClearEntireCostmap name="ClearGlobalCostmap-360" '
        'service_name="global_costmap/clear_entirely_global_costmap"/>\n',
        f'{child_indent}  <Spin name="RecoverySpin360" '
        'spin_dist="6.283185"/>\n',
        f'{child_indent}  <Wait name="WaitAfterRecoverySpin" '
        'wait_duration="3"/>\n',
        f'{child_indent}  <UnixRecoveryLog message="Recovery spin complete: '
        'waiting 3 seconds before retrying path" level="info"/>\n',
        f'{child_indent}</Sequence>\n',
    )
    insert_at = round_robin.end()
    patched = patched[:insert_at] + "".join(recovery) + patched[insert_at:]
    if '<Spin name="RecoverySpin360"' not in patched:
        raise ValueError("360-degree recovery search was not installed")
    patched = patched.replace(
        f'default_planner="{LATTICE_PLANNER}"',
        f'default_planner="{DEFAULT_PLANNER_2D}"',
    )
    return patched, wrapped_count + standalone_count


def _backup(path, backup_dir):
    backup_dir.mkdir(parents=True, exist_ok=True)
    destination = backup_dir / path.name
    if destination.exists():
        raise FileExistsError(f"backup already exists: {destination}")
    shutil.copy2(path, destination)
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--params-file", required=True, type=Path)
    parser.add_argument("--behavior-tree", required=True, type=Path)
    parser.add_argument("--backup-dir", type=Path)
    parser.add_argument("--apply", action="store_true")
    args = parser.parse_args()

    params_text = args.params_file.read_text(encoding="utf-8")
    tree_text = args.behavior_tree.read_text(encoding="utf-8")
    patched_params = patch_params(params_text)
    patched_tree, removed_backups = patch_behavior_tree(tree_text)

    print(f"rotation_shim={ROTATION_SHIM}")
    print(f"default_position_planner={DEFAULT_PLANNER_2D}")
    print("position_planner_allow_unknown=false")
    print("track_unknown_space=true")
    print("rotate_to_goal_heading=false")
    print(f"prefer_forward_critic={PREFER_FORWARD_CRITIC}")
    print(f"follow_path_vx_min={FOLLOW_PATH_VX_MIN}")
    print(f"robot_radius={ROBOT_RADIUS}")
    print(f"inflation_radius={INFLATION_RADIUS}")
    print(
        f"global_clearance_layer={CLEARANCE_LAYER} "
        f"radius={CLEARANCE_INFLATION_RADIUS} "
        f"cost_scaling_factor={CLEARANCE_COST_SCALING_FACTOR}"
    )
    print(f"global_footprint={GLOBAL_FOOTPRINT} radius={ROBOT_RADIUS}")
    print(f"local_footprint={LOCAL_FOOTPRINT}")
    print(f"removed_backup_actions={removed_backups}")
    if not args.apply:
        print("dry-run: no files changed")
        return
    if args.backup_dir is None:
        raise SystemExit("--backup-dir is required with --apply")
    params_backup = _backup(args.params_file, args.backup_dir)
    tree_backup = _backup(args.behavior_tree, args.backup_dir)
    args.params_file.write_text(patched_params, encoding="utf-8")
    args.behavior_tree.write_text(patched_tree, encoding="utf-8")
    print(f"params_backup={params_backup}")
    print(f"behavior_tree_backup={tree_backup}")
    print("applied")


if __name__ == "__main__":
    main()
