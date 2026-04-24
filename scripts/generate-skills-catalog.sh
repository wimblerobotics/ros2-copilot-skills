#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd "$(dirname "$0")/.." && pwd)
out_file="$repo_root/docs/SKILLS-CATALOG.md"

mkdir -p "$repo_root/docs"

{
  cat <<'EOF'
<!--
SPDX-FileCopyrightText: 2026 Michael Wimble
SPDX-License-Identifier: Apache-2.0
-->

# ROS 2 Skills Search Catalog

This catalog is intentionally stored in a standard repository path so GitHub search can index ROS 2 skill names, synonyms, and descriptions even when skill consumers load content from special skill directories.

Search phrases this repository targets include: ROS2 skills, ROS 2 Copilot skills, Nav2 skills, AMCL tuning, MPPI controller tuning, behavior tree ROS2, SLAM Toolbox, robot_localization EKF, Gazebo Harmonic ROS 2, and ros2 navigation tuning.

## Skills

EOF

  while IFS= read -r skill_file; do
    skill_dir="${skill_file%/SKILL.md}"
    skill_key=$(rg -m1 '^name:' "$repo_root/$skill_file" | sed -E 's/^name:[[:space:]]*//')
    skill_desc=$(rg -m1 '^description:' "$repo_root/$skill_file" | sed -E 's/^description:[[:space:]]*//' | sed -E "s/^'(.*)'$/\1/")
    skill_title=$(rg -m1 '^# ' "$repo_root/$skill_file" | sed -E 's/^# //')
    skill_keywords=$(echo "$skill_dir" | tr '-' ' ')

    if [[ -z "$skill_title" || "$skill_title" == "Role" ]]; then
      skill_title=$(echo "$skill_dir" | tr '-' ' ' | awk '{for (i = 1; i <= NF; i++) $i = toupper(substr($i,1,1)) substr($i,2); print}')
    fi

    cat <<EOF
### $skill_title

- Skill folder: [$skill_dir](../$skill_dir/SKILL.md)
- Skill key: $skill_key
- Search aliases: ROS2 $skill_keywords, ROS 2 $skill_keywords, nav2 $skill_keywords, robotics $skill_keywords
- Description: $skill_desc

EOF
  done < <(cd "$repo_root" && rg --files -g '*/SKILL.md' | sort)
} > "$out_file"

echo "Generated $out_file"
