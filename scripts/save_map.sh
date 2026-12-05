#!/usr/bin/env bash
set -euo pipefail

MAP_OUT="/workspace/ros2_ws/src/push_bot_navigation/maps/arena_map"
mkdir -p "$(dirname "${MAP_OUT}")"

echo "Saving current /map to ${MAP_OUT}.yaml and ${MAP_OUT}.pgm ..."
ros2 run nav2_map_server map_saver_cli -f "${MAP_OUT}" --ros-args -p use_sim_time:=true

# Align map origin from spawn-centered SLAM frame to official arena frame:
# Robot spawns at (-2.4, -1.4, yaw=0) where SLAM initializes (0, 0).
# Shifting YAML origin by (-2.4, -1.4) aligns map coordinates 1:1 with the Project Brief.
cp "${MAP_OUT}.yaml" "${MAP_OUT}_raw.yaml"
python3 - "${MAP_OUT}.yaml" <<'EOF'
import sys, yaml

path = sys.argv[1]
with open(path, 'r', encoding='utf-8') as f:
    data = yaml.safe_load(f)

raw_origin = list(data['origin'])
data['origin'] = [
    round(float(raw_origin[0]) - 2.4, 4),
    round(float(raw_origin[1]) - 1.4, 4),
    float(raw_origin[2]),
]

with open(path, 'w', encoding='utf-8') as f:
    yaml.safe_dump(data, f, sort_keys=False)

print(f"Map origin aligned to official arena frame: {raw_origin} -> {data['origin']}")
EOF

echo "Saved successfully:"
ls -lh "${MAP_OUT}.yaml" "${MAP_OUT}.pgm"
