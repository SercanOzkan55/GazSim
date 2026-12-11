#!/usr/bin/env bash
# Print the exact installed versions of the course software stack as Markdown table rows.
# Run inside the gazsim container (./scripts/dev_shell.sh) and paste the output into README §1.
set -uo pipefail

row() { printf '| %s | `%s` |\n' "$1" "$2"; }
pkg() { dpkg-query -W -f='${Version}' "$1" 2>/dev/null || echo "not installed"; }

# shellcheck disable=SC1091
. /etc/os-release
echo '| Component | Exact version |'
echo '|---|---|'
row "Operating System" "${PRETTY_NAME}"
row "ROS 2 (ros-jazzy-ros-base)" "$(pkg ros-jazzy-ros-base)"
row "Gazebo Sim (gz sim --versions)" "$(gz sim --versions 2>/dev/null | head -n1 || echo unknown)"
row "ros-jazzy-gz-sim-vendor" "$(pkg ros-jazzy-gz-sim-vendor)"
row "ros-jazzy-ros-gz" "$(pkg ros-jazzy-ros-gz)"
row "ros-jazzy-slam-toolbox" "$(pkg ros-jazzy-slam-toolbox)"
row "ros-jazzy-navigation2" "$(pkg ros-jazzy-navigation2)"
row "ros-jazzy-nav2-bringup" "$(pkg ros-jazzy-nav2-bringup)"
row "ros-jazzy-xacro" "$(pkg ros-jazzy-xacro)"
row "ros-jazzy-cv-bridge" "$(pkg ros-jazzy-cv-bridge)"
row "python3-opencv" "$(pkg python3-opencv)"
row "Python" "$(python3 --version 2>&1 | cut -d' ' -f2)"
