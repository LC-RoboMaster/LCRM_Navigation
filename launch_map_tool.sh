#!/usr/bin/env bash
set -eo pipefail
workspace_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_root/install/setup.bash"

$workspace_root/build-editor/passage_map_editor --cli "$PWD/install/lc_passage_nav2/lib/lc_passage_nav2/passage_cli"