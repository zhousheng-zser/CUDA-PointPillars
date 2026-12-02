#!/usr/bin/env bash
# 发布到海思 3403 平台（/opt/Lidar_config_web，配置下发到 /opt/point_cloud_detect/config）
# 具体逻辑在 deploy_remote.sh，这里固定 --platform 3403。
#
# 用法：bash scripts/deploy_3403.sh
set -euo pipefail
exec bash "$(cd "$(dirname "$0")" && pwd)/deploy_remote.sh" --platform 3403 "$@"
