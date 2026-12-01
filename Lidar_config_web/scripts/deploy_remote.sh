#!/usr/bin/env bash
# 将 Lidar_config_web 发布到远端（离线生产包，不含本机开发态 CDN 依赖）
#
# 用法：
#   bash scripts/deploy_remote.sh
#   （可用环境变量覆盖：REMOTE_PASS / REMOTE_HOST / REMOTE_PORT / JUMP_* 等）
#
# 发布路径（双跳 SSH，密码认证）：
#   本机 --ssh:7722--> root@192.168.1.10 --ssh:22--> root@10.168.1.63
#
# 说明：
#   - 两跳密码通过 SSH_ASKPASS 自动提供（默认密码见 REMOTE_PASS），无需 sshpass
#   - 发布前打 release：去掉 Google Fonts，three.js 落到本地 static（避免 CDN 慢）
#   - 同步本机已修复好的 .venv，远端不再 python3 -m venv / 不装 python3-venv
#   - 同步 tools/get_pcd（二进制 + lib + 样例 2.inno_pc），不依赖 CUDA-PointPillars/Docker
#   - 不同步 data/frames、data/backups；保留远端 deploy_password.bin
#   - 若远端没有 systemctl 单元，则创建并 enable 开机自启

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
JUMP_USER="${JUMP_USER:-root}"
JUMP_HOST="${JUMP_HOST:-192.168.1.10}"
JUMP_PORT="${JUMP_PORT:-7722}"
REMOTE_USER="${REMOTE_USER:-root}"
REMOTE_HOST="${REMOTE_HOST:-10.168.1.63}"
REMOTE_PORT="${REMOTE_PORT:-22}"
REMOTE_DIR="${REMOTE_DIR:-/home/nvidia/zser/Lidar_config_web}"
REMOTE_PASS="${REMOTE_PASS:-1}"
SERVICE_NAME="${SERVICE_NAME:-lidar-config-web}"
APP_PORT="${APP_PORT:-8787}"

THREE_URL="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"
STAGING="$(mktemp -d /tmp/lidar_config_web_release.XXXXXX)"
ASKPASS="$(mktemp /tmp/lcw_askpass.XXXXXX)"
cleanup() { rm -rf "$STAGING" "$ASKPASS"; }
trap cleanup EXIT

die() { echo "错误: $*" >&2; exit 1; }

need_cmd() {
  command -v "$1" >/dev/null 2>&1 || die "缺少命令: $1"
}

need_cmd rsync
need_cmd ssh
need_cmd python3

# 两跳均用密码认证：通过 SSH_ASKPASS 自动提供（需 OpenSSH >= 8.4）
export SSHPASS="$REMOTE_PASS"
cat > "$ASKPASS" <<'EOF'
#!/bin/sh
echo "$SSHPASS"
EOF
chmod 700 "$ASKPASS"
export SSH_ASKPASS="$ASKPASS"
export SSH_ASKPASS_REQUIRE=force
export DISPLAY="${DISPLAY:-:0}"

JUMP="${JUMP_USER}@${JUMP_HOST}:${JUMP_PORT}"
SSH=(ssh -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20 -p "${REMOTE_PORT}" -J "${JUMP}")
RSYNC_SSH="ssh -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20 -p ${REMOTE_PORT} -J ${JUMP}"

remote() {
  "${SSH[@]}" "${REMOTE_USER}@${REMOTE_HOST}" "$@"
}

# 本机 .venv 必须可用
if [[ ! -x "$ROOT/.venv/bin/python" ]] || ! "$ROOT/.venv/bin/python" -c 'import fastapi,uvicorn' 2>/dev/null; then
  die "本机 .venv 不可用（缺 fastapi/uvicorn）。请先在本机修复 .venv 后再发布。"
fi
if [[ ! -x "$ROOT/.venv/bin/uvicorn" ]]; then
  die "本机缺少 .venv/bin/uvicorn"
fi
if [[ ! -f "$ROOT/frontend/static/OrbitControls.js" ]]; then
  die "本机缺少 frontend/static/OrbitControls.js（可从 CUDA-PointPillars/web_show 复制）"
fi
if [[ ! -f "$ROOT/frontend/static/three.min.js" ]]; then
  die "本机缺少 frontend/static/three.min.js"
fi
if [[ ! -x "$ROOT/tools/get_pcd/get_pcd" ]]; then
  die "本机缺少 tools/get_pcd/get_pcd（可执行）"
fi
if [[ ! -d "$ROOT/tools/get_pcd/lib" ]] || [[ -z "$(ls -A "$ROOT/tools/get_pcd/lib" 2>/dev/null || true)" ]]; then
  die "本机缺少 tools/get_pcd/lib（get_pcd 动态库）"
fi

echo "==> 1/4 组装离线生产包 -> $STAGING"
rsync -a \
  --exclude '.venv/' \
  --exclude '__pycache__/' \
  --exclude '*.pyc' \
  --exclude '.git/' \
  --exclude '.cursor/' \
  --exclude 'data/frames/' \
  --exclude 'data/backups/' \
  --exclude 'shell.txt' \
  --exclude '*.log' \
  "$ROOT/" "$STAGING/"

mkdir -p "$STAGING/frontend/static" "$STAGING/data/frames" "$STAGING/data/drafts" "$STAGING/data/backups"

python3 - "$STAGING/frontend/index.html" <<'PY'
from pathlib import Path
import re
import sys
p = Path(sys.argv[1])
html = p.read_text(encoding="utf-8")
html = re.sub(
    r'\s*<link rel="preconnect" href="https://fonts\.googleapis\.com"\s*/?>\s*',
    "\n  ",
    html,
)
html = re.sub(
    r'\s*<link rel="preconnect" href="https://fonts\.gstatic\.com"[^>]*>\s*',
    "\n  ",
    html,
)
html = re.sub(
    r'\s*<link href="https://fonts\.googleapis\.com/css2\?[^"]*"\s+rel="stylesheet"\s*/?>\s*',
    "\n  ",
    html,
)
html = html.replace(
    "https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js",
    "/static/three.min.js",
)
p.write_text(html, encoding="utf-8")
print("patched index.html for offline fonts/three.js")
PY

THREE_DST="$STAGING/frontend/static/three.min.js"
if [[ -f "$ROOT/frontend/static/three.min.js" ]]; then
  cp -f "$ROOT/frontend/static/three.min.js" "$THREE_DST"
elif command -v curl >/dev/null 2>&1; then
  echo "    下载 three.min.js …"
  curl -fsSL "$THREE_URL" -o "$THREE_DST" || die "下载 three.js 失败（可先放到 frontend/static/three.min.js 再发布）"
else
  die "没有 three.min.js，且本机无 curl"
fi

cat > "$STAGING/scripts/${SERVICE_NAME}.service" <<EOF
[Unit]
Description=Lidar Config Web (Inno)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
WorkingDirectory=${REMOTE_DIR}
Environment=PYTHONUNBUFFERED=1
ExecStart=${REMOTE_DIR}/.venv/bin/uvicorn backend.app:app --host 0.0.0.0 --port ${APP_PORT} --workers 1
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

echo "==> 2/4 同步代码到 ${REMOTE_USER}@${REMOTE_HOST}:${REMOTE_PORT} ${REMOTE_DIR}（经跳板 ${JUMP_HOST}:${JUMP_PORT}）"
remote "mkdir -p '${REMOTE_DIR}' '/home/nvidia/zser'"
rsync -az --delete \
  --exclude '.venv/' \
  --exclude 'data/frames/' \
  --exclude 'data/backups/' \
  --exclude 'deploy_password.bin' \
  -e "$RSYNC_SSH" \
  "$STAGING/" "${REMOTE_USER}@${REMOTE_HOST}:${REMOTE_DIR}/"

echo "==> 3/4 同步本机 .venv（不在远端建 venv）"
rsync -az --delete \
  -e "$RSYNC_SSH" \
  "$ROOT/.venv/" "${REMOTE_USER}@${REMOTE_HOST}:${REMOTE_DIR}/.venv/"

remote bash -s <<REMOTE_EOF
set -euo pipefail
cd '${REMOTE_DIR}'
.venv/bin/python -c 'import fastapi,uvicorn; print("remote venv ok", fastapi.__version__)'
if [[ ! -f deploy_password.bin ]]; then
  .venv/bin/python scripts/init_password.py
  echo "已初始化 deploy_password.bin（默认见 README）"
else
  echo "保留已有 deploy_password.bin"
fi
mkdir -p data/frames data/drafts data/backups
REMOTE_EOF

echo "==> 4/4 systemd 开机自启"
remote bash -s <<REMOTE_EOF
set -euo pipefail
UNIT='/etc/systemd/system/${SERVICE_NAME}.service'
SRC='${REMOTE_DIR}/scripts/${SERVICE_NAME}.service'
if [[ ! -f "\$UNIT" ]]; then
  echo "未找到 \$UNIT，正在创建…"
  cp "\$SRC" "\$UNIT"
  systemctl daemon-reload
  systemctl enable '${SERVICE_NAME}.service'
else
  echo "已存在 systemd 单元，更新文件并重载…"
  cp "\$SRC" "\$UNIT"
  systemctl daemon-reload
fi
systemctl restart '${SERVICE_NAME}.service'
systemctl --no-pager -l status '${SERVICE_NAME}.service' | head -n 20
echo "访问: http://${REMOTE_HOST}:${APP_PORT}/"
REMOTE_EOF

echo "==> 发布完成（含本机 .venv，远端无需 python3-venv）"
