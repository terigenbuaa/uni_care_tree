#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
INTERFACE="${1:-eth0}"

cd "$PROJECT_DIR"
if [[ ! -f "$PROJECT_DIR/.venv/bin/activate" ]]; then
  echo "错误：找不到项目虚拟环境 $PROJECT_DIR/.venv" >&2
  exit 2
fi

source "$PROJECT_DIR/.venv/bin/activate"
export PYTHONPATH="$PROJECT_DIR/src${PYTHONPATH:+:$PYTHONPATH}"
echo "D435i 观察模式启动 | project=$PROJECT_DIR | python=$(command -v python)"
python -m unitree_red_target \
  --config "$PROJECT_DIR/config/go2_red_target.json" \
  --interface "$INTERFACE"
