#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${PROJECT_DIR}"

SHARED_RUNTIME="${UNITREE_SHARED_RUNTIME:-/home/unitree/unitree}"
CYCLONEDDS_ROOT="${CYCLONEDDS_HOME:-${PROJECT_DIR}/.local/cyclonedds}"
if [[ ! -f "${CYCLONEDDS_ROOT}/lib/libddsc.so" ]]; then
  CYCLONEDDS_ROOT="${SHARED_RUNTIME}/.local/cyclonedds"
fi
if [[ ! -f "${CYCLONEDDS_ROOT}/lib/libddsc.so" ]]; then
  echo "错误：找不到与 Python SDK 匹配的项目专用 CycloneDDS" >&2
  exit 2
fi

export CMAKE_PREFIX_PATH="${CYCLONEDDS_ROOT}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
export LD_LIBRARY_PATH="${CYCLONEDDS_ROOT}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export PYTHONPATH="${PROJECT_DIR}/src${PYTHONPATH:+:${PYTHONPATH}}"
PYTHON_BIN="${PROJECT_DIR}/.venv/bin/python"
if [[ ! -x "${PYTHON_BIN}" ]]; then
  PYTHON_BIN="python3"
fi
exec "${PYTHON_BIN}" -m unitree_red_target.simple_orbit_app "$@"
