#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${REPO_ROOT}"

echo "[setup_sim] Настройка окружения Клевер 5 (ROS 2 Jazzy / Gazebo)"
echo "[setup_sim] Каталог: ${REPO_ROOT}"

APT_PACKAGES=(
  xvfb
  x11-utils
  python3-pip
  python3-opencv
  python3-numpy
  python3-scipy
  python3-yaml
  python3-pil
  python3-requests
  python3-jinja2
  python3-fastapi
  python3-uvicorn
  python3-websockets
  python3-multipart
  ros-jazzy-cv-bridge
)

MISSING_APT=()
for pkg in "${APT_PACKAGES[@]}"; do
  if ! dpkg -s "${pkg}" >/dev/null 2>&1; then
    MISSING_APT+=("${pkg}")
  fi
done

if [ "${#MISSING_APT[@]}" -gt 0 ]; then
  echo "[setup_sim] Установка пакетов: ${MISSING_APT[*]}"
  if [ "$(id -u)" -eq 0 ]; then
    apt-get update -qq
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${MISSING_APT[@]}"
  elif sudo -n true 2>/dev/null; then
    sudo apt-get update -qq
    sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${MISSING_APT[@]}"
  elif [ -t 0 ]; then
    sudo apt-get update -qq
    sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${MISSING_APT[@]}"
  else
    echo "[setup_sim] Требуется sudo для установки: ${MISSING_APT[*]}" >&2
    echo "[setup_sim] Выполните: sudo apt-get update && sudo apt-get install -y --no-install-recommends ${MISSING_APT[*]}" >&2
    exit 1
  fi
else
  echo "[setup_sim] Системные пакеты уже установлены"
fi

NEED_PIP=0
python3 - << 'PY' || NEED_PIP=1
import importlib
for m in ("numpy", "scipy", "yaml", "PIL", "requests", "fastapi", "uvicorn", "websockets", "jinja2"):
    importlib.import_module(m)
try:
    importlib.import_module("python_multipart")
except ImportError:
    importlib.import_module("multipart")
PY

if [ "${NEED_PIP}" -eq 1 ]; then
  echo "[setup_sim] Установка Python-пакетов из requirements.txt..."
  python3 -m pip install --user --break-system-packages --upgrade-strategy only-if-needed -r "${REPO_ROOT}/requirements.txt"
else
  echo "[setup_sim] Python-зависимости уже установлены"
fi

source "${REPO_ROOT}/scripts/env.sh"

BASHRC="${HOME}/.bashrc"
MARKER_BEGIN="# >>> NTO_POWERLINE_ENV >>>"
MARKER_END="# <<< NTO_POWERLINE_ENV <<<"
ENV_BLOCK="${MARKER_BEGIN}
if [ -f \"${REPO_ROOT}/scripts/env.sh\" ]; then
  source \"${REPO_ROOT}/scripts/env.sh\"
fi
${MARKER_END}"

touch "${BASHRC}"
python3 - "${BASHRC}" "${MARKER_BEGIN}" "${MARKER_END}" "${ENV_BLOCK}" << 'PY'
import re
import sys
from pathlib import Path

bashrc = Path(sys.argv[1])
begin_m, end_m, block = sys.argv[2:5]
text = bashrc.read_text(encoding="utf-8")

pat = re.compile(re.escape(begin_m) + r".*?" + re.escape(end_m), re.DOTALL)
if pat.search(text):
    new_text = pat.sub(lambda _m: block, text, count=1)
else:
    sep = "\n\n" if text.strip() else ""
    new_text = text.rstrip("\n") + sep + block + "\n"

if new_text.strip():
    new_text = re.sub(r"\n{3,}", "\n\n", new_text.rstrip("\n")) + "\n"

if new_text != text:
    bashrc.write_text(new_text, encoding="utf-8")
    print(f"[setup_sim] Обновлён {bashrc}")
else:
    print(f"[setup_sim] {bashrc} без изменений")
PY

python3 "${REPO_ROOT}/scripts/generate_aruco_field.py" --repo-root "${REPO_ROOT}"
python3 "${REPO_ROOT}/scripts/patch_clover2_sim.py" --repo-root "${REPO_ROOT}"

python3 - << 'PY'
import numpy as np
import cv2
import cv_bridge
import fastapi
import uvicorn
import websockets
import jinja2
import requests
import scipy
import PIL
import yaml

try:
    import python_multipart
except ImportError:
    import multipart

major = int(np.__version__.split(".")[0])
assert major < 2, f"NumPy {np.__version__} несовместим с cv_bridge"
assert hasattr(cv2, "aruco"), "cv2.aruco недоступен"
print(f"[setup_sim] Проверка пакетов OK (numpy={np.__version__}, cv2={cv2.__version__})")
PY

echo "[setup_sim] Готово"
