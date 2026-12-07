#!/usr/bin/env bash

_NTO_SCRIPT_PATH="${BASH_SOURCE[0]}"
_NTO_REPO_ROOT="$(cd "$(dirname "${_NTO_SCRIPT_PATH}")/.." && pwd)"
export NTO_REPO_ROOT="${_NTO_REPO_ROOT}"

_NTO_HAD_NOUNSET=0
case "$-" in
  *u*) _NTO_HAD_NOUNSET=1; set +u ;;
esac

if [ -f "/opt/ros/jazzy/setup.bash" ]; then
  source "/opt/ros/jazzy/setup.bash"
else
  echo "[env.sh] ERROR: /opt/ros/jazzy/setup.bash not found." >&2
  [ "${_NTO_HAD_NOUNSET}" -eq 1 ] && set -u
  return 1 2>/dev/null || exit 1
fi

_NTO_CLOVER2_WS="${CLOVER2_WS:-}"
if [ -z "${_NTO_CLOVER2_WS}" ] || [ ! -f "${_NTO_CLOVER2_WS}/install/setup.bash" ]; then
  for _cand in "/home/pi/clover2-dev" "${HOME}/clover2-dev" "/workspaces/clover2-dev" "/clover2-dev"; do
    if [ -f "${_cand}/install/setup.bash" ]; then
      _NTO_CLOVER2_WS="${_cand}"
      break
    fi
  done
fi

if [ -n "${_NTO_CLOVER2_WS}" ] && [ -f "${_NTO_CLOVER2_WS}/install/setup.bash" ]; then
  export CLOVER2_WS="${_NTO_CLOVER2_WS}"
  source "${CLOVER2_WS}/install/setup.bash"
else
  if ! ros2 pkg prefix clover2_sim >/dev/null 2>&1; then
    echo "[env.sh] ERROR: clover2_sim workspace not found. Set CLOVER2_WS=/path/to/clover2-dev" >&2
    [ "${_NTO_HAD_NOUNSET}" -eq 1 ] && set -u
    return 1 2>/dev/null || exit 1
  fi
fi

_nto_prepend_path() {
  local _var_name="$1"
  local _new_dir="$2"
  local _cur_val="${!_var_name:-}"
  case ":${_cur_val}:" in
    *":${_new_dir}:"*) ;;
    *)
      if [ -z "${_cur_val}" ]; then
        export "${_var_name}=${_new_dir}"
      else
        export "${_var_name}=${_new_dir}:${_cur_val}"
      fi
      ;;
  esac
}

_nto_prepend_path "GZ_SIM_RESOURCE_PATH" "${NTO_REPO_ROOT}/models"

_NTO_GZ_SHARE="$(ros2 pkg prefix --share clover2_gz_sim 2>/dev/null || true)"
if [ -n "${_NTO_GZ_SHARE}" ]; then
  [ -d "${_NTO_GZ_SHARE}/models" ] && _nto_prepend_path "GZ_SIM_RESOURCE_PATH" "${_NTO_GZ_SHARE}/models"
  [ -d "${_NTO_GZ_SHARE}/worlds" ] && _nto_prepend_path "GZ_SIM_RESOURCE_PATH" "${_NTO_GZ_SHARE}/worlds"
fi

export CLOVER2_GZ_SIM_RENDER_ENGINE="${CLOVER2_GZ_SIM_RENDER_ENGINE:-ogre}"

unset _NTO_SCRIPT_PATH _NTO_REPO_ROOT _NTO_CLOVER2_WS _cand _NTO_GZ_SHARE
unset -f _nto_prepend_path
[ "${_NTO_HAD_NOUNSET}" -eq 1 ] && set -u
unset _NTO_HAD_NOUNSET
