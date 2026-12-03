#!/usr/bin/env bash
set -e
if [[ $# -eq 0 ]]; then set -- --quick; fi
if [[ "$1" == --quick ]]; then exec </dev/null; fi
kit="$(cd -- "$(dirname -- "$0")" && pwd -P)"
cd "$kit"
case "$1" in
  -h|--help) echo 'bash start_hybrid.sh [--quick（默认） | preview | --quick-calibrate | --check-inputs | --auto | --publish-path] [vehicle.env]'; exit 0 ;;
  preview|--quick|--quick-calibrate|--check-inputs|--auto|--publish-path) ;;
  *) echo '参数错误，请使用 --help' >&2; exit 2 ;;
esac
if [[ "$1" == --quick || "$1" == --quick-calibrate ]]; then
  set -a
  source "$kit/examples/yhs.env"
  set +a
fi
settings="${2:-$kit/vehicle.env}"
if [[ ! -f "$settings" && -z "${2:-}" ]]; then settings="$kit/examples/yhs.env"; fi
if [[ -f "$settings" ]]; then
  set -a
  source "$settings"
  set +a
elif [[ "$1" != --check-inputs || -n "${2:-}" ]]; then
  echo '首次配置：cp vehicle.env.example vehicle.env，然后填写车体、雷达安装参数和 SCENE。见 一键双车.md' >&2
  exit 2
fi
exec /usr/bin/python3 hybrid/start_team.py "$1"
