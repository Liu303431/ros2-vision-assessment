#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p outputs
exec 9>outputs/run.lock
flock -n 9 || { echo "Another local run is active"; exit 1; }
case "${1:-all}" in
  all)
    bash offline/build.sh
    for mode in keyboard pickup vision; do
      bash offline/test_room.sh "$mode"
    done
    python3 offline/report.py; python3 offline/guide.py ;;
  build) bash offline/build.sh ;;
  train) bash offline/build.sh; bash offline/train.sh ;;
  keyboard|pickup|vision) bash offline/test_room.sh "$1" ;;
  report) python3 offline/report.py; python3 offline/guide.py ;;
  *) echo "Use all, build, train, keyboard, pickup, vision or report"; exit 2 ;;
esac
