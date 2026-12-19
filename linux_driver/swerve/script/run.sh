#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
if [ "$#" -eq 0 ]; then set -- bench; fi
case "$1" in
    stop)
        pid=$(cat preview.pid)
        case "$pid" in ''|*[!0-9]*) exit 1 ;; esac
        test "$(readlink /proc/$pid/cwd)" = "$PWD"
        case "$(ps -p "$pid" -o args=)" in
            './build/swerve bench'|'./build/swerve preview') kill "$pid" ;;
            *) echo "No default bench or preview running" >&2; exit 1 ;;
        esac
        exit 0 ;;
    preview|bench|live|roll|read|link|zero) ;;
    *) echo "usage: sh script/run.sh [preview|bench|live|roll|read|link|zero|stop]" >&2; exit 2 ;;
esac
exec 9>build/run.lock
flock -n 9 || { echo "Already running. Stop preview/bench with sh script/run.sh stop" >&2; exit 1; }
echo $$ >preview.pid
exec ./build/swerve "$@"
