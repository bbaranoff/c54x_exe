#!/bin/sh
# demo.sh - the demonstration of harvard.sh on the running bench (osmo-all).
#   ./demo.sh                     everything: tour, call to 600, pause of the DSP, forged LAC, gdb of the ARM
#   ./demo.sh --lecture           reads only: nothing of the bench is touched
#   ./demo.sh --asciinema [FILE]  record it too (default demo-harvard-<date>.cast; the file stays here)
#   ./demo.sh --vite              no typing effect, no time to read
#   ./demo.sh --script NAME       another script of harvard/scripts/
set -eu
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
script=tout; cast=""; frappe=0.03; pause=2
while [ $# -gt 0 ]; do
    case $1 in
        --lecture) script=lecture ;;
        --vite) frappe=0; pause=0 ;;
        --script) script=${2:?--script NAME}; shift ;;
        --asciinema) cast=demo-harvard-$(date +%Y%m%d-%H%M%S).cast
                     case ${2:-} in ''|--*) ;; *) cast=$2; shift ;; esac ;;
        -h|--help) sed -n '2,/^set /{/^set /!p}' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "demo.sh: unknown option $1 (--help)" >&2; exit 2 ;;
    esac; shift
done
export HARVARD_FRAPPE="$frappe" HARVARD_PAUSE="$pause"
if [ -z "$cast" ]; then exec "$HERE/harvard.sh" --script "$script"; fi
command -v asciinema >/dev/null || { echo "demo.sh: asciinema is missing (sudo apt install asciinema)" >&2; exit 1; }
[ ! -e "$cast" ] || { echo "demo.sh: $cast exists already" >&2; exit 1; }
case $script in *[!A-Za-z0-9_./-]*) echo "demo.sh: script name" >&2; exit 2 ;; esac
[ "$(id -u)" = 0 ] || sudo -v      # the password now, not in the recording
asciinema rec --title "harvard: a live C54x" --command "'$HERE/harvard.sh' --script $script" "$cast"
echo "recorded: $cast   (asciinema play $cast)"
