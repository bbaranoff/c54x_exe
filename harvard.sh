#!/bin/sh
# harvard.sh - shell on the running Calypso DSP (c54x_exe --arm of osmo-all), built like pySim-shell.
#   ./harvard.sh                      interactive (help: the commands, by category)
#   ./harvard.sh regs                 one command, then exit
#   ./harvard.sh -e 'select P boucle' -e 'disasm 8'
#   ./harvard.sh --script visite      a script of harvard/scripts/, or a file
# The bench runs as root: the shell restarts itself under sudo (--no-root: no).
# The code is in harvard/ (shell.py, vif.py: the live process, commandes/: the command sets).
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
exec env PYTHONPATH="$HERE" PYTHONDONTWRITEBYTECODE=1 python3 -m harvard "$@"
