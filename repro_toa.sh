#!/bin/bash
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# Writes toa.log into tools/toa23/work/ (or into the directory given as argument).
exec "$(dirname "$0")/tools/toa23/reproduce.sh" "$@"
