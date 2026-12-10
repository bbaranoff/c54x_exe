#!/usr/bin/env python3
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# analyse_sb.py - summary of the SB attempts of a verbose replay (c54x_exe --rejouer --verbeux):
# SCH present (burst inside the window), CRC OK rate, mean angle OK/KO, TOA.
# Usage: tools/analyse_sb.py rejeu.log "label"
import re,sys,collections
L=open(sys.argv[1],errors='replace').read().split('\n')
att=[]
for l in L:
    m=re.search(r'SBresp att=(\d) fn=(\d+) p51=(\d+) crc=(\w+) a_sch=(\w+) (\w+) (\w+) (\w+) (\w+) toa=(-?\d+) pm=(-?\d+) angle=(-?\d+) snr=(-?\d+) sb_cmd_fn=(\d+)',l)
    if m: att.append(dict(att=int(m.group(1)),crc=m.group(4),toa=int(m.group(10)),angle=int(m.group(12)),snr=int(m.group(13))))
pres=[a for a in att if a['snr']>1000]           # burst present inside the window
ok=[a for a in pres if a['crc']=='OK']; ko=[a for a in pres if a['crc']!='OK']
ma=lambda g: (sum(a['angle'] for a in g)/len(g)) if g else float('nan')
print(f"{sys.argv[2]:28s} SCH present={len(pres):3d} OK={len(ok):3d} ({100*len(ok)/max(1,len(pres)):3.0f}%)  angle OK={ma(ok):5.0f} KO={ma(ko):5.0f}  toa OK={collections.Counter(a['toa'] for a in ok).most_common(2)}")
