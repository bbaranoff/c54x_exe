#!/usr/bin/env python3
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# decoder_add.py - decode with libgsm the FR frames recorded by montant.c and look for a tone.
# /dev/shm/calypso_add_dl.bin downlink speech returned by the ROM (a_dd), converted TI -> FR
# /dev/shm/calypso_add_ul.bin uplink speech (a_du): type 1 = raw TI, type 0 = converted FR
# 48-byte records: fn u32, type u8, n u8, state u16, err u16, [12..12+n] data.
# The downlink a_dd is bit-exact with what the BTS transmits (comparer_parole.py): if it
# does not carry the tone injected at the microphone, the uplink (or the echo) lost it.
# Usage: tools/decoder_add.py [dl|ul] [--ton 1000] [--out file.raw]
import argparse, ctypes, math, struct, sys
import numpy as np
ap = argparse.ArgumentParser()
ap.add_argument("sens", nargs="?", default="dl", choices=["dl", "ul"])
ap.add_argument("--ton", type=float, default=1000.0, help="tone frequency to look for (Hz)")
ap.add_argument("--out", help="decoded PCM s16le 8 kHz")
a = ap.parse_args()
path = "/dev/shm/calypso_add_%s.bin" % a.sens
raw = open(path, "rb").read()
recs = []
for o in range(0, len(raw) - 47, 48):
    fn, typ, n, etat, err = struct.unpack_from("<IBBHH", raw, o)
    recs.append((fn, typ, n, etat, err, raw[o + 12:o + 12 + n]))
fr = [r for r in recs if r[1] == 0 and r[2] == 33]
print("%s: %d records, %d FR frames (fn %d..%d), header nibble %s" % (
    path, len(recs), len(fr), fr[0][0] if fr else 0, fr[-1][0] if fr else 0,
    sorted({hex(x[5][0] >> 4) for x in fr})))
g = ctypes.CDLL("libgsm.so.1"); g.gsm_create.restype = ctypes.c_void_p
g.gsm_decode.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_ubyte), ctypes.POINTER(ctypes.c_short)]
h = g.gsm_create()
pcm = []
for _, _, _, _, _, d in fr:
    out = (ctypes.c_short * 160)()
    g.gsm_decode(h, (ctypes.c_ubyte * 33)(*d), out)
    pcm.extend(out)
x = np.array(pcm, dtype=float); sr = 8000
if a.out:
    open(a.out, "wb").write(np.array(pcm, dtype="<i2").tobytes())
print(" sec    rms  peak(Hz)    %%in %.0f+-50  fn" % a.ton)
for s in range(int(len(x) // sr)):
    v = x[s * sr:(s + 1) * sr]
    rms = math.sqrt(np.mean(v * v)) + 1e-9
    f = np.fft.rfftfreq(len(v), 1 / sr); sp = np.abs(np.fft.rfft(v * np.hanning(len(v)))) ** 2
    k = int(np.argmax(sp[1:])) + 1; band = (f >= a.ton - 50) & (f <= a.ton + 50)
    print("%4d %6.0f %9.0f %12.0f  %d" % (s, rms, f[k], 100 * sp[band].sum() / (sp[1:].sum() + 1e-9), fr[min(s * 50, len(fr) - 1)][0]))
