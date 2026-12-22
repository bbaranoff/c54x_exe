"""API RAM (data 0800-27ff): the fields the layer 1 of the ARM and the DSP share, and their decoding."""
import os
import re

from .outils import ICI

CARTE = os.environ.get("CARTE", ICI + "/docs/carte-memoire.md")
# double pages of dsp_api.h: DSP word = 0x0800 + (ARM address - 0xFFD00000) / 2
PAGES = {"W0": (0x0800, 20), "W1": (0x0814, 20), "R0": (0x0828, 20), "R1": (0x083c, 20),
         "NDB": (0x08d4, 268), "PARAM": (0x0c31, 57)}
TACHES = {0: "none", 1: "IDLE1", 5: "FB", 6: "SB", 8: "TCH_FB", 9: "TCH_SB", 10: "RACH", 11: "AUL", 12: "DUL",
          13: "TCHT", 14: "TCHA", 15: "TCH_DTX_UL", 17: "NBN", 18: "EBN", 19: "NBS", 20: "EBS", 21: "NP", 22: "EP",
          24: "ALLC", 25: "CB", 26: "DDL", 27: "ADL", 28: "TCHD", 30: "PNP", 31: "PEP", 32: "PALLC", 33: "CHECKSUM",
          35: "TST_NDB", 36: "TST_DB", 37: "INIT_VEGA", 38: "DSP_LOOP_C"}
MODES = "SIG_ONLY TCH_FS TCH_HS TCH_96 TCH_48F TCH_48H TCH_24F TCH_24H TCH_EFR TCH_144".split()
TYPES = "INVALID TCH_F TCH_H SDCCH_4 SDCCH_8".split()


def page(a):
    for n, (b, l) in PAGES.items():
        if b <= a < b + l:
            return n
    return "API"


def table():
    """{address: name}: the generated map, and the arrays the ELF does not name."""
    t = {}
    try:
        for l in open(CARTE):
            m = re.match(r"\| *[^|]*\| *([a-z][a-z0-9_]*) *\| *0x[0-9a-fA-F]* *\| *0xFFD[0-9A-F]* *\| *(0x[0-9a-f]+)", l)
            if m:
                t[int(m.group(2), 16)] = m.group(1)
    except OSError:
        pass
    for b in (0x0800, 0x0814):
        t[b + 12], t[b + 13] = "a_a5fn[0]", "a_a5fn[1]"
    noms = ["a_serv_demod[TOA]", "a_serv_demod[PM]", "a_serv_demod[ANGLE]", "a_serv_demod[SNR]",
            "a_pm[0]", "a_pm[1]", "a_pm[2]"] + ["a_sch[%d]" % i for i in range(5)]
    for b in (0x0828, 0x083c):
        for i, n in enumerate(noms):
            t[b + 8 + i] = n
    return t


def signe(v):
    return v - 65536 if v > 32767 else v


def decoder(nom, v):
    if nom in ("d_task_d", "d_task_u", "d_task_md", "d_task_ra"):
        return TACHES.get(v, "task %d" % v)
    if nom == "d_fn":
        return "fn_report=%d fn_sid=%d" % (v & 0xff, v >> 8)
    if nom == "d_ctrl_tch":
        m, ty = v & 15, v >> 4 & 3
        f = ["%s %s" % (MODES[m] if m < len(MODES) else m, TYPES[ty])]
        f += [n for b, n in ((6, "RESET_SACCH"), (7, "VOCODER_ON"), (8, "SYNC_UL"), (9, "SYNC_DL"), (10, "STOP_UL"),
                             (11, "STOP_DL"), (15, "SUBCHANNEL")) if v >> b & 1]
        return " ".join(f)
    if nom == "d_ctrl_system":
        return "tsq=%d%s%s" % (v & 7, " BCCH_FREQ_IND" if v >> 3 & 1 else "", " TASK_ABORT" if v >> 15 else "")
    if nom == "a_a5fn[0]":
        return "T2=%d T3=%d" % (v & 31, v >> 5 & 63)
    if nom == "a_a5fn[1]":
        return "T1=%d" % (v & 0xfff)
    if nom in ("d_afc", "a_serv_demod[TOA]", "a_serv_demod[ANGLE]"):
        return "%d" % signe(v)
    return ""


def adresse(nom):
    """The first address of a word of the API RAM."""
    return min(a for a, n in table().items() if n == nom)
