"""Colours of the terminal; none when the output is not a terminal, or with NO_COLOR."""
import os
import re
import sys

ACTIF = sys.stdout.isatty() and "NO_COLOR" not in os.environ


def _c(code):
    return lambda t: "\033[%sm%s\033[0m" % (code, t) if ACTIF else str(t)


gras, gris, rouge, vert = _c("1"), _c("90"), _c("1;31"), _c("1;32")
jaune, bleu, magenta, cyan = _c("33"), _c("1;34"), _c("35"), _c("36")

SAUTS = re.compile(r"^(b|bd|bc|bcd|banz|banzd|bacc|baccd|call|calld|cc|ccd|cala|calad|ret|retd|rete|reted|retf|retfd|"
                   r"rc|rcd|fb|fbd|fcall|fcalld|fbacc|fcala|fret|fretd|frete|freted|intr|trap|reset)$")


def insn(texte):
    """One instruction: the mnemonic by kind, the numbers and the registers."""
    m, _, reste = texte.partition(" ")
    if SAUTS.match(m):
        m = magenta(m)
    elif m.startswith("idle"):
        m = rouge(m)
    elif m in ("nop", ".word"):
        m = gris(m)
    elif m.startswith("rpt"):
        m = jaune(m)
    else:
        m = vert(m)
    if ACTIF:
        reste = re.sub(r"(?<![\w\[])(#?-?(?:0x[0-9a-fA-F]+|\d+))\b", lambda x: jaune(x.group(1)), reste)
        reste = re.sub(r"\b(ar[0-7]|sp|[ab]|t|dp)\b", lambda x: cyan(x.group(1)), reste)
    return m + " " + reste


def mot(v):
    """A 16-bit word: zeros and ffff step back."""
    return gris("%04x" % v) if v in (0, 0xffff) else "%04x" % v
