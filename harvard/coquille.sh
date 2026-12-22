#!/bin/sh
# Code written with the support of Osmocom's work (osmocom-bb, libosmocore); C54x
# emulation with the support of TI's C54x documentation (SPRU131, SPRU172) and Calypso DSP ROM.
# Not affiliated with or endorsed by Osmocom or TI.
# coquille.sh - the offline side of harvard.sh: one instruction at a time on a shell state
# (registers + words, isa_test as the core), never on the running c54x_exe. Called by
# harvard/commandes/coquille.py: coquille.sh <command> [arguments].

set -u
HERE=$(cd "$(dirname "$0")/.." && pwd)
DIR=${HARVARD_DIR:-${XDG_STATE_HOME:-$HOME/.local/state}/harvard-c54x}
ROM_DIR=${ROM_DIR:-$HERE/rom}
ISA_TEST=${ISA_TEST:-$HERE/isa_test}
OBJDUMP=${OBJDUMP:-$HERE/build-tic54x/binutils/objdump}
GAS=${GAS:-$HERE/build-tic54x/gas/as-new}
ETAT=$DIR/etat.txt          # one line per item: "REG hex" | "M addr hex" | "P addr hex"
JOURNAL=$DIR/journal.txt
LOG=$DIR/coeur.log          # stderr of the core ([c54x] warnings ...)
REGS="A B T SP PC ST0 ST1 PMST AR0 AR1 AR2 AR3 AR4 AR5 AR6 AR7 BK BRC RSA REA TRN IMR IFR XPC"
SENT_REG=deadbeef1          # 36-bit sentinel: never equal to a register -> isa_test always prints the value got
SENT_MEM=1ffff              # 17-bit sentinel: never equal to a 16-bit word
mkdir -p "$DIR"; : >> "$ETAT"; : >> "$JOURNAL"

# ---------------------------------------------------------------- helpers
rouge() { if [ -t 1 ]; then printf '\033[31m%s\033[0m\n' "$*"; else printf '%s\n' "$*"; fi; }
vert()  { if [ -t 1 ]; then printf '\033[32m%s\033[0m\n' "$*"; else printf '%s\n' "$*"; fi; }
gras()  { if [ -t 1 ]; then printf '\033[1m%s\033[0m\n' "$*"; else printf '%s\n' "$*"; fi; }
hex() { # hex <text>: accepts 0x1234, 1234, 1:8000 (page:address); returns the integer
    case $1 in
        *:*) printf '%d' $(( ( ${1%%:*} << 16 ) | 0x${1#*:} )) ;;
        0x*|0X*) printf '%d' $(( $1 )) ;;
        *) printf '%d' $(( 0x$1 )) ;;
    esac 2>/dev/null
}
est_hex_mots() { # true if every argument is a hex word of 1 to 4 digits
    [ $# -gt 0 ] || return 1
    for m in "$@"; do case $m in ''|*[!0-9a-fA-F]*|?????*) return 1;; esac; done; return 0
}
verifier_outils() {
    [ -x "$ISA_TEST" ] || rouge "isa_test missing ($ISA_TEST): make isa_test"
    [ -x "$OBJDUMP" ]  || rouge "objdump tic54x missing ($OBJDUMP): make tic54x-tools"
    [ -x "$GAS" ]      || rouge "gas tic54x missing ($GAS): make tic54x-tools"
}

# ---------------------------------------------------------------- state (D side)
etat_reg() { awk -v r="$1" '$1==r {v=$2} END {print v}' "$ETAT"; }
etat_fixe() { # etat_fixe <key...> <val>: replaces or adds the line "<keys> <val>"
    cle=$1; shift
    [ $# -gt 1 ] && { cle="$cle $1"; shift; }
    { grep -v "^$cle " "$ETAT"; echo "$cle $1"; } > "$ETAT.new" && mv "$ETAT.new" "$ETAT"
}
etat_mem() { awk -v a="$1" '$1=="M" && $2==a {v=$3} END {print v}' "$ETAT"; }
drapeaux() { # drapeaux <st0> <st1>: names of the bits set to 1
    st0=$(( 0x${1:-0} )); st1=$(( 0x${2:-0} )); d=""
    [ $(( st0 >> 12 & 1 )) = 1 ] && d="$d TC";  [ $(( st0 >> 11 & 1 )) = 1 ] && d="$d C"
    [ $(( st0 >> 10 & 1 )) = 1 ] && d="$d OVA"; [ $(( st0 >> 9 & 1 )) = 1 ]  && d="$d OVB"
    [ $(( st1 >> 15 & 1 )) = 1 ] && d="$d BRAF"; [ $(( st1 >> 14 & 1 )) = 1 ] && d="$d CPL"
    [ $(( st1 >> 13 & 1 )) = 1 ] && d="$d XF";  [ $(( st1 >> 12 & 1 )) = 1 ] && d="$d HM"
    [ $(( st1 >> 11 & 1 )) = 1 ] && d="$d INTM"; [ $(( st1 >> 9 & 1 )) = 1 ] && d="$d OVM"
    [ $(( st1 >> 8 & 1 )) = 1 ]  && d="$d SXM"; [ $(( st1 >> 7 & 1 )) = 1 ]  && d="$d C16"
    [ $(( st1 >> 6 & 1 )) = 1 ]  && d="$d FRCT"; [ $(( st1 >> 5 & 1 )) = 1 ] && d="$d CMPT"
    printf 'ARP=%d DP=%03x ASM=%02x flags:%s' $(( st0 >> 13 )) $(( st0 & 0x1ff )) $(( st1 & 0x1f )) "${d:- (none)}"
}
montrer_regs() {
    [ -s "$ETAT" ] || { echo "(empty state: registers hold the core's init values; run a step)"; return; }
    printf '  A  =%12s   B  =%12s   T  =%6s   PC =%6s   SP =%6s   XPC=%4s\n' \
        "$(etat_reg A)" "$(etat_reg B)" "$(etat_reg T)" "$(etat_reg PC)" "$(etat_reg SP)" "$(etat_reg XPC)"
    printf '  AR0=%6s AR1=%6s AR2=%6s AR3=%6s AR4=%6s AR5=%6s AR6=%6s AR7=%6s\n' \
        "$(etat_reg AR0)" "$(etat_reg AR1)" "$(etat_reg AR2)" "$(etat_reg AR3)" "$(etat_reg AR4)" "$(etat_reg AR5)" "$(etat_reg AR6)" "$(etat_reg AR7)"
    printf '  ST0=%6s ST1=%6s PMST=%5s BK=%6s BRC=%6s RSA=%6s REA=%6s TRN=%6s IMR=%5s IFR=%5s\n' \
        "$(etat_reg ST0)" "$(etat_reg ST1)" "$(etat_reg PMST)" "$(etat_reg BK)" "$(etat_reg BRC)" "$(etat_reg RSA)" "$(etat_reg REA)" "$(etat_reg TRN)" "$(etat_reg IMR)" "$(etat_reg IFR)"
    printf '  %s\n' "$(drapeaux "$(etat_reg ST0)" "$(etat_reg ST1)")"
}
montrer_mem() {
    n=$(grep -c '^M ' "$ETAT"); [ "$n" = 0 ] && { echo "  D: no word set"; return; }
    echo "  D (words set / read, $n):"; awk '$1=="M" {printf "   [%04x]=%04x", strtonum("0x"$2), strtonum("0x"$3); if (++k%6==0) print ""} END {if (k%6) print ""}' "$ETAT" 2>/dev/null \
      || awk '$1=="M" {printf "   [%s]=%s", $2, $3; if (++k%6==0) print ""} END {if (k%6) print ""}' "$ETAT"
    n=$(grep -c '^P ' "$ETAT"); [ "$n" != 0 ] && { echo "  P (words set, $n):"; awk '$1=="P" {printf "   [%s]=%s", $2, $3; if (++k%6==0) print ""} END {if (k%6) print ""}' "$ETAT"; }
}
cmd_etat() { gras "--- registers (D side)"; montrer_regs; montrer_mem; }
cmd_raz() { : > "$ETAT"; echo "state reset (core init values at the next step)"; }
cmd_reg() {
    [ $# -lt 2 ] && { montrer_regs; return; }
    r=$(printf '%s' "$1" | tr a-z A-Z); v=$(hex "$2") || { rouge "invalid value"; return 1; }
    etat_fixe "$r" "$(printf '%x' "$v")"; echo "$r <- $(printf '%x' "$v")"
}

# ---------------------------------------------------------------- assembly / disassembly (P side)
asm() { # asm <instruction> -> hex words on stdout, 1 on failure
    if (set -f; est_hex_mots $*); then printf '%s\n' "$*" | tr A-F a-f; return 0; fi
    [ -x "$GAS" ] && [ -x "$OBJDUMP" ] || { rouge "assembly needs GAS and objdump: make tic54x-tools" >&2; return 1; }
    printf '\t.text\n\t%s\n' "$*" > "$DIR/a.s"
    if ! "$GAS" -o "$DIR/a.o" "$DIR/a.s" 2> "$DIR/a.err"; then
        rouge "assembly rejected:" >&2; sed 's/^/    /' "$DIR/a.err" >&2; return 1
    fi
    dump=$("$OBJDUMP" -dz "$DIR/a.o") || return 1
    words=$(printf '%s\n' "$dump" | sed -n 's/^ *[0-9a-f]*:[[:space:]]*\([0-9a-f]\{4\}\).*/\1/p' | paste -sd ' ' -)
    [ -n "$words" ] || { rouge "assembly emitted no instruction words" >&2; return 1; }
    printf '%s\n' "$words"
}
dis_mots() { # dis_mots <address> <hex words...>: disassembles words
    a=$1; shift; : > "$DIR/d.bin"
    for m in "$@"; do v=$(( 0x$m )); printf "\\$(printf '%03o' $(( v & 255 )))\\$(printf '%03o' $(( v >> 8 )))" >> "$DIR/d.bin"; done
    "$OBJDUMP" -D -b binary -m tms320c54x --adjust-vma="0x${a:-9000}" "$DIR/d.bin" | sed -n 's/^ *\([0-9a-f]*:.*\)/    \1/p'
}
rom_fichier() { # rom_fichier <linear P or D addr> <P|D> -> "file base_words"
    a=$1
    if [ "$2" = P ]; then
        page=$(( a >> 16 )); off=$(( a & 0xffff ))
        case $page in
            0) if [ $off -ge $(( 0xe000 )) ]; then echo "$ROM_DIR/calypso_dsp.PDROM.bin $(( 0xe000 ))"
               elif [ $off -ge $(( 0x7000 )) ]; then echo "$ROM_DIR/calypso_dsp.PROM0.bin $(( 0x7000 ))"; else return 1; fi ;;
            1|2|3) [ $off -ge $(( 0x8000 )) ] || return 1; echo "$ROM_DIR/calypso_dsp.PROM$page.bin $(( (page << 16) | 0x8000 ))" ;;
            *) return 1 ;;
        esac
    else
        if [ $a -ge $(( 0xe000 )) ]; then echo "$ROM_DIR/calypso_dsp.PDROM.bin $(( 0xe000 ))"
        elif [ $a -ge $(( 0x9000 )) ]; then echo "$ROM_DIR/calypso_dsp.DROM.bin $(( 0x9000 ))"; else return 1; fi
    fi
}
cmd_p() { # p <address> [n words]: disassemble the program ROM
    [ $# -ge 1 ] || { echo "usage: p <address> [n]   (0x7000.., 0xe000.., 1:8000 = page 1)"; return 1; }
    a=$(hex "$1") || { rouge "invalid address"; return 1; }; n=${2:-16}
    set -- $(rom_fichier "$a" P) || { rouge "$(printf '%x' "$a"): outside program ROM (PROM0 7000-dfff, PDROM e000-ffff, pages 1-3: 8000-ffff)"; return 1; }
    f=$1; base=$2; [ -r "$f" ] || { rouge "ROM missing: $f (rom/fetch-rom.sh)"; return 1; }
    page=$(( a >> 16 )); off=$(( a & 0xffff )); vma=$(( base & 0xffff ))
    [ $page -gt 0 ] && gras "  page $page (XPC=$page), file $(basename "$f")"
    "$OBJDUMP" -D -b binary -m tms320c54x --adjust-vma=$vma --start-address=$off --stop-address=$(( off + n )) "$f" \
        | sed -n 's/^ *\([0-9a-f]*:.*\)/    \1/p'
}
cmd_drom() { # drom <address> [n]: read the data ROM
    [ $# -ge 1 ] || { echo "usage: drom <address> [n]   (DROM 9000-dfff, PDROM e000-ffff)"; return 1; }
    a=$(hex "$1") || { rouge "invalid address"; return 1; }; n=${2:-16}
    set -- $(rom_fichier "$a" D) || { rouge "$(printf '%x' "$a"): outside data ROM"; return 1; }
    f=$1; base=$2; [ -r "$f" ] || { rouge "ROM missing: $f"; return 1; }
    od -An -v -tx2 -w16 -j $(( (a - base) * 2 )) -N $(( n * 2 )) "$f" | awk -v a=$a '{printf "    [%04x]", a; print; a+=8}'
}
cmd_asm() { m=$(asm "$@") || return 1; printf '    words: %s\n' "$m"; dis_mots "$(etat_reg PC)" $m; }
cmd_dis() { est_hex_mots "$@" || { echo "usage: dis <hex words>"; return 1; }; dis_mots "$(etat_reg PC)" "$@"; }

# ---------------------------------------------------------------- execution of one instruction (P -> D)
surveiller() { # surveiller <word1> [word2]: D addresses to read at each step (those a single instruction can touch)
    w1=$(( 0x$1 )); st0=$(etat_reg ST0); sp=$(etat_reg SP)
    {
        for rg in AR0 AR1 AR2 AR3 AR4 AR5 AR6 AR7; do v=$(etat_reg $rg); [ -n "$v" ] || continue
            v=$(( 0x$v )); printf '%04x\n%04x\n%04x\n' $(( (v - 1) & 0xffff )) $v $(( (v + 1) & 0xffff )); done
        [ -n "$sp" ] && { v=$(( 0x$sp )); printf '%04x\n%04x\n%04x\n' $(( (v - 1) & 0xffff )) $v $(( (v + 1) & 0xffff )); }
        printf '%04x\n' $(( ((0x${st0:-0} & 0x1ff) << 7) | (w1 & 0x7f) ))      # direct addressing DP:dma
        [ $# -ge 2 ] && printf '%04x\n' $(( 0x$2 & 0xffff ))                     # long address lk
    } | sort -u > "$DIR/cand.txt"; awk '$1=="M" {print $2}' "$ETAT" > "$DIR/connu.txt"; grep -v -F -x -f "$DIR/connu.txt" "$DIR/cand.txt" 2>/dev/null || cat "$DIR/cand.txt"
}
executer() { # executer <keep 0|1> <title> <hex words...> [D addresses to read...]  ->  $DIR/pas.apres: lines "NAME value"
    garder=$1; titre=$2; mots=$3; shift 3
    t=$DIR/pas.txt; nm=$(grep -c '^M ' "$ETAT"); place=$(( 28 - nm )); [ $place -lt 0 ] && place=0
    {
        echo "T 0 $titre"; echo "W $mots"
        sed -n 's/^\([A-Z][A-Z0-9]*\) \([0-9a-fA-F]*\)$/B \1 \2/p; s/^\([MP]\) \([0-9a-fA-F]*\) \([0-9a-fA-F]*\)$/B \1 \2 \3/p' "$ETAT"
        for rg in $REGS; do echo "A $rg $SENT_REG"; done
        awk '$1=="M" {print "A M " $2 " '"$SENT_MEM"'"}' "$ETAT"
        { for adr in "$@"; do echo "$adr"; done; [ $# -eq 0 ] && surveiller $mots; } | head -n $place | sed "s/^/A M /; s/\$/ $SENT_MEM/"
        echo "E"
    } > "$t"
    "$ISA_TEST" "$t" 2>> "$LOG" > "$DIR/pas.out"
    grep -q '^FAIL' "$DIR/pas.out" || { rouge "isa_test returned nothing:"; cat "$DIR/pas.out"; return 1; }
    grep -q '\[[0-9a-f ]*?\]' "$DIR/pas.out" && rouge "  (a register of the state is unknown to isa_test, ignored)"
    # " A: attendu deadbeef1, obtenu 12 data[0100]: attendu 1ffff, obtenu 0000" -> "A 12" / "M 0100 0000"
    sed -n 's/^FAIL[^]]*\]//p' "$DIR/pas.out" | sed 's/  /\n/g' | sed -n \
        's/^data\[\([0-9a-f]*\)\]: [a-z]* [0-9a-f]*, [a-z]* \([0-9a-f]*\)$/M \1 \2/p;
         s/^prog\[\([0-9a-f]*\)\]: [a-z]* [0-9a-f]*, [a-z]* \([0-9a-f]*\)$/P \1 \2/p;
         s/^\([A-Z][A-Z0-9]*\): [a-z]* [0-9a-f]*, [a-z]* \([0-9a-f]*\)$/\1 \2/p' > "$DIR/pas.apres"
    if [ "$garder" = 1 ]; then
        # kept: the registers, the P words set, the D words already in the state, and any D word that became non-zero
        { grep '^P ' "$ETAT"
          awk 'FILENAME==ARGV[1] { if ($1=="M") connu[$2]=1; next }
               $1=="P" { next } $1!="M" { print; next } ($2 in connu) || ($3 != "0000" && $2 >= "0060") { print }' "$ETAT" "$DIR/pas.apres"
        } > "$ETAT.new" && mv "$ETAT.new" "$ETAT"
        printf '%s  %s  | %s\n' "$(date +%H:%M:%S)" "$mots" "$titre" >> "$JOURNAL"
    fi
}
diff_etat() { # diff_etat <before> <after>: what changed
    awk 'FILENAME==ARGV[1] { if ($1=="M"||$1=="P") av[$1" "$2]=$3; else av[$1]=$2; next }
         { if ($1=="M"||$1=="P") { k=$1" "$2; v=$3 } else { k=$1; v=$2 }
           if (!(k in av)) { if (k !~ /^M |^P /) nouveaux=nouveaux" "k"="v; else if (v != "0000") printf "    %-10s %12s -> %s\n", k, "(new)", v }
           else if (av[k] != v) printf "    %-10s %12s -> %s\n", k, av[k], v }
         END { if (nouveaux != "") print "    (first read:" nouveaux ")" }' "$1" "$2"
}
cmd_pas() { # pas <instruction | hex words>
    [ $# -ge 1 ] || { echo "usage: pas <instruction>   e.g. pas LD #0x1234, A   |   pas f020 1234"; return 1; }
    mots=$(asm "$@") || return 1
    pc=$(etat_reg PC); printf '  P[%s] %s   <- %s\n' "${pc:-9000}" "$mots" "$*"
    cp "$ETAT" "$DIR/avant.txt"
    executer 1 "$*" "$mots" || return 1
    gras "  changes:"; diff_etat "$DIR/avant.txt" "$ETAT" | grep . || echo "    (no register or word set changed)"
    printf '  PC=%s  A=%s  B=%s  T=%s  %s\n' "$(etat_reg PC)" "$(etat_reg A)" "$(etat_reg B)" "$(etat_reg T)" "$(drapeaux "$(etat_reg ST0)" "$(etat_reg ST1)")"
}
cmd_essai() { # essai <instruction>: execute without keeping the state
    [ $# -ge 1 ] || { echo "usage: essai <instruction>"; return 1; }
    mots=$(asm "$@") || return 1
    executer 0 "$*" "$mots" || return 1
    gras "  result (state NOT kept):"; diff_etat "$ETAT" "$DIR/pas.apres" | grep . || echo "    (nothing changes)"
}
cmd_d() { # d <address> [n]: read the core's data memory (through a NOP that is not kept)
    [ $# -ge 1 ] || { echo "usage: d <address> [n<=24]"; return 1; }
    a=$(hex "$1") || { rouge "invalid address"; return 1; }; n=${2:-8}; [ $n -gt 24 ] && n=24
    liste=""; i=0; while [ $i -lt $n ]; do liste="$liste $(printf '%04x' $(( a + i )))"; i=$(( i + 1 )); done
    executer 0 "D read" f495 $liste || return 1
    awk -v a=$a 'BEGIN{k=0} $1=="M" { lu[$2]=$3 }
         END { for (i=0;i<'"$n"';i++) { k=sprintf("%04x", a+i); printf "    [%s]=%s", k, (k in lu)?lu[k]:"????"; if ((i+1)%8==0) print "" } if (i%8) print "" }' "$DIR/pas.apres"
    st0=$(etat_reg ST0); echo "    (read by the core with the current state; DP=$(printf '%03x' $(( 0x${st0:-0} & 0x1ff ))); words not set read 0 except mapped registers 0000-005f)"
}
cmd_d_pose() { # d! <address> <words...>: set words in D
    [ $# -ge 2 ] || { echo "usage: d! <address> <word> [word...]"; return 1; }
    a=$(hex "$1") || { rouge "invalid address"; return 1; }; shift
    for m in "$@"; do v=$(hex "$m") || { rouge "invalid word: $m"; return 1; }
        etat_fixe M "$(printf '%04x' $a)" "$(printf '%04x' $(( v & 0xffff )))"; printf '    D[%04x] <- %04x\n' $a $(( v & 0xffff )); a=$(( a + 1 )); done
}
cmd_p_pose() { # p! <address> <instruction | words>: set words in P (preloaded at each step)
    [ $# -ge 2 ] || { echo "usage: p! <address> <instruction|hex words>   (e.g. a subroutine called by CALL)"; return 1; }
    a=$(hex "$1") || { rouge "invalid address"; return 1; }; shift
    mots=$(asm "$@") || return 1
    for m in $mots; do etat_fixe P "$(printf '%04x' $a)" "$m"; printf '    P[%04x] <- %s\n' $a "$m"; a=$(( a + 1 )); done
}
cmd_journal() { gras "--- step log"; tail -n ${1:-30} "$JOURNAL"; }
cmd_log() { gras "--- core warnings (last lines)"; tail -n ${1:-20} "$LOG"; }
cmd_sauve() { [ $# -ge 1 ] || { echo "usage: sauve <file>"; return 1; }; cp "$ETAT" "$1" && echo "state -> $1"; }
cmd_charge() { [ $# -ge 1 ] && [ -r "$1" ] || { echo "usage: charge <file>"; return 1; }; cp "$1" "$ETAT" && echo "state <- $1" && montrer_regs; }

# ---------------------------------------------------------------- cours / arret: run inside the ROM (shell state)
# "arret" sets breakpoints (linear P addresses, 1:8000 = page 1); "cours" starts from the current PC
# (ff80 = reset vector if the state is empty), reads each instruction from the ROM (or from the P words
# IDLE, an address outside the ROM (RAM without a word set), a PC that does not move, or the step budget.
# All of this acts on the SHELL STATE, never on the running c54x_exe (for that: stop / go / dsp).
# Limits (the core restarts from a "registers + words" state at each step): the delay slot of a
# delayed branch (BD, CALLD, RETD...) and the counter of an RPT do not survive from one step to the next.
ARRETS=$DIR/arrets.txt; : >> "$ARRETS"
cmd_arret() { # arret [addr...] | arret -: set / list / clear the breakpoints
    if [ $# -eq 0 ]; then
        [ -s "$ARRETS" ] && { gras "--- breakpoints (P addresses)"; sed 's/^/    /' "$ARRETS"; } || echo "  no breakpoint (arret <addr> [addr...])"; return
    fi
    [ "$1" = - ] && { : > "$ARRETS"; echo "  breakpoints cleared"; return; }
    for s in "$@"; do a=$(hex "$s") || { rouge "invalid address: $s"; return 1; }
        a=$(printf '%x:%04x' $(( a >> 16 )) $(( a & 0xffff ))); grep -q -x -F "$a" "$ARRETS" || echo "$a" >> "$ARRETS"; echo "    breakpoint at $a"; done
}
rom_insn() { # rom_insn <linear P> -> "hex words|mnemonic"; P words set take priority; 1 if outside the ROM
    a=$1; page=$(( a >> 16 )); off=$(( a & 0xffff )); : > "$DIR/i.bin"
    i=0; while [ $i -lt 3 ]; do
        lin=$(( (page << 16) | ((off + i) & 0xffff) )); ad=$(printf '%04x' $(( lin & 0xffff )))
        m=$(awk -v a="$ad" '$1=="P" && $2==a {v=$3} END {print v}' "$ETAT")
        if [ -z "$m" ]; then
            if fb=$(rom_fichier $lin P); then set -- $fb; m=$(od -An -v -tx2 -j $(( (lin - $2) * 2 )) -N 2 "$1" | tr -d ' ')
            elif [ $i -eq 0 ]; then return 1; else m=f495; fi
        fi
        v=$(( 0x$m )); printf "\\$(printf '%03o' $(( v & 255 )))\\$(printf '%03o' $(( v >> 8 )))" >> "$DIR/i.bin"; i=$(( i + 1 ))
    done
    "$OBJDUMP" -D -b binary -m tms320c54x --adjust-vma="0x$(printf '%04x' $off)" "$DIR/i.bin" | sed -n 's/^ *[0-9a-f]*:[[:space:]]*//p' \
      | awk 'NR==1 { w=$1; $1=""; sub(/^ +/,""); m=$0; next } NF>1 { exit } { w=w" "$1 } END { print w "|" m }'
}
cmd_cours() { # cours [N steps]: run from the current PC until a stop
    n=${1:-200}; case $n in ''|*[!0-9]*) echo "usage: cours [max number of steps]"; return 1;; esac
    pc=$(etat_reg PC); xpc=$(etat_reg XPC)
    [ -n "$pc" ] || { etat_fixe PC ff80; etat_fixe XPC 0; pc=ff80; xpc=0; echo "  (empty state: start at reset vector ff80)"; }
    gras "  run from $(printf '%x:%04x' $(( 0x${xpc:-0} )) $(( 0x$pc )))  (budget $n steps; breakpoints: $(tr '\n' ' ' < "$ARRETS"))"
    : > "$DIR/cours_adr.txt"; k=0; motif=""
    while :; do
        pc=$(etat_reg PC); xpc=$(etat_reg XPC); lin=$(( (0x${xpc:-0} << 16) | 0x$pc )); cle=$(printf '%x:%04x' $(( lin >> 16 )) $(( lin & 0xffff )))
        if [ $k -gt 0 ] && grep -q -x -F "$cle" "$ARRETS"; then motif="breakpoint $cle"; break; fi
        [ $k -lt $n ] || { motif="budget of $n steps used up"; break; }
        r=$(rom_insn $lin) || { motif="$cle outside program ROM (RAM with no word set)"; break; }
        mots=${r%%|*}; mn=${r#*|}
        printf '%s\n' "$cle" >> "$DIR/cours_adr.txt"
        case $mn in idle*) printf '    %-7s %-14s %s\n' "$cle" "$mots" "$mn"; motif="IDLE at $cle"; k=$(( k + 1 )); break ;; esac
        executer 1 "cours $cle $mn" "$mots" || { motif="isa_test failed at $cle"; break; }
        k=$(( k + 1 )); pc2=$(etat_reg PC); xpc2=$(etat_reg XPC)
        printf '    %-7s %-14s %-28s -> %x:%04x  A=%s B=%s\n' "$cle" "$mots" "$mn" $(( 0x${xpc2:-0} )) $(( 0x${pc2:-0} )) "$(etat_reg A)" "$(etat_reg B)"
        [ "$pc2" = "$pc" ] && [ "${xpc2:-0}" = "${xpc:-0}" ] && { motif="PC stuck at $cle (loop in place / instruction not executed)"; break; }
    done
    gras "  stop: $motif  ($k steps)"
    gras "  addresses visited ($(sort -u "$DIR/cours_adr.txt" | wc -l) distinct, in order):"
    awk '!(seen[$0]++)' "$DIR/cours_adr.txt" | tr '\n' ' ' | fold -s -w 96 | sed 's/^/    /'; echo
    printf '  PC=%s  A=%s  B=%s  T=%s  %s\n' "$(etat_reg PC)" "$(etat_reg A)" "$(etat_reg B)" "$(etat_reg T)" "$(drapeaux "$(etat_reg ST0)" "$(etat_reg ST1)")"
}

lancer() { # lancer <cmd...>: run, log, show the tail
    gras "  \$ $*"; "$@" > "$DIR/dernier_run.log" 2>&1; rc=$?
    n=$(wc -l < "$DIR/dernier_run.log")
    [ $n -gt 60 ] && echo "  ... ($n lines, all in $DIR/dernier_run.log)"
    tail -n 60 "$DIR/dernier_run.log"; echo "  (exit code $rc)"; return $rc
}
cmd_rejeu() { # rejeu [frames] [-v..]: c54x_exe --rejouer, deterministic FB/SB acquisition
    t=${1:-200}; shift 2>/dev/null; (cd "$HERE" && lancer ./c54x_exe --rom-dir "$ROM_DIR" --rejouer --trames "$t" --verbeux "$@"); }
cmd_banc() { # banc [test|--all|--list] [options dsp_tester]
    [ $# -ge 1 ] || set -- --list; (cd "$HERE" && lancer ./dsp_tester --rom-dir "$ROM_DIR" "$@"); }
cmd_isa() { # isa [-k WORD]: the SPRU172C examples against the core
    (cd "$HERE" && lancer ./isa_test tools/isa_tests.txt "$@"); }

c=${1:-}; [ $# -gt 0 ] && shift
case $c in
    pas) cmd_pas "$@" ;;      essai) cmd_essai "$@" ;;    cours) cmd_cours "$@" ;;
    arret) cmd_arret "$@" ;;  reg) cmd_reg "$@" ;;        etat) cmd_etat ;;
    raz) cmd_raz ;;           d) cmd_d "$@" ;;            'd!') cmd_d_pose "$@" ;;
    'p!') cmd_p_pose "$@" ;;  journal) cmd_journal "$@" ;; log) cmd_log "$@" ;;
    sauve) cmd_sauve "$@" ;;  charge) cmd_charge "$@" ;;
    rejeu) cmd_rejeu "$@" ;;  banc) cmd_banc "$@" ;;      isa) cmd_isa "$@" ;;
    *) echo "coquille.sh: unknown command: $c" >&2; exit 2 ;;
esac
