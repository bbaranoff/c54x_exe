# Couverture du shadow ROM TI contre libosmocoding (état au 2026-12-09)

Relevé avant toute extension. ROM : `~/.cache/dspcon/rom/calypso_dsp.*.bin`, identique à
`rom/SHA256SUMS.3606` (6/6 fichiers, `sha256sum -c`).

Il n'existe pas de répertoire `tests/rom-tx`. Deux mécanismes comparent la ROM à libosmocoding :

1. **`dsp_tester`** (`tools/dsp_tester.c`, hors ligne). Le cœur C54x exécute la ROM ; l'ARM
   osmocom-bb et la BTS sont simulés (`tools/dsp_banc_commun.c`). Rejouable par
   `make dsp_tester OSMOBB=<arbre firmware osmocom-bb> && ./dsp_tester --all`.
2. **Shadow en direct** (`PONT_TX_OMBRE=1`, `src/pont.c`). Sur le banc réel, chaque bloc
   SDCCH montant de la ROM est comparé à `gsm0503_xcch_encode`. Ni vecteurs enregistrés ni
   graine : il compare ce que le mobile envoie.

## dsp_tester : bilan actuel

**11 PASS, 2 FAIL**, identique avant la refonte (qosmo 90a9f934 + c54x_exe 2997613).

| Test | Sens | Canal / tâche | Vecteurs | Référence | Résultat |
|---|---|---|---|---|---|
| boot | - | chargeur, `dsp_power_on` | 1 | état API | PASS |
| idle | - | aucune tâche | 100 trames | état API | PASS |
| checksum | - | tâche 33 | 1 | a_pm | PASS |
| fb0 / fb1 / fbpos / fb-afc | descendant | FCCH (tâche 5) | 1 essai chacun | TOA, angle | PASS |
| sb | descendant | SCH (tâche 6) | 20 SCH | CRC, BSIC, T1/T2/T3 | PASS |
| fbsb | descendant | FB0 → FB1 → SB | 1 enchaînement | prim_fbsb.c | **FAIL** : SB non décodé après FB1 (essai 1 CRC ok mais fn=31 au lieu de 30, essai 2 CRC KO) |
| nb | descendant | BCCH (tâche 24, ALLC) | 8 blocs | `gsm0503_xcch_encode` | **FAIL** : 0/8, contenu faux sans FIRE (L2 `00 02 fe 34..` au lieu de `00 01 fa 00..`) |
| rach | montant | RACH (tâche 10) | 5 RA aléatoires, **BSIC 7 seulement** | `gsm0503_rach_ext_encode` + burst final du script TSP | PASS 5/5 |
| tx-sdcch | montant | SDCCH/4 n0 (tâche 12) | 6 blocs = 24 bursts | `gsm0503_xcch_encode` | PASS 24/24 |
| tx-sdcch-a5 | montant | SDCCH/4 n0 + A5/1 | 6 blocs = 24 bursts, **un seul Kc** (`12 34 56 78 9a bc de f0`) | `xcch_encode` XOR `osmo_a5` | PASS 24/24 |

Le banc réel décode pourtant le BCCH. L'échec `nb` vient donc du banc simulé (burst
synthétique ou attente du test), pas forcément de la ROM. Il n'est pas expliqué ici.

## Coeur C54x (isa_test)

`./isa_test tools/isa_tests.txt` : **210 exemples, 210 ok, 0 FAIL, 22 non assemblés**.
Les exemples viennent du manuel SPRU172C, avec 102 mnémoniques distincts. Les cas les plus
présents utilisent AR3, FRCT, PC, SP et DP. Les errata du manuel sont notés en commentaire dans
le fichier. Il n'y a pas de test ciblé par mode (OVM, SXM, C16, circulaire, RPT, retardés)
indépendant des exemples du manuel.

## Ce qui n'est pas couvert

| Canal | Sens | Couvert ? |
|---|---|---|
| RACH, autres BSIC, RA aux bornes (00, ff) | montant | non (5 RA aléatoires, BSIC 7) |
| FACCH/F | montant | non |
| TCH/FR, TCH/EFR (parole, silence) | montant | non |
| SACCH sur TCH | montant | non |
| A5/1 montant, Kc et fn variés | montant | non (un seul Kc) |
| Tous canaux en réception, sans bruit puis avec bruit | descendant | BCCH seulement, en échec |
| Compte de cycles par trame | - | non (le cœur compte des instructions, pas des cycles) |

## Qui code l'uplink sur le banc réel

Le pont (`osmo-operator/pont/dsp/uplink.py`) lit les bursts finaux de la ROM dans
`/dev/shm/calypso_tx_rom` (publiés par c54x_exe, `MONTANT_ROM_TX=1`). Il les envoie tels quels
à la BTS quand `PONT_UL_RAW=1`. Environnement relevé sur le banc en marche : `PONT_UL_RAW=1`,
`PONT_UL_RAW_TCH=1`.

- RACH, SDCCH, SACCH, FACCH : par la ROM.
- TCH/F : par la ROM (`PONT_UL_RAW_TCH=1`, réglé par osmo-operator `14-demarrage.sh`).
  Avec `--gapk`, la voix revient au vocodeur hôte (`PONT_UL_RAW_TCH=0`).
- TCH/H : toujours codé par l'hôte (`TCHH_HOTE` : la ROM émulée n'émet aucun burst montant
  sur un TCH/H).
- `PONT_UL_RAW_SACCH_T=0` par défaut : SACCH/T en mesure seulement.
- `PONT_UL_RAW_DCCH_HOTE=1` (non actif) : SDCCH et SACCH repris par l'hôte.
