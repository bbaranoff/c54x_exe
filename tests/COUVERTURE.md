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

## dsp_tester : bilan après les étapes 1 à 3

Une commande : `tests/shadow.sh` (vérifie le SHA de la ROM avant et après, écrit les vecteurs dans
`tests/vecteurs/`). **22 PASS, 1 FAIL.** Le relevé initial (11 PASS, 2 FAIL) est dans l'historique
git de ce fichier ; les deux échecs d'alors (`nb`, `fbsb`) venaient du banc, pas de la ROM
(commit 7bfc4ea).

| Test | Sens | Canal / tâche | Vecteurs | Référence | Résultat |
|---|---|---|---|---|---|
| boot, idle, checksum | - | chargeur, aucune tâche, tâche 33 | - | état API | PASS |
| fb0 / fb1 / fbpos / fb-afc | descendant | FCCH (tâche 5) | 1 essai chacun | TOA, angle | PASS |
| sb | descendant | SCH (tâche 6) | 20 SCH | CRC, BSIC, T1/T2/T3 | PASS |
| fbsb | descendant | FB0 → FB1 → SB | 1 enchaînement | horloge de la cellule au SCH | PASS |
| nb | descendant | BCCH (tâche 24) | 8 blocs | `gsm0503_xcch_encode` | PASS 8/8 |
| rach, rach-v | montant | RACH (tâche 10) | 320 : 64 BSIC × RA 00/ff/55/aa + 64 aléatoires | `gsm0503_rach_ext_encode` | PASS 320/320 |
| rach-c | montant | RACH, l1rom contre la ROM | 320 | ROM | PASS 320/320 |
| tx-sdcch, tx-sdcch-v | montant | SDCCH/4 (tâche 12) | 208 blocs (zéros, uns, damiers, aléatoires, fn aux bornes) | `gsm0503_xcch_encode` | PASS |
| tx-sdcch-a5, tx-a5-v | montant | SDCCH/4 + A5/1 | 208 blocs, 13 Kc, fn variés | `xcch_encode` XOR `osmo_a5` | PASS |
| tx-facch | montant | FACCH/F (tâches 13+14) | 208 blocs | `gsm0503_tch_fr_encode` | PASS 832/832 bursts |
| tx-tch-fr | montant | TCH/F parole FR | 208 trames (ordre TI) | `gsm0503_tch_fr_encode` | PASS 832/832 |
| tx-tch-efr | montant | TCH/F parole EFR | 208 trames | `gsm0503_tch_fr_encode` (EFR) | **FAIL** 5/832 : 1er écart bloc 1 (trame tout à un), fn 8, 3 bits faux |
| tx-sacch-tch | montant | SACCH/TF (tâche 14) | 200 blocs | `gsm0503_xcch_encode` | PASS 805/805 bursts |
| rx-xcch | descendant | BCCH (tâche 24) | 200 blocs, sans bruit | vecteur émis, et hôte `gsm0503_xcch_decode` | PASS 200/200 |
| rx-bruit | descendant | BCCH sous bruit gaussien | 12 niveaux × 100 blocs | courbe `tests/vecteurs/rx-bruit.csv`, sans seuil | mesure |

## Coeur C54x

- `./isa_test tools/isa_tests.txt` : exemples de SPRU172C, **210 ok, 0 FAIL, 22 non assemblés**.
- `tests/coins.sh` : 40 coins de SPRU131G (OVM, SXM, FRCT, arrondi, SMUL, SST, C16, adressage
  circulaire, RPT/RPTZ, branchements retardés et conditionnels), chacun citant sa page.
  **35 ok, 5 FAIL** :
  - n° 4 (p. 4-12) : `BC pmad, AOV` n'est pas pris avec OVA=1 et OVA n'est pas effacé.
    `c54x_cond_true` (qosmo `c54x_decode.c`) lit OVA au bit 8 et OVB au bit 9 de ST0 ; SPRU131G
    les place aux bits 10 et 9, le bit 8 est celui de DP. Un test AOV/ANOV lit donc DP et efface
    son bit 8.
  - n° 19, 20 (p. 4-23) : MAC 8000h × 8000h en mode fractionnaire. Le produit est gardé sur
    32 bits signés (`int32_t mac_prod`) : +2^31 devient -2^31. SMUL n'est pas modélisé.
  - n° 21, 22 (p. 4-15) : SST (saturation à l'écriture) n'est pas modélisé ; STH écrit les
    bits 31-16 sans saturer.

## Ce qui n'est pas couvert

| Point | Pourquoi |
|---|---|
| TCH/H, AMR | le banc simulé ne programme que TCH/F ; sur le banc réel la ROM émulée n'émet pas sur TCH/H |
| Réception autre que BCCH (SDCCH, SACCH, TCH) | non écrit à ce stade |
| RPT et interruptions masquées pendant la répétition (p. 6-20) | `isa_test` ne sait pas injecter d'interruption |
| Compte de cycles par trame | étape 4 |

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

## ROM libre : vocodeur FR et chemin l1phy (`tests/vocodeur.sh`)

Le vocodeur plein débit de la ROM libre (`rom-libre/vocodeur.s`, GSM 06.10) est porté de libgsm
1.0.22. Une commande : `tests/vocodeur.sh`. Elle construit la ROM libre dans un dossier
temporaire et écrit les vecteurs dans `tests/vocodeur/`. Graine fixe.

| Test | Ce qui est vérifié | Référence | Résultat |
|---|---|---|---|
| `vocodeur_test dec` | `fr_dec`, appelé seul dans le cœur émulé, sur 5000 trames : moitié paramètres aléatoires sur toute leur plage, moitié voix synthétique codée par libgsm. L'état est gardé d'une trame à l'autre. | `gsm_decode` | PASS 5000/5000, bit à bit |
| `vocodeur_test enc` | `fr_enc` sur 5000 trames de 160 échantillons : voix, bruit plein échelle, silence, sinus, tons graves, carrés saturants | `gsm_encode` (76 paramètres) | PASS 5000/5000 |
| `tx-l1phy` | Micro injecté sur le port voix (IT 20, 960 échantillons pour 26 trames, comme `calypso_vsp.c`), sans trame de l'ARM et vocodeur non coupé. La ROM code les tranches qu'elle a lues, et l'émet. | `gsm0503_tch_fr_decode` des bursts émis == `gsm_encode` des mêmes tranches | PASS 231/231 trames, lecture du micro à la suite |
| `rx-l1phy` | Parole FR reçue sur l'air : paramètres décodés par la ROM, puis échantillons DXR | `gsm_explode` des trames reçues ; `gsm_decode` des blocs de l'anneau | PASS 210/210 blocs, 34006/34006 échantillons |

`tx-l1phy` et `rx-l1phy` lisent les anneaux de la ROM libre par `rom.sym`. La ROM TI ne les
expose pas : sous `tests/shadow.sh` ces deux tests échouent par construction.

Charge : au plus 395 000 cycles par trame quand la ROM code la parole, et 343 000 quand elle la
décode. Le budget est de 480 000 cycles (4,615 ms à 104 MHz).

Les tests TCH de `dsp_tester` posent désormais les sourdines du vocodeur
(`B_MUTE_VOCODEC_UL/DL`) comme le fait l1s (`prim_tch.c:101-111`). En mode gapk, le mobile porte
les trames ; en mode l1phy, il ne les porte pas. `tx-tch-trou` est le mode gapk : sans trame de
l'ARM, on attend toujours la trame de silence.
