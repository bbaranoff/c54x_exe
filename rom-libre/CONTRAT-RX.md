# Réception : ce que la ROM doit programmer et écrire

Relevé le 2026-12-09 en traçant les PORTW et PORTR de la ROM TI (3606) pendant les tests
`fb0`, `sb` et `nb` de `dsp_tester`. Les registres sont ceux de CAL207, ch. 11 et 12.

## Entrées : RIF et DMA2 (canal RX), côté DSP

| Port | Valeur | PC (ROM TI) | Rôle |
|---|---|---|---|
| F800 | 6666 | b369 | initialisation |
| FA00 | 0380 | b375 | INTH du DSP |
| F801 | 01FF | b398 | initialisation |
| FC20 | 7002 | b3ba | DMA2_RAD : adresse RHEA du RIF RX |
| FC22 | 0002 | b3c0 | DMA2_RDPTH (octets) |
| 0003 | 3920 / 3922, 3CA0 / 3CA2 | a67b, a681 | SPCR du RIF : RRST en deux écritures (§12.6) |
| FC24 | 099C | a5e8 | DMA2_AAD (octets dans l'API) : données en DSP 0x0CCE |
| FC26 | FB 00C0, SB 02FC, NB 025C | a5ef | DMA2_ALGTH (octets) : FB 96 mots par page, SB 191 échantillons complexes, NB 151 |
| FC28 | FB 04A9 ; SB et NB 04AD, puis 05BE | a5f6, a646 | DMA2_CTRL : ENABLE, MAS, IRQ_MODE, DIRECTION ; +ONE_SHOT (bit 2) pour SB et NB |
| 0003 | 5922 / 7922 / 5D22 | a626, a634, b59d | SPCR : ouverture de la réception |
| 0002 | 0179, 017B | b572, b579 | registre 2 du RIF |
| F900 | 0 / 2 / 4 | partout | API control (calypso_xio.c) |

La fin de transfert lève INT10n, vecteur 30, bit 14 de l'IMR. Les échantillons I/Q
(entiers 16 bits, I puis Q) sont alors en 0x0CCE.

## Sorties (API, mots de données DSP)

| Mot | Adresse | Écrit par |
|---|---|---|
| d_fb_det | 0x08F8 | FB : 1 si FCCH trouvé |
| a_sync_demod : TOA, PM, ANGLE, SNR | 0x08FA..0x08FD | FB et SB |
| a_sch[5] | page R + 15..19 | SB : a_sch[0] bit CRC, a_sch[3..4] SCH décodé |
| a_cd[15] | NDB | NB (ALLC 24) : en-tête, puis 23 octets avec contrôle FIRE |
| a_serv_demod[4], a_pm[3] | page R + 8..14 | NB, PM |

## Ordre de travail prévu

1. **FB.** Programmer DMA2 et le RIF comme ci-dessus. Détecter la tonalité FCCH, une
   rotation de +π/2 par symbole, avec la corrélation z[n]·conj(z[n−1]). Écrire d_fb_det, le
   TOA et l'angle.
2. **SB.** Démodulation différentielle (GMSK ≈ MSK), recherche de la séquence d'entraînement
   étendue de 64 bits, Viterbi en décision dure sur le code (78 → 39 bits), CRC de 10 bits,
   puis a_sch.
3. **NB.** Démodulation, 2 × 57 bits, désentrelacement sur 4 bursts, Viterbi (456 → 228),
   FIRE, puis a_cd.

## État (2026-12-09)

- **FB** : fait. Le TOA rendu suit la convention de la ROM TI : 18 symboles avant la position
  nominale (8755 = 7 × 1250 + 5 sur le banc). Le firmware en déduit la trame du SB par une
  division tronquée (`prim_fbsb.c`) ; avec la position nominale il vise une trame trop tard.
- **SB** : fait. `sb` 20/20, `fbsb` (FB0, FB1, SB) passe. La démodulation différentielle ne
  suffit pas sur la forme d'onde du banc (24 % d'erreurs binaires avec son filtre à trois
  coefficients) : la ROM estime le canal sur la séquence d'entraînement (4 coefficients) et
  égalise par Viterbi à 8 états, puis décode le code convolutif et contrôle le CRC.
  - SPCR : 3920h puis 5922h. 7922h masque le DMA (bit 13) : écrit avant le transfert, la
    fenêtre arrive vide.
  - Page : DMA2_CTRL bascule CURRENT_PAGE (bit 4) à la fin du transfert ; relu à 1 dans l'IT,
    la fenêtre est en page 0.
  - Coût : 208 800 cycles au plus dans une trame, contre 27 650 pour la ROM TI, soit 43 % du
    budget de 480 000 (380 906 avec 16 états et la métrique en sous-programme). Reste à
    gagner : adressage direct ou indirect au lieu des adresses absolues.
  - Non mesurés : ANGLE (0), SNR (4000h), PM (non calibré). TOA à 2 symboles près.
- **NB** : fait (tâches descendantes 17 à 27, testé avec ALLC 24). Fenêtre de 151 échantillons,
  corrélation sur les 16 symboles centraux de la séquence d'entraînement (TSC de `d_ctrl_system`),
  canal de 4 coefficients, égaliseur de Viterbi à 8 états par demi-burst, 2 × 57 bits **décidés**
  (pas de valeur souple), désentrelacement, Viterbi du code déroulé en papillons, FIRE, `a_cd`
  (`[0]` 8000h ou 8040h, `[2]` bits codés corrigés, `[3..14]` les 23 octets).
  - `nb` 8/8, `rx-xcch` 200/200, décalage de fenêtre 0 à 6 échantillons : 8/8.
  - TOA = rang du canal + 3 : égal à celui de la ROM TI (début du burst + 2) pour un décalage de
    1 à 6 ; à 0 la ROM libre rend 3, la TI 2.
  - Sous bruit (`rx-bruit`, blocs justes sur 100) : 4,9 dB 88 contre 98 pour la TI, 3,0 dB 21
    contre 57. C'est le prix de la décision dure ; les valeurs souples restent à faire.
  - Coût : 285 179 cycles au plus (trame du 4e burst), budget 480 000.
  - PM non calibré ; ANGLE 0 et SNR 4000h, non mesurés. Les bits de vol (stealing) ne sont pas lus.
  - Non testé : les autres tâches (NP, DDL, ADL...), le TCH (FACCH, parole), le déchiffrement A5.

Les tests `fb0`, `sb` et `nb` tournent sans bruit. `rx-bruit` mesurera la perte d'une
démodulation dure par rapport au MLSE de la ROM TI.
