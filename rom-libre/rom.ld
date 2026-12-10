/* SPDX-License-Identifier: GPL-2.0-or-later */
SECTIONS
{
  .text 0x7000 : { *(.text) }
  .boot 0xE000 : { *(.boot) }
  .vect 0x6F80 : { *(.vect) }     /* placed at FF80h by construire.sh; linked below .text, which may grow to DFFFh */
}
