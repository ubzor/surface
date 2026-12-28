/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments */
/* App entry. The SPL maps app.bin at XIP 0x02000120 and jumps to its first
 * byte with r0 = boot-parameter block (0x01C7FE08, inside the vector table).
 * The SPL expects `goto +4; rts` as the first instruction. The core state
 * the SPL left is saved first; then interrupts off and our stacks. */
	.section .text.crt0,"ax",@progbits
	.globl _start
_start:
	goto 1f
	rts
1:	r1 = icfg
	r2 = psr
	cli
	r3 = 0x1C07F00		/* STATUS (debug area) */
	[r3 + 0x20] = r1	/* icfg as handed over */
	[r3 + 0x24] = r2	/* psr */
	[r3 + 0x28] = r0	/* boot-parameter pointer */
	r1 = sp
	[r3 + 0x2C] = r1
	r1 = ssp
	[r3 + 0x30] = r1
	/* The SFC plain window, fixed before any fetch of the app area above 0x93000 (the old VM start): below
	 * 0x020EC000 (flash 0xF0000) XIP reads are decrypted (the app area is SFC-encrypted by the package with
	 * the unit's chip key), above it plain (Textura's data zone, store.h). The SPL may still hold the window
	 * at the stock place, which would read our code above it plain; it may also have XIP-cached lines there
	 * under the old window, so they are dropped (a line holds decoded bytes: flushinv [a], 32 B a line).
	 * (The state dump above goes first: this block spends r1 / r2.) */
	r1 = 0x40300
	r2 = [r1]
	r2 = r2 & ~2
	[r1] = r2
	r1 = 0x4030C
	r2 = 0x020EC000
	[r1] = r2
	r1 = 0x40308
	r2 = 0x07FFFFFF
	[r1] = r2
	r1 = 0x40300
	r2 = [r1]
	r2 = r2 | 2
	[r1] = r2
	r1 = 0x0208F000
	r2 = 0x020EC000
2:	flushinv [r1]
	r1 = r1 + 32
	if (r1 != r2) goto 2b
	sp = _ustack_top
	ssp = _sstack_top
	call fm1_cstart
	goto .
