#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""The device-only platform paths no host build runs (make fw-test), checked in their source: what each guards
against is said with its check. Exit 1 on a failed check."""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
fails = 0


def check(ok, what):
    global fails
    print(("ok    " if ok else "FAIL  ") + what)
    fails += not ok


def src(name):
    return (ROOT / "firmware" / "src" / name).read_text(encoding="utf-8")


def body(text, head):
    """a function's body: from its head's line to the first column-0 closing brace"""
    m = re.search(r"^" + re.escape(head) + r"\n\{(.*?)^\}\n", text, re.S | re.M)
    return m.group(1) if m else ""


# USB RESCUE (recovery.c) drops the MIDI ring every step: nothing plays there, and a full ring makes usb.c hold EP1 OUT
# (NAK, ep1_take: fewer than EP1_ROOM slots free), so the installer's SysEx never arrives (Frodhes 1004e7bdc)
step = body(src("recovery.c"), "static void recovery_step(void)")
check(bool(re.search(r"while \(midi_get\(&st, &d1, &d2\)\)\s*(/\*.*?\*/\s*)?;", step, re.S)),
      "recovery: recovery_step drains the MIDI ring (a full ring held EP1 OUT: USB RESCUE took no installer)")
check(bool(re.search(r"if \(MQ - \(mi_w - mi_r\) < EP1_ROOM\)\n\s+return 0;", src("usb.c"))),
      "recovery: ... the ring's back-pressure on EP1 (what the drain is for) still there")

# the USB audio's EP4 poll (usb.c uac_ep4_poll, uac_service's and uac_slot's; tests/uac_check.py runs it): sie_rd returns 0 when the SIE does not answer, and 0 read as TxPktRdy
# clear queued a new packet over the one still waiting (its 44 frames lost, uncounted). A timed-out INDEX write or
# TXCSR1 read is "still queued", counted in uac.sie_to (Frodhes 76404313d)
svc = body(src("usb.c"), "static uint32_t uac_ep4_poll(uint32_t probe)")
m = re.search(r"sie_wr\(S_INDEX, 4\);(.*?)if \(csr & 0x01u\)", svc, re.S)
check(bool(m) and "usb.timeouts" in m.group(1) and "sie_to++" in m.group(1),
      "usb: a timed-out SIE access in the EP4 poll is still queued (sie_rd's 0 queued a packet over a waiting one)")

# the 48 kHz USB tap (usb.c uac_tap48): the 160 / 147 FIR's phases gain up to 1.67 on a loud high passage, so a signal
# the limiter kept at 24000 overshot full scale and was clamped flat; above UAC_KNEE (24576) the excess is halved before
# the clamp, both channels, nothing changes below it (Frodhes 9f896abeb)
usb = src("usb.c")
tap = body(usb, "static FR_RAM __attribute__((noinline)) void uac_tap48(const int32_t *out, uint32_t n)")
knee = re.search(r"#define UAC_KNEE (\d+)", usb)
ok = bool(knee) and int(knee.group(1)) == 24576
for ch in ("vl", "vr"):
    k = tap.find(f"if ((uint32_t)({ch} + UAC_KNEE) > 2u * UAC_KNEE)")
    c = tap.find(f"{ch} = {ch} < -32768 ? -32768 : {ch};")
    ok = ok and 0 <= k < c and f"{ch} = {ch} > 0 ? UAC_KNEE + (({ch} - UAC_KNEE) >> 1) : -UAC_KNEE - ((-{ch} - UAC_KNEE) >> 1);" in tap
check(ok, "usb: the 48 kHz tap's knee before its clamp (UAC_KNEE 24576, both channels: a loud passage clamped flat)")

# the USB audio's EP4 poll on the host's IN token and the flash slices right after a packet (Frodhes 0.9.9; usb.c is
# run by tests/uac_check.py, this is platform.c's side): both on, TIMER5 hands uac_tick its folded ticks every tick
# (and no fixed 2 kHz uac_service in the render), the slice gate before fm1_flash.h, the rescue's own 2 kHz poll
plat = src("platform.c")
t5 = body(plat, "void fm1_timer5_irq(void)")
check(re.search(r"#define FELUCCA_UAC_PHASE 1\b", plat) is not None and re.search(r"#define FELUCCA_UAC_ALIGN 1\b", plat)
      is not None and "uac_tick(n);" in t5 and "#if FELUCCA_UAC_PHASE\n    if (in_audio)\n        return;" in t5 and
      plat.find("#define FL_SLICE_OK() uac_slice_ok()") < plat.find('#include "fm1_flash.h"') and
      "#define FL_SLICE_OK() uac_slice_ok()" in plat and
      "#if FELUCCA_UAC_PHASE\n        uac_service();" in src("recovery.c"),
      "usb: the EP4 poll follows the IN token (TIMER5 uac_tick), each flash slice after a packet (FL_SLICE_OK)")

# the update staging (platform.c, store.h): fixed at 0xF0000, Textura's own data zone at the chip's end (the layout
# is exclusive: the unit carries no other firmware's data, so there is nothing to pick around). At power-on, once
# the flash is known, a leftover staging is erased so the SPL does not re-enter the loader (ota_boot_cleanup); the
# USB rescue (OCT- at power-on) does no flash write just for entering it
plat = src("platform.c")
check("tx_ota_pick" not in plat and "tx_ota_area" not in plat and "TX_OTA_V15" not in plat,
      "ota: no per-unit staging place left (the exclusive layout: store.h TX_OTA)")
check(re.search(r"flash_ok = FL_JEDEC_OK\(FL_FAR\(fl_jedec_ram\)\(\)\);\n#endif\n    ota_boot_cleanup\(\);", plat)
      is not None, "ota: the leftover staging erased at power-on, once the flash is known")
store = src("store.h")
check("#define TX_OTA 0x000F0000u" in store and "#define OTA_AREA TX_OTA" in store and "#ifndef OTA_AREA" in src("ota.c"),
      "ota: ota.c stages at store.h's TX_OTA (0xF0000), Textura's data zone")
ldr = (ROOT / "firmware" / "loader" / "ldr_core.c").read_text(encoding="utf-8")
check("#define LDR_APP_HI 0xF0000u" in ldr and "#define LDR_REC_LO 0xF0000u" in ldr and "#define LDR_REC_HI 0xFF000u" in ldr,
      "ota: the loader writes the app area to 0xF0000 and drops records in the data zone, below key_mac")

sys.exit(1 if fails else 0)
