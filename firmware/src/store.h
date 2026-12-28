/* SPDX-License-Identifier: GPL-3.0-only */
/* Where Dinghy keeps your data in flash, per board (platform.c: settings_*, blob_*, slot_*). Macros and compile-time
 * checks only, so the host tests include it (tests/smk_flash_test.c, tests/set_ab_test.c).
 *
 *              FM-1 (Textura)                SMK-37 (Pro, Elite, MKE-P37)
 *   settings   0xF5000, 0xF6000 (A / B)      0x9D000, 1 sector
 *   scenes     0xF7000.. banks A / B, 4 each -
 *   blobs      none (NBLOB 0)                0x9E000.. NBLOB sectors
 *   slots      none (NSLOT 0)                0xC2000.. NSLOT x SLOT_SECT (USRFLASH, SLOOP's sample slots)
 *   staging    0xF0000 (ota.c)               0xBB000 (ota.c)
 *   owner tag  -                             0xAF000: "SMK37DATA" + DATA_FAMILY (smk_owner_check)
 *
 * Textura's FM-1 data zone (2026-12-28): 0xF0000..0xFF000 at the chip's end, its own STORE_MAGIC ("TXST"). The layout
 * is exclusive to this firmware: a unit running it carries no other firmware's data (the stock V15 / V16 and
 * Frodhes' zones below it are code territory now), so the zone holds exactly what the app persists and nothing else
 * (the PRCT runs to 0xF0000: fm1pkg_make.py FLASH_SIZE, the app slot 0xEA000, app.ld):
 *
 *   0xF0000..0xF4FFF  the update staging (ota.c), 5 x 4 KiB, the UPDATA_PARM record at its end (0xF4F00)
 *   0xF5000           settings A  } set_store.c: a 256-byte record, a save writes the sector the load would not pick,
 *   0xF6000           settings B  } so a power cut mid-save keeps the older record
 *   0xF7000..0xFAFFF  scene bank A  } scenes.c: the 16 user scenes, the two copies written in turn (the same rule)
 *   0xFB000..0xFEFFF  scene bank B  }
 *   0xFF000..0xFFFFF  key_mac (never written)
 *
 * One-time cost, accepted: a unit that carried the earlier store (0xAE000..0xB9FFF, in the stock VM's place,
 * 2026-11-16) loses its settings and scenes when this layout is installed - those sectors are code now and the
 * update loader rewrites them. Nothing was migrated.
 *
 * On the FM-1 the update loader may drop update records anywhere in the data zone (ldr_core.c), but only a sector
 * whose last 256 bytes hold a record with a valid CRC (none of ours do; a settings sector's end is erased). The
 * SMK-37's store is shared by the ports under the fm1-to-smk37 kit's convention: whose data it is says the owner tag,
 * anything else is cleared once at boot (the stock settings, another port's), never parsed. key_mac is never in reach:
 * FL_RANGE_OK below is the app's allow-list, and the RAM flash driver refuses every protected range on its own as
 * well (FL_GUARD, hal/fm1_flash_map.h). */
#pragma once
#include <stdint.h>

#ifndef STORE_MAGIC
#define STORE_MAGIC 0x54535854u                 /* "TXST" (Textura; Dinghy's "DNGY"): settings and blobs (slots: "SLOT") */
#endif
#ifndef NBLOB                                   /* (Frodhes: the app may set fewer, frodhes_store.h; NSLOT 0: none) */
#define NBLOB 0u                                /* blobs: one 4 KiB sector each (Textura: none) */
#endif
#ifndef NSLOT
#define NSLOT 0u                                /* slots: SLOT_SECT sectors each, for something bigger (samples, songs;
                                                 * Textura: none, the FM-1 has no room for them) */
#endif
#define SLOT_SECT 4u

#if BOARD_SMK37
#define SETTINGS_AT 0x0009D000u
#define BLOBS_AT 0x0009E000u
#define OWNER_AT 0x000AF000u                    /* (the kit's place for it) */
#define SLOTS_AT 0x000C2000u
#ifndef DATA_FAMILY
#define DATA_FAMILY "DINGHY"                    /* the owner tag's family: 1..7 of A-Z 0-9 (tools/build.py DATA_FAMILY) */
#endif
#define FL_RANGE_OK(off, n) (FL_IN(off, n, FL_OTA_LO, FL_OTA_HI) || FL_IN(off, n, SETTINGS_AT, SETTINGS_AT + 0x1000u) || \
                             FL_IN(off, n, BLOBS_AT, BLOBS_AT + NBLOB * 0x1000u) || FL_IN(off, n, OWNER_AT, OWNER_AT + 0x1000u) || \
                             FL_IN(off, n, SLOTS_AT, SLOTS_AT + NSLOT * SLOT_SECT * 0x1000u))
#else
#define SETTINGS_AT 0x000F5000u                 /* the settings record A, B (set_store.c) */
#define SETTINGS_B 0x000F6000u
#define SCENES_AT 0x000F7000u                   /* the scene banks A, B (scenes.c), SCENES_SECT sectors in all */
#define SCENES_SECT 8u
#define BLOBS_AT 0x000FF000u                    /* (none: NBLOB 0 - the zone keeps no spare sector; nominal, never
                                                 * written, outside the allow-list: a misuse fails loudly) */
#define SLOTS_AT 0x000FF000u                    /* (none: NSLOT 0) */
#define STORE_HI 0x000FF000u                    /* the store's end: key_mac starts here */
#define TX_OTA 0x000F0000u                      /* the update staging (ota.c), 5 x 4 KiB, the record at its end */
#define OTA_AREA TX_OTA                         /* (ota.c) */
#define FL_RANGE_OK(off, n) (FL_IN(off, n, SETTINGS_AT, STORE_HI) || \
                             FL_IN(off, n, TX_OTA, TX_OTA + 0x5000u))
#endif
#if defined(TX_MIX_SLOTS) && TX_MIX_SLOTS > 4u
#define SCENES_WIN_SECT 16u                     /* a desktop build with more lanes (the plugin): its scene banks in its
                                                 * own window (web/web_hal.c, tests/host.c), twice the room (scenes.c:
                                                 * records twice as long); never the FM-1's flash */
#endif
#ifdef APP_FL_RANGE
/* Frodhes (a platform delta, README): the app's own, tighter allow-list in place of the one above: the update staging,
 * the settings sector and APP_FL_RANGE (frodhes_store.h: the preset bank A / B, the pattern A / B; on the SMK-37 also
 * the owner tag) */
#undef FL_RANGE_OK
#define FL_RANGE_OK(off, n) (FL_IN(off, n, FL_OTA_LO, FL_OTA_HI) || FL_IN(off, n, SETTINGS_AT, SETTINGS_AT + 0x1000u) || \
                             APP_FL_RANGE(off, n))
#endif
#include "../hal/fm1_flash_map.h"           /* (Frodhes: relative, as midi_uart.c's fm1_uart.h: the host builds have no -Ifirmware/hal) */
#define SECTOR_MAX (4096u - 12u)                /* settings, a blob: the sector minus the header */
#define SLOT_MAX (SLOT_SECT * 0x1000u - 12u)

#if BOARD_SMK37
_Static_assert(SETTINGS_AT >= FL_DATA_LO && SETTINGS_AT + 0x1000u <= BLOBS_AT, "SMK store: settings outside FL_DATA");
_Static_assert(BLOBS_AT + NBLOB * 0x1000u <= OWNER_AT && OWNER_AT + 0x1000u <= FL_DATA_HI, "SMK store: blobs / owner tag");
#if NSLOT
_Static_assert(SLOTS_AT >= FL_SMP_LO && SLOTS_AT + NSLOT * SLOT_SECT * 0x1000u <= FL_SMP_HI, "SMK store: slots outside FL_SMP");
_Static_assert(FL_WIN_SAFE(SLOTS_AT, SLOTS_AT + NSLOT * SLOT_SECT * 0x1000u), "SMK store: the slots overlap a protected range");
#endif
_Static_assert(FL_WIN_SAFE(SETTINGS_AT, OWNER_AT + 0x1000u), "SMK store: overlaps a protected range");
_Static_assert(sizeof DATA_FAMILY - 1u >= 1u && sizeof DATA_FAMILY - 1u <= 7u, "SMK store: family 1..7 characters");

/* the 16-byte owner tag: "SMK37DATA" + the family, zero padded (a 7-letter family fills it, no NUL) */
static void smk_owner_tag(uint8_t tag[16])
{
    static const char FAM[] = DATA_FAMILY;
    uint32_t i;
    for (i = 0; i < 16u; i++)
        tag[i] = i < 9u ? (uint8_t)"SMK37DATA"[i] : i - 9u < sizeof FAM - 1u ? (uint8_t)FAM[i - 9u] : 0u;
}
#else
/* the map above: the data zone at the chip's end, key_mac next to it, nothing else */
#define TX_SECTOR_OK(at) ((at) % 0x1000u == 0u && FL_GUARD(at, 0x1000u))
_Static_assert(SETTINGS_B == SETTINGS_AT + 0x1000u && SCENES_AT == SETTINGS_B + 0x1000u &&
               SCENES_AT + SCENES_SECT * 0x1000u == STORE_HI && STORE_HI == 0xFF000u && NBLOB == 0u && NSLOT == 0u,
               "FM-1 store: settings A / B, the scene banks, in this order, filling the data zone");
_Static_assert(TX_OTA + 0x5000u == SETTINGS_AT && TX_OTA == 0xF0000u,
               "FM-1 store: the staging first, then the settings; the zone starts at 0xF0000");
_Static_assert(TX_SECTOR_OK(SETTINGS_AT) && TX_SECTOR_OK(SETTINGS_B) && TX_SECTOR_OK(SCENES_AT) &&
               TX_SECTOR_OK(SCENES_AT + (SCENES_SECT - 1u) * 0x1000u) && TX_SECTOR_OK(TX_OTA) &&
               TX_SECTOR_OK(TX_OTA + 0x4000u),
               "FM-1 store: every sector it writes in the allow-list");
_Static_assert(!FL_GUARD(0xFF000u, 0x1000u) && !FL_GUARD(0xE0000u, 0x1000u) && !FL_GUARD(0x93000u, 0x1000u) &&
               !FL_GUARD(0xAE000u, 0x1000u) && !FL_GUARD(0xB9000u, 0x1000u),
               "FM-1 store: key_mac, the code zone, and the old store's place are outside the allow-list");
#endif
