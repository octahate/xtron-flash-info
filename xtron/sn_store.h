/* Power-safe writing of 64 KB blocks on the Xtron Pro's storage chip.
 *
 * IDENTICAL COPY in GameBoy-xtron, Arduboy-emu, Pico8-xtron and Xtron-Flash-Info (xtron/sn_store.h).
 * Change all four together; GameBoy-xtron/tests/test_power_cut.cpp checks this.
 *
 * SNORFS (the system's file system) keeps exactly ONE spare block. If it ever finds two blocks
 * without a valid header it refuses to mount, and may format the chip. So a block must never be
 * erased in place: a power cut during that erase would make a second one. Like SNORFS's own
 * swapRow(), we fill the spare, verify it, give it the logical number, and only then erase the
 * old block, which becomes the new spare. Before the switch the old content counts, after it the
 * new one. The PHYSICAL block number of the content changes each time. */
#ifndef SN_STORE_H /* not "pragma once": the tests include several copies */
#define SN_STORE_H
#include <stdint.h>
#include <string.h>

#define SN_MAGIC   0x3576348Eu
#define SN_FREE    0xD09FF063u
#define SN_COPIED  0x4601C6DCu
#define SN_ROWS    255u

enum { SN_OK = 0, SN_E_MAP = -21 /* block table not as expected: touch nothing */, SN_E_FLASH = -22 /* write failed, old data in place */ };

typedef void (*SnReadFn)(uint32_t addr, uint8_t *buf, uint32_t len);
typedef int  (*SnProgFn)(uint32_t addr, const uint8_t *buf, uint32_t len);
typedef int  (*SnEraseFn)(uint32_t addr);

static struct {
    SnReadFn rd; SnProgFn pr; SnEraseFn er;
    uint8_t phys[SN_ROWS];  /* logical -> physical block */
    uint8_t spare, meta;    /* meta = number of file-list blocks; never ours */
} g_sn;

static inline uint32_t sn_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline void sn_put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static int sn_set(uint32_t p, uint32_t off, uint32_t v, uint32_t n) { /* 0xFF bytes leave the flash unchanged */
    uint8_t t[20]; memset(t, 0xFF, sizeof t);
    for (uint32_t i = 0; i < n; i++) t[off + i] = (uint8_t)(v >> (8u * i));
    return g_sn.pr(p << 16, t, sizeof t);
}

static int sn_make_spare(uint32_t p, uint32_t erase_count) {
    uint8_t h[20], v[20];
    memset(h, 0xFF, sizeof h);
    sn_put32(h, SN_MAGIC); h[4] = 0; h[5] = g_sn.meta; sn_put32(h + 8, erase_count);
    if (g_sn.er(p << 16) != 0 || g_sn.pr(p << 16, h, sizeof h) != 0) return SN_E_FLASH;
    if (sn_set(p, 12, SN_FREE, 4) != 0) return SN_E_FLASH;
    sn_put32(h + 12, SN_FREE);
    g_sn.rd(p << 16, v, sizeof v);
    return memcmp(h, v, sizeof h) ? SN_E_FLASH : SN_OK;
}

/* Read the block table, by the rules of SNORFS readHeaders(); anything unexpected means hands off.
 * Only writes to clean up the spare after an interrupted write. */
static int sn_load(SnReadFn rd, SnProgFn pr, SnEraseFn er) {
    uint8_t h[20], have[SN_ROWS]; int spare = -1, dirty = 0; uint32_t spare_ec = 0, sum = 0;
    g_sn.rd = rd; g_sn.pr = pr; g_sn.er = er; g_sn.meta = 0;
    memset(have, 0, sizeof have);
    for (uint32_t p = 0; p < 256u; p++) {
        rd(p << 16, h, sizeof h);
        int valid = sn_le32(h) == SN_MAGIC && h[4] == 0;
        uint32_t id = (uint32_t)h[6] | ((uint32_t)h[7] << 8);
        if (valid && id != 0xFFFFu && sn_le32(h + 16) == SN_COPIED) {
            if (id >= SN_ROWS) return SN_E_MAP;
            if (!have[id]) { /* only blocks in use are trusted: a half-erased spare can hold garbage */
                if (g_sn.meta && h[5] != g_sn.meta) return SN_E_MAP;
                g_sn.meta = h[5]; sum += sn_le32(h + 8);
                have[id] = 1; g_sn.phys[id] = (uint8_t)p; continue;
            }
        }
        if (spare >= 0) return SN_E_MAP;
        spare = (int)p; spare_ec = valid ? sn_le32(h + 8) : 0xFFFFFFFFu;
        dirty = !valid || id != 0xFFFFu || sn_le32(h + 12) != SN_FREE;
    }
    if (spare < 0 || g_sn.meta == 0 || g_sn.meta > 8u) return SN_E_MAP;
    g_sn.spare = (uint8_t)spare;
    uint8_t t[256];
    for (uint32_t a = 0; a < 65536u && !dirty; a += 256u) {
        rd(((uint32_t)spare << 16) + a, t, 256u);
        for (uint32_t i = a ? 0u : 20u; i < 256u; i++) if (t[i] != 0xFFu) { dirty = 1; break; }
    }
    return dirty ? sn_make_spare((uint32_t)spare, spare_ec > 100000u ? sum / SN_ROWS : spare_ec + 1u) : SN_OK;
}

static int sn_id_of(uint32_t phys) { /* logical number of a physical block; -1 = not ours to write */
    for (uint32_t id = g_sn.meta; id < SN_ROWS; id++) if (g_sn.phys[id] == phys) return (int)id;
    return -1;
}

/* Low level: sn_begin() opens the spare for writing and returns its flash address in *base. Fill pages
 * 1..255, then sn_commit(id) to let it replace logical block id, or sn_abort(). Needs sn_load() first. */
static int sn_begin(uint32_t *base) {
    *base = (uint32_t)g_sn.spare << 16;
    return sn_set(g_sn.spare, 12, 0, 4) ? SN_E_FLASH : SN_OK;
}
static int sn_abort(void) {
    uint8_t h[20]; g_sn.rd((uint32_t)g_sn.spare << 16, h, sizeof h);
    uint32_t ec = sn_le32(h + 8);
    return sn_make_spare(g_sn.spare, ec > 100000u ? 1u : ec + 1u);
}
static int sn_commit(uint32_t id) {
    if (id < g_sn.meta || id >= SN_ROWS) { sn_abort(); return SN_E_MAP; }
    uint32_t src = g_sn.phys[id], trg = g_sn.spare; uint8_t h[20];
    g_sn.rd(src << 16, h, sizeof h);
    uint32_t ec = sn_le32(h + 8);
    if (sn_set(trg, 6, id, 2) != 0 || sn_set(trg, 16, SN_COPIED, 4) != 0) return SN_E_FLASH;
    g_sn.rd(trg << 16, h, sizeof h);
    if (((uint32_t)h[6] | ((uint32_t)h[7] << 8)) != id || sn_le32(h + 16) != SN_COPIED) return SN_E_FLASH;
    if (sn_set(src, 16, 0, 4) != 0) return SN_E_FLASH; /* from here on the new copy counts */
    g_sn.phys[id] = (uint8_t)trg; g_sn.spare = (uint8_t)src;
    return sn_make_spare(src, ec + 1u);
}

/* Program one page and check it */
static int sn_page(uint32_t addr, const uint8_t *d, uint32_t n) {
    uint8_t t[256], v[256];
    memset(t, 0xFF, sizeof t); memcpy(t, d, n);
    if (g_sn.pr(addr, t, 256u) != 0) return SN_E_FLASH;
    g_sn.rd(addr, v, 256u);
    return memcmp(t, v, 256u) ? SN_E_FLASH : SN_OK;
}

/* Replace logical block id: all 254 page labels = tag, signature in page 1, data from page 2.
 * sig == NULL: make it an empty, free block. */
static int sn_replace(uint32_t id, uint8_t tag, const void *sig, uint32_t sig_len, const uint8_t *data, uint32_t len) {
    uint32_t base;
    if (id < g_sn.meta || id >= SN_ROWS || len > 253u * 256u) return SN_E_MAP;
    int bad = sn_begin(&base);
    if (sig && !bad) {
        uint8_t t[256]; memset(t, tag, sizeof t); t[0] = 0xFF; t[255] = 0xFF;
        bad = sn_page(base + 0xFF00u, t, 256u);
        for (uint32_t o = 0; o < len && !bad; o += 256u) bad = sn_page(base + 512u + o, data + o, len - o > 256u ? 256u : len - o);
        if (!bad) bad = sn_page(base + 256u, (const uint8_t *)sig, sig_len);
    }
    if (bad) { sn_abort(); return SN_E_FLASH; }
    return sn_commit(id);
}

/* The same for a physical block number, as the emulators' tables hold them. *phys is updated. */
static int sn_write_phys(SnReadFn rd, SnProgFn pr, SnEraseFn er, uint32_t *phys, uint8_t tag,
                         const void *sig, uint32_t sig_len, const uint8_t *data, uint32_t len) {
    int r = sn_load(rd, pr, er), id;
    if (r) return r;
    if ((id = sn_id_of(*phys)) < 0) return SN_E_MAP;
    r = sn_replace((uint32_t)id, tag, sig, sig_len, data, len);
    *phys = g_sn.phys[id];
    return r;
}
#endif
