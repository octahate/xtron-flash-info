/* Power-safe deletion of games from the Xtron Pro's storage chip. Block writing: sn_store.h.
 *
 * A pack is rewritten chunk by chunk. New chunk i only needs old chunks >= i, so at any moment
 * new chunks 0..i-1 plus old chunks i.. hold every remaining game. Each new chunk's signature
 * page records what is being deleted, and pd_resume() finishes an interrupted delete. When all is
 * done, chunk 0 gets a "done" mark.
 *
 * Tested by tests/test_pack_delete.cpp, including power cuts at every write. */
#pragma once
#include "sn_store.h"

#define PD_CHUNK   64768u          /* 253 pages */
#define PD_MAX_CHUNKS 220u

typedef void (*PdProgressFn)(uint32_t done, uint32_t total);

enum {
    PD_OK = 0, PD_NOTHING = 1,
    PD_E_MAP = SN_E_MAP,
    PD_E_INCOMPLETE = -2, /* a block of the pack is missing or damaged */
    PD_E_LEFTOVERS = -3,  /* blocks of another pack are present */
    PD_E_DIR = -4,        /* unexpected game list, or not the game that was picked */
    PD_E_FLASH = SN_E_FLASH,
};

typedef struct { uint32_t total, ci, len, crc, del_off, old_total, nonce; uint8_t used, open, isnew; } PdRow;

static struct {
    SnReadFn rd; SnProgFn pr; SnEraseFn er; PdProgressFn progress;
    uint8_t *buf;                  /* PD_CHUNK bytes */
    PdRow row[SN_ROWS];
    uint8_t map_a[PD_MAX_CHUNKS], map_b[PD_MAX_CHUNKS]; /* chunk -> logical block, 0xFF = none */
} g_pd;
#define pd_le32 sn_le32
#define pd_put32 sn_put32

static uint32_t pd_crc_add(uint32_t crc, const uint8_t *d, uint32_t n) {
    while (n--) { crc ^= *d++; for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u)); }
    return crc;
}
static uint32_t pd_flash_crc(uint32_t addr, uint32_t n) {
    uint8_t t[256]; uint32_t c = 0xFFFFFFFFu;
    while (n) { uint32_t k = n > 256u ? 256u : n; g_pd.rd(addr, t, k); c = pd_crc_add(c, t, k); addr += k; n -= k; }
    return ~c;
}

/* ---------------- Packs (GBROMS01 / P8CART01) ---------------- */

/* Is logical block `id` ours? A few labels may have been wiped (0x00) by the system software. */
static int pd_owned(uint32_t id, uint8_t tag, const char *magic, uint8_t sig[48]) {
    uint8_t t[256]; uint32_t base = (uint32_t)g_sn.phys[id] << 16; int n = 0;
    if (id < g_sn.meta) return 0;
    g_pd.rd(base + 0xFF00u, t, 256u);
    for (int i = 1; i <= 254; i++) { if (t[i] == tag) n++; else if (t[i] != 0) return 0; }
    if (n < 192) return 0;
    g_pd.rd(base + 256u, sig, 48u);
    return memcmp(sig, magic, 8u) == 0;
}

static int pd_scan(uint8_t tag, const char *magic) {
    int r = sn_load(g_pd.rd, g_pd.pr, g_pd.er); if (r) return r;
    uint8_t s[48];
    for (uint32_t id = 0; id < SN_ROWS; id++) {
        PdRow *w = &g_pd.row[id]; memset(w, 0, sizeof *w);
        if (!pd_owned(id, tag, magic, s)) continue;
        w->ci = pd_le32(s + 8); w->total = pd_le32(s + 12); w->len = pd_le32(s + 16); w->crc = pd_le32(s + 20);
        w->used = 1;
        if (memcmp(s + 24, "DELMOVE1", 8u) == 0) {
            w->del_off = pd_le32(s + 32); w->old_total = pd_le32(s + 36); w->nonce = pd_le32(s + 40);
            w->open = pd_le32(s + 44) == 0xFFFFFFFFu;
        }
    }
    return PD_OK;
}

static uint32_t pd_chunks(uint32_t total) { return (total + PD_CHUNK - 1u) / PD_CHUNK; }
static uint32_t pd_len(uint32_t total, uint32_t ci) { uint32_t r = total - ci * PD_CHUNK; return r > PD_CHUNK ? PD_CHUNK : r; }

/* Chunk map of the rows with this `isnew` state. An appended PICO-8 pack keeps older totals in its
 * middle blocks; chunk 0 and the last one have the current total. Returns the number of chunks found. */
static int pd_map(uint32_t total, int isnew, int mixed_ok, uint8_t *map) {
    int n = 0; memset(map, 0xFF, PD_MAX_CHUNKS);
    for (uint32_t id = 0; id < SN_ROWS; id++) {
        PdRow *w = &g_pd.row[id];
        if (!w->used || w->isnew != isnew) continue;
        if (w->ci >= PD_MAX_CHUNKS || w->ci >= pd_chunks(total) || map[w->ci] != 0xFFu || w->len != pd_len(total, w->ci)) return PD_E_LEFTOVERS;
        if (w->total != total && (!mixed_ok || w->ci == 0 || w->ci + 1u == pd_chunks(total))) return PD_E_LEFTOVERS;
        map[w->ci] = (uint8_t)id; n++;
    }
    return n;
}

static int pd_intact(const uint8_t *map, uint32_t from, uint32_t to) {
    for (uint32_t c = from; c < to; c++) {
        if (map[c] == 0xFFu) return 0;
        if (pd_flash_crc(((uint32_t)g_sn.phys[map[c]] << 16) + 512u, g_pd.row[map[c]].len) != g_pd.row[map[c]].crc) return 0;
        if (g_pd.progress) g_pd.progress(0, 0);
    }
    return 1;
}

static int pd_read(const uint8_t *map, uint32_t off, uint8_t *dst, uint32_t n) {
    while (n) {
        uint32_t c = off / PD_CHUNK, o = off % PD_CHUNK, k = PD_CHUNK - o; if (k > n) k = n;
        if (c >= PD_MAX_CHUNKS || map[c] == 0xFFu) return 0;
        g_pd.rd(((uint32_t)g_sn.phys[map[c]] << 16) + 512u + o, dst, k);
        dst += k; off += k; n -= k;
    }
    return 1;
}

static int pd_done(uint32_t id) { /* mark chunk 0: nothing left to finish */
    uint8_t t[256]; memset(t, 0xFF, sizeof t); pd_put32(t + 44, 0);
    return g_pd.pr(((uint32_t)g_sn.phys[id] << 16) + 256u, t, 256u) ? PD_E_FLASH : PD_OK;
}

/* Write new chunks from..end, then free the old blocks that are no longer needed.
 * dir_idx >= 0: also drop that entry from the game list (only for chunk 0). */
static int pd_move(uint8_t tag, const char *magic, uint32_t from, uint32_t old_total, uint32_t new_total, uint32_t del_off, int dir_idx, uint32_t nonce, uint32_t id0) {
    uint32_t cut = old_total - new_total, nn = pd_chunks(new_total), on = pd_chunks(old_total);
    for (uint32_t c = from; c < nn; c++) {
        uint32_t s = c * PD_CHUNK, len = pd_len(new_total, c), a = 0;
        if (g_pd.progress) g_pd.progress(c, on);
        if (s < del_off) a = del_off - s > len ? len : del_off - s;
        if (!pd_read(g_pd.map_a, s, g_pd.buf, a) || !pd_read(g_pd.map_a, s + a + cut, g_pd.buf + a, len - a)) return PD_E_INCOMPLETE;
        if (c == 0 && dir_idx >= 0) {
            uint32_t n = pd_le32(g_pd.buf + 8); uint8_t *e = g_pd.buf + 16u;
            for (uint32_t i = (uint32_t)dir_idx; i + 1u < n; i++) {
                memcpy(e + i * 64u, e + (i + 1u) * 64u, 64u);
                pd_put32(e + i * 64u + 32u, pd_le32(e + i * 64u + 32u) - cut);
            }
            memset(e + (n - 1u) * 64u, 0xFF, 64u);
            pd_put32(g_pd.buf + 8, n - 1u);
        }
        uint8_t sig[44];
        memcpy(sig, magic, 8u); pd_put32(sig + 8, c); pd_put32(sig + 12, new_total); pd_put32(sig + 16, len);
        pd_put32(sig + 20, ~pd_crc_add(0xFFFFFFFFu, g_pd.buf, len));
        memcpy(sig + 24, "DELMOVE1", 8u); pd_put32(sig + 32, del_off); pd_put32(sig + 36, old_total); pd_put32(sig + 40, nonce);
        int r = sn_replace(g_pd.map_a[c], tag, sig, sizeof sig, g_pd.buf, len);
        if (r) return r;
    }
    for (uint32_t c = on; c-- > nn;) {
        if (g_pd.map_a[c] == 0xFFu) continue;
        if (g_pd.progress) g_pd.progress(c, on);
        int r = sn_replace(g_pd.map_a[c], tag, 0, 0, 0, 0);
        if (r) return r;
    }
    return pd_done(id0);
}

/* Finish a delete that was interrupted. PD_NOTHING if there is none. */
static int pd_resume(uint8_t tag, const char *magic) {
    int r = pd_scan(tag, magic); if (r) return r;
    PdRow *z = 0; int others = 0;
    for (uint32_t i = 0; i < SN_ROWS; i++) if (g_pd.row[i].used && g_pd.row[i].open && g_pd.row[i].ci == 0) z = &g_pd.row[i];
    if (!z) return PD_NOTHING;
    uint32_t nt = z->total, ot = z->old_total, doff = z->del_off, nonce = z->nonce, id0 = (uint32_t)(z - g_pd.row);
    for (uint32_t i = 0; i < SN_ROWS; i++) { /* the nonce is unique to one delete */
        PdRow *w = &g_pd.row[i]; if (!w->used) continue;
        w->isnew = w->old_total != 0 && w->nonce == nonce;
        if (!w->isnew) others++;
    }
    if (ot <= nt || doff >= ot || pd_chunks(ot) > PD_MAX_CHUNKS) return PD_E_DIR;
    uint32_t nn = pd_chunks(nt), on = pd_chunks(ot);
    int n = pd_map(nt, 1, 0, g_pd.map_b);
    if (n < 0) return PD_E_LEFTOVERS;
    if (!others && (uint32_t)n == nn) return pd_done(id0);
    if ((uint32_t)n == nn) { /* some old blocks left to free; their neighbours are gone already */
        memset(g_pd.map_a, 0xFF, sizeof g_pd.map_a);
        for (uint32_t i = 0; i < SN_ROWS; i++) { PdRow *w = &g_pd.row[i];
            if (!w->used || w->isnew) continue;
            if (w->ci < nn || w->ci >= on || g_pd.map_a[w->ci] != 0xFFu) return PD_E_LEFTOVERS;
            g_pd.map_a[w->ci] = (uint8_t)i; }
    } else if (pd_map(ot, 0, tag != 0x6Bu, g_pd.map_a) < 0) return PD_E_LEFTOVERS;
    for (uint32_t c = 0; c < (uint32_t)n; c++) if (g_pd.map_a[c] != 0xFFu) return PD_E_LEFTOVERS;
    if (!pd_intact(g_pd.map_b, 0, (uint32_t)n)) return PD_E_INCOMPLETE;
    if ((uint32_t)n < nn && !pd_intact(g_pd.map_a, (uint32_t)n, on)) return PD_E_INCOMPLETE;
    return pd_move(tag, magic, (uint32_t)n, ot, nt, doff, -1, nonce, id0);
}

/* Delete game `idx`; name and offset must match what the user saw. Nothing is written
 * unless every block of the pack is present and passes its checksum. */
static int pd_delete(uint8_t tag, const char *magic, const char *pack_magic, uint32_t idx, const char *name, uint32_t offset) {
    int r = pd_resume(tag, magic);
    if (r != PD_NOTHING && r != PD_OK) return r;
    if ((r = pd_scan(tag, magic)) != 0) return r;
    uint32_t total = 0;
    for (uint32_t i = 0; i < SN_ROWS; i++) {
        if (!g_pd.row[i].used || g_pd.row[i].ci != 0) continue;
        if (total) return PD_E_LEFTOVERS;
        total = g_pd.row[i].total;
    }
    if (!total || pd_chunks(total) > PD_MAX_CHUNKS) return PD_E_INCOMPLETE;
    if (pd_map(total, 0, tag != 0x6Bu, g_pd.map_a) < 0) return PD_E_LEFTOVERS;

    uint8_t h[16], e[64], prev[64]; uint32_t n, first, end = total, last = 0;
    if (!pd_read(g_pd.map_a, 0, h, 16u)) return PD_E_INCOMPLETE;
    n = pd_le32(h + 8);
    if (memcmp(h, pack_magic, 8u) || n == 0 || n > 63u || idx >= n) return PD_E_DIR;
    first = 16u + n * 64u;
    for (uint32_t i = 0; i < n; i++) {
        if (!pd_read(g_pd.map_a, 16u + i * 64u, e, 64u)) return PD_E_INCOMPLETE;
        uint32_t off = pd_le32(e + 32);
        if (off < first || off <= last || off >= total) return PD_E_DIR;
        last = off;
        if (i == idx) memcpy(prev, e, 64u);
        if (i == idx + 1u) end = off;
    }
    if (strncmp((const char *)prev, name, 31u) || pd_le32(prev + 32) != offset) return PD_E_DIR;

    if (n == 1u) { /* last game: free everything, list last, so an interrupted delete can be repeated */
        for (uint32_t c = pd_chunks(total); c-- > 0;) {
            if (g_pd.progress) g_pd.progress(pd_chunks(total) - c, pd_chunks(total));
            if (g_pd.map_a[c] != 0xFFu && (r = sn_replace(g_pd.map_a[c], tag, 0, 0, 0, 0)) != 0) return r;
        }
        return PD_OK;
    }
    if (!pd_intact(g_pd.map_a, 0, pd_chunks(total))) return PD_E_INCOMPLETE;
    uint32_t nonce = 0; /* sum of all erase counts: only ever grows */
    for (uint32_t p = 0; p < 256u; p++) { g_pd.rd((p << 16) + 8u, h, 4u); nonce += pd_le32(h); }
    return pd_move(tag, magic, 0, total, total - (end - offset), offset, (int)idx, nonce, g_pd.map_a[0]);
}

/* Delete a single Arduboy game (ABFXGAME blocks with this id) */
static int pd_delete_arduboy(uint32_t game_id) {
    int r = sn_load(g_pd.rd, g_pd.pr, g_pd.er), n = 0; uint8_t s[48];
    if (r) return r;
    if (!game_id) return PD_E_DIR;
    for (uint32_t id = 0; id < SN_ROWS; id++) {
        if (!pd_owned(id, 0xABu, "ABFXGAME", s) || pd_le32(s + 8) != game_id) continue;
        if ((r = sn_replace(id, 0xABu, 0, 0, 0, 0)) != 0) return r;
        n++;
    }
    return n ? PD_OK : PD_E_DIR;
}
