/* Deletes games from a copy of a real chip backup, with power cuts at every write.
 * From Xtron-Flash-Info:
 *   c++ -O2 -std=c++17 -w -I.. tests/test_pack_delete.cpp -o /tmp/tpd
 *   /tmp/tpd backup.bin basic | p8 N | gb N SAMPLES SEED | fail
 * The emulators' own storage code is the judge, not the code under test. */
#include <stdio.h>
#include <stdlib.h>
#include <setjmp.h>
#include <vector>
#include <map>
#include <string>
#include "../xtron/pack_delete.h"
#include "GameBoy-xtron/xtron/gb_store.h"
#include "Pico8-xtron/xtron/p8_store.h"
#include "Arduboy-emu/xtron/fx_store.h"
typedef std::vector<uint8_t> V;
static V F, ORIG; static long ops, cut_at, fail_at; static int nor_err; static jmp_buf jb; static uint8_t buf[PD_CHUNK];
static void rd(uint32_t a, uint8_t *b, uint32_t n) { memcpy(b, &F[a], n); }
static int pr(uint32_t a, const uint8_t *b, uint32_t n) {
    if (a & 255 || n > 256) { puts("BAD PROGRAM CALL"); exit(1); }
    long k = ++ops; if (k == fail_at) return -2;
    uint32_t m = k == cut_at ? rand() % (n + 1) : n;
    for (uint32_t i = 0; i < m; i++) { if (k != cut_at && (b[i] & ~F[a + i]) && b[i] != 0xFF) nor_err++; F[a + i] &= b[i]; }
    if (k == cut_at) { if (m < n) F[a + m] &= b[m] | (uint8_t)rand(); longjmp(jb, 1); }
    return 0; }
static int er(uint32_t a) {
    long k = ++ops; if (k == fail_at) return -2;
    if (k == cut_at) { int mode = rand() % 3; /* barely begun, garbage, nearly done */
        for (int i = 0; i < 65536; i++) F[a + i] = mode == 0 ? F[a + i] | (rand() % 50 ? 0 : 1 << (rand() & 7)) : mode == 1 ? rand() : rand() % 50 ? 255 : rand();
        longjmp(jb, 1); }
    memset(&F[a], 0xFF, 65536); return 0; }
static uint32_t u32(const V &b, uint32_t a) { return b[a] | b[a + 1] << 8 | b[a + 2] << 16 | (uint32_t)b[a + 3] << 24; }
/* SNORFS readHeaders(): false = the system would not mount (and might format) */
static bool mounts(const V &b, int *l2p) {
    int fr = -1; for (int i = 0; i < 255; i++) l2p[i] = -1;
    for (int p = 0; p < 256; p++) { uint32_t a = p << 16; int id = b[a + 6] | b[a + 7] << 8;
        if (u32(b, a) != SN_MAGIC || b[a + 4]) { if (fr == -1) { fr = p; continue; } return false; }
        if (id != 0xFFFF && u32(b, a + 16) == SN_COPIED) { if (id >= 255) return false; if (l2p[id] < 0) { l2p[id] = p; continue; } }
        if (fr != -1) return false; fr = p; }
    if (fr < 0) return false; for (int i = 0; i < 255; i++) if (l2p[i] < 0) return false; return true; }
typedef std::map<std::string, V> Games;
static GbStoreMap gm; static P8StoreMap pm; static FxStoreMap xm;
static bool games(bool p8, Games &o) { o.clear(); uint8_t h[16], e[64];
    uint32_t tot; if (p8) { p8_store_scan(&pm, rd); tot = pm.p8_total_size; if (!pm.p8_blocks) return true; } else { gb_store_scan(&gm, rd); tot = gm.gb_total_size; if (!gm.gb_blocks) return true; }
    auto get = [&](uint32_t off, uint8_t *d, uint32_t n) { return (p8 ? p8_store_read(&pm, rd, off, d, n) : gb_store_read(&gm, rd, off, d, n)) == n; };
    /* every chunk must pass the emulator's own checksum */
    for (uint32_t c = 0; c < (tot + PD_CHUNK - 1) / PD_CHUNK; c++) { int p = p8 ? pm.chunk_to_phys[c] : gm.chunk_to_phys[c]; if (p == 0xFFFF) return false;
        uint32_t a = (p << 16) + 256; if (u32(F, a + 8) != c || (!p8 && u32(F, a + 12) != tot) || gb_crc32(&F[a + 256], u32(F, a + 16)) != u32(F, a + 20)) return false; }
    if (!get(0, h, 16) || memcmp(h, p8 ? "P8PACK01" : "GBPACK01", 8)) return false; uint32_t n = gb_le32(h + 8);
    for (uint32_t i = 0; i < n; i++) { if (!get(16 + 64 * i, e, 64)) return false; uint32_t sz = gb_le32(e + 36) + (p8 ? 0x4300 : 0); V d(sz + 24); if (!get(gb_le32(e + 32), &d[0], sz)) return false; memcpy(&d[sz], e + 40, 24); o[(char *)e] = d; }
    return o.size() == n; }
static uint8_t TAG; static const char *MAG, *PK; static bool P8; static int L0[255];
static bool is_pack(const V &b, int p) { return !memcmp(&b[(p << 16) + 256], MAG, 8) && b[(p << 16) + 0xFF01] == TAG; }
/* All blocks that are not part of this pack must be the same, in every byte, under the same logical number */
static bool others_same() { int l[255]; if (!mounts(F, l)) { puts("WOULD NOT MOUNT"); return false; }
    for (int i = 0; i < 255; i++) if (!is_pack(ORIG, L0[i]) && memcmp(&F[l[i] << 16], &ORIG[L0[i] << 16], 65536)) { printf("block %d changed\n", i); return false; } return true; }
static void sel(bool p8) { P8 = p8; TAG = p8 ? 0x6D : 0x6B; MAG = p8 ? "P8CART01" : "GBROMS01"; PK = p8 ? "P8PACK01" : "GBPACK01"; }
static uint32_t dir(uint32_t idx, char *name) { uint8_t e[64]; if (P8) p8_store_read(&pm, rd, 16 + idx * 64, e, 64); else gb_store_read(&gm, rd, 16 + idx * 64, e, 64); memcpy(name, e, 32); return gb_le32(e + 32); }
static int del(uint32_t idx) { char nm[32]; Games g; games(P8, g); uint32_t off = dir(idx, nm); return pd_delete(TAG, MAG, PK, idx, nm, off); }
#define DIE(...) do { printf("FAIL: "); printf(__VA_ARGS__); puts(""); exit(1); } while (0)
static void expect(const Games &want, const char *what, long k) { Games g; if (!games(P8, g) || g != want) DIE("%s: remaining games wrong (op %ld)", what, k); if (!others_same()) DIE("%s: other data changed (op %ld)", what, k); if (nor_err) DIE("wrote over unerased flash"); }
int main(int c, char **v) {
    FILE *f = fopen(v[1], "rb"); ORIG.resize(1 << 24); if (!f || fread(&ORIG[0], 1, 1 << 24, f) != 1 << 24) DIE("backup");
    F = ORIG; if (!mounts(F, L0)) DIE("backup does not mount");
    if (c > 3 && !strcmp(v[c - 1], "mixed")) { /* as after appending carts: middle blocks keep an older total */
        c--; p8_store_scan(&pm, rd); for (int i = 1; i < 3; i++) { uint32_t a = (pm.chunk_to_phys[i] << 16) + 256 + 12; F[a] = ORIG[a] = 1; } }
    g_pd.rd = rd; g_pd.pr = pr; g_pd.er = er; g_pd.buf = buf; std::string m = v[2];
    if (m == "basic") {
        for (int p8 = 0; p8 < 2; p8++) { sel(p8); F = ORIG; Games all; if (!games(P8, all)) DIE("pack not intact in backup"); uint32_t n = all.size();
            ops = 0; if (pd_resume(TAG, MAG) != PD_NOTHING || ops) DIE("start-up wrote something");
            for (uint32_t i = 0; i < n; i += p8 ? 1 : 6) { F = ORIG; games(P8, all); char nm[32]; dir(i, nm); all.erase(nm); int r = del(i); if (r) DIE("delete %u: %d", i, r); expect(all, "single delete", 0); ops = 0; if (pd_resume(TAG, MAG) != PD_NOTHING || ops) DIE("resume after a finished delete"); }
            F = ORIG; games(P8, all); srand(5); while (all.size()) { games(P8, all); uint32_t i = rand() % all.size(); char nm[32]; dir(i, nm); all.erase(nm); int r = del(i); if (r) DIE("delete all: %d", r); expect(all, "delete one by one", 0); }
            printf("ok %s: single deletes, and all %u deleted one by one\n", MAG, n); }
        sel(0); F = ORIG; Games g; games(0, g); char nm[32]; uint32_t off = dir(3, nm); V S = F;
        if (pd_delete(TAG, MAG, PK, 2, nm, off) != PD_E_DIR || F != S) DIE("wrong game accepted");
        F[(gm.chunk_to_phys[60] << 16) + 5000] ^= 4; S = F; if (pd_delete(TAG, MAG, PK, 3, nm, off) != PD_E_INCOMPLETE || F != S) DIE("damaged block accepted");
        F = ORIG; memset(&F[(gm.chunk_to_phys[60] << 16) + 0xFF01], 0, 254); S = F; if (pd_delete(TAG, MAG, PK, 3, nm, off) != PD_E_INCOMPLETE || F != S) DIE("missing block accepted");
        F = ORIG; F[7 << 16] ^= 1; S = F; if (pd_delete(TAG, MAG, PK, 3, nm, off) != PD_E_MAP || F != S) DIE("odd table accepted");
        puts("ok refuses without writing: wrong game, damaged block, missing block, odd block table");
        F = ORIG; fx_store_scan(&xm, rd); uint32_t n0 = xm.game_count; uint32_t id = xm.games[n0 / 2].game_id; if (pd_delete_arduboy(id)) DIE("arduboy"); fx_store_scan(&xm, rd); if (xm.game_count != n0 - 1) DIE("arduboy count %u", xm.game_count);
        for (uint32_t i = 0; i < n0 - 1; i++) if (xm.games[i].game_id == id || xm.games[i].parts_found != xm.games[i].part_cnt) DIE("arduboy list"); int l[255]; if (!mounts(F, l)) DIE("arduboy mount"); int ch = 0; for (int i = 0; i < 255; i++) ch += memcmp(&F[(l[i] << 16) + 256], &ORIG[(L0[i] << 16) + 256], 65280) != 0; printf("ok Arduboy: %u -> %u games, %d block(s) changed\n", n0, n0 - 1, ch); return 0; }
    sel(m == "p8"); uint32_t idx = m == "fail" ? 2 : atoi(v[3]); if (m == "fail") sel(1);
    Games all; games(P8, all); char nm[32]; dir(idx, nm); Games want = all; want.erase(nm);
    ops = 0; if (del(idx)) DIE("plain run"); long N = ops; long samples = m == "gb" ? atol(v[4]) : N; srand(m == "gb" ? atoi(v[5]) : 1); long done = 0, kept = 0, twice = 0;
    for (long s = 1; s <= samples; s++) { long k = m == "gb" ? 1 + (long)((double)rand() / RAND_MAX * (N - 1)) : s; F = ORIG; ops = 0;
        if (m == "fail") { fail_at = k; int r = del(idx); fail_at = 0; if (!r) DIE("write failure %ld not reported", k); }
        else { cut_at = k; if (!setjmp(jb)) { del(idx); DIE("no cut"); } }
        cut_at = 0; if (!others_same()) DIE("after cut %ld", k);
        if (m != "fail" && rand() % 2) { V S = F; ops = 0; pd_resume(TAG, MAG); long M = ops; F = S; if (M) { ops = 0; cut_at = 1 + (long)((double)rand() / RAND_MAX * (M - 1)); if (!setjmp(jb)) { pd_resume(TAG, MAG); DIE("no 2nd cut"); } cut_at = 0; twice++; if (!others_same()) DIE("after 2nd cut"); } }
        int r = pd_resume(TAG, MAG); if (r == PD_OK) { expect(want, "after recovery", k); done++; } else if (r == PD_NOTHING) { Games g; games(P8, g); if (g == all) kept++; else done++; expect(g == all ? all : want, "after cut", k); } else DIE("recovery %d at op %ld", r, k); }
    printf("ok %s %s game %u '%s': %ld of %ld writes interrupted (%ld twice); %ld finished, %ld not yet started, 0 lost\n", MAG, m.c_str(), idx, nm, samples, N, twice, done, kept); }
