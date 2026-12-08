#include "fast_path.h"
#include "config.h"
#include <string.h>

static uint8_t dlc_bytes(uint8_t n)
{
    if (n <= 8u) return n;
    if (n <= 12u) return 12u;
    if (n <= 16u) return 16u;
    if (n <= 20u) return 20u;
    if (n <= 24u) return 24u;
    if (n <= 32u) return 32u;
    if (n <= 48u) return 48u;
    return 64u;
}
static uint8_t bits(uint64_t x)
{
    uint8_t n = 0;
    while (x) { x &= x - 1u; n++; }
    return n;
}
static void sort(uint16_t *v, uint8_t n)
{
    for (uint8_t i = 1; i < n; i++) {
        uint16_t a = v[i];
        uint8_t j = i;
        while (j && v[j-1u] > a) { v[j] = v[j-1u]; j--; }
        v[j] = a;
    }
}
static void mark(uint64_t *m, int lo, int hi, uint8_t n)
{
    if (lo < 0) lo = 0;
    if (hi >= n) hi = n-1;
    for (int i = lo; i <= hi; i++) *m |= UINT64_C(1) << i;
}
uint64_t fast_scan_plan(FastScan *s, uint8_t n, uint8_t full)
{
    if (!n || n > 64u) { s->sampled = 0; return 0; }
    uint64_t mask = 0;
    s->flags = full ? FAST_SCAN_FULL : s->tracked ? FAST_SCAN_ROI : FAST_SCAN_SEARCH;
    s->cycles = (!full && s->tracked && s->long_window) ? DEMOD_ADAPT_CYCLES : FAST_DEMOD_CYCLES;
    if (s->cycles > FAST_DEMOD_CYCLES) s->flags |= FAST_SCAN_LONG;
    if (full) mark(&mask, 0, n-1, n);
    else if (s->tracked) {
        int half = s->half;
        if (half < FAST_ROI_MIN_HALF) half = FAST_ROI_MIN_HALF;
        mark(&mask, (int)s->center-half-2, (int)s->center+half+2, n);
        /* A rotating six-channel scout prevents permanent lock to a stale
         * lobe. No old measurements are replayed into this cycle. */
        mark(&mask, s->cursor, (int)s->cursor+FAST_SCOUT_CHANNELS-1, n);
        s->cursor = (uint8_t)((s->cursor+FAST_SCOUT_CHANNELS) % n);
    } else {
        int start = s->cursor;
        /* Do not leave the last tile as only 2/10 channels. A short tail
         * cannot estimate background or resolve a broad weak lobe reliably. */
        if (start+FAST_SEARCH_CHANNELS > n)
            start = n > FAST_SEARCH_CHANNELS ? n-FAST_SEARCH_CHANNELS : 0;
        mark(&mask, start-2, start+FAST_SEARCH_CHANNELS+1, n);
        s->cursor = (uint8_t)(s->cursor+FAST_SEARCH_CHANNELS);
        if (s->cursor >= n) s->cursor = 0;
    }
    s->sampled = mask;
    s->scanned = bits(mask);
    return mask;
}
void fast_scan_process(FastScan *s, uint16_t *v, uint8_t n)
{
    uint16_t sm[64] = {0}, noise[64], curvature[64];
    uint64_t valid = 0;
    uint8_t nn = 0;
    if (!n || n > 64u) return;
    /* The two-channel halo is sampled too. Only complete five-tap windows
     * enter the output: absent channels never become measured zero light. */
    for (uint8_t i = 0; i < n; i++) {
        if (!(s->sampled & (UINT64_C(1) << i))) continue;
        uint32_t acc = 0;
        uint8_t complete = 1;
        for (int d = -2; d <= 2; d++) {
            int j = (int)i+d;
            if (j < 0 || j >= n) continue;
            if (!(s->sampled & (UINT64_C(1) << j))) { complete = 0; break; }
            uint8_t w = d == 0 ? 3u : (d == -1 || d == 1) ? 2u : 1u;
            acc += (uint32_t)v[j]*w;
        }
        if (complete) {
            sm[i] = (uint16_t)(acc/9u);
            noise[nn++] = sm[i];
            valid |= UINT64_C(1) << i;
        }
    }
    sort(noise, nn);
    /* A lower-quartile background is robust when a broad peak occupies more
     * than half a tracking window. Use the same estimator during calibration. */
    uint16_t base = nn ? noise[nn/4u] : 0u;
    /* Estimate residual spatial noise BEFORE zeroing any diode. The
     * [1,2,3,2,1]/9 smoother has sigma(second difference)/sigma(sample)
     * sqrt(6/19); MAD->sigma gives 2.64. The robust median rejects isolated
     * switching spikes and the high curvature at a narrow optical peak.
     * This is a noise estimate, never a substituted optical sample. */
    uint8_t nc = 0;
    for (uint8_t i = 1; i+1u < n; i++) {
        uint64_t triple = UINT64_C(7) << (i-1u);
        if ((valid & triple) != triple) continue;
        int32_t d = (int32_t)sm[i-1u] - 2*(int32_t)sm[i] + sm[i+1u];
        curvature[nc++] = (uint16_t)(d < 0 ? -d : d);
    }
    sort(curvature, nc);
    uint32_t sigma = nc >= 4u ? ((uint32_t)curvature[nc/2u]*21u+4u)/8u : 2u;
    if (sigma < 2u) sigma = 2u;
    uint32_t core = (s->tracked ? 4u : 6u)*sigma;
    uint32_t minimum = s->tracked ? FAST_ROI_KEEP_PEAK : FAST_ROI_MIN_PEAK;
    if (core < minimum) core = minimum;
    uint32_t wing_gate = (3u*sigma+1u)/2u;
    if (wing_gate < FAST_WING_MIN) wing_gate = FAST_WING_MIN;
    uint8_t pk = 0;
    for (uint8_t i = 0; i < n; i++) {
        uint16_t a = sm[i] > base ? (uint16_t)(sm[i]-base) : 0u;
        v[i] = (valid & (UINT64_C(1) << i)) && a >= wing_gate ? a : 0u;
        if (v[i] > v[pk]) pk = i;
    }
    if (s->tracked) {
        int lo = (int)s->center - FAST_ROI_MIN_HALF;
        int hi = (int)s->center + FAST_ROI_MIN_HALF;
        if (lo < 0) lo = 0;
        if (hi >= n) hi = n-1;
        uint8_t near = (uint8_t)lo;
        for (int i = lo+1; i <= hi; i++)
            if (v[i] > v[near]) near = (uint8_t)i;
        uint8_t near_wing = (near && v[near-1u] >= wing_gate) ||
                           (near+1u < n && v[near+1u] >= wing_gate);
        if (v[near] >= core && near_wing &&
            (pk == near || (uint32_t)v[pk] < 2u*(uint32_t)v[near])) pk = near;
    }
    uint16_t peak = v[pk];
    uint8_t wing = (pk && v[pk-1u] >= wing_gate) ||
                   (pk+1u < n && v[pk+1u] >= wing_gate);
    if (peak < core || !wing) {
        /* Unconfirmed scouts/noise are not transmitted as illuminated data.
         * Keep the scan reference briefly, never the old waveform. */
        memset(v, 0, n*sizeof(*v));
        if (s->tracked && s->misses < FAST_ROI_MISS_FRAMES) {
            s->misses++;
            s->long_window = 1u;
            return;
        }
        s->tracked = s->long_window = 0;
        s->misses = 0;
        return;
    }
    int lo = pk, hi = pk;
    uint16_t gate = peak/10u;
    if (gate < wing_gate) gate = (uint16_t)wing_gate;
    while (lo && v[lo-1] >= gate) lo--;
    while (hi+1 < n && v[hi+1] >= gate) hi++;
    int half = ((int)pk-lo > hi-(int)pk ? (int)pk-lo : hi-(int)pk)+4;
    if (half < FAST_ROI_MIN_HALF) half = FAST_ROI_MIN_HALF;
    if (half > FAST_ROI_MAX_HALF) half = FAST_ROI_MAX_HALF;
    s->center = pk; s->half = (uint8_t)half; s->tracked = 1;
    s->misses = 0;
    /* Weak tracked light retains the old four-cycle SNR. Dark search stays
     * short; a weak/absent edge must not force every board into a long scan. */
    s->long_window = peak < FAST_WEAK_PEAK;
}
uint8_t fast_wave_encode(const uint16_t *v, uint8_t n, uint16_t seq,
                         uint8_t fragment, uint8_t flags, uint8_t scanned,
                         uint8_t out[64])
{
    if (!n || n > 64u || !scanned || scanned > n) return 0;
    uint8_t nz = 0;
    for (uint8_t i = 0; i < n; i++) if (v[i]) nz++;
    uint8_t total = nz ? (uint8_t)((nz+FAST_WAVE_VALUES-1u)/FAST_WAVE_VALUES) : 1u;
    if (fragment >= total) return 0;
    memset(out, 0, 64);
    out[0] = FAST_WAVE_MAGIC; out[1] = flags;
    memcpy(&out[2], &seq, 2);
    out[4] = n; out[5] = scanned; out[6] = total;
    uint8_t skip = fragment*FAST_WAVE_VALUES, used = 0;
    uint64_t mask = 0;
    for (uint8_t i = 0; i < n; i++) {
        if (!v[i]) continue;
        if (skip) { skip--; continue; }
        mask |= UINT64_C(1) << i;
        memcpy(&out[16u+2u*used], &v[i], 2);
        if (++used == FAST_WAVE_VALUES) break;
    }
    memcpy(&out[8], &mask, 8);
    return dlc_bytes((uint8_t)(16u+2u*used));
}
uint8_t fast_wave_decode(const uint8_t *in, uint8_t len, uint16_t seq,
                         uint8_t n, uint8_t fragment, uint16_t *dst)
{
    uint16_t got;
    uint64_t mask;
    if (len < 16u || len > 64u || !n || n > 64u) return 0;
    memcpy(&got, &in[2], 2);
    memcpy(&mask, &in[8], 8);
    uint8_t used = bits(mask), total = in[6];
    uint8_t max_total = (uint8_t)((n+FAST_WAVE_VALUES-1u)/FAST_WAVE_VALUES);
    uint8_t mode = in[1] & 7u;
    if (in[0] != FAST_WAVE_MAGIC || got != seq || in[4] != n ||
        !in[5] || in[5] > n || in[7] || (in[1] & 0xF0u) ||
        (mode != FAST_SCAN_ROI && mode != FAST_SCAN_SEARCH && mode != FAST_SCAN_FULL) ||
        ((in[1] & FAST_SCAN_LONG) && mode != FAST_SCAN_ROI) || used > in[5] ||
        !total || total > max_total || fragment >= total ||
        used > FAST_WAVE_VALUES || (n < 64u && mask >> n) ||
        (total > 1u && (fragment+1u < total ? used != FAST_WAVE_VALUES : !used)) ||
        len != dlc_bytes((uint8_t)(16u+2u*used))) return 0;
    for (uint8_t j = 0; j < used; j++) {
        uint16_t value;
        memcpy(&value, &in[16u+2u*j], 2);
        if (!value) return 0;
    }
    uint8_t j = 0;
    for (uint8_t i = 0; i < n; i++) if (mask & (UINT64_C(1) << i)) {
        memcpy(&dst[i], &in[16u+2u*j], 2); j++;
    }
    return total;
}
