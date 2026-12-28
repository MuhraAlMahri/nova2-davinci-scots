/*
 * Kernels of nova2scots/zoned.py (the relative SCOTS controller per zone of the right tip, coop.shaft_zones).
 * Built once with gcc (-O3 -fopenmp) into results/cache; called through ctypes.
 *
 * zone_free  per relative cell d: is it free in the zone (no pose of the two arms with the right tip in the zone box,
 *            both tips in their own arms' certified domains and right - left in the cell of d, whose instruments'
 *            chains come closer than thr)? Branch and bound over the zone box: the gap at a box centre bounds the
 *            gap over the box by Lipschitz constants (kj: both tips moved together, kl: the left tip alone).
 * pre_step   one step of SCOTS's safety fixed point in one zone: S(d) stays only if some input's post window lies in
 *            T (the zone and its neighbours' sets intersected) and inside the grid.
 */
#include <math.h>
#include <stdint.h>
#include <omp.h>

typedef struct {
    int kind;               /* 0: through the port (rcm, wrist straight), 1: constant offsets (a held blade) */
    double port[3], L;
    double off[4][3];       /* housing end, wrist, yaw joint, tip (from the tip) */
} chain_t;

typedef struct {            /* an arm's certified domain: integral image over its own grid (base frame) */
    const int32_t *I;       /* (sx + 1) (sy + 1) (sz + 1), I[0, ., .] = 0 ...; cell (i, j, k) at index i + sx (j + sy k) */
    const uint8_t *dom;
    double lb[3], eta, toff[3];   /* base = world + toff */
    int s[3];
} dom_t;

static double seg_seg(const double *P1, const double *Q1, const double *P2, const double *Q2) {
    double d1[3], d2[3], r[3];
    for (int i = 0; i < 3; i++) { d1[i] = Q1[i] - P1[i]; d2[i] = Q2[i] - P2[i]; r[i] = P1[i] - P2[i]; }
    double a = d1[0]*d1[0] + d1[1]*d1[1] + d1[2]*d1[2];
    double e = d2[0]*d2[0] + d2[1]*d2[1] + d2[2]*d2[2];
    double f = d2[0]*r[0] + d2[1]*r[1] + d2[2]*r[2];
    double c = d1[0]*r[0] + d1[1]*r[1] + d1[2]*r[2];
    double b = d1[0]*d2[0] + d1[1]*d2[1] + d1[2]*d2[2];
    double s, t, den = a * e - b * b;
    s = den > 1e-12 ? (b * f - c * e) / den : 0.0;
    s = s < 0 ? 0 : (s > 1 ? 1 : s);
    t = e > 1e-12 ? (b * s + f) / e : 0.0;
    if (t < 0) { t = 0; s = a > 1e-12 ? -c / a : 0; s = s < 0 ? 0 : (s > 1 ? 1 : s); }
    else if (t > 1) { t = 1; s = a > 1e-12 ? (b - c) / a : 0; s = s < 0 ? 0 : (s > 1 ? 1 : s); }
    double q = 0;
    for (int i = 0; i < 3; i++) { double z = P1[i] + d1[i] * s - P2[i] - d2[i] * t; q += z * z; }
    return sqrt(q);
}

static int segs(const chain_t *C, const double *p, double S[3][2][3]) {
    if (C->kind == 0) {
        double u[3], n = 0;
        for (int i = 0; i < 3; i++) { u[i] = C->port[i] - p[i]; n += u[i] * u[i]; }
        n = sqrt(n); if (n < 1e-9) n = 1e-9;
        for (int i = 0; i < 3; i++) { S[0][0][i] = p[i]; S[0][1][i] = p[i] + u[i] / n * C->L; }
        return 1;                           /* the tool and the shaft are one line */
    }
    for (int k = 0; k < 3; k++)             /* tip -> yaw, yaw -> wrist, wrist -> housing end */
        for (int i = 0; i < 3; i++) { S[k][0][i] = p[i] + C->off[3 - k][i]; S[k][1][i] = p[i] + C->off[2 - k][i]; }
    return 3;
}

static double gap(const chain_t *R, const chain_t *Lc, const double *pr, const double *pl, double r2) {
    double A[3][2][3], B[3][2][3];
    int na = segs(R, pr, A), nb = segs(Lc, pl, B);
    double g = 1e30;
    for (int i = 0; i < na; i++)
        for (int j = 0; j < nb; j++) {
            double d = seg_seg(A[i][0], A[i][1], B[j][0], B[j][1]);
            if (d < g) g = d;
        }
    return g - r2;
}

static int32_t isum(const dom_t *D, int i0, int j0, int k0, int i1, int j1, int k1) {   /* cells [i0, i1) ... */
    int X = D->s[0] + 1, Y = D->s[1] + 1;
#define AT(i, j, k) D->I[(i) + X * ((j) + Y * (k))]
    return AT(i1, j1, k1) - AT(i0, j1, k1) - AT(i1, j0, k1) - AT(i1, j1, k0)
         + AT(i0, j0, k1) + AT(i0, j1, k0) + AT(i1, j0, k0) - AT(i0, j0, k0);
#undef AT
}

static int box_hits(const dom_t *D, const double *lo, const double *hi) {   /* a domain cell box meets [lo, hi] */
    int a[3], b[3];
    for (int i = 0; i < 3; i++) {
        a[i] = (int)ceil((lo[i] + D->toff[i] - D->lb[i]) / D->eta - 0.5 - 1e-9);
        b[i] = (int)floor((hi[i] + D->toff[i] - D->lb[i]) / D->eta + 0.5 + 1e-9);
        if (a[i] < 0) a[i] = 0;
        if (b[i] > D->s[i] - 1) b[i] = D->s[i] - 1;
        if (a[i] > b[i]) return 0;
    }
    return isum(D, a[0], a[1], a[2], b[0] + 1, b[1] + 1, b[2] + 1) > 0;
}

static int in_dom(const dom_t *D, const double *p) {
    int k[3];
    for (int i = 0; i < 3; i++) {
        k[i] = (int)floor((p[i] + D->toff[i] - D->lb[i]) / D->eta + 0.5);
        if (k[i] < 0 || k[i] >= D->s[i]) return 0;
    }
    return D->dom[k[0] + D->s[0] * (k[1] + D->s[1] * k[2])];
}

typedef struct {
    const chain_t *R, *L; const dom_t *DR, *DL;
    double thr, r2, kj, kl, leaf;
    long evals;
} ctx_t;

/* 1: some pose may be closer than thr with the right tip in c +- h and right - left in dc +- hd. The gap at the
 * centres bounds it over the boxes by kj |h| + kl |hd|; the box with the larger share is halved (8 children) until
 * that bound is below `leaf` mm, where an undecided pair of boxes counts as unsafe. */
static int unsafe_box(ctx_t *X, const double *c, const double *h, const double *dc, const double *hd) {
    double lo[3], hi[3], pl[3];
    for (int i = 0; i < 3; i++) { lo[i] = c[i] - h[i]; hi[i] = c[i] + h[i]; }
    if (!box_hits(X->DR, lo, hi)) return 0;
    for (int i = 0; i < 3; i++) { lo[i] -= dc[i] + hd[i]; hi[i] -= dc[i] - hd[i]; pl[i] = c[i] - dc[i]; }
    if (!box_hits(X->DL, lo, hi)) return 0;
    double g = gap(X->R, X->L, c, pl, X->r2);
    X->evals++;
    double mj = X->kj * sqrt(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
    double ml = X->kl * sqrt(hd[0] * hd[0] + hd[1] * hd[1] + hd[2] * hd[2]);
    if (g >= X->thr + mj + ml) return 0;
    if (g < X->thr && in_dom(X->DR, c) && in_dom(X->DL, pl)) return 1;      /* a real pose too close */
    if (mj + ml <= X->leaf) return 1;                                       /* undecided at the finest boxes */
    double cc[3], hh[3];
    if (mj >= ml) {
        for (int i = 0; i < 3; i++) hh[i] = h[i] / 2;
        for (int m = 0; m < 8; m++) {
            for (int i = 0; i < 3; i++) cc[i] = c[i] + ((m >> i) & 1 ? hh[i] : -hh[i]);
            if (unsafe_box(X, cc, hh, dc, hd)) return 1;
        }
    } else {
        for (int i = 0; i < 3; i++) hh[i] = hd[i] / 2;
        for (int m = 0; m < 8; m++) {
            for (int i = 0; i < 3; i++) cc[i] = dc[i] + ((m >> i) & 1 ? hh[i] : -hh[i]);
            if (unsafe_box(X, c, h, cc, hh)) return 1;
        }
    }
    return 0;
}

static void chain_from(chain_t *C, const double *v) {   /* kind, port[3], L, off[12] */
    C->kind = (int)v[0];
    for (int i = 0; i < 3; i++) C->port[i] = v[1 + i];
    C->L = v[4];
    for (int k = 0; k < 4; k++) for (int i = 0; i < 3; i++) C->off[k][i] = v[5 + 3 * k + i];
}

static void dom_from(dom_t *D, const int32_t *I, const uint8_t *dom, const double *v, const int32_t *s) {
    D->I = I; D->dom = dom;
    for (int i = 0; i < 3; i++) { D->lb[i] = v[i]; D->toff[i] = v[4 + i]; D->s[i] = s[i]; }
    D->eta = v[3];
}

/* free[n] for the cells d = lb + idx * eta (idx in 'F' order over steps): 1 free, 0 not. Returns the gap evaluations. */
long zone_free(const double *zlo, const double *zhi, const double *dlb, double deta, const int32_t *dsteps,
               const double *chR, const double *chL, const int32_t *IR, const uint8_t *domR, const double *dvR,
               const int32_t *sR, const int32_t *IL, const uint8_t *domL, const double *dvL, const int32_t *sL,
               const double *par /* thr, r2, kj, kl, leaf */, uint8_t *out, int threads) {
    chain_t R, L; dom_t DR, DL;
    chain_from(&R, chR); chain_from(&L, chL);
    dom_from(&DR, IR, domR, dvR, sR); dom_from(&DL, IL, domL, dvL, sL);
    double c[3], h[3];
    for (int i = 0; i < 3; i++) { c[i] = 0.5 * (zlo[i] + zhi[i]); h[i] = 0.5 * (zhi[i] - zlo[i]); }
    long n = (long)dsteps[0] * dsteps[1] * dsteps[2], total = 0;
    omp_set_num_threads(threads);
#pragma omp parallel reduction(+:total)
    {
        ctx_t X = {&R, &L, &DR, &DL, par[0], par[1], par[2], par[3], par[4], 0};
        double hd[3] = {deta / 2, deta / 2, deta / 2};
#pragma omp for schedule(dynamic, 4096)
        for (long q = 0; q < n; q++) {
            long i = q % dsteps[0], j = (q / dsteps[0]) % dsteps[1], k = q / ((long)dsteps[0] * dsteps[1]);
            double dc[3] = {dlb[0] + i * deta, dlb[1] + j * deta, dlb[2] + k * deta};
            out[q] = !unsafe_box(&X, c, h, dc, hd);
        }
        total += X.evals;
    }
    return total;
}

/* S[q] &= exists input m: T on the window cells (q + [win[6m + 2a], win[6m + 2a + 1]] per axis a), inside the grid.
 * win: the feasible inputs' windows, v = 0 first. Returns the number of cells removed. */
long pre_step(const uint8_t *T, uint8_t *S, const int32_t *steps, const int32_t *win, int nwin, int threads) {
    long sx = steps[0], sy = steps[1], sz = steps[2], n = sx * sy * sz, removed = 0;
    omp_set_num_threads(threads);
#pragma omp parallel for schedule(dynamic, 4096) reduction(+:removed)
    for (long q = 0; q < n; q++) {
        if (!S[q]) continue;
        long i = q % sx, j = (q / sx) % sy, k = q / (sx * sy);
        int found = 0;
        for (int m = 0; m < nwin && !found; m++) {
            const int32_t *w = win + 6 * m;
            long i0 = i + w[0], i1 = i + w[1], j0 = j + w[2], j1 = j + w[3], k0 = k + w[4], k1 = k + w[5];
            if (i0 < 0 || j0 < 0 || k0 < 0 || i1 >= sx || j1 >= sy || k1 >= sz) continue;
            int ok = 1;
            for (long kk = k0; kk <= k1 && ok; kk++)
                for (long jj = j0; jj <= j1 && ok; jj++)
                    for (long ii = i0; ii <= i1; ii++)
                        if (!T[ii + sx * (jj + sy * kk)]) { ok = 0; break; }
            found = ok;
        }
        if (!found) { S[q] = 0; removed++; }
    }
    return removed;
}
