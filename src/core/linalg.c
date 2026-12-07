/*
 * linalg.c - balancing, reduction to Hessenberg form by stabilised elementary
 * similarity transforms, and the Francis double-shift QR algorithm
 * (after the classic EISPACK hqr / Numerical Recipes formulation).
 */
#include "linalg.h"
#include <math.h>
#include <string.h>

#define SIGN(a, b) ((b) >= 0.0 ? fabs(a) : -fabs(a))

static void balance(double a[EIG_MAXN][EIG_MAXN], int n) {
    const double RADIX = 2.0, sqrdx = RADIX * RADIX;
    int last = 0;
    while (last == 0) {
        last = 1;
        for (int i = 0; i < n; i++) {
            double r = 0, c = 0;
            for (int j = 0; j < n; j++)
                if (j != i) {
                    c += fabs(a[j][i]);
                    r += fabs(a[i][j]);
                }
            if (c != 0.0 && r != 0.0) {
                double g = r / RADIX, f = 1.0, s = c + r;
                while (c < g) {
                    f *= RADIX;
                    c *= sqrdx;
                }
                g = r * RADIX;
                while (c > g) {
                    f /= RADIX;
                    c /= sqrdx;
                }
                if ((c + r) / f < 0.95 * s) {
                    last = 0;
                    g = 1.0 / f;
                    for (int j = 0; j < n; j++) a[i][j] *= g;
                    for (int j = 0; j < n; j++) a[j][i] *= f;
                }
            }
        }
    }
}

static void elmhes(double a[EIG_MAXN][EIG_MAXN], int n) {
    for (int m = 1; m < n - 1; m++) {
        double x = 0.0;
        int i = m;
        for (int j = m; j < n; j++) {
            if (fabs(a[j][m - 1]) > fabs(x)) {
                x = a[j][m - 1];
                i = j;
            }
        }
        if (i != m) {
            for (int j = m - 1; j < n; j++) {
                double t = a[i][j];
                a[i][j] = a[m][j];
                a[m][j] = t;
            }
            for (int j = 0; j < n; j++) {
                double t = a[j][i];
                a[j][i] = a[j][m];
                a[j][m] = t;
            }
        }
        if (x != 0.0) {
            for (i = m + 1; i < n; i++) {
                double y = a[i][m - 1];
                if (y != 0.0) {
                    y /= x;
                    a[i][m - 1] = y;
                    for (int j = m; j < n; j++) a[i][j] -= y * a[m][j];
                    for (int j = 0; j < n; j++) a[j][m] += y * a[j][i];
                }
            }
        }
    }
    /* zero out the multipliers below the subdiagonal */
    for (int i = 2; i < n; i++)
        for (int j = 0; j < i - 1; j++) a[i][j] = 0.0;
}

static int hqr(double a[EIG_MAXN][EIG_MAXN], int n, double wr[], double wi[]) {
    int nn, m, l, k, j, its, i, mmin;
    double z = 0, y, x, w, v, u, t, s, r = 0, q = 0, p = 0, anorm = 0.0;
    for (i = 0; i < n; i++)
        for (j = (i - 1 > 0 ? i - 1 : 0); j < n; j++) anorm += fabs(a[i][j]);
    nn = n - 1;
    t = 0.0;
    while (nn >= 0) {
        its = 0;
        do {
            for (l = nn; l >= 1; l--) {
                s = fabs(a[l - 1][l - 1]) + fabs(a[l][l]);
                if (s == 0.0) s = anorm;
                if ((double)(fabs(a[l][l - 1]) + s) == s) {
                    a[l][l - 1] = 0.0;
                    break;
                }
            }
            x = a[nn][nn];
            if (l == nn) {
                wr[nn] = x + t;
                wi[nn--] = 0.0;
            } else {
                y = a[nn - 1][nn - 1];
                w = a[nn][nn - 1] * a[nn - 1][nn];
                if (l == (nn - 1)) {
                    p = 0.5 * (y - x);
                    q = p * p + w;
                    z = sqrt(fabs(q));
                    x += t;
                    if (q >= 0.0) {
                        z = p + SIGN(z, p);
                        wr[nn - 1] = wr[nn] = x + z;
                        if (z != 0.0) wr[nn] = x - w / z;
                        wi[nn - 1] = wi[nn] = 0.0;
                    } else {
                        wr[nn - 1] = wr[nn] = x + p;
                        wi[nn - 1] = -(wi[nn] = z);
                    }
                    nn -= 2;
                } else {
                    if (its == 60) return 0;
                    if (its == 10 || its == 20 || its == 40) {
                        t += x;
                        for (i = 0; i <= nn; i++) a[i][i] -= x;
                        s = fabs(a[nn][nn - 1]) + fabs(a[nn - 1][nn - 2]);
                        y = x = 0.75 * s;
                        w = -0.4375 * s * s;
                    }
                    ++its;
                    for (m = nn - 2; m >= l; m--) {
                        z = a[m][m];
                        r = x - z;
                        s = y - z;
                        p = (r * s - w) / a[m + 1][m] + a[m][m + 1];
                        q = a[m + 1][m + 1] - z - r - s;
                        r = a[m + 2][m + 1];
                        s = fabs(p) + fabs(q) + fabs(r);
                        p /= s;
                        q /= s;
                        r /= s;
                        if (m == l) break;
                        u = fabs(a[m][m - 1]) * (fabs(q) + fabs(r));
                        v = fabs(p) * (fabs(a[m - 1][m - 1]) + fabs(z) + fabs(a[m + 1][m + 1]));
                        if ((double)(u + v) == v) break;
                    }
                    for (i = m + 2; i <= nn; i++) {
                        a[i][i - 2] = 0.0;
                        if (i != (m + 2)) a[i][i - 3] = 0.0;
                    }
                    for (k = m; k <= nn - 1; k++) {
                        if (k != m) {
                            p = a[k][k - 1];
                            q = a[k + 1][k - 1];
                            r = 0.0;
                            if (k != (nn - 1)) r = a[k + 2][k - 1];
                            if ((x = fabs(p) + fabs(q) + fabs(r)) != 0.0) {
                                p /= x;
                                q /= x;
                                r /= x;
                            }
                        }
                        if ((s = SIGN(sqrt(p * p + q * q + r * r), p)) != 0.0) {
                            if (k == m) {
                                if (l != m) a[k][k - 1] = -a[k][k - 1];
                            } else
                                a[k][k - 1] = -s * x;
                            p += s;
                            x = p / s;
                            y = q / s;
                            z = r / s;
                            q /= p;
                            r /= p;
                            for (j = k; j <= nn; j++) {
                                p = a[k][j] + q * a[k + 1][j];
                                if (k != (nn - 1)) {
                                    p += r * a[k + 2][j];
                                    a[k + 2][j] -= p * z;
                                }
                                a[k + 1][j] -= p * y;
                                a[k][j] -= p * x;
                            }
                            mmin = nn < k + 3 ? nn : k + 3;
                            for (i = l; i <= mmin; i++) {
                                p = x * a[i][k] + y * a[i][k + 1];
                                if (k != (nn - 1)) {
                                    p += z * a[i][k + 2];
                                    a[i][k + 2] -= p * r;
                                }
                                a[i][k + 1] -= p * q;
                                a[i][k] -= p;
                            }
                        }
                    }
                }
            }
        } while (l < nn - 1);
    }
    return 1;
}

int eig_real(const double *A, int n, double *wr, double *wi) {
    if (n < 1 || n > EIG_MAXN) return 0;
    double a[EIG_MAXN][EIG_MAXN];
    memset(a, 0, sizeof a);
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) a[i][j] = A[i * n + j];
    if (n == 1) {
        wr[0] = a[0][0];
        wi[0] = 0;
        return 1;
    }
    balance(a, n);
    elmhes(a, n);
    return hqr(a, n, wr, wi);
}

/* complex Gaussian elimination with partial pivoting: solve M x = b (in place) */
static int csolve(int n, double Mr[EIG_MAXN][EIG_MAXN], double Mi[EIG_MAXN][EIG_MAXN], double *br, double *bi) {
    for (int k = 0; k < n; k++) {
        int piv = k;
        double best = -1;
        for (int i = k; i < n; i++) {
            double m = Mr[i][k] * Mr[i][k] + Mi[i][k] * Mi[i][k];
            if (m > best) {
                best = m;
                piv = i;
            }
        }
        if (best <= 0) return 0;
        if (piv != k) {
            for (int j = 0; j < n; j++) {
                double t = Mr[k][j]; Mr[k][j] = Mr[piv][j]; Mr[piv][j] = t;
                t = Mi[k][j]; Mi[k][j] = Mi[piv][j]; Mi[piv][j] = t;
            }
            double t = br[k]; br[k] = br[piv]; br[piv] = t;
            t = bi[k]; bi[k] = bi[piv]; bi[piv] = t;
        }
        double dr = Mr[k][k], di = Mi[k][k], dd = dr * dr + di * di;
        for (int i = k + 1; i < n; i++) {
            /* f = M[i][k] / M[k][k] */
            double fr = (Mr[i][k] * dr + Mi[i][k] * di) / dd;
            double fi = (Mi[i][k] * dr - Mr[i][k] * di) / dd;
            for (int j = k; j < n; j++) {
                Mr[i][j] -= fr * Mr[k][j] - fi * Mi[k][j];
                Mi[i][j] -= fr * Mi[k][j] + fi * Mr[k][j];
            }
            br[i] -= fr * br[k] - fi * bi[k];
            bi[i] -= fr * bi[k] + fi * br[k];
        }
    }
    for (int i = n - 1; i >= 0; i--) {
        double sr = br[i], si = bi[i];
        for (int j = i + 1; j < n; j++) {
            sr -= Mr[i][j] * br[j] - Mi[i][j] * bi[j];
            si -= Mr[i][j] * bi[j] + Mi[i][j] * br[j];
        }
        double dr = Mr[i][i], di = Mi[i][i], dd = dr * dr + di * di;
        if (dd <= 0) return 0;
        br[i] = (sr * dr + si * di) / dd;
        bi[i] = (si * dr - sr * di) / dd;
    }
    return 1;
}

int eigvec_complex(const double *A, int n, double lr, double li, double *vr, double *vi) {
    if (n < 1 || n > EIG_MAXN) return 0;
    double scale = 1e-9 * (1 + sqrt(lr * lr + li * li));
    for (int i = 0; i < n; i++) {
        vr[i] = 1.0 / (1 + i);
        vi[i] = 0.0;
    }
    for (int it = 0; it < 3; it++) {
        double Mr[EIG_MAXN][EIG_MAXN], Mi[EIG_MAXN][EIG_MAXN];
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) {
                Mr[i][j] = A[i * n + j] - (i == j ? lr + scale : 0);
                Mi[i][j] = (i == j ? -li : 0);
            }
        if (!csolve(n, Mr, Mi, vr, vi)) return 0;
        double mx = 0;
        int im = 0;
        for (int i = 0; i < n; i++) {
            double m = vr[i] * vr[i] + vi[i] * vi[i];
            if (m > mx) {
                mx = m;
                im = i;
            }
        }
        if (mx <= 0) return 0;
        /* normalise so the largest component is 1 + 0i */
        double pr = vr[im], pi = vi[im], pd = pr * pr + pi * pi;
        for (int i = 0; i < n; i++) {
            double r = (vr[i] * pr + vi[i] * pi) / pd, m = (vi[i] * pr - vr[i] * pi) / pd;
            vr[i] = r;
            vi[i] = m;
        }
    }
    return 1;
}
