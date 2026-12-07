/*
 * linalg.h - eigenvalues of small dense real matrices (Hessenberg + shifted QR).
 */
#ifndef LINALG_H
#define LINALG_H

#define EIG_MAXN 12

/* Eigenvalues of the n x n row-major matrix A (n <= EIG_MAXN).
 * A is not modified.  Returns 1 on success. */
int eig_real(const double *A, int n, double *wr, double *wi);

/* Eigenvector for eigenvalue (lr + i li) of A (n x n) by complex inverse iteration.
 * vr/vi receive the normalised eigenvector (max |component| = 1). Returns 1 on success. */
int eigvec_complex(const double *A, int n, double lr, double li, double *vr, double *vi);

#endif
