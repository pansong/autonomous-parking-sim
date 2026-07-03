// Tiny dense linear-algebra kit for the trajectory optimizer.
//
// Conventions:
//   - All matrices are row-major Float64Array. An n×n matrix has length n²;
//     entry (i, j) is at index i*n + j.
//   - All vectors are Float64Array of the appropriate length.
//   - Functions write into pre-allocated output buffers (reuse across iters
//     to avoid GC pressure).
//
// The Cholesky factorization is in-place: it overwrites the *lower* triangle
// of A with L. The upper triangle is left untouched (matrix is assumed
// symmetric). cholSolve uses the lower triangle of the same buffer.

// In-place Cholesky factorization of an n×n symmetric positive-definite
// matrix A. After return, the lower triangle of A holds L such that L·Lᵀ = A.
// Returns true on success, false if A is not PD (negative pivot encountered).
export function chol(A, n) {
  for (let j = 0; j < n; j++) {
    let s = A[j * n + j];
    for (let k = 0; k < j; k++) {
      const Ljk = A[j * n + k];
      s -= Ljk * Ljk;
    }
    if (s <= 0 || !Number.isFinite(s)) return false;
    const Ljj = Math.sqrt(s);
    A[j * n + j] = Ljj;
    const inv = 1 / Ljj;
    for (let i = j + 1; i < n; i++) {
      let t = A[i * n + j];
      for (let k = 0; k < j; k++) {
        t -= A[i * n + k] * A[j * n + k];
      }
      A[i * n + j] = t * inv;
    }
  }
  return true;
}

// Solve A·x = b given the Cholesky factorization L (lower triangle of A).
// Forward solve L·y = b, then back solve Lᵀ·x = y. Result written to `out`.
// `out` must have length n; b can alias out.
export function cholSolve(L, n, b, out) {
  // Forward: y[i] = (b[i] - sum_{k<i} L[i,k] y[k]) / L[i,i]
  for (let i = 0; i < n; i++) {
    let s = b[i];
    for (let k = 0; k < i; k++) s -= L[i * n + k] * out[k];
    out[i] = s / L[i * n + i];
  }
  // Back: x[i] = (y[i] - sum_{k>i} L[k,i] x[k]) / L[i,i]
  for (let i = n - 1; i >= 0; i--) {
    let s = out[i];
    for (let k = i + 1; k < n; k++) s -= L[k * n + i] * out[k];
    out[i] = s / L[i * n + i];
  }
}

// Compute Jᵀ·J for an m×n Jacobian J. Result is a symmetric n×n matrix in
// row-major; only the lower triangle is filled (upper is zeroed for safety
// since chol() reads only the lower triangle but other consumers may not).
export function gramJtJ(J, m, n, out) {
  out.fill(0, 0, n * n);
  // (Jᵀ J)[i, j] = sum_{k} J[k, i] * J[k, j]
  // Iterate k outer-most for cache locality on J's rows.
  for (let k = 0; k < m; k++) {
    const rowOff = k * n;
    for (let i = 0; i < n; i++) {
      const Jki = J[rowOff + i];
      if (Jki === 0) continue;
      for (let j = 0; j <= i; j++) {
        out[i * n + j] += Jki * J[rowOff + j];
      }
    }
  }
  // Mirror lower → upper so callers can use either triangle.
  for (let i = 0; i < n; i++) {
    for (let j = i + 1; j < n; j++) {
      out[i * n + j] = out[j * n + i];
    }
  }
}

// Compute Jᵀ·r where J is m×n and r is length m. Result length n in `out`.
export function matVecMulT(J, m, n, r, out) {
  out.fill(0, 0, n);
  for (let k = 0; k < m; k++) {
    const rk = r[k];
    if (rk === 0) continue;
    const rowOff = k * n;
    for (let i = 0; i < n; i++) {
      out[i] += J[rowOff + i] * rk;
    }
  }
}

// Sum of squares of v[0..n-1].
export function vNorm2(v, n) {
  let s = 0;
  for (let i = 0; i < n; i++) s += v[i] * v[i];
  return s;
}

// Maximum absolute entry.
export function vMaxAbs(v, n) {
  let m = 0;
  for (let i = 0; i < n; i++) {
    const a = v[i] < 0 ? -v[i] : v[i];
    if (a > m) m = a;
  }
  return m;
}
