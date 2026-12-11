//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: mpc_ctrl.cpp
//
// Code generated for Simulink model 'mpc_ctrl'.
//
// Model version                  : 1.2
// Simulink Coder version         : 26.2 (R2026b) 22-May-2026
// C/C++ source code generated on : Fri Dec  4 21:16:53 2026
//
// Target selection: ert.tlc
// Embedded hardware selection: Intel->x86-64 (Linux 64)
// Code generation objectives: Unspecified
// Validation result: Not run
//
#include "mpc_ctrl.h"
#include "coder_posix_time.h"
#include "rtwtypes.h"
#include <cstring>
#include <emmintrin.h>
#include <cmath>
#include "mpc_ctrl_private.h"

// Named constants for MATLAB Function: '<S31>/FixedHorizonOptimizer'
const real_T mpc_ctrl_Wu{ 0.0 };

const int32_T mpc_ctrl_degrees{ 6 };

const int32_T mpc_ctrl_p{ 20 };

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
int32_T mpc_ctrl::mpc_ctrl_xpotrf(real_T b_A[36])
{
  int32_T info;
  int32_T j;
  info = 0;
  j = 0;
  while (j < 6) {
    real_T c;
    real_T ssq;
    int32_T idxAjj;
    idxAjj = j * 6 + j;
    ssq = 0.0;
    if (j >= 1) {
      for (int32_T b_k{0}; b_k < j; b_k++) {
        c = b_A[b_k * 6 + j];
        ssq += c * c;
      }
    }

    ssq = b_A[idxAjj] - ssq;
    if (ssq > 0.0) {
      ssq = std::sqrt(ssq);
      b_A[idxAjj] = ssq;
      if (j + 1 < 6) {
        int32_T b;
        int32_T c_tmp;
        int32_T d;
        if (j != 0) {
          b = ((j - 1) * 6 + j) + 2;
          for (int32_T b_k{j + 2}; b_k <= b; b_k += 6) {
            c_tmp = b_k - j;
            c = -b_A[(c_tmp - 2) / 6 * 6 + j];
            d = c_tmp + 4;
            for (c_tmp = b_k; c_tmp <= d; c_tmp++) {
              int32_T tmp;
              tmp = ((idxAjj + c_tmp) - b_k) + 1;
              b_A[tmp] += b_A[c_tmp - 1] * c;
            }
          }
        }

        ssq = 1.0 / ssq;
        b = (idxAjj - j) + 6;
        c_tmp = (((((b - idxAjj) - 1) / 2) << 1) + idxAjj) + 2;
        d = c_tmp - 2;
        for (int32_T b_k{idxAjj + 2}; b_k <= d; b_k += 2) {
          _mm_storeu_pd(&b_A[b_k - 1], _mm_mul_pd(_mm_loadu_pd(&b_A[b_k - 1]),
            _mm_set1_pd(ssq)));
        }

        for (int32_T b_k{c_tmp}; b_k <= b; b_k++) {
          b_A[b_k - 1] *= ssq;
        }
      }

      j++;
    } else {
      b_A[idxAjj] = ssq;
      info = j + 1;
      break;
    }
  }

  return info;
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
real_T mpc_ctrl::mpc_ctrl_minimum(const real_T x[6])
{
  real_T ex;
  int32_T idx;
  int32_T k;
  if (!std::isnan(x[0])) {
    idx = 1;
  } else {
    idx = 0;
    k = 2;
    while (k < 7) {
      if (!std::isnan(x[k - 1])) {
        idx = k;
        break;
      } else {
        k++;
      }
    }
  }

  if (idx == 0) {
    ex = x[0];
  } else {
    ex = x[idx - 1];
    for (k = idx + 1; k < 7; k++) {
      real_T x_0;
      x_0 = x[k - 1];
      if (ex > x_0) {
        ex = x_0;
      }
    }
  }

  return ex;
}

real_T rt_powd_snf(real_T u0, real_T u1)
{
  real_T y;
  if (std::isnan(u0) || std::isnan(u1)) {
    y = (rtNaN);
  } else {
    real_T tmp;
    real_T tmp_0;
    tmp = std::abs(u0);
    tmp_0 = std::abs(u1);
    if (std::isinf(u1)) {
      if (tmp == 1.0) {
        y = 1.0;
      } else if (tmp > 1.0) {
        if (u1 > 0.0) {
          y = (rtInf);
        } else {
          y = 0.0;
        }
      } else if (u1 > 0.0) {
        y = 0.0;
      } else {
        y = (rtInf);
      }
    } else if (tmp_0 == 0.0) {
      y = 1.0;
    } else if (tmp_0 == 1.0) {
      if (u1 > 0.0) {
        y = u0;
      } else {
        y = 1.0 / u0;
      }
    } else if (u1 == 2.0) {
      y = u0 * u0;
    } else if ((u1 == 0.5) && (u0 >= 0.0)) {
      y = std::sqrt(u0);
    } else if ((u0 < 0.0) && (u1 > std::floor(u1))) {
      y = (rtNaN);
    } else {
      y = std::pow(u0, u1);
    }
  }

  return y;
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
void mpc_ctrl::mpc_ctrl_trisolve(const real_T b_A[36], real_T b_B[36])
{
  for (int32_T j{0}; j < 6; j++) {
    int32_T jBcol;
    jBcol = 6 * j;
    for (int32_T b_k{0}; b_k < 6; b_k++) {
      real_T b_B_0;
      int32_T b_B_tmp;
      int32_T kAcol;
      kAcol = 6 * b_k;
      b_B_tmp = b_k + jBcol;
      b_B_0 = b_B[b_B_tmp];
      if (b_B_0 != 0.0) {
        b_B[b_B_tmp] = b_B_0 / b_A[b_k + kAcol];
        for (int32_T i{b_k + 2}; i < 7; i++) {
          int32_T tmp;
          tmp = (i + jBcol) - 1;
          b_B[tmp] -= b_A[(i + kAcol) - 1] * b_B[b_B_tmp];
        }
      }
    }
  }
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
void mpc_ctrl::mpc_ctrl_tic(real_T *tstart_tv_sec, real_T *tstart_tv_nsec)
{
  coderTimespec origTimespec;
  if (!mpc_ctrl_DW.freq_not_empty) {
    mpc_ctrl_DW.freq_not_empty = true;
    coderInitTimeFunctions(&mpc_ctrl_DW.freq);
  }

  coderTimeClockGettimeMonotonic(&origTimespec, mpc_ctrl_DW.freq);
  *tstart_tv_sec = origTimespec.tv_sec;
  *tstart_tv_nsec = origTimespec.tv_nsec;
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
real_T mpc_ctrl::mpc_ctrl_norm(const real_T x[6])
{
  real_T scale;
  real_T y;
  int32_T k;
  y = 0.0;
  scale = 3.312168642111238E-170;
  for (k = 0; k < 6; k++) {
    real_T absxk;
    absxk = std::abs(x[k]);
    if (absxk > scale) {
      real_T t;
      t = scale / absxk;
      y = y * t * t + 1.0;
      scale = absxk;
    } else {
      real_T t;
      t = absxk / scale;
      y += t * t;
    }
  }

  y = scale * std::sqrt(y);
  if (std::isnan(y)) {
    k = 0;
    int32_T exitg1;
    do {
      exitg1 = 0;
      if (k < 6) {
        if (std::isnan(x[k])) {
          exitg1 = 1;
        } else {
          k++;
        }
      } else {
        y = (rtInf);
        exitg1 = 1;
      }
    } while (exitg1 == 0);
  }

  return y;
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
real_T mpc_ctrl::mpc_ctrl_toc(real_T tstart_tv_sec, real_T tstart_tv_nsec)
{
  coderTimespec origTimespec;
  if (!mpc_ctrl_DW.freq_not_empty) {
    mpc_ctrl_DW.freq_not_empty = true;
    coderInitTimeFunctions(&mpc_ctrl_DW.freq);
  }

  coderTimeClockGettimeMonotonic(&origTimespec, mpc_ctrl_DW.freq);
  return (origTimespec.tv_nsec - tstart_tv_nsec) / 1.0E+9 + (origTimespec.tv_sec
    - tstart_tv_sec);
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
real_T mpc_ctrl::mpc_ctrl_maximum(const real_T x[6])
{
  real_T ex;
  int32_T idx;
  int32_T k;
  if (!std::isnan(x[0])) {
    idx = 1;
  } else {
    idx = 0;
    k = 2;
    while (k < 7) {
      if (!std::isnan(x[k - 1])) {
        idx = k;
        break;
      } else {
        k++;
      }
    }
  }

  if (idx == 0) {
    ex = x[0];
  } else {
    ex = x[idx - 1];
    for (k = idx + 1; k < 7; k++) {
      real_T x_0;
      x_0 = x[k - 1];
      if (ex < x_0) {
        ex = x_0;
      }
    }
  }

  return ex;
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
real_T mpc_ctrl::mpc_ctrl_xnrm2(int32_T n, const real_T x[36], int32_T ix0)
{
  real_T y;
  y = 0.0;
  if (n >= 1) {
    if (n == 1) {
      y = std::abs(x[ix0 - 1]);
    } else {
      real_T scale;
      int32_T k;
      int32_T kend;
      scale = 3.312168642111238E-170;
      kend = ix0 + n;
      for (k = ix0; k < kend; k++) {
        real_T absxk;
        absxk = std::abs(x[k - 1]);
        if (absxk > scale) {
          real_T t;
          t = scale / absxk;
          y = y * t * t + 1.0;
          scale = absxk;
        } else {
          real_T t;
          t = absxk / scale;
          y += t * t;
        }
      }

      y = scale * std::sqrt(y);
      if (std::isnan(y)) {
        k = ix0;
        int32_T exitg1;
        do {
          exitg1 = 0;
          if (k <= kend - 1) {
            if (std::isnan(x[k - 1])) {
              exitg1 = 1;
            } else {
              k++;
            }
          } else {
            y = (rtInf);
            exitg1 = 1;
          }
        } while (exitg1 == 0);
      }
    }
  }

  return y;
}

real_T rt_hypotd_snf(real_T u0, real_T u1)
{
  real_T a;
  real_T b;
  real_T y;
  a = std::abs(u0);
  b = std::abs(u1);
  if (a < b) {
    a /= b;
    y = std::sqrt(a * a + 1.0) * b;
  } else if (a > b) {
    b /= a;
    y = std::sqrt(b * b + 1.0) * a;
  } else if (std::isnan(b)) {
    y = (rtNaN);
  } else {
    y = a * 1.4142135623730951;
  }

  return y;
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
void mpc_ctrl::mpc_ctrl_xgemv(int32_T b_m, int32_T n, const real_T b_A[36],
  int32_T ia0, const real_T x[36], int32_T ix0, real_T y[6])
{
  if ((b_m != 0) && (n != 0)) {
    int32_T b;
    if (n - 1 >= 0) {
      std::memset(&y[0], 0, static_cast<uint32_T>(n) * sizeof(real_T));
    }

    b = (n - 1) * 6 + ia0;
    for (int32_T b_iy{ia0}; b_iy <= b; b_iy += 6) {
      real_T c;
      int32_T d;
      int32_T ia;
      c = 0.0;
      d = b_iy + b_m;
      for (ia = b_iy; ia < d; ia++) {
        c += x[((ix0 + ia) - b_iy) - 1] * b_A[ia - 1];
      }

      ia = (b_iy - ia0) / 6;
      y[ia] += c;
    }
  }
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
void mpc_ctrl::mpc_ctrl_xgerc(int32_T b_m, int32_T n, real_T alpha1, int32_T ix0,
  const real_T y[6], real_T b_A[36], int32_T ia0)
{
  if (!(alpha1 == 0.0)) {
    int32_T jA;
    jA = ia0;
    for (int32_T j{0}; j < n; j++) {
      real_T temp;
      temp = y[j];
      if (temp != 0.0) {
        int32_T b;
        temp *= alpha1;
        b = b_m + jA;
        for (int32_T ijA{jA}; ijA < b; ijA++) {
          b_A[ijA - 1] += b_A[((ix0 + ijA) - jA) - 1] * temp;
        }
      }

      jA += 6;
    }
  }
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
real_T mpc_ctrl::mpc_ctrl_KWIKfactor(const real_T b_Ac[120], const int32_T iC[20],
  int32_T nA, const real_T b_Linv[36], real_T RLinv[36], real_T b_D[36], real_T
  b_H[36], int32_T n)
{
  real_T R[36];
  real_T TL[36];
  real_T b_A[36];
  real_T tau[6];
  real_T work[6];
  real_T atmp;
  real_T factorStatus;
  real_T xnorm;
  int32_T b_coltop;
  int32_T b_lastv;
  int32_T c_lastc;
  int32_T e;
  int32_T exitg1;
  int32_T h_k;
  int32_T i;
  int32_T ii;
  int32_T knt;
  factorStatus = 1.0;
  std::memset(&RLinv[0], 0, 36U * sizeof(real_T));
  for (b_lastv = 0; b_lastv < nA; b_lastv++) {
    b_coltop = iC[b_lastv];
    for (i = 0; i < 6; i++) {
      RLinv[i + 6 * b_lastv] = 0.0;
    }

    for (i = 0; i < 6; i++) {
      xnorm = b_Ac[(20 * i + b_coltop) - 1];
      for (ii = 0; ii < 6; ii++) {
        c_lastc = 6 * b_lastv + ii;
        RLinv[c_lastc] += b_Linv[6 * i + ii] * xnorm;
      }
    }
  }

  std::memcpy(&b_A[0], &RLinv[0], 36U * sizeof(real_T));
  for (i = 0; i < 6; i++) {
    work[i] = 0.0;
  }

  for (i = 0; i < 6; i++) {
    ii = i * 6 + i;
    if (i + 1 < 6) {
      atmp = b_A[ii];
      b_coltop = ii + 2;
      tau[i] = 0.0;
      xnorm = mpc_ctrl_xnrm2(5 - i, b_A, ii + 2);
      if (xnorm != 0.0) {
        xnorm = rt_hypotd_snf(b_A[ii], xnorm);
        if (b_A[ii] >= 0.0) {
          xnorm = -xnorm;
        }

        if (std::abs(xnorm) < 1.0020841800044864E-292) {
          knt = 0;
          e = (ii - i) + 6;
          b_lastv = (((((e - ii) - 1) / 2) << 1) + ii) + 2;
          c_lastc = b_lastv - 2;
          do {
            knt++;
            for (h_k = b_coltop; h_k <= c_lastc; h_k += 2) {
              _mm_storeu_pd(&b_A[h_k - 1], _mm_mul_pd(_mm_set1_pd
                (9.9792015476736E+291), _mm_loadu_pd(&b_A[h_k - 1])));
            }

            for (h_k = b_lastv; h_k <= e; h_k++) {
              b_A[h_k - 1] *= 9.9792015476736E+291;
            }

            xnorm *= 9.9792015476736E+291;
            atmp *= 9.9792015476736E+291;
          } while ((std::abs(xnorm) < 1.0020841800044864E-292) && (knt < 20));

          xnorm = rt_hypotd_snf(atmp, mpc_ctrl_xnrm2(5 - i, b_A, ii + 2));
          if (atmp >= 0.0) {
            xnorm = -xnorm;
          }

          tau[i] = (xnorm - atmp) / xnorm;
          atmp = 1.0 / (atmp - xnorm);
          c_lastc = b_lastv - 2;
          for (h_k = b_coltop; h_k <= c_lastc; h_k += 2) {
            _mm_storeu_pd(&b_A[h_k - 1], _mm_mul_pd(_mm_set1_pd(atmp),
              _mm_loadu_pd(&b_A[h_k - 1])));
          }

          for (h_k = b_lastv; h_k <= e; h_k++) {
            b_A[h_k - 1] *= atmp;
          }

          for (b_lastv = 0; b_lastv < knt; b_lastv++) {
            xnorm *= 1.0020841800044864E-292;
          }

          atmp = xnorm;
        } else {
          tau[i] = (xnorm - b_A[ii]) / xnorm;
          atmp = 1.0 / (b_A[ii] - xnorm);
          knt = (ii - i) + 6;
          b_lastv = (((((knt - ii) - 1) / 2) << 1) + ii) + 2;
          c_lastc = b_lastv - 2;
          for (h_k = b_coltop; h_k <= c_lastc; h_k += 2) {
            _mm_storeu_pd(&b_A[h_k - 1], _mm_mul_pd(_mm_set1_pd(atmp),
              _mm_loadu_pd(&b_A[h_k - 1])));
          }

          for (h_k = b_lastv; h_k <= knt; h_k++) {
            b_A[h_k - 1] *= atmp;
          }

          atmp = xnorm;
        }
      }

      b_A[ii] = atmp;
      xnorm = b_A[ii];
      b_A[ii] = 1.0;
      if (tau[i] != 0.0) {
        b_lastv = 6 - i;
        c_lastc = (ii - i) + 5;
        while ((b_lastv > 0) && (b_A[c_lastc] == 0.0)) {
          b_lastv--;
          c_lastc--;
        }

        c_lastc = 5 - i;
        while (c_lastc > 0) {
          b_coltop = ((c_lastc - 1) * 6 + ii) + 6;
          h_k = b_coltop;
          do {
            exitg1 = 0;
            if (h_k + 1 <= b_coltop + b_lastv) {
              if (b_A[h_k] != 0.0) {
                exitg1 = 1;
              } else {
                h_k++;
              }
            } else {
              c_lastc--;
              exitg1 = 2;
            }
          } while (exitg1 == 0);

          if (exitg1 == 1) {
            break;
          }
        }
      } else {
        b_lastv = 0;
        c_lastc = 0;
      }

      if (b_lastv > 0) {
        mpc_ctrl_xgemv(b_lastv, c_lastc, b_A, ii + 7, b_A, ii + 1, work);
        mpc_ctrl_xgerc(b_lastv, c_lastc, -tau[i], ii + 1, work, b_A, ii + 7);
      }

      b_A[ii] = xnorm;
    } else {
      tau[5] = 0.0;
    }
  }

  for (i = 0; i < 6; i++) {
    for (ii = 0; ii <= i; ii++) {
      R[ii + 6 * i] = b_A[6 * i + ii];
    }

    for (ii = i + 2; ii < 7; ii++) {
      R[(ii + 6 * i) - 1] = 0.0;
    }

    work[i] = 0.0;
  }

  for (i = 5; i >= 0; i--) {
    ii = i * 6 + i;
    if (i + 1 < 6) {
      b_A[ii] = 1.0;
      if (tau[i] != 0.0) {
        b_lastv = 6 - i;
        c_lastc = (ii - i) + 5;
        while ((b_lastv > 0) && (b_A[c_lastc] == 0.0)) {
          b_lastv--;
          c_lastc--;
        }

        c_lastc = 5 - i;
        while (c_lastc > 0) {
          b_coltop = ((c_lastc - 1) * 6 + ii) + 6;
          h_k = b_coltop;
          do {
            exitg1 = 0;
            if (h_k + 1 <= b_coltop + b_lastv) {
              if (b_A[h_k] != 0.0) {
                exitg1 = 1;
              } else {
                h_k++;
              }
            } else {
              c_lastc--;
              exitg1 = 2;
            }
          } while (exitg1 == 0);

          if (exitg1 == 1) {
            break;
          }
        }
      } else {
        b_lastv = 0;
        c_lastc = 0;
      }

      if (b_lastv > 0) {
        mpc_ctrl_xgemv(b_lastv, c_lastc, b_A, ii + 7, b_A, ii + 1, work);
        mpc_ctrl_xgerc(b_lastv, c_lastc, -tau[i], ii + 1, work, b_A, ii + 7);
      }

      h_k = (ii - i) + 6;
      b_lastv = (((((h_k - ii) - 1) / 2) << 1) + ii) + 2;
      c_lastc = b_lastv - 2;
      for (b_coltop = ii + 2; b_coltop <= c_lastc; b_coltop += 2) {
        _mm_storeu_pd(&b_A[b_coltop - 1], _mm_mul_pd(_mm_set1_pd(-tau[i]),
          _mm_loadu_pd(&b_A[b_coltop - 1])));
      }

      for (b_coltop = b_lastv; b_coltop <= h_k; b_coltop++) {
        b_A[b_coltop - 1] *= -tau[i];
      }
    }

    b_A[ii] = 1.0 - tau[i];
    for (b_lastv = 0; b_lastv < i; b_lastv++) {
      b_A[(ii - b_lastv) - 1] = 0.0;
    }
  }

  i = 0;
  do {
    exitg1 = 0;
    if (i <= nA - 1) {
      if (std::abs(R[6 * i + i]) < 1.0E-12) {
        factorStatus = -2.0;
        exitg1 = 1;
      } else {
        i++;
      }
    } else {
      for (ii = 0; ii < n; ii++) {
        for (b_lastv = 0; b_lastv < n; b_lastv++) {
          xnorm = 0.0;
          for (i = 0; i < 6; i++) {
            xnorm += b_Linv[6 * ii + i] * b_A[6 * b_lastv + i];
          }

          TL[ii + 6 * b_lastv] = xnorm;
        }
      }

      std::memset(&RLinv[0], 0, 36U * sizeof(real_T));
      for (b_lastv = nA; b_lastv >= 1; b_lastv--) {
        i = (b_lastv - 1) * 6;
        ii = (b_lastv + i) - 1;
        RLinv[ii] = 1.0;
        for (b_coltop = b_lastv; b_coltop <= nA; b_coltop++) {
          c_lastc = ((b_coltop - 1) * 6 + b_lastv) - 1;
          RLinv[c_lastc] /= R[ii];
        }

        if (b_lastv > 1) {
          for (b_coltop = 0; b_coltop <= b_lastv - 2; b_coltop++) {
            for (h_k = b_lastv; h_k <= nA; h_k++) {
              ii = (h_k - 1) * 6;
              c_lastc = ii + b_coltop;
              RLinv[c_lastc] -= RLinv[(ii + b_lastv) - 1] * R[i + b_coltop];
            }
          }
        }
      }

      for (b_lastv = 0; b_lastv < n; b_lastv++) {
        for (c_lastc = b_lastv + 1; c_lastc <= n; c_lastc++) {
          i = (c_lastc - 1) * 6 + b_lastv;
          b_H[i] = 0.0;
          for (b_coltop = nA + 1; b_coltop <= n; b_coltop++) {
            ii = (b_coltop - 1) * 6;
            b_H[i] -= TL[(ii + c_lastc) - 1] * TL[ii + b_lastv];
          }

          b_H[(c_lastc + 6 * b_lastv) - 1] = b_H[i];
        }
      }

      for (b_lastv = 0; b_lastv < nA; b_lastv++) {
        for (c_lastc = 0; c_lastc < n; c_lastc++) {
          i = 6 * b_lastv + c_lastc;
          b_D[i] = 0.0;
          for (b_coltop = b_lastv + 1; b_coltop <= nA; b_coltop++) {
            ii = (b_coltop - 1) * 6;
            b_D[i] += TL[ii + c_lastc] * RLinv[ii + b_lastv];
          }
        }
      }

      exitg1 = 1;
    }
  } while (exitg1 == 0);

  return factorStatus;
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
void mpc_ctrl::mpc_ctrl_DropConstraint(int32_T kDrop, boolean_T iA[20], int32_T *
  nA, int32_T iC[20])
{
  if (kDrop > 0) {
    iA[iC[kDrop - 1] - 1] = false;
    if (kDrop < *nA) {
      for (int32_T i{kDrop}; i < *nA; i++) {
        iC[i - 1] = iC[i];
      }
    }

    iC[*nA - 1] = 0;
    (*nA)--;
  }
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
void mpc_ctrl::mpc_ctrl_qpkwik(const real_T b_Linv[36], const real_T b_Hinv[36],
  const real_T f[6], const real_T b_Ac[120], const real_T b[20], boolean_T iA[20],
  int32_T maxiter, real_T FeasTol, real_T x[6], real_T lambda[20], int32_T
  *status)
{
  __m128d tmp;
  real_T RLinv[36];
  real_T U[36];
  real_T b_D[36];
  real_T b_H[36];
  real_T cTol[20];
  real_T Opt[12];
  real_T Rhs[12];
  real_T r[6];
  real_T z[6];
  real_T Xnorm0;
  real_T cMin;
  real_T cVal;
  real_T rMin;
  real_T stopwatch_TimerSeed_tv_nsec;
  real_T stopwatch_TimerSeed_tv_sec;
  real_T t;
  int32_T iC[20];
  int32_T MaxWSiter;
  int32_T U_tmp;
  int32_T b_exponent;
  int32_T exitg1;
  int32_T exitg3;
  int32_T exponent;
  int32_T i;
  int32_T iSave;
  int32_T kDrop;
  int32_T nA;
  boolean_T ColdReset;
  boolean_T DualFeasible;
  boolean_T cTolComputed;
  boolean_T exitg2;
  boolean_T guard1;
  boolean_T guard2;
  mpc_ctrl_tic(&stopwatch_TimerSeed_tv_sec, &stopwatch_TimerSeed_tv_nsec);
  for (i = 0; i < 6; i++) {
    x[i] = 0.0;
  }

  std::memset(&lambda[0], 0, 20U * sizeof(real_T));
  *status = 1;
  for (i = 0; i < 6; i++) {
    r[i] = 0.0;
  }

  rMin = 0.0;
  cTolComputed = false;
  for (i = 0; i < 20; i++) {
    cTol[i] = 1.0;
    iC[i] = 0;
  }

  nA = 0;
  for (i = 0; i < 20; i++) {
    if (iA[i]) {
      nA++;
      iC[nA - 1] = i + 1;
    }
  }

  guard1 = false;
  if (nA > 0) {
    std::memset(&Opt[0], 0, 12U * sizeof(real_T));
    for (i = 0; i < 6; i++) {
      Rhs[i] = f[i];
      Rhs[i + 6] = 0.0;
    }

    DualFeasible = false;
    if (std::round(0.3 * static_cast<real_T>(nA)) <= 5.0) {
      MaxWSiter = 5;
    } else {
      MaxWSiter = 6;
    }

    ColdReset = false;
    do {
      exitg3 = 0;
      if (!DualFeasible && (nA > 0) && (*status <= maxiter)) {
        mpc_ctrl_toc(stopwatch_TimerSeed_tv_sec, stopwatch_TimerSeed_tv_nsec);
        Xnorm0 = mpc_ctrl_KWIKfactor(b_Ac, iC, nA, b_Linv, RLinv, b_D, b_H,
          mpc_ctrl_degrees);
        if (Xnorm0 < 0.0) {
          if (ColdReset) {
            *status = -2;
            exitg3 = 2;
          } else {
            nA = 0;
            std::memset(&iC[0], 0, 20U * sizeof(int32_T));
            for (i = 0; i < 20; i++) {
              iA[i] = false;
            }

            ColdReset = true;
          }
        } else {
          for (i = 0; i < nA; i++) {
            Rhs[i + 6] = b[iC[i] - 1];
            for (kDrop = i + 1; kDrop <= nA; kDrop++) {
              U_tmp = (6 * i + kDrop) - 1;
              U[U_tmp] = 0.0;
              for (iSave = 0; iSave < nA; iSave++) {
                U[U_tmp] += RLinv[(6 * iSave + kDrop) - 1] * RLinv[6 * iSave + i];
              }

              U[i + 6 * (kDrop - 1)] = U[U_tmp];
            }
          }

          for (kDrop = 0; kDrop < 6; kDrop++) {
            Xnorm0 = 0.0;
            for (i = 0; i < 6; i++) {
              Xnorm0 += b_H[6 * i + kDrop] * Rhs[i];
            }

            Opt[kDrop] = Xnorm0;
            for (i = 0; i < nA; i++) {
              Opt[kDrop] += b_D[6 * i + kDrop] * Rhs[i + 6];
            }
          }

          Xnorm0 = -1.0E-12;
          kDrop = -1;
          for (iSave = 0; iSave < nA; iSave++) {
            cMin = 0.0;
            for (i = 0; i < 6; i++) {
              cMin += b_D[6 * iSave + i] * Rhs[i];
            }

            Opt[iSave + 6] = cMin;
            for (i = 0; i < nA; i++) {
              Opt[iSave + 6] += U[6 * i + iSave] * Rhs[i + 6];
            }

            cMin = Opt[iSave + 6];
            lambda[iC[iSave] - 1] = cMin;
            if ((cMin < Xnorm0) && (iSave + 1 <= nA)) {
              kDrop = iSave;
              Xnorm0 = cMin;
            }
          }

          if (kDrop + 1 <= 0) {
            DualFeasible = true;
            for (i = 0; i < 6; i++) {
              x[i] = Opt[i];
            }
          } else {
            (*status)++;
            if (*status > MaxWSiter) {
              nA = 0;
              std::memset(&iC[0], 0, 20U * sizeof(int32_T));
              for (i = 0; i < 20; i++) {
                iA[i] = false;
              }

              ColdReset = true;
            } else {
              lambda[iC[kDrop] - 1] = 0.0;
              mpc_ctrl_DropConstraint(kDrop + 1, iA, &nA, iC);
            }
          }
        }
      } else {
        if (nA <= 0) {
          std::memset(&lambda[0], 0, 20U * sizeof(real_T));
          for (MaxWSiter = 0; MaxWSiter < 6; MaxWSiter++) {
            Xnorm0 = 0.0;
            for (i = 0; i < 6; i++) {
              Xnorm0 += -b_Hinv[6 * i + MaxWSiter] * f[i];
            }

            x[MaxWSiter] = Xnorm0;
          }
        }

        exitg3 = 1;
      }
    } while (exitg3 == 0);

    if (exitg3 == 1) {
      guard1 = true;
    }
  } else {
    for (MaxWSiter = 0; MaxWSiter < 6; MaxWSiter++) {
      Xnorm0 = 0.0;
      for (i = 0; i < 6; i++) {
        Xnorm0 += -b_Hinv[6 * i + MaxWSiter] * f[i];
      }

      x[MaxWSiter] = Xnorm0;
    }

    guard1 = true;
  }

  if (guard1) {
    Xnorm0 = mpc_ctrl_norm(x);
    exitg2 = false;
    while (!exitg2 && (*status <= maxiter)) {
      mpc_ctrl_toc(stopwatch_TimerSeed_tv_sec, stopwatch_TimerSeed_tv_nsec);
      cMin = -FeasTol;
      MaxWSiter = -1;
      for (kDrop = 0; kDrop < 20; kDrop++) {
        if (!cTolComputed) {
          for (i = 0; i < 6; i++) {
            z[i] = std::abs(b_Ac[20 * i + kDrop] * x[i]);
          }

          cTol[kDrop] = std::fmax(cTol[kDrop], mpc_ctrl_maximum(z));
        }

        if (!iA[kDrop]) {
          cVal = 0.0;
          for (i = 0; i < 6; i++) {
            cVal += b_Ac[20 * i + kDrop] * x[i];
          }

          cVal = (cVal - b[kDrop]) / cTol[kDrop];
          if (cVal < cMin) {
            cMin = cVal;
            MaxWSiter = kDrop;
          }
        }
      }

      cTolComputed = true;
      if (MaxWSiter + 1 <= 0) {
        exitg2 = true;
      } else if (*status == maxiter) {
        *status = 0;
        exitg2 = true;
      } else {
        do {
          exitg1 = 0;
          if ((MaxWSiter + 1 > 0) && (*status < maxiter)) {
            guard2 = false;
            if (nA == 0) {
              for (i = 0; i < 6; i++) {
                z[i] = 0.0;
              }

              for (i = 0; i < 6; i++) {
                cMin = b_Ac[20 * i + MaxWSiter];
                _mm_storeu_pd(&z[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&b_Hinv
                  [6 * i + 0]), _mm_set1_pd(cMin)), _mm_loadu_pd(&z[0])));
                _mm_storeu_pd(&z[2], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&b_Hinv
                  [6 * i + 2]), _mm_set1_pd(cMin)), _mm_loadu_pd(&z[2])));
                _mm_storeu_pd(&z[4], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&b_Hinv
                  [6 * i + 4]), _mm_set1_pd(cMin)), _mm_loadu_pd(&z[4])));
              }

              guard2 = true;
            } else {
              cMin = mpc_ctrl_KWIKfactor(b_Ac, iC, nA, b_Linv, RLinv, b_D, b_H,
                mpc_ctrl_degrees);
              if (cMin <= 0.0) {
                *status = -2;
                exitg1 = 1;
              } else {
                for (i = 0; i <= 34; i += 2) {
                  _mm_storeu_pd(&U[i], _mm_mul_pd(_mm_loadu_pd(&b_H[i]),
                    _mm_set1_pd(-1.0)));
                }

                for (i = 0; i < 6; i++) {
                  z[i] = 0.0;
                }

                for (i = 0; i < 6; i++) {
                  cMin = b_Ac[20 * i + MaxWSiter];
                  _mm_storeu_pd(&z[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&U[6 *
                    i + 0]), _mm_set1_pd(cMin)), _mm_loadu_pd(&z[0])));
                  _mm_storeu_pd(&z[2], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&U[6 *
                    i + 2]), _mm_set1_pd(cMin)), _mm_loadu_pd(&z[2])));
                  _mm_storeu_pd(&z[4], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&U[6 *
                    i + 4]), _mm_set1_pd(cMin)), _mm_loadu_pd(&z[4])));
                }

                for (kDrop = 0; kDrop < nA; kDrop++) {
                  cVal = 0.0;
                  for (i = 0; i < 6; i++) {
                    cVal += b_Ac[20 * i + MaxWSiter] * b_D[6 * kDrop + i];
                  }

                  r[kDrop] = cVal;
                }

                guard2 = true;
              }
            }

            if (guard2) {
              kDrop = 0;
              cMin = 0.0;
              DualFeasible = true;
              ColdReset = true;
              if (nA > 0) {
                i = 0;
                while (i <= nA - 1) {
                  if (r[i] >= 1.0E-12) {
                    ColdReset = false;
                    break;
                  } else {
                    i++;
                  }
                }
              }

              if ((nA != 0) && !ColdReset) {
                for (i = 0; i < nA; i++) {
                  cVal = r[i];
                  if (cVal > 1.0E-12) {
                    cVal = lambda[iC[i] - 1] / cVal;
                    if ((kDrop == 0) || (cVal < rMin)) {
                      rMin = cVal;
                      kDrop = i + 1;
                    }
                  }
                }

                if (kDrop > 0) {
                  cMin = rMin;
                  DualFeasible = false;
                }
              }

              t = 0.0;
              for (i = 0; i < 6; i++) {
                t += b_Ac[20 * i + MaxWSiter] * z[i];
              }

              if (t <= 0.0) {
                cVal = 0.0;
                ColdReset = true;
              } else {
                cVal = 0.0;
                for (i = 0; i < 6; i++) {
                  cVal += b_Ac[20 * i + MaxWSiter] * x[i];
                }

                cVal = (b[MaxWSiter] - cVal) / t;
                ColdReset = false;
              }

              if (DualFeasible && ColdReset) {
                *status = -1;
                exitg1 = 1;
              } else {
                if (ColdReset) {
                  t = cMin;
                } else if (DualFeasible) {
                  t = cVal;
                } else if (cMin < cVal) {
                  t = cMin;
                } else {
                  t = cVal;
                }

                for (i = 0; i < nA; i++) {
                  iSave = iC[i];
                  lambda[iSave - 1] -= t * r[i];
                  if ((iSave <= 20) && (lambda[iSave - 1] < 0.0)) {
                    lambda[iSave - 1] = 0.0;
                  }
                }

                lambda[MaxWSiter] += t;
                std::frexp(1.0, &exponent);
                if (std::abs(t - cMin) < 2.220446049250313E-16) {
                  mpc_ctrl_DropConstraint(kDrop, iA, &nA, iC);
                }

                if (!ColdReset) {
                  tmp = _mm_set1_pd(t);
                  _mm_storeu_pd(&x[0], _mm_add_pd(_mm_loadu_pd(&x[0]),
                    _mm_mul_pd(tmp, _mm_loadu_pd(&z[0]))));
                  _mm_storeu_pd(&x[2], _mm_add_pd(_mm_loadu_pd(&x[2]),
                    _mm_mul_pd(tmp, _mm_loadu_pd(&z[2]))));
                  _mm_storeu_pd(&x[4], _mm_add_pd(_mm_loadu_pd(&x[4]),
                    _mm_mul_pd(tmp, _mm_loadu_pd(&z[4]))));
                  std::frexp(1.0, &b_exponent);
                  if (std::abs(t - cVal) < 2.220446049250313E-16) {
                    if (nA == mpc_ctrl_degrees) {
                      *status = -1;
                      exitg1 = 1;
                    } else {
                      nA++;
                      iC[nA - 1] = MaxWSiter + 1;
                      kDrop = nA - 1;
                      while (kDrop + 1 > 1) {
                        i = iC[kDrop - 1];
                        if (iC[kDrop] > i) {
                          break;
                        } else {
                          iSave = iC[kDrop];
                          iC[kDrop] = i;
                          iC[kDrop - 1] = iSave;
                          kDrop--;
                        }
                      }

                      iA[MaxWSiter] = true;
                      MaxWSiter = -1;
                      (*status)++;
                    }
                  } else {
                    (*status)++;
                  }
                } else {
                  (*status)++;
                }
              }
            }
          } else {
            cMin = mpc_ctrl_norm(x);
            if (std::abs(cMin - Xnorm0) > 0.001) {
              Xnorm0 = cMin;
              for (i = 0; i < 20; i++) {
                cTol[i] = std::fmax(std::abs(b[i]), 1.0);
              }

              cTolComputed = false;
            }

            exitg1 = 2;
          }
        } while (exitg1 == 0);

        if (exitg1 == 1) {
          break;
        }
      }
    }
  }
}

// Function for MATLAB Function: '<S31>/FixedHorizonOptimizer'
void mpc_ctrl::mpc_ctrl_mpcblock_optimizer(const real_T rseq[40], const real_T
  vseq[42], const real_T x[5], real_T old_u, const boolean_T iA[20], const
  real_T b_Mlim[20], const real_T b_Mx[100], const real_T b_Mu1[20], const
  real_T b_Mv[840], const real_T b_utarget[20], real_T b_uoff, const real_T
  b_Ac[120], const real_T b_A[25], const real_T Bu[105], const real_T Bv[210],
  const real_T b_C[10], const real_T Dv[84], real_T *u, real_T useq[21], real_T *
  status, boolean_T iAout[20])
{
  real_T c_Kv[210];
  real_T WySuJm[200];
  real_T c_Sx[200];
  real_T I2Jm[100];
  real_T WuI2Jm[100];
  real_T c_Su1[40];
  real_T L[36];
  real_T c_Linv[36];
  real_T CA[10];
  real_T b_x[6];
  real_T c_x[6];
  real_T c_Ku1[5];
  real_T Sum[2];
  real_T normH;
  real_T s;
  int32_T Tries;
  int32_T info;
  int8_T y[100];
  int8_T b[36];
  int8_T rows[2];
  static const int8_T c_b[100]{ 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0 };

  __m128d tmp_3;
  real_T CA_0[84];
  real_T Sum_0[40];
  real_T c_SuJm[25];
  real_T d[25];
  real_T b_Mlim_0[20];
  real_T b_Mlim_1[20];
  real_T b_Mv_0[20];
  real_T CA_1[10];
  real_T c_Su1_0[5];
  real_T tmp[5];
  real_T tmp_0[2];
  real_T tmp_1[2];
  real_T tmp_2[2];
  real_T WuI2Jm_0;
  real_T c_Kv_0;
  int32_T d_tmp;
  int32_T i;
  int32_T i_1;
  int8_T i_0;
  int8_T rows_0;
  static const real_T c[36]{ 48.75831617991092, 41.82920313066687,
    36.29298506925508, 31.15604261892964, 26.423891233689837, 0.0,
    41.82920313066687, 37.72556969665091, 31.945509563927025, 27.4958359403767,
    23.382929449254025, 0.0, 36.29298506925508, 31.945509563927025,
    28.866236527584377, 24.055165960227143, 20.5191110697368, 0.0,
    31.15604261892964, 27.4958359403767, 24.055165960227143, 21.834032678480966,
    17.83243609513817, 0.0, 26.423891233689837, 23.382929449254025,
    20.5191110697368, 17.83243609513817, 16.32290452545813, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 100000.0 };

  static const int8_T c_b_0[100]{ 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0 };

  static const int8_T c_A[400]{ 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0,
    0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1,
    1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 };

  static const int8_T d_0[100]{ 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0,
    0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0 };

  boolean_T guard1;
  boolean_T guard2;
  std::memcpy(&c_Linv[0], &c[0], 36U * sizeof(real_T));
  std::memset(&useq[0], 0, 21U * sizeof(real_T));
  for (i = 0; i < 20; i++) {
    iAout[i] = false;
  }

  Sum[0] = 0.0;
  Sum[1] = 0.0;
  for (info = 0; info < 5; info++) {
    normH = 0.0;
    s = 0.0;
    for (Tries = 0; Tries < 5; Tries++) {
      _mm_storeu_pd(&tmp_2[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&b_C[Tries <<
        1]), _mm_set1_pd(b_A[5 * info + Tries])), _mm_set_pd(s, normH)));
      normH = tmp_2[0];
      s = tmp_2[1];
    }

    Tries = info << 1;
    CA[Tries + 1] = s;
    CA[Tries] = normH;
    _mm_storeu_pd(&Sum[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&b_C[Tries]),
      _mm_set1_pd(Bu[info])), _mm_loadu_pd(&Sum[0])));
  }

  for (info = 0; info < 2; info++) {
    normH = 0.0;
    s = 0.0;
    for (Tries = 0; Tries < 5; Tries++) {
      _mm_storeu_pd(&tmp_2[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&b_C[Tries <<
        1]), _mm_set1_pd(Bv[5 * info + Tries])), _mm_set_pd(s, normH)));
      normH = tmp_2[0];
      s = tmp_2[1];
    }

    mpc_ctrl_B.c_Hv[40 * info] = normH;
    Tries = info << 1;
    i = (info + 2) * 40;
    mpc_ctrl_B.c_Hv[i] = Dv[Tries];
    mpc_ctrl_B.c_Hv[40 * info + 1] = s;
    mpc_ctrl_B.c_Hv[i + 1] = Dv[Tries + 1];
  }

  for (info = 0; info < 38; info++) {
    Tries = (info + 4) * 40;
    mpc_ctrl_B.c_Hv[Tries] = 0.0;
    mpc_ctrl_B.c_Hv[Tries + 1] = 0.0;
  }

  for (info = 0; info < 42; info++) {
    std::memset(&mpc_ctrl_B.c_Hv[info * 40 + 2], 0, 38U * sizeof(real_T));
  }

  for (info = 0; info < 5; info++) {
    Tries = info << 1;
    c_Sx[40 * info] = CA[Tries];
    c_Sx[40 * info + 1] = CA[Tries + 1];
  }

  c_Su1[0] = Sum[0];
  c_Su1[1] = Sum[1];
  for (info = 0; info < 5; info++) {
    std::memset(&c_Sx[info * 40 + 2], 0, 38U * sizeof(real_T));
  }

  std::memset(&c_Su1[2], 0, 38U * sizeof(real_T));
  mpc_ctrl_B.Su[0] = Sum[0];
  mpc_ctrl_B.Su[1] = Sum[1];
  for (info = 0; info < 19; info++) {
    Tries = (info + 1) * 40;
    mpc_ctrl_B.Su[Tries] = 0.0;
    mpc_ctrl_B.Su[Tries + 1] = 0.0;
  }

  for (info = 0; info < 20; info++) {
    std::memset(&mpc_ctrl_B.Su[info * 40 + 2], 0, 38U * sizeof(real_T));
  }

  for (i = 0; i < 19; i++) {
    i_0 = static_cast<int8_T>(((i + 1) << 1) + 1);
    for (info = 0; info < 2; info++) {
      rows_0 = static_cast<int8_T>(info + i_0);
      rows[info] = rows_0;
      normH = 0.0;
      for (Tries = 0; Tries < 5; Tries++) {
        normH += CA[(Tries << 1) + info] * Bu[Tries];
      }

      normH += Sum[info];
      Sum[info] = normH;
      c_Su1[rows_0 - 1] = normH;
      Sum_0[info] = normH;
    }

    rows_0 = rows[0];
    i_0 = rows[1];
    for (info = 0; info < 19; info++) {
      Tries = (info + 1) << 1;
      Sum_0[Tries] = mpc_ctrl_B.Su[(40 * info + rows_0) - 3];
      Sum_0[Tries + 1] = mpc_ctrl_B.Su[(40 * info + i_0) - 3];
    }

    rows_0 = rows[0];
    i_0 = rows[1];
    for (info = 0; info < 20; info++) {
      Tries = info << 1;
      mpc_ctrl_B.Su[(rows_0 + 40 * info) - 1] = Sum_0[Tries];
      mpc_ctrl_B.Su[(i_0 + 40 * info) - 1] = Sum_0[Tries + 1];
    }

    for (info = 0; info < 2; info++) {
      normH = 0.0;
      s = 0.0;
      for (Tries = 0; Tries < 5; Tries++) {
        _mm_storeu_pd(&tmp_2[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&CA[Tries <<
          1]), _mm_set1_pd(Bv[5 * info + Tries])), _mm_set_pd(s, normH)));
        normH = tmp_2[0];
        s = tmp_2[1];
      }

      Tries = info << 1;
      CA_0[Tries] = normH;
      CA_0[Tries + 1] = s;
    }

    rows_0 = rows[0];
    i_0 = rows[1];
    for (info = 0; info < 40; info++) {
      Tries = (info + 2) << 1;
      CA_0[Tries] = mpc_ctrl_B.c_Hv[(40 * info + rows_0) - 3];
      CA_0[Tries + 1] = mpc_ctrl_B.c_Hv[(40 * info + i_0) - 3];
    }

    rows_0 = rows[0];
    i_0 = rows[1];
    for (info = 0; info < 42; info++) {
      Tries = info << 1;
      mpc_ctrl_B.c_Hv[(rows_0 + 40 * info) - 1] = CA_0[Tries];
      mpc_ctrl_B.c_Hv[(i_0 + 40 * info) - 1] = CA_0[Tries + 1];
    }

    for (info = 0; info < 5; info++) {
      normH = 0.0;
      s = 0.0;
      for (Tries = 0; Tries < 5; Tries++) {
        _mm_storeu_pd(&tmp_2[0], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&CA[Tries <<
          1]), _mm_set1_pd(b_A[5 * info + Tries])), _mm_set_pd(s, normH)));
        normH = tmp_2[0];
        s = tmp_2[1];
      }

      Tries = info << 1;
      CA_1[Tries + 1] = s;
      CA_1[Tries] = normH;
    }

    std::memcpy(&CA[0], &CA_1[0], 10U * sizeof(real_T));
    rows_0 = rows[0];
    i_0 = rows[1];
    for (info = 0; info < 5; info++) {
      Tries = info << 1;
      c_Sx[(rows_0 + 40 * info) - 1] = CA[Tries];
      c_Sx[(i_0 + 40 * info) - 1] = CA[Tries + 1];
    }
  }

  for (info = 0; info < 100; info++) {
    WuI2Jm[info] = c_b_0[info];
  }

  std::memset(&WySuJm[0], 0, 200U * sizeof(real_T));
  for (info = 0; info < 5; info++) {
    for (Tries = 0; Tries < 20; Tries++) {
      i = static_cast<int32_T>(WuI2Jm[20 * info + Tries]);
      for (i_1 = 0; i_1 <= 38; i_1 += 2) {
        d_tmp = 40 * info + i_1;
        _mm_storeu_pd(&WySuJm[d_tmp], _mm_add_pd(_mm_loadu_pd(&WySuJm[d_tmp]),
          _mm_mul_pd(_mm_loadu_pd(&mpc_ctrl_B.Su[i_1 + 40 * Tries]), _mm_set1_pd
                     (static_cast<real_T>(i)))));
      }
    }
  }

  std::memset(&I2Jm[0], 0, 100U * sizeof(real_T));
  for (info = 0; info < 5; info++) {
    for (Tries = 0; Tries < 20; Tries++) {
      i = static_cast<int32_T>(WuI2Jm[20 * info + Tries]);
      for (i_1 = 0; i_1 <= 18; i_1 += 2) {
        d_tmp = 20 * Tries + i_1;
        tmp_1[0] = (&c_A[0])[d_tmp] * i;
        tmp_1[1] = (&c_A[0])[d_tmp + 1] * i;
        d_tmp = 20 * info + i_1;
        _mm_storeu_pd(&I2Jm[d_tmp], _mm_add_pd(_mm_loadu_pd(&tmp_1[0]),
          _mm_loadu_pd(&I2Jm[d_tmp])));
      }
    }
  }

  for (info = 0; info <= 80; info += 16) {
    tmp_3 = _mm_set1_pd(mpc_ctrl_Wu);
    _mm_storeu_pd(&WuI2Jm[info], _mm_mul_pd(_mm_loadu_pd(&I2Jm[info]), tmp_3));
    _mm_storeu_pd(&WuI2Jm[info + 2], _mm_mul_pd(_mm_loadu_pd(&I2Jm[info + 2]),
      tmp_3));
    _mm_storeu_pd(&WuI2Jm[info + 4], _mm_mul_pd(_mm_loadu_pd(&I2Jm[info + 4]),
      tmp_3));
    _mm_storeu_pd(&WuI2Jm[info + 6], _mm_mul_pd(_mm_loadu_pd(&I2Jm[info + 6]),
      tmp_3));
    _mm_storeu_pd(&WuI2Jm[info + 8], _mm_mul_pd(_mm_loadu_pd(&I2Jm[info + 8]),
      tmp_3));
    _mm_storeu_pd(&WuI2Jm[info + 10], _mm_mul_pd(_mm_loadu_pd(&I2Jm[info + 10]),
      tmp_3));
    _mm_storeu_pd(&WuI2Jm[info + 12], _mm_mul_pd(_mm_loadu_pd(&I2Jm[info + 12]),
      tmp_3));
    _mm_storeu_pd(&WuI2Jm[info + 14], _mm_mul_pd(_mm_loadu_pd(&I2Jm[info + 14]),
      tmp_3));
    _mm_storeu_si128((__m128i *)&y[info], _mm_loadu_si128((const __m128i *)
      &c_b[info]));
  }

  WuI2Jm[96] = I2Jm[96] * mpc_ctrl_Wu;
  y[96] = c_b_0[96];
  WuI2Jm[97] = I2Jm[97] * mpc_ctrl_Wu;
  y[97] = c_b_0[97];
  WuI2Jm[98] = I2Jm[98] * mpc_ctrl_Wu;
  y[98] = c_b_0[98];
  WuI2Jm[99] = I2Jm[99] * mpc_ctrl_Wu;
  y[99] = c_b_0[99];
  for (info = 0; info < 5; info++) {
    for (Tries = 0; Tries < 5; Tries++) {
      normH = 0.0;
      for (i = 0; i < 40; i++) {
        normH += WySuJm[40 * Tries + i] * WySuJm[40 * info + i];
      }

      i = 5 * info + Tries;
      c_SuJm[i] = normH;
      d[i] = 0.0;
    }

    for (Tries = 0; Tries < 20; Tries++) {
      i = y[20 * info + Tries];
      for (i_1 = 0; i_1 < 5; i_1++) {
        d_tmp = 5 * info + i_1;
        d[d_tmp] += static_cast<real_T>(d_0[5 * Tries + i_1] * i);
      }
    }
  }

  for (info = 0; info < 5; info++) {
    for (Tries = 0; Tries < 5; Tries++) {
      normH = 0.0;
      for (i = 0; i < 20; i++) {
        normH += I2Jm[20 * info + i] * WuI2Jm[20 * Tries + i];
      }

      i = 5 * Tries + info;
      c_Linv[info + 6 * Tries] = (c_SuJm[i] + d[i]) + normH;
    }

    c_Su1_0[info] = 0.0;
  }

  for (info = 0; info < 40; info++) {
    normH = c_Su1[info];
    for (Tries = 0; Tries < 5; Tries++) {
      c_Su1_0[Tries] += WySuJm[40 * Tries + info] * normH;
    }
  }

  for (info = 0; info < 5; info++) {
    tmp[info] = 0.0;
  }

  for (info = 0; info < 20; info++) {
    for (Tries = 0; Tries < 5; Tries++) {
      tmp[Tries] += WuI2Jm[20 * Tries + info];
    }
  }

  _mm_storeu_pd(&c_Ku1[0], _mm_add_pd(_mm_loadu_pd(&c_Su1_0[0]), _mm_loadu_pd
    (&tmp[0])));
  _mm_storeu_pd(&c_Ku1[2], _mm_add_pd(_mm_loadu_pd(&c_Su1_0[2]), _mm_loadu_pd
    (&tmp[2])));
  c_Ku1[4] = c_Su1_0[4] + tmp[4];
  for (info = 0; info <= 98; info += 2) {
    _mm_storeu_pd(&WuI2Jm[info], _mm_mul_pd(_mm_loadu_pd(&WuI2Jm[info]),
      _mm_set1_pd(-1.0)));
  }

  for (info = 0; info < 5; info++) {
    for (Tries = 0; Tries < 5; Tries++) {
      normH = 0.0;
      for (i = 0; i < 40; i++) {
        normH += c_Sx[40 * Tries + i] * WySuJm[40 * info + i];
      }

      c_SuJm[Tries + 5 * info] = normH;
    }

    for (Tries = 0; Tries < 42; Tries++) {
      normH = 0.0;
      for (i = 0; i < 40; i++) {
        normH += mpc_ctrl_B.c_Hv[40 * Tries + i] * WySuJm[40 * info + i];
      }

      c_Kv[Tries + 42 * info] = normH;
    }
  }

  for (info = 0; info <= 198; info += 2) {
    _mm_storeu_pd(&WySuJm[info], _mm_mul_pd(_mm_loadu_pd(&WySuJm[info]),
      _mm_set1_pd(-1.0)));
  }

  i = 0;
  std::memcpy(&L[0], &c_Linv[0], 36U * sizeof(real_T));
  info = mpc_ctrl_xpotrf(L);
  guard1 = false;
  if (info == 0) {
    for (info = 0; info < 6; info++) {
      b_x[info] = L[6 * info + info];
    }

    if (mpc_ctrl_minimum(b_x) > 1.4901161193847656E-7) {
    } else {
      guard1 = true;
    }
  } else {
    guard1 = true;
  }

  if (guard1) {
    normH = 0.0;
    info = 0;
    while (info < 6) {
      s = 0.0;
      for (Tries = 0; Tries < 6; Tries++) {
        s += std::abs(c_Linv[6 * Tries + info]);
      }

      if (std::isnan(s)) {
        normH = (rtNaN);
        break;
      } else {
        if (s > normH) {
          normH = s;
        }

        info++;
      }
    }

    if (normH >= 1.0E+10) {
      i = 2;
    } else {
      Tries = 0;
      while (Tries <= 4) {
        normH = rt_powd_snf(10.0, static_cast<real_T>(Tries)) *
          1.4901161193847656E-7;
        for (info = 0; info < 36; info++) {
          b[info] = 0;
        }

        for (info = 0; info < 6; info++) {
          b[info + 6 * info] = 1;
        }

        for (info = 0; info <= 34; info += 2) {
          tmp_0[0] = b[info];
          tmp_0[1] = b[info + 1];
          tmp_3 = _mm_add_pd(_mm_loadu_pd(&c_Linv[info]), _mm_mul_pd(_mm_set1_pd
            (normH), _mm_loadu_pd(&tmp_0[0])));
          _mm_storeu_pd(&c_Linv[info], tmp_3);
          _mm_storeu_pd(&L[info], tmp_3);
        }

        info = mpc_ctrl_xpotrf(L);
        guard2 = false;
        if (info == 0) {
          for (info = 0; info < 6; info++) {
            c_x[info] = L[6 * info + info];
          }

          if (mpc_ctrl_minimum(c_x) > 1.4901161193847656E-7) {
            i = 1;
            break;
          } else {
            guard2 = true;
          }
        } else {
          guard2 = true;
        }

        if (guard2) {
          i = 3;
          Tries++;
        }
      }
    }
  }

  if (i > 1) {
    *u = old_u + b_uoff;
    for (i = 0; i < 21; i++) {
      useq[i] = *u;
    }

    *status = -2.0;
  } else {
    for (info = 0; info < 36; info++) {
      b[info] = 0;
    }

    for (info = 0; info < 6; info++) {
      b[info + 6 * info] = 1;
    }

    for (info = 0; info < 6; info++) {
      for (Tries = 0; Tries < 6; Tries++) {
        i = 6 * info + Tries;
        c_Linv[i] = b[i];
      }

      b_x[info] = 0.0;
    }

    mpc_ctrl_trisolve(L, c_Linv);
    for (i = 0; i < 5; i++) {
      normH = 0.0;
      for (info = 0; info < 5; info++) {
        normH += c_SuJm[5 * i + info] * x[info];
      }

      s = 0.0;
      for (info = 0; info < 40; info++) {
        s += WySuJm[40 * i + info] * rseq[info];
      }

      c_Kv_0 = 0.0;
      for (info = 0; info < 42; info++) {
        c_Kv_0 += c_Kv[42 * i + info] * vseq[info];
      }

      WuI2Jm_0 = 0.0;
      for (info = 0; info < 20; info++) {
        WuI2Jm_0 += WuI2Jm[20 * i + info] * b_utarget[info];
      }

      b_x[i] = (((normH + s) + c_Ku1[i] * old_u) + c_Kv_0) + WuI2Jm_0;
    }

    for (i = 0; i < 20; i++) {
      iAout[i] = iA[i];
      normH = 0.0;
      for (info = 0; info < 5; info++) {
        normH += b_Mx[20 * info + i] * x[info];
      }

      b_Mlim_0[i] = (b_Mlim[i] + normH) + b_Mu1[i] * old_u;
      b_Mv_0[i] = 0.0;
    }

    for (info = 0; info < 42; info++) {
      normH = vseq[info];
      for (Tries = 0; Tries <= 18; Tries += 2) {
        _mm_storeu_pd(&b_Mv_0[Tries], _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&b_Mv
          [20 * info + Tries]), _mm_set1_pd(normH)), _mm_loadu_pd(&b_Mv_0[Tries])));
      }
    }

    for (info = 0; info < 6; info++) {
      for (Tries = 0; Tries < 6; Tries++) {
        normH = 0.0;
        for (i = 0; i < 6; i++) {
          normH += c_Linv[6 * Tries + i] * c_Linv[6 * info + i];
        }

        L[Tries + 6 * info] = normH;
      }
    }

    for (info = 0; info <= 18; info += 2) {
      _mm_storeu_pd(&b_Mlim_1[info], _mm_mul_pd(_mm_add_pd(_mm_loadu_pd
        (&b_Mlim_0[info]), _mm_loadu_pd(&b_Mv_0[info])), _mm_set1_pd(-1.0)));
    }

    mpc_ctrl_qpkwik(c_Linv, L, b_x, b_Ac, b_Mlim_1, iAout, 120, 1.0E-6, c_x,
                    b_Mlim_0, &info);
    if ((info < 0) || (info == 0)) {
      for (i = 0; i < 6; i++) {
        c_x[i] = 0.0;
      }
    }

    *status = info;
    *u = (old_u + c_x[0]) + b_uoff;
  }
}

// Model step function
void mpc_ctrl::step()
{
  real_T Bv[210];
  real_T Bu[105];
  real_T Dv[84];
  real_T vseq[42];
  real_T rseq[40];
  real_T A[25];
  real_T b_B[25];
  real_T useq[21];
  real_T B[10];
  real_T rtb_Saturation;
  real_T status;
  int32_T i;
  int8_T b_D[10];
  static const real_T tmp[10]{ 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
  };

  real_T tmp_1[100];
  real_T tmp_2[20];
  real_T tmp_0[5];
  real_T A_tmp;
  real_T A_tmp_0;
  int32_T Dv_tmp;
  int32_T Dv_tmp_0;
  static const real_T c[25]{ 0.0, 0.0, 1.0, 0.0, 0.0, -0.03125000000000001,
    -0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0 };

  static const int8_T d[10]{ 0, 0, 0, 0, 0, 0, 1, 0, 0, 1 };

  static const real_T e[20]{ 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6, 0.6,
    0.13999999999999999, 0.13999999999999999, 0.13999999999999999,
    0.13999999999999999, 0.13999999999999999, 0.13999999999999999,
    0.13999999999999999, 0.13999999999999999, 0.13999999999999999,
    0.13999999999999999 };

  static const real_T n[20]{ -1.0, -1.0, -1.0, -1.0, -1.0, 1.0, 1.0, 1.0, 1.0,
    1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

  static const real_T q[120]{ -1.0, -1.0, -1.0, -1.0, -1.0, 1.0, 1.0, 1.0, 1.0,
    1.0, -1.0, -0.0, -0.0, -0.0, -0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -0.0, -1.0, -1.0,
    -1.0, -1.0, 0.0, 1.0, 1.0, 1.0, 1.0, -0.0, -1.0, -0.0, -0.0, -0.0, 0.0, 1.0,
    0.0, 0.0, 0.0, -0.0, -0.0, -1.0, -1.0, -1.0, 0.0, 0.0, 1.0, 1.0, 1.0, -0.0,
    -0.0, -1.0, -0.0, -0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -0.0, -0.0, -0.0, -1.0,
    -1.0, 0.0, 0.0, 0.0, 1.0, 1.0, -0.0, -0.0, -0.0, -1.0, -0.0, 0.0, 0.0, 0.0,
    1.0, 0.0, -0.0, -0.0, -0.0, -0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0, -0.0, -0.0,
    -0.0, -0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

  boolean_T tmp_3[20];

  // Saturate: '<Root>/Saturation' incorporates:
  //   Inport: '<Root>/v'

  if (mpc_ctrl_U.v > mpc_ctrl_P.Saturation_UpperSat) {
    rtb_Saturation = mpc_ctrl_P.Saturation_UpperSat;
  } else if (mpc_ctrl_U.v < mpc_ctrl_P.Saturation_LowerSat) {
    rtb_Saturation = mpc_ctrl_P.Saturation_LowerSat;
  } else {
    rtb_Saturation = mpc_ctrl_U.v;
  }

  // End of Saturate: '<Root>/Saturation'

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant'
  //   Inport: '<Root>/L'

  std::memset(&A[0], 0, 25U * sizeof(real_T));
  A[0] = 1.0;
  status = rtb_Saturation * mpc_ctrl_P.Ts_mpc;
  A[5] = status;
  A[1] = 0.0;
  A_tmp = rtb_Saturation * rtb_Saturation;
  A_tmp_0 = mpc_ctrl_P.Ts_mpc * mpc_ctrl_P.Ts_mpc;
  A[20] = A_tmp * A_tmp_0 / (2.0 * mpc_ctrl_U.L);
  A[13] = 1.0;
  A[6] = 1.0;
  A[21] = status / mpc_ctrl_U.L;
  A[19] = 1.0;
  std::memset(&B[0], 0, 10U * sizeof(real_T));
  B[2] = 1.0;
  B[5] = -A_tmp * A_tmp_0 / 2.0;
  B[6] = -rtb_Saturation * mpc_ctrl_P.Ts_mpc;

  // MATLAB Function: '<S31>/FixedHorizonOptimizer' incorporates:
  //   Constant: '<Root>/Constant2'
  //   Inport: '<Root>/kappa'
  //   MATLAB Function: '<Root>/MATLAB Function'

  std::memset(&Bu[0], 0, 105U * sizeof(real_T));
  std::memset(&Bv[0], 0, 210U * sizeof(real_T));
  std::memset(&Dv[0], 0, 84U * sizeof(real_T));
  std::memcpy(&b_B[0], &c[0], 25U * sizeof(real_T));
  for (i = 0; i < 10; i++) {
    b_D[i] = d[i];
  }

  b_D[2] = 0;
  b_D[3] = 0;
  for (i = 0; i < 5; i++) {
    rtb_Saturation = static_cast<int32_T>(B[i]);
    b_B[i] = rtb_Saturation;
    b_B[i + 5] = B[i + 5];
    Bu[i] = rtb_Saturation;
  }

  for (i = 0; i < 2; i++) {
    for (Dv_tmp = 0; Dv_tmp < 5; Dv_tmp++) {
      Bv[Dv_tmp + 5 * i] = b_B[(i + 1) * 5 + Dv_tmp];
    }

    Dv_tmp = (i + 1) << 1;
    Dv_tmp_0 = i << 1;
    Dv[Dv_tmp_0] = b_D[Dv_tmp];
    Dv[Dv_tmp_0 + 1] = b_D[Dv_tmp + 1];
  }

  for (i = 0; i < 5; i++) {
    Bv[i + 5] = 0.0;
  }

  std::memset(&vseq[0], 0, 42U * sizeof(real_T));
  for (i = 0; i < 21; i++) {
    vseq[(i << 1) + 1] = 1.0;
  }

  rtb_Saturation = mpc_ctrl_P.Constant2_Value[0];
  status = mpc_ctrl_P.Constant2_Value[1];
  for (i = 0; i < 20; i++) {
    Dv_tmp = i << 1;
    rseq[Dv_tmp] = rtb_Saturation;
    rseq[Dv_tmp + 1] = status;
  }

  for (i = 0; i < 21; i++) {
    vseq[i << 1] = mpc_ctrl_U.kappa;
  }

  // SignalConversion generated from: '<S32>/ SFunction ' incorporates:
  //   Inport: '<Root>/e_psi'
  //   Inport: '<Root>/e_y'
  //   MATLAB Function: '<S31>/FixedHorizonOptimizer'
  //   S-Function (sfix_udelay): '<Root>/Tapped Delay1'

  tmp_0[0] = mpc_ctrl_U.e_y;
  tmp_0[1] = mpc_ctrl_U.e_psi;
  tmp_0[2] = mpc_ctrl_DW.TappedDelay1_X[0];
  tmp_0[3] = mpc_ctrl_DW.TappedDelay1_X[1];
  tmp_0[4] = mpc_ctrl_DW.TappedDelay1_X[2];

  // MATLAB Function: '<S31>/FixedHorizonOptimizer' incorporates:
  //   MATLAB Function: '<Root>/MATLAB Function'

  std::memset(&tmp_1[0], 0, 100U * sizeof(real_T));
  std::memset(&mpc_ctrl_B.dv[0], 0, 840U * sizeof(real_T));
  std::memset(&tmp_2[0], 0, 20U * sizeof(real_T));
  for (i = 0; i <= 8; i += 2) {
    _mm_storeu_pd(&B[i], _mm_div_pd(_mm_loadu_pd(&tmp[i]), _mm_set1_pd(1.0)));
  }

  // Memory: '<S3>/Memory'
  for (i = 0; i < 20; i++) {
    tmp_3[i] = mpc_ctrl_DW.Memory_PreviousInput[i];
  }

  // End of Memory: '<S3>/Memory'

  // Update for Memory: '<S3>/Memory' incorporates:
  //   MATLAB Function: '<S31>/FixedHorizonOptimizer'
  //   UnitDelay: '<S3>/last_mv'

  mpc_ctrl_mpcblock_optimizer(rseq, vseq, tmp_0, mpc_ctrl_DW.last_mv_DSTATE,
    tmp_3, &e[0], tmp_1, n, mpc_ctrl_B.dv, tmp_2, 0.0, q, A, Bu, Bv, B, Dv,
    &rtb_Saturation, useq, &status, mpc_ctrl_DW.Memory_PreviousInput);

  // Outport: '<Root>/delta_ref' incorporates:
  //   Gain: '<S3>/u_scale'

  mpc_ctrl_Y.delta_ref = mpc_ctrl_P.u_scale_Gain * rtb_Saturation;

  // Update for S-Function (sfix_udelay): '<Root>/Tapped Delay1' incorporates:
  //   Outport: '<Root>/delta_ref'

  mpc_ctrl_DW.TappedDelay1_X[2] = mpc_ctrl_DW.TappedDelay1_X[1];
  mpc_ctrl_DW.TappedDelay1_X[1] = mpc_ctrl_DW.TappedDelay1_X[0];
  mpc_ctrl_DW.TappedDelay1_X[0] = mpc_ctrl_Y.delta_ref;

  // Update for UnitDelay: '<S3>/last_mv'
  mpc_ctrl_DW.last_mv_DSTATE = rtb_Saturation;
}

// Model initialize function
void mpc_ctrl::initialize()
{
  {
    int32_T i;

    // InitializeConditions for S-Function (sfix_udelay): '<Root>/Tapped Delay1' 
    mpc_ctrl_DW.TappedDelay1_X[0] = mpc_ctrl_P.TappedDelay1_vinit;
    mpc_ctrl_DW.TappedDelay1_X[1] = mpc_ctrl_P.TappedDelay1_vinit;
    mpc_ctrl_DW.TappedDelay1_X[2] = mpc_ctrl_P.TappedDelay1_vinit;

    // InitializeConditions for UnitDelay: '<S3>/last_mv'
    mpc_ctrl_DW.last_mv_DSTATE = mpc_ctrl_P.last_mv_InitialCondition;

    // InitializeConditions for Memory: '<S3>/Memory'
    for (i = 0; i < 20; i++) {
      mpc_ctrl_DW.Memory_PreviousInput[i] = mpc_ctrl_P.Memory_InitialCondition[i];
    }

    // End of InitializeConditions for Memory: '<S3>/Memory'
  }
}

// Model terminate function
void mpc_ctrl::terminate()
{
  // (no terminate code required)
}

const char_T* mpc_ctrl::RT_MODEL_mpc_ctrl_T::getErrorStatus() const
{
  return (errorStatus);
}

void mpc_ctrl::RT_MODEL_mpc_ctrl_T::setErrorStatus(const char_T* const volatile
  aErrorStatus)
{
  (errorStatus = aErrorStatus);
}

// Constructor
mpc_ctrl::mpc_ctrl() :
  mpc_ctrl_U(),
  mpc_ctrl_Y(),
  mpc_ctrl_B(),
  mpc_ctrl_DW(),
  mpc_ctrl_M()
{
  // Currently there is no constructor body generated.
}

// Destructor
// Currently there is no destructor body generated.
mpc_ctrl::~mpc_ctrl() = default;

// Real-Time Model get method
mpc_ctrl::RT_MODEL_mpc_ctrl_T * mpc_ctrl::getRTM()
{
  return (&mpc_ctrl_M);
}

//
// File trailer for generated code.
//
// [EOF]
//
