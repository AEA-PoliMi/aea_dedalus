//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: lqr_ctrl.cpp
//
// Code generated for Simulink model 'lqr_ctrl'.
//
// Model version                  : 5.1
// Simulink Coder version         : 26.2 (R2026b) 22-May-2026
// C/C++ source code generated on : Tue Dec  1 16:59:21 2026
//
// Target selection: ert.tlc
// Embedded hardware selection: Intel->x86-64 (Linux 64)
// Code generation objectives: Unspecified
// Validation result: Not run
//
#include "lqr_ctrl.h"
#include <cmath>
#include "lqr_ctrl_private.h"

real_T look1_binlcpw(real_T u0, const real_T bp0[], const real_T table[],
                     uint32_T maxIndex)
{
  real_T frac;
  real_T yL_0d0;
  uint32_T iLeft;

  // Column-major Lookup 1-D
  // Search method: 'binary'
  // Use previous index: 'off'
  // Interpolation method: 'Linear point-slope'
  // Extrapolation method: 'Clip'
  // Use last breakpoint for index at or above upper limit: 'off'
  // Remove protection against out-of-range input in generated code: 'off'

  // Prelookup - Index and Fraction
  // Index Search method: 'binary'
  // Extrapolation method: 'Clip'
  // Use previous index: 'off'
  // Use last breakpoint for index at or above upper limit: 'off'
  // Remove protection against out-of-range input in generated code: 'off'

  if (u0 <= bp0[0U]) {
    iLeft = 0U;
    frac = 0.0;
  } else if (u0 < bp0[maxIndex]) {
    uint32_T bpIdx;
    uint32_T iRght;

    // Binary Search
    bpIdx = maxIndex >> 1U;
    iLeft = 0U;
    iRght = maxIndex;
    while (iRght - iLeft > 1U) {
      if (u0 < bp0[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }

      bpIdx = (iRght + iLeft) >> 1U;
    }

    frac = (u0 - bp0[iLeft]) / (bp0[iLeft + 1U] - bp0[iLeft]);
  } else {
    iLeft = maxIndex - 1U;
    frac = 1.0;
  }

  // Column-major Interpolation 1-D
  // Interpolation method: 'Linear point-slope'
  // Use last breakpoint for index at or above upper limit: 'off'
  // Overflow mode: 'portable wrapping'

  yL_0d0 = table[iLeft];
  return (table[iLeft + 1U] - yL_0d0) * frac + yL_0d0;
}

// Model step function
void lqr_ctrl::step()
{
  // Outport: '<Root>/delta_ref' incorporates:
  //   Inport: '<Root>/L'
  //   Inport: '<Root>/e_psi'
  //   Inport: '<Root>/e_y'
  //   Inport: '<Root>/kappa'
  //   Inport: '<Root>/v'
  //   Lookup_n-D: '<Root>/1-D Lookup Table'
  //   Lookup_n-D: '<Root>/1-D Lookup Table1'
  //   MATLAB Function: '<Root>/LQR'

  lqr_ctrl_Y.delta_ref = (-look1_binlcpw(lqr_ctrl_U.v, lqr_ctrl_P.v_tab,
    lqr_ctrl_P.uDLookupTable_tableData, 22U) * lqr_ctrl_U.e_y + -look1_binlcpw
    (lqr_ctrl_U.v, lqr_ctrl_P.v_tab, lqr_ctrl_P.uDLookupTable1_tableData, 22U) *
    lqr_ctrl_U.e_psi) + std::atan(lqr_ctrl_U.L * lqr_ctrl_U.kappa);
}

// Model initialize function
void lqr_ctrl::initialize()
{
  // (no initialization code required)
}

// Model terminate function
void lqr_ctrl::terminate()
{
  // (no terminate code required)
}

const char_T* lqr_ctrl::RT_MODEL_lqr_ctrl_T::getErrorStatus() const
{
  return (errorStatus);
}

void lqr_ctrl::RT_MODEL_lqr_ctrl_T::setErrorStatus(const char_T* const volatile
  aErrorStatus)
{
  (errorStatus = aErrorStatus);
}

// Constructor
lqr_ctrl::lqr_ctrl() :
  lqr_ctrl_U(),
  lqr_ctrl_Y(),
  lqr_ctrl_M()
{
  // Currently there is no constructor body generated.
}

// Destructor
// Currently there is no destructor body generated.
lqr_ctrl::~lqr_ctrl() = default;

// Real-Time Model get method
lqr_ctrl::RT_MODEL_lqr_ctrl_T * lqr_ctrl::getRTM()
{
  return (&lqr_ctrl_M);
}

//
// File trailer for generated code.
//
// [EOF]
//
