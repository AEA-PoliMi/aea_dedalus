//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: mpc_ctrl_data.cpp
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

// Block parameters (default storage)
mpc_ctrl::P_mpc_ctrl_T mpc_ctrl::mpc_ctrl_P{
  // Variable: Ts_mpc
  //  Referenced by: '<Root>/Constant'

  0.05,

  // Mask Parameter: TappedDelay1_vinit
  //  Referenced by: '<Root>/Tapped Delay1'

  0.0,

  // Expression: lastu+uoff
  //  Referenced by: '<S3>/last_mv'

  0.0,

  // Expression: zeros(nym,1)
  //  Referenced by: '<S3>/ym_zero'

  { 0.0, 0.0 },

  // Expression: [0 0]
  //  Referenced by: '<Root>/Constant2'

  { 0.0, 0.0 },

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/umin_zero'

  0.0,

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/umax_zero'

  0.0,

  // Expression: zeros(2,1)
  //  Referenced by: '<S1>/ymin_zero'

  { 0.0, 0.0 },

  // Expression: zeros(2,1)
  //  Referenced by: '<S1>/ymax_zero'

  { 0.0, 0.0 },

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/E_zero'

  0.0,

  // Expression: MVscale(:,ones(1,max(nCC,1)))'
  //  Referenced by: '<S3>/umin_scale4'

  1.0,

  // Expression: zeros(1,2)
  //  Referenced by: '<S1>/F_zero'

  { 0.0, 0.0 },

  // Expression: Yscale(:,ones(1,max(nCC,1)))'
  //  Referenced by: '<S3>/ymin_scale1'

  { 1.0, 1.0 },

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/G_zero'

  0.0,

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/S_zero'

  0.0,

  // Expression: MDscale(:,ones(1,max(nCC,1)))'
  //  Referenced by: '<S3>/ymin_scale2'

  1.0,

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/switch_zero'

  0.0,

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/ext.mv_zero'

  0.0,

  // Expression: RMVscale
  //  Referenced by: '<S3>/ext.mv_scale'

  1.0,

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/mv.target_zero'

  0.0,

  // Expression: RMVscale
  //  Referenced by: '<S3>/uref_scale'

  1.0,

  // Expression: zeros(2,1)
  //  Referenced by: '<S1>/y.wt_zero'

  { 0.0, 0.0 },

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/u.wt_zero'

  0.0,

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/du.wt_zero'

  0.0,

  // Expression: zeros(1,1)
  //  Referenced by: '<S1>/ecr.wt_zero'

  0.0,

  // Expression: inf
  //  Referenced by: '<Root>/Saturation'

  std::numeric_limits<real_T>::infinity(),

  // Expression: 1
  //  Referenced by: '<Root>/Saturation'

  1.0,

  // Expression: lastPcov
  //  Referenced by: '<S3>/LastPcov'

  { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },

  // Expression: MVscale
  //  Referenced by: '<S3>/u_scale'

  1.0,

  // Expression: Ndis
  //  Referenced by: '<S31>/FixedHorizonOptimizer'

  0,

  // Expression: iA
  //  Referenced by: '<S3>/Memory'

  { false, false, false, false, false, false, false, false, false, false, false,
    false, false, false, false, false, false, false, false, false }
};

//
// File trailer for generated code.
//
// [EOF]
//
