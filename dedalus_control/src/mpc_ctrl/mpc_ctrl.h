//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: mpc_ctrl.h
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
#ifndef MPC_CTRL_H_
#define MPC_CTRL_H_
#include <limits>
#include <cmath>
#include "rtwtypes.h"
#include "rt_nonfinite.h"
#include "mpc_ctrl_types.h"

extern "C"
{

#include "rtGetInf.h"

}

extern "C"
{

#include "rtGetNaN.h"

}

// Class declaration for model mpc_ctrl
class mpc_ctrl final
{
  // public data and function members
 public:
  // Block signals (default storage)
  struct B_mpc_ctrl_T {
    real_T c_Hv[1680];
    real_T dv[840];
    real_T Su[800];
  };

  // Block states (default storage) for system '<Root>'
  struct DW_mpc_ctrl_T {
    real_T TappedDelay1_X[3];          // '<Root>/Tapped Delay1'
    real_T last_mv_DSTATE;             // '<S3>/last_mv'
    real_T freq;                       // '<S31>/FixedHorizonOptimizer'
    boolean_T Memory_PreviousInput[20];// '<S3>/Memory'
    boolean_T freq_not_empty;          // '<S31>/FixedHorizonOptimizer'
  };

  // External inputs (root inport signals with default storage)
  struct ExtU_mpc_ctrl_T {
    real_T v;                          // '<Root>/v'
    real_T e_y;                        // '<Root>/e_y'
    real_T e_psi;                      // '<Root>/e_psi'
    real_T kappa;                      // '<Root>/kappa'
    real_T L;                          // '<Root>/L'
  };

  // External outputs (root outports fed by signals with default storage)
  struct ExtY_mpc_ctrl_T {
    real_T delta_ref;                  // '<Root>/delta_ref'
  };

  // Parameters (default storage)
  struct P_mpc_ctrl_T {
    real_T Ts_mpc;                     // Variable: Ts_mpc
                                          //  Referenced by: '<Root>/Constant'

    real_T TappedDelay1_vinit;         // Mask Parameter: TappedDelay1_vinit
                                          //  Referenced by: '<Root>/Tapped Delay1'

    real_T last_mv_InitialCondition;   // Expression: lastu+uoff
                                          //  Referenced by: '<S3>/last_mv'

    real_T ym_zero_Value[2];           // Expression: zeros(nym,1)
                                          //  Referenced by: '<S3>/ym_zero'

    real_T Constant2_Value[2];         // Expression: [0 0]
                                          //  Referenced by: '<Root>/Constant2'

    real_T umin_zero_Value;            // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/umin_zero'

    real_T umax_zero_Value;            // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/umax_zero'

    real_T ymin_zero_Value[2];         // Expression: zeros(2,1)
                                          //  Referenced by: '<S1>/ymin_zero'

    real_T ymax_zero_Value[2];         // Expression: zeros(2,1)
                                          //  Referenced by: '<S1>/ymax_zero'

    real_T E_zero_Value;               // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/E_zero'

    real_T umin_scale4_Gain;       // Expression: MVscale(:,ones(1,max(nCC,1)))'
                                      //  Referenced by: '<S3>/umin_scale4'

    real_T F_zero_Value[2];            // Expression: zeros(1,2)
                                          //  Referenced by: '<S1>/F_zero'

    real_T ymin_scale1_Gain[2];     // Expression: Yscale(:,ones(1,max(nCC,1)))'
                                       //  Referenced by: '<S3>/ymin_scale1'

    real_T G_zero_Value;               // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/G_zero'

    real_T S_zero_Value;               // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/S_zero'

    real_T ymin_scale2_Gain;       // Expression: MDscale(:,ones(1,max(nCC,1)))'
                                      //  Referenced by: '<S3>/ymin_scale2'

    real_T switch_zero_Value;          // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/switch_zero'

    real_T extmv_zero_Value;           // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/ext.mv_zero'

    real_T extmv_scale_Gain;           // Expression: RMVscale
                                          //  Referenced by: '<S3>/ext.mv_scale'

    real_T mvtarget_zero_Value;        // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/mv.target_zero'

    real_T uref_scale_Gain;            // Expression: RMVscale
                                          //  Referenced by: '<S3>/uref_scale'

    real_T ywt_zero_Value[2];          // Expression: zeros(2,1)
                                          //  Referenced by: '<S1>/y.wt_zero'

    real_T uwt_zero_Value;             // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/u.wt_zero'

    real_T duwt_zero_Value;            // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/du.wt_zero'

    real_T ecrwt_zero_Value;           // Expression: zeros(1,1)
                                          //  Referenced by: '<S1>/ecr.wt_zero'

    real_T Saturation_UpperSat;        // Expression: inf
                                          //  Referenced by: '<Root>/Saturation'

    real_T Saturation_LowerSat;        // Expression: 1
                                          //  Referenced by: '<Root>/Saturation'

    real_T LastPcov_InitialCondition[25];// Expression: lastPcov
                                            //  Referenced by: '<S3>/LastPcov'

    real_T u_scale_Gain;               // Expression: MVscale
                                          //  Referenced by: '<S3>/u_scale'

    int32_T FixedHorizonOptimizer_Ndis;// Expression: Ndis
                                          //  Referenced by: '<S31>/FixedHorizonOptimizer'

    boolean_T Memory_InitialCondition[20];// Expression: iA
                                             //  Referenced by: '<S3>/Memory'

  };

  // Real-time Model Data Structure
  struct RT_MODEL_mpc_ctrl_T {
    const char_T * volatile errorStatus;
    const char_T* getErrorStatus() const;
    void setErrorStatus(const char_T* const volatile aErrorStatus);
  };

  // Copy Constructor
  mpc_ctrl(mpc_ctrl const&) = delete;

  // Assignment Operator
  mpc_ctrl& operator= (mpc_ctrl const&) & = delete;

  // Move Constructor
  mpc_ctrl(mpc_ctrl &&) = delete;

  // Move Assignment Operator
  mpc_ctrl& operator= (mpc_ctrl &&) = delete;

  // Real-Time Model get method
  mpc_ctrl::RT_MODEL_mpc_ctrl_T * getRTM();

  // Root inports set method
  void setExternalInputs(const ExtU_mpc_ctrl_T *pExtU_mpc_ctrl_T)
  {
    mpc_ctrl_U = *pExtU_mpc_ctrl_T;
  }

  // Root outports get method
  const ExtY_mpc_ctrl_T &getExternalOutputs() const
  {
    return mpc_ctrl_Y;
  }

  // model initialize function
  void initialize();

  // model step function
  void step();

  // model terminate function
  static void terminate();

  // Constructor
  mpc_ctrl();

  // Destructor
  ~mpc_ctrl();

  // private data and function members
 private:
  // External inputs
  ExtU_mpc_ctrl_T mpc_ctrl_U;

  // External outputs
  ExtY_mpc_ctrl_T mpc_ctrl_Y;

  // Block signals
  B_mpc_ctrl_T mpc_ctrl_B;

  // Block states
  DW_mpc_ctrl_T mpc_ctrl_DW;

  // Tunable parameters
  static P_mpc_ctrl_T mpc_ctrl_P;

  // private member function(s) for subsystem '<Root>'
  int32_T mpc_ctrl_xpotrf(real_T b_A[36]);
  real_T mpc_ctrl_minimum(const real_T x[6]);
  void mpc_ctrl_trisolve(const real_T b_A[36], real_T b_B[36]);
  void mpc_ctrl_tic(real_T *tstart_tv_sec, real_T *tstart_tv_nsec);
  real_T mpc_ctrl_norm(const real_T x[6]);
  real_T mpc_ctrl_toc(real_T tstart_tv_sec, real_T tstart_tv_nsec);
  real_T mpc_ctrl_maximum(const real_T x[6]);
  real_T mpc_ctrl_xnrm2(int32_T n, const real_T x[36], int32_T ix0);
  void mpc_ctrl_xgemv(int32_T b_m, int32_T n, const real_T b_A[36], int32_T ia0,
                      const real_T x[36], int32_T ix0, real_T y[6]);
  void mpc_ctrl_xgerc(int32_T b_m, int32_T n, real_T alpha1, int32_T ix0, const
                      real_T y[6], real_T b_A[36], int32_T ia0);
  real_T mpc_ctrl_KWIKfactor(const real_T b_Ac[120], const int32_T iC[20],
    int32_T nA, const real_T b_Linv[36], real_T RLinv[36], real_T b_D[36],
    real_T b_H[36], int32_T n);
  void mpc_ctrl_DropConstraint(int32_T kDrop, boolean_T iA[20], int32_T *nA,
    int32_T iC[20]);
  void mpc_ctrl_qpkwik(const real_T b_Linv[36], const real_T b_Hinv[36], const
                       real_T f[6], const real_T b_Ac[120], const real_T b[20],
                       boolean_T iA[20], int32_T maxiter, real_T FeasTol, real_T
                       x[6], real_T lambda[20], int32_T *status);
  void mpc_ctrl_mpcblock_optimizer(const real_T rseq[40], const real_T vseq[42],
    const real_T x[5], real_T old_u, const boolean_T iA[20], const real_T
    b_Mlim[20], const real_T b_Mx[100], const real_T b_Mu1[20], const real_T
    b_Mv[840], const real_T b_utarget[20], real_T b_uoff, const real_T b_Ac[120],
    const real_T b_A[25], const real_T Bu[105], const real_T Bv[210], const
    real_T b_C[10], const real_T Dv[84], real_T *u, real_T useq[21], real_T
    *status, boolean_T iAout[20]);

  // Real-Time Model
  RT_MODEL_mpc_ctrl_T mpc_ctrl_M;
};

//-
//  These blocks were eliminated from the model due to optimizations:
//
//  Block '<S3>/Constant' : Unused code path elimination
//  Block '<S3>/Floor' : Unused code path elimination
//  Block '<S3>/Floor1' : Unused code path elimination
//  Block '<S4>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S5>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S6>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S7>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S8>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S9>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S10>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S11>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S12>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S13>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S14>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S15>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S16>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S17>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S18>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S19>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S20>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S21>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S22>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S23>/Matrix Dimension Check' : Unused code path elimination
//  Block '<S24>/Vector Dimension Check' : Unused code path elimination
//  Block '<S25>/Vector Dimension Check' : Unused code path elimination
//  Block '<S26>/Vector Dimension Check' : Unused code path elimination
//  Block '<S27>/Vector Dimension Check' : Unused code path elimination
//  Block '<S28>/Vector Dimension Check' : Unused code path elimination
//  Block '<S29>/Vector Dimension Check' : Unused code path elimination
//  Block '<S3>/Min' : Unused code path elimination
//  Block '<S3>/last_x' : Unused code path elimination
//  Block '<S30>/Vector Dimension Check' : Unused code path elimination
//  Block '<S3>/useq_scale' : Unused code path elimination
//  Block '<S3>/useq_scale1' : Unused code path elimination
//  Block '<S1>/m_zero' : Unused code path elimination
//  Block '<S1>/p_zero' : Unused code path elimination


//-
//  The generated code includes comments that allow you to trace directly
//  back to the appropriate location in the model.  The basic format
//  is <system>/block_name, where system is the system number (uniquely
//  assigned by Simulink) and block_name is the name of the block.
//
//  Use the MATLAB hilite_system command to trace the generated code back
//  to the model.  For example,
//
//  hilite_system('<S3>')    - opens system 3
//  hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
//
//  Here is the system hierarchy for this model
//
//  '<Root>' : 'mpc_ctrl'
//  '<S1>'   : 'mpc_ctrl/Adaptive MPC Controller'
//  '<S2>'   : 'mpc_ctrl/MATLAB Function'
//  '<S3>'   : 'mpc_ctrl/Adaptive MPC Controller/MPC'
//  '<S4>'   : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check'
//  '<S5>'   : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check A'
//  '<S6>'   : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check B'
//  '<S7>'   : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check C'
//  '<S8>'   : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check D'
//  '<S9>'   : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check DX'
//  '<S10>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check U'
//  '<S11>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check X'
//  '<S12>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check Y'
//  '<S13>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check1'
//  '<S14>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Matrix Signal Check2'
//  '<S15>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check'
//  '<S16>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check1'
//  '<S17>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check2'
//  '<S18>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check3'
//  '<S19>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check4'
//  '<S20>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check5'
//  '<S21>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check6'
//  '<S22>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check7'
//  '<S23>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Preview Signal Check8'
//  '<S24>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Scalar Signal Check'
//  '<S25>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Scalar Signal Check1'
//  '<S26>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Scalar Signal Check2'
//  '<S27>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Vector Signal Check'
//  '<S28>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Vector Signal Check1'
//  '<S29>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/MPC Vector Signal Check6'
//  '<S30>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/moorx'
//  '<S31>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/optimizer'
//  '<S32>'  : 'mpc_ctrl/Adaptive MPC Controller/MPC/optimizer/FixedHorizonOptimizer'

#endif                                 // MPC_CTRL_H_

//
// File trailer for generated code.
//
// [EOF]
//
