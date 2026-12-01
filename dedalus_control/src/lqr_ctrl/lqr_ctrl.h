//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: lqr_ctrl.h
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
#ifndef LQR_CTRL_H_
#define LQR_CTRL_H_
#include <limits>
#include <cmath>
#include "rtwtypes.h"
#include "lqr_ctrl_types.h"

// Class declaration for model lqr_ctrl
class lqr_ctrl final
{
  // public data and function members
 public:
  // External inputs (root inport signals with default storage)
  struct ExtU_lqr_ctrl_T {
    real_T e_y;                        // '<Root>/e_y'
    real_T e_psi;                      // '<Root>/e_psi'
    real_T kappa;                      // '<Root>/kappa'
    real_T v;                          // '<Root>/v'
    real_T L;                          // '<Root>/L'
  };

  // External outputs (root outports fed by signals with default storage)
  struct ExtY_lqr_ctrl_T {
    real_T delta_ref;                  // '<Root>/delta_ref'
  };

  // Parameters (default storage)
  struct P_lqr_ctrl_T {
    real_T v_tab[23];                  // Variable: v_tab
                                          //  Referenced by:
                                          //    '<Root>/1-D Lookup Table'
                                          //    '<Root>/1-D Lookup Table1'

    real_T uDLookupTable_tableData[23];// Expression: K_tab(:, 1)
                                          //  Referenced by: '<Root>/1-D Lookup Table'

    real_T uDLookupTable1_tableData[23];// Expression: K_tab(:,2)
                                           //  Referenced by: '<Root>/1-D Lookup Table1'

  };

  // Real-time Model Data Structure
  struct RT_MODEL_lqr_ctrl_T {
    const char_T * volatile errorStatus;
    const char_T* getErrorStatus() const;
    void setErrorStatus(const char_T* const volatile aErrorStatus);
  };

  // Copy Constructor
  lqr_ctrl(lqr_ctrl const&) = delete;

  // Assignment Operator
  lqr_ctrl& operator= (lqr_ctrl const&) & = delete;

  // Move Constructor
  lqr_ctrl(lqr_ctrl &&) = delete;

  // Move Assignment Operator
  lqr_ctrl& operator= (lqr_ctrl &&) = delete;

  // Real-Time Model get method
  lqr_ctrl::RT_MODEL_lqr_ctrl_T * getRTM();

  // Root inports set method
  void setExternalInputs(const ExtU_lqr_ctrl_T *pExtU_lqr_ctrl_T)
  {
    lqr_ctrl_U = *pExtU_lqr_ctrl_T;
  }

  // Root outports get method
  const ExtY_lqr_ctrl_T &getExternalOutputs() const
  {
    return lqr_ctrl_Y;
  }

  // model initialize function
  static void initialize();

  // model step function
  void step();

  // model terminate function
  static void terminate();

  // Constructor
  lqr_ctrl();

  // Destructor
  ~lqr_ctrl();

  // private data and function members
 private:
  // External inputs
  ExtU_lqr_ctrl_T lqr_ctrl_U;

  // External outputs
  ExtY_lqr_ctrl_T lqr_ctrl_Y;

  // Tunable parameters
  static P_lqr_ctrl_T lqr_ctrl_P;

  // Real-Time Model
  RT_MODEL_lqr_ctrl_T lqr_ctrl_M;
};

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
//  '<Root>' : 'lqr_ctrl'
//  '<S1>'   : 'lqr_ctrl/LQR'

#endif                                 // LQR_CTRL_H_

//
// File trailer for generated code.
//
// [EOF]
//
