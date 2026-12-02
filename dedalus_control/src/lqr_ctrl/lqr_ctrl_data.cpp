//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// File: lqr_ctrl_data.cpp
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

// Block parameters (default storage)
lqr_ctrl::P_lqr_ctrl_T lqr_ctrl::lqr_ctrl_P{
  // Variable: v_tab
  //  Referenced by:
  //    '<Root>/1-D Lookup Table'
  //    '<Root>/1-D Lookup Table1'

  { 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 6.5, 7.0, 7.5, 8.0,
    8.5, 9.0, 9.5, 10.0, 10.5, 11.0, 11.5, 12.0 },

  // Expression: K_tab(:, 1)
  //  Referenced by: '<Root>/1-D Lookup Table'

  { 0.3154844561235679, 0.31511347869518347, 0.31474295232701144,
    0.31437287655521412, 0.31400325091587517, 0.31363407494522694,
    0.31326534817952512, 0.31289707015501311, 0.31252924040804797,
    0.31216185847500294, 0.3117949238922802, 0.31142843619639277,
    0.31106239492389881, 0.3106967996113541, 0.31033164979544686,
    0.3099669450129004, 0.30960268480048092, 0.30923886869503958,
    0.30887549623350585, 0.3085125669528811, 0.30815008039018243,
    0.30778803608257893, 0.30742643356727317 },

  // Expression: K_tab(:,2)
  //  Referenced by: '<Root>/1-D Lookup Table1'

  { 1.4126542476339137, 1.4117820339605176, 1.4109104399376724,
    1.4100394652670283, 1.4091691096494279, 1.4082993727853452,
    1.4074302543745794, 1.4065617541164535, 1.4056938717097851,
    1.4048266068527524, 1.4039599592429886, 1.4030939285778596,
    1.4022285145540234, 1.40136371686759, 1.4004995352142942, 1.3996359692892106,
    1.3987730187870118, 1.3979106834018444, 1.3970489628273188,
    1.3961878567566057, 1.3953273648823461, 1.3944674868966551,
    1.3936082224912452 }
};

//
// File trailer for generated code.
//
// [EOF]
//
