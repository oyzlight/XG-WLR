/**
  ******************************************************************************
  * @file    fourmoder.c
  * @author  AST Embedded Analytics Research Platform
  * @date    2026-12-02T16:22:31+0800
  * @brief   AI Tool Automatic Code Generator for Embedded NN computing
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  ******************************************************************************
  */


#include "fourmoder.h"
#include "fourmoder_data.h"

#include "ai_platform.h"
#include "ai_platform_interface.h"
#include "ai_math_helpers.h"

#include "core_common.h"
#include "core_convert.h"

#include "layers.h"



#undef AI_NET_OBJ_INSTANCE
#define AI_NET_OBJ_INSTANCE g_fourmoder
 
#undef AI_FOURMODER_MODEL_SIGNATURE
#define AI_FOURMODER_MODEL_SIGNATURE     "0xb874ae2165060bbe111ca3a4f3d14011"

#ifndef AI_TOOLS_REVISION_ID
#define AI_TOOLS_REVISION_ID     ""
#endif

#undef AI_TOOLS_DATE_TIME
#define AI_TOOLS_DATE_TIME   "2026-12-02T16:22:31+0800"

#undef AI_TOOLS_COMPILE_TIME
#define AI_TOOLS_COMPILE_TIME    __DATE__ " " __TIME__

#undef AI_FOURMODER_N_BATCHES
#define AI_FOURMODER_N_BATCHES         (1)

static ai_ptr g_fourmoder_activations_map[1] = AI_C_ARRAY_INIT;
static ai_ptr g_fourmoder_weights_map[1] = AI_C_ARRAY_INIT;



/**  Array declarations section  **********************************************/
/* Array#0 */
AI_ARRAY_OBJ_DECLARE(
  obs_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 186, AI_STATIC)

/* Array#1 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_11_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#2 */
AI_ARRAY_OBJ_DECLARE(
  _Clip_5_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#3 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_6_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#4 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_14_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#5 */
AI_ARRAY_OBJ_DECLARE(
  _Clip_4_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#6 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_10_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#7 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_15_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#8 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_9_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#9 */
AI_ARRAY_OBJ_DECLARE(
  _Greater_4_output_0_output_array, AI_ARRAY_FORMAT_BOOL,
  NULL, NULL, 1, AI_STATIC)

/* Array#10 */
AI_ARRAY_OBJ_DECLARE(
  _Cast_5_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#11 */
AI_ARRAY_OBJ_DECLARE(
  _Add_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#12 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_8_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#13 */
AI_ARRAY_OBJ_DECLARE(
  _GreaterOrEqual_1_output_0_output_array, AI_ARRAY_FORMAT_BOOL,
  NULL, NULL, 1, AI_STATIC)

/* Array#14 */
AI_ARRAY_OBJ_DECLARE(
  _Cast_6_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#15 */
AI_ARRAY_OBJ_DECLARE(
  _GreaterOrEqual_output_0_output_array, AI_ARRAY_FORMAT_BOOL,
  NULL, NULL, 1, AI_STATIC)

/* Array#16 */
AI_ARRAY_OBJ_DECLARE(
  _Cast_3_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#17 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_7_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#18 */
AI_ARRAY_OBJ_DECLARE(
  _Greater_2_output_0_output_array, AI_ARRAY_FORMAT_BOOL,
  NULL, NULL, 1, AI_STATIC)

/* Array#19 */
AI_ARRAY_OBJ_DECLARE(
  _Cast_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#20 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_6_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 4, AI_STATIC)

/* Array#21 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_8_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#22 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_5_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#23 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_4_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#24 */
AI_ARRAY_OBJ_DECLARE(
  _Greater_3_output_0_output_array, AI_ARRAY_FORMAT_BOOL,
  NULL, NULL, 1, AI_STATIC)

/* Array#25 */
AI_ARRAY_OBJ_DECLARE(
  _Cast_4_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#26 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_25_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#27 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_29_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#28 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_26_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#29 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_8_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#30 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_13_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#31 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_16_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#32 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_3_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#33 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_20_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#34 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_21_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#35 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_22_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#36 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_23_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#37 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_6_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#38 */
AI_ARRAY_OBJ_DECLARE(
  _Greater_1_output_0_output_array, AI_ARRAY_FORMAT_BOOL,
  NULL, NULL, 1, AI_STATIC)

/* Array#39 */
AI_ARRAY_OBJ_DECLARE(
  _Cast_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#40 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#41 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#42 */
AI_ARRAY_OBJ_DECLARE(
  _Concat_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 4, AI_STATIC)

/* Array#43 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#44 */
AI_ARRAY_OBJ_DECLARE(
  _Greater_output_0_output_array, AI_ARRAY_FORMAT_BOOL,
  NULL, NULL, 1, AI_STATIC)

/* Array#45 */
AI_ARRAY_OBJ_DECLARE(
  _Cast_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#46 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#47 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 11, AI_STATIC)

/* Array#48 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#49 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_30_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#50 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_9_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#51 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_18_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#52 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_4_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#53 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_9_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#54 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_3_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#55 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_8_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#56 */
AI_ARRAY_OBJ_DECLARE(
  _Min_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#57 */
AI_ARRAY_OBJ_DECLARE(
  _Clip_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#58 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_5_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#59 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_10_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#60 */
AI_ARRAY_OBJ_DECLARE(
  _Clip_3_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#61 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_11_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#62 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_3_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 40, AI_STATIC)

/* Array#63 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_9_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#64 */
AI_ARRAY_OBJ_DECLARE(
  _Add_7_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#65 */
AI_ARRAY_OBJ_DECLARE(
  _Add_8_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#66 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#67 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#68 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#69 */
AI_ARRAY_OBJ_DECLARE(
  _Clip_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#70 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_3_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#71 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#72 */
AI_ARRAY_OBJ_DECLARE(
  _Clip_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#73 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_4_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#74 */
AI_ARRAY_OBJ_DECLARE(
  _Add_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#75 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_5_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#76 */
AI_ARRAY_OBJ_DECLARE(
  _Add_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#77 */
AI_ARRAY_OBJ_DECLARE(
  _Concat_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 186, AI_STATIC)

/* Array#78 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#79 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_7_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#80 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_5_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#81 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 40, AI_STATIC)

/* Array#82 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_12_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 40, AI_STATIC)

/* Array#83 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_6_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#84 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_4_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 8, AI_STATIC)

/* Array#85 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_17_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 8, AI_STATIC)

/* Array#86 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_7_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#87 */
AI_ARRAY_OBJ_DECLARE(
  _base_l0_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#88 */
AI_ARRAY_OBJ_DECLARE(
  _Add_3_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#89 */
AI_ARRAY_OBJ_DECLARE(
  _Add_4_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#90 */
AI_ARRAY_OBJ_DECLARE(
  _Add_5_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#91 */
AI_ARRAY_OBJ_DECLARE(
  _elu_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#92 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_19_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#93 */
AI_ARRAY_OBJ_DECLARE(
  _base_l2_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#94 */
AI_ARRAY_OBJ_DECLARE(
  _elu_1_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#95 */
AI_ARRAY_OBJ_DECLARE(
  _base_l4_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#96 */
AI_ARRAY_OBJ_DECLARE(
  _Concat_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 192, AI_STATIC)

/* Array#97 */
AI_ARRAY_OBJ_DECLARE(
  _stand_l0_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#98 */
AI_ARRAY_OBJ_DECLARE(
  _elu_2_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#99 */
AI_ARRAY_OBJ_DECLARE(
  _stand_l2_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#100 */
AI_ARRAY_OBJ_DECLARE(
  _Max_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#101 */
AI_ARRAY_OBJ_DECLARE(
  _Min_2_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#102 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_32_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#103 */
AI_ARRAY_OBJ_DECLARE(
  _Max_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#104 */
AI_ARRAY_OBJ_DECLARE(
  _Min_1_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#105 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_28_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#106 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_7_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#107 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_24_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#108 */
AI_ARRAY_OBJ_DECLARE(
  _Add_9_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#109 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_27_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#110 */
AI_ARRAY_OBJ_DECLARE(
  _Add_10_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#111 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_31_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#112 */
AI_ARRAY_OBJ_DECLARE(
  _Add_11_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#113 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_34_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#114 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_33_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#115 */
AI_ARRAY_OBJ_DECLARE(
  _Clip_6_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#116 */
AI_ARRAY_OBJ_DECLARE(
  _Concat_3_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 186, AI_STATIC)

/* Array#117 */
AI_ARRAY_OBJ_DECLARE(
  _normh_l0_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#118 */
AI_ARRAY_OBJ_DECLARE(
  _elu_3_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#119 */
AI_ARRAY_OBJ_DECLARE(
  _normh_l2_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#120 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_35_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#121 */
AI_ARRAY_OBJ_DECLARE(
  action_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 6, AI_STATIC)

/* Array#122 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_12_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#123 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_17_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#124 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_22_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#125 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_23_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#126 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_40_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#127 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_47_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#128 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_51_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#129 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_64_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#130 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_72_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#131 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_73_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#132 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_74_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#133 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_75_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#134 */
AI_ARRAY_OBJ_DECLARE(
  _Constant_76_output_0_2D_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#135 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_14_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#136 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_14_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#137 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_8_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 512, AI_STATIC)

/* Array#138 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_8_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#139 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_22_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#140 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_1_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#141 */
AI_ARRAY_OBJ_DECLARE(
  onnxMin_386_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#142 */
AI_ARRAY_OBJ_DECLARE(
  onnxMax_385_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1, AI_STATIC)

/* Array#143 */
AI_ARRAY_OBJ_DECLARE(
  wheel_mask_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#144 */
AI_ARRAY_OBJ_DECLARE(
  onnxMin_381_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#145 */
AI_ARRAY_OBJ_DECLARE(
  onnxMax_380_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#146 */
AI_ARRAY_OBJ_DECLARE(
  jp_gain_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#147 */
AI_ARRAY_OBJ_DECLARE(
  b_right_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#148 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_9_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#149 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_9_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#150 */
AI_ARRAY_OBJ_DECLARE(
  b_left_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#151 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_8_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#152 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_10_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5, AI_STATIC)

/* Array#153 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_3_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 200, AI_STATIC)

/* Array#154 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_9_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 640, AI_STATIC)

/* Array#155 */
AI_ARRAY_OBJ_DECLARE(
  c_norm_mean_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#156 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#157 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#158 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_1_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#159 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5952, AI_STATIC)

/* Array#160 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_5_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 4096, AI_STATIC)

/* Array#161 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_2_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 7440, AI_STATIC)

/* Array#162 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_6_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 5120, AI_STATIC)

/* Array#163 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_4_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1488, AI_STATIC)

/* Array#164 */
AI_ARRAY_OBJ_DECLARE(
  _MatMul_7_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 1024, AI_STATIC)

/* Array#165 */
AI_ARRAY_OBJ_DECLARE(
  _base_l0_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 23808, AI_STATIC)

/* Array#166 */
AI_ARRAY_OBJ_DECLARE(
  _base_l0_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#167 */
AI_ARRAY_OBJ_DECLARE(
  _base_l2_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 8192, AI_STATIC)

/* Array#168 */
AI_ARRAY_OBJ_DECLARE(
  _base_l2_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#169 */
AI_ARRAY_OBJ_DECLARE(
  _base_l4_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 384, AI_STATIC)

/* Array#170 */
AI_ARRAY_OBJ_DECLARE(
  _base_l4_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#171 */
AI_ARRAY_OBJ_DECLARE(
  _stand_l0_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 12288, AI_STATIC)

/* Array#172 */
AI_ARRAY_OBJ_DECLARE(
  _stand_l0_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#173 */
AI_ARRAY_OBJ_DECLARE(
  _stand_l2_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 384, AI_STATIC)

/* Array#174 */
AI_ARRAY_OBJ_DECLARE(
  _stand_l2_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#175 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_33_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 175, AI_STATIC)

/* Array#176 */
AI_ARRAY_OBJ_DECLARE(
  _normh_l0_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 11904, AI_STATIC)

/* Array#177 */
AI_ARRAY_OBJ_DECLARE(
  _normh_l0_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 64, AI_STATIC)

/* Array#178 */
AI_ARRAY_OBJ_DECLARE(
  _normh_l2_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 384, AI_STATIC)

/* Array#179 */
AI_ARRAY_OBJ_DECLARE(
  _normh_l2_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/**  Tensor declarations section  *********************************************/
/* Tensor #0 */
AI_TENSOR_OBJ_DECLARE(
  _Add_10_output_0_output, AI_STATIC,
  0, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Add_10_output_0_output_array, NULL)

/* Tensor #1 */
AI_TENSOR_OBJ_DECLARE(
  _Add_11_output_0_output, AI_STATIC,
  1, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Add_11_output_0_output_array, NULL)

/* Tensor #2 */
AI_TENSOR_OBJ_DECLARE(
  _Add_1_output_0_output, AI_STATIC,
  2, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Add_1_output_0_output_array, NULL)

/* Tensor #3 */
AI_TENSOR_OBJ_DECLARE(
  _Add_2_output_0_output, AI_STATIC,
  3, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Add_2_output_0_output_array, NULL)

/* Tensor #4 */
AI_TENSOR_OBJ_DECLARE(
  _Add_3_output_0_output, AI_STATIC,
  4, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_Add_3_output_0_output_array, NULL)

/* Tensor #5 */
AI_TENSOR_OBJ_DECLARE(
  _Add_4_output_0_output, AI_STATIC,
  5, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_Add_4_output_0_output_array, NULL)

/* Tensor #6 */
AI_TENSOR_OBJ_DECLARE(
  _Add_5_output_0_output, AI_STATIC,
  6, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_Add_5_output_0_output_array, NULL)

/* Tensor #7 */
AI_TENSOR_OBJ_DECLARE(
  _Add_7_output_0_output, AI_STATIC,
  7, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_Add_7_output_0_output_array, NULL)

/* Tensor #8 */
AI_TENSOR_OBJ_DECLARE(
  _Add_8_output_0_output, AI_STATIC,
  8, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_Add_8_output_0_output_array, NULL)

/* Tensor #9 */
AI_TENSOR_OBJ_DECLARE(
  _Add_9_output_0_output, AI_STATIC,
  9, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Add_9_output_0_output_array, NULL)

/* Tensor #10 */
AI_TENSOR_OBJ_DECLARE(
  _Add_output_0_output, AI_STATIC,
  10, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Add_output_0_output_array, NULL)

/* Tensor #11 */
AI_TENSOR_OBJ_DECLARE(
  _Cast_1_output_0_output, AI_STATIC,
  11, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Cast_1_output_0_output_array, NULL)

/* Tensor #12 */
AI_TENSOR_OBJ_DECLARE(
  _Cast_2_output_0_output, AI_STATIC,
  12, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Cast_2_output_0_output_array, NULL)

/* Tensor #13 */
AI_TENSOR_OBJ_DECLARE(
  _Cast_3_output_0_output, AI_STATIC,
  13, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Cast_3_output_0_output_array, NULL)

/* Tensor #14 */
AI_TENSOR_OBJ_DECLARE(
  _Cast_4_output_0_output, AI_STATIC,
  14, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Cast_4_output_0_output_array, NULL)

/* Tensor #15 */
AI_TENSOR_OBJ_DECLARE(
  _Cast_5_output_0_output, AI_STATIC,
  15, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Cast_5_output_0_output_array, NULL)

/* Tensor #16 */
AI_TENSOR_OBJ_DECLARE(
  _Cast_6_output_0_output, AI_STATIC,
  16, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Cast_6_output_0_output_array, NULL)

/* Tensor #17 */
AI_TENSOR_OBJ_DECLARE(
  _Cast_output_0_output, AI_STATIC,
  17, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Cast_output_0_output_array, NULL)

/* Tensor #18 */
AI_TENSOR_OBJ_DECLARE(
  _Clip_1_output_0_output, AI_STATIC,
  18, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Clip_1_output_0_output_array, NULL)

/* Tensor #19 */
AI_TENSOR_OBJ_DECLARE(
  _Clip_2_output_0_output, AI_STATIC,
  19, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Clip_2_output_0_output_array, NULL)

/* Tensor #20 */
AI_TENSOR_OBJ_DECLARE(
  _Clip_3_output_0_output, AI_STATIC,
  20, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Clip_3_output_0_output_array, NULL)

/* Tensor #21 */
AI_TENSOR_OBJ_DECLARE(
  _Clip_4_output_0_output, AI_STATIC,
  21, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Clip_4_output_0_output_array, NULL)

/* Tensor #22 */
AI_TENSOR_OBJ_DECLARE(
  _Clip_5_output_0_output, AI_STATIC,
  22, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Clip_5_output_0_output_array, NULL)

/* Tensor #23 */
AI_TENSOR_OBJ_DECLARE(
  _Clip_6_output_0_output, AI_STATIC,
  23, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Clip_6_output_0_output_array, NULL)

/* Tensor #24 */
AI_TENSOR_OBJ_DECLARE(
  _Clip_output_0_output, AI_STATIC,
  24, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Clip_output_0_output_array, NULL)

/* Tensor #25 */
AI_TENSOR_OBJ_DECLARE(
  _Concat_1_output_0_output, AI_STATIC,
  25, 0x0,
  AI_SHAPE_INIT(4, 1, 4, 1, 1), AI_STRIDE_INIT(4, 4, 4, 16, 16),
  1, &_Concat_1_output_0_output_array, NULL)

/* Tensor #26 */
AI_TENSOR_OBJ_DECLARE(
  _Concat_2_output_0_output, AI_STATIC,
  26, 0x0,
  AI_SHAPE_INIT(4, 1, 192, 1, 1), AI_STRIDE_INIT(4, 4, 4, 768, 768),
  1, &_Concat_2_output_0_output_array, NULL)

/* Tensor #27 */
AI_TENSOR_OBJ_DECLARE(
  _Concat_3_output_0_output, AI_STATIC,
  27, 0x0,
  AI_SHAPE_INIT(4, 1, 186, 1, 1), AI_STRIDE_INIT(4, 4, 4, 744, 744),
  1, &_Concat_3_output_0_output_array, NULL)

/* Tensor #28 */
AI_TENSOR_OBJ_DECLARE(
  _Concat_output_0_output, AI_STATIC,
  28, 0x0,
  AI_SHAPE_INIT(4, 1, 186, 1, 1), AI_STRIDE_INIT(4, 4, 4, 744, 744),
  1, &_Concat_output_0_output_array, NULL)

/* Tensor #29 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_12_output_0_2D, AI_STATIC,
  29, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_12_output_0_2D_array, NULL)

/* Tensor #30 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_17_output_0_2D, AI_STATIC,
  30, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_17_output_0_2D_array, NULL)

/* Tensor #31 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_22_output_0_2D, AI_STATIC,
  31, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_22_output_0_2D_array, NULL)

/* Tensor #32 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_23_output_0_2D, AI_STATIC,
  32, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_23_output_0_2D_array, NULL)

/* Tensor #33 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_40_output_0_2D, AI_STATIC,
  33, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_40_output_0_2D_array, NULL)

/* Tensor #34 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_47_output_0_2D, AI_STATIC,
  34, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_47_output_0_2D_array, NULL)

/* Tensor #35 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_51_output_0_2D, AI_STATIC,
  35, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_51_output_0_2D_array, NULL)

/* Tensor #36 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_64_output_0_2D, AI_STATIC,
  36, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_64_output_0_2D_array, NULL)

/* Tensor #37 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_72_output_0_2D, AI_STATIC,
  37, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_72_output_0_2D_array, NULL)

/* Tensor #38 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_73_output_0_2D, AI_STATIC,
  38, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_73_output_0_2D_array, NULL)

/* Tensor #39 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_74_output_0_2D, AI_STATIC,
  39, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_74_output_0_2D_array, NULL)

/* Tensor #40 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_75_output_0_2D, AI_STATIC,
  40, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_75_output_0_2D_array, NULL)

/* Tensor #41 */
AI_TENSOR_OBJ_DECLARE(
  _Constant_76_output_0_2D, AI_STATIC,
  41, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Constant_76_output_0_2D_array, NULL)

/* Tensor #42 */
AI_TENSOR_OBJ_DECLARE(
  _GreaterOrEqual_1_output_0_output, AI_STATIC,
  42, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 1, 1, 1, 1),
  1, &_GreaterOrEqual_1_output_0_output_array, NULL)

/* Tensor #43 */
AI_TENSOR_OBJ_DECLARE(
  _GreaterOrEqual_output_0_output, AI_STATIC,
  43, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 1, 1, 1, 1),
  1, &_GreaterOrEqual_output_0_output_array, NULL)

/* Tensor #44 */
AI_TENSOR_OBJ_DECLARE(
  _Greater_1_output_0_output, AI_STATIC,
  44, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 1, 1, 1, 1),
  1, &_Greater_1_output_0_output_array, NULL)

/* Tensor #45 */
AI_TENSOR_OBJ_DECLARE(
  _Greater_2_output_0_output, AI_STATIC,
  45, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 1, 1, 1, 1),
  1, &_Greater_2_output_0_output_array, NULL)

/* Tensor #46 */
AI_TENSOR_OBJ_DECLARE(
  _Greater_3_output_0_output, AI_STATIC,
  46, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 1, 1, 1, 1),
  1, &_Greater_3_output_0_output_array, NULL)

/* Tensor #47 */
AI_TENSOR_OBJ_DECLARE(
  _Greater_4_output_0_output, AI_STATIC,
  47, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 1, 1, 1, 1),
  1, &_Greater_4_output_0_output_array, NULL)

/* Tensor #48 */
AI_TENSOR_OBJ_DECLARE(
  _Greater_output_0_output, AI_STATIC,
  48, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 1, 1, 1, 1),
  1, &_Greater_output_0_output_array, NULL)

/* Tensor #49 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_1_output_0_output, AI_STATIC,
  49, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_MatMul_1_output_0_output_array, NULL)

/* Tensor #50 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_1_output_0_weights, AI_STATIC,
  50, 0x0,
  AI_SHAPE_INIT(4, 4, 32, 1, 1), AI_STRIDE_INIT(4, 4, 16, 512, 512),
  1, &_MatMul_1_output_0_weights_array, NULL)

/* Tensor #51 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_2_output_0_output, AI_STATIC,
  51, 0x0,
  AI_SHAPE_INIT(4, 1, 40, 1, 1), AI_STRIDE_INIT(4, 4, 4, 160, 160),
  1, &_MatMul_2_output_0_output_array, NULL)

/* Tensor #52 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_2_output_0_weights, AI_STATIC,
  52, 0x0,
  AI_SHAPE_INIT(4, 186, 40, 1, 1), AI_STRIDE_INIT(4, 4, 744, 29760, 29760),
  1, &_MatMul_2_output_0_weights_array, NULL)

/* Tensor #53 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_3_output_0_output, AI_STATIC,
  53, 0x0,
  AI_SHAPE_INIT(4, 1, 40, 1, 1), AI_STRIDE_INIT(4, 4, 4, 160, 160),
  1, &_MatMul_3_output_0_output_array, NULL)

/* Tensor #54 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_3_output_0_weights, AI_STATIC,
  54, 0x0,
  AI_SHAPE_INIT(4, 5, 40, 1, 1), AI_STRIDE_INIT(4, 4, 20, 800, 800),
  1, &_MatMul_3_output_0_weights_array, NULL)

/* Tensor #55 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_4_output_0_output, AI_STATIC,
  55, 0x0,
  AI_SHAPE_INIT(4, 1, 8, 1, 1), AI_STRIDE_INIT(4, 4, 4, 32, 32),
  1, &_MatMul_4_output_0_output_array, NULL)

/* Tensor #56 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_4_output_0_weights, AI_STATIC,
  56, 0x0,
  AI_SHAPE_INIT(4, 186, 8, 1, 1), AI_STRIDE_INIT(4, 4, 744, 5952, 5952),
  1, &_MatMul_4_output_0_weights_array, NULL)

/* Tensor #57 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_5_output_0_output, AI_STATIC,
  57, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_MatMul_5_output_0_output_array, NULL)

/* Tensor #58 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_5_output_0_weights, AI_STATIC,
  58, 0x0,
  AI_SHAPE_INIT(4, 32, 128, 1, 1), AI_STRIDE_INIT(4, 4, 128, 16384, 16384),
  1, &_MatMul_5_output_0_weights_array, NULL)

/* Tensor #59 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_6_output_0_output, AI_STATIC,
  59, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_MatMul_6_output_0_output_array, NULL)

/* Tensor #60 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_6_output_0_weights, AI_STATIC,
  60, 0x0,
  AI_SHAPE_INIT(4, 40, 128, 1, 1), AI_STRIDE_INIT(4, 4, 160, 20480, 20480),
  1, &_MatMul_6_output_0_weights_array, NULL)

/* Tensor #61 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_7_output_0_output, AI_STATIC,
  61, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_MatMul_7_output_0_output_array, NULL)

/* Tensor #62 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_7_output_0_weights, AI_STATIC,
  62, 0x0,
  AI_SHAPE_INIT(4, 8, 128, 1, 1), AI_STRIDE_INIT(4, 4, 32, 4096, 4096),
  1, &_MatMul_7_output_0_weights_array, NULL)

/* Tensor #63 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_8_output_0_bias, AI_STATIC,
  63, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_MatMul_8_output_0_bias_array, NULL)

/* Tensor #64 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_8_output_0_output, AI_STATIC,
  64, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_MatMul_8_output_0_output_array, NULL)

/* Tensor #65 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_8_output_0_weights, AI_STATIC,
  65, 0x0,
  AI_SHAPE_INIT(4, 4, 128, 1, 1), AI_STRIDE_INIT(4, 4, 16, 2048, 2048),
  1, &_MatMul_8_output_0_weights_array, NULL)

/* Tensor #66 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_9_output_0_output, AI_STATIC,
  66, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_MatMul_9_output_0_output_array, NULL)

/* Tensor #67 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_9_output_0_weights, AI_STATIC,
  67, 0x0,
  AI_SHAPE_INIT(4, 5, 128, 1, 1), AI_STRIDE_INIT(4, 4, 20, 2560, 2560),
  1, &_MatMul_9_output_0_weights_array, NULL)

/* Tensor #68 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_output_0_output, AI_STATIC,
  68, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_MatMul_output_0_output_array, NULL)

/* Tensor #69 */
AI_TENSOR_OBJ_DECLARE(
  _MatMul_output_0_weights, AI_STATIC,
  69, 0x0,
  AI_SHAPE_INIT(4, 186, 32, 1, 1), AI_STRIDE_INIT(4, 4, 744, 23808, 23808),
  1, &_MatMul_output_0_weights_array, NULL)

/* Tensor #70 */
AI_TENSOR_OBJ_DECLARE(
  _Max_1_output_0_output, AI_STATIC,
  70, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Max_1_output_0_output_array, NULL)

/* Tensor #71 */
AI_TENSOR_OBJ_DECLARE(
  _Max_output_0_output, AI_STATIC,
  71, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Max_output_0_output_array, NULL)

/* Tensor #72 */
AI_TENSOR_OBJ_DECLARE(
  _Min_1_output_0_output, AI_STATIC,
  72, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Min_1_output_0_output_array, NULL)

/* Tensor #73 */
AI_TENSOR_OBJ_DECLARE(
  _Min_2_output_0_output, AI_STATIC,
  73, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Min_2_output_0_output_array, NULL)

/* Tensor #74 */
AI_TENSOR_OBJ_DECLARE(
  _Min_output_0_output, AI_STATIC,
  74, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Min_output_0_output_array, NULL)

/* Tensor #75 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_10_output_0_output, AI_STATIC,
  75, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Mul_10_output_0_output_array, NULL)

/* Tensor #76 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_10_output_0_scale, AI_STATIC,
  76, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Mul_10_output_0_scale_array, NULL)

/* Tensor #77 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_11_output_0_output, AI_STATIC,
  77, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Mul_11_output_0_output_array, NULL)

/* Tensor #78 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_12_output_0_output, AI_STATIC,
  78, 0x0,
  AI_SHAPE_INIT(4, 1, 40, 1, 1), AI_STRIDE_INIT(4, 4, 4, 160, 160),
  1, &_Mul_12_output_0_output_array, NULL)

/* Tensor #79 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_13_output_0_output, AI_STATIC,
  79, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_13_output_0_output_array, NULL)

/* Tensor #80 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_14_output_0_bias, AI_STATIC,
  80, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_14_output_0_bias_array, NULL)

/* Tensor #81 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_14_output_0_output, AI_STATIC,
  81, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_14_output_0_output_array, NULL)

/* Tensor #82 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_14_output_0_scale, AI_STATIC,
  82, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_14_output_0_scale_array, NULL)

/* Tensor #83 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_15_output_0_output, AI_STATIC,
  83, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_15_output_0_output_array, NULL)

/* Tensor #84 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_16_output_0_output, AI_STATIC,
  84, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_16_output_0_output_array, NULL)

/* Tensor #85 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_17_output_0_output, AI_STATIC,
  85, 0x0,
  AI_SHAPE_INIT(4, 1, 8, 1, 1), AI_STRIDE_INIT(4, 4, 4, 32, 32),
  1, &_Mul_17_output_0_output_array, NULL)

/* Tensor #86 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_18_output_0_output, AI_STATIC,
  86, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_Mul_18_output_0_output_array, NULL)

/* Tensor #87 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_19_output_0_output, AI_STATIC,
  87, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_Mul_19_output_0_output_array, NULL)

/* Tensor #88 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_1_output_0_output, AI_STATIC,
  88, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_1_output_0_output_array, NULL)

/* Tensor #89 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_1_output_0_scale, AI_STATIC,
  89, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_1_output_0_scale_array, NULL)

/* Tensor #90 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_20_output_0_output, AI_STATIC,
  90, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_20_output_0_output_array, NULL)

/* Tensor #91 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_21_output_0_output, AI_STATIC,
  91, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_21_output_0_output_array, NULL)

/* Tensor #92 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_22_output_0_output, AI_STATIC,
  92, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_22_output_0_output_array, NULL)

/* Tensor #93 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_22_output_0_scale, AI_STATIC,
  93, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_22_output_0_scale_array, NULL)

/* Tensor #94 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_23_output_0_output, AI_STATIC,
  94, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_23_output_0_output_array, NULL)

/* Tensor #95 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_24_output_0_output, AI_STATIC,
  95, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Mul_24_output_0_output_array, NULL)

/* Tensor #96 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_25_output_0_output, AI_STATIC,
  96, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_25_output_0_output_array, NULL)

/* Tensor #97 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_26_output_0_output, AI_STATIC,
  97, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_26_output_0_output_array, NULL)

/* Tensor #98 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_27_output_0_output, AI_STATIC,
  98, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Mul_27_output_0_output_array, NULL)

/* Tensor #99 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_28_output_0_output, AI_STATIC,
  99, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Mul_28_output_0_output_array, NULL)

/* Tensor #100 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_29_output_0_output, AI_STATIC,
  100, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_29_output_0_output_array, NULL)

/* Tensor #101 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_2_output_0_output, AI_STATIC,
  101, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_2_output_0_output_array, NULL)

/* Tensor #102 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_30_output_0_output, AI_STATIC,
  102, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Mul_30_output_0_output_array, NULL)

/* Tensor #103 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_31_output_0_output, AI_STATIC,
  103, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Mul_31_output_0_output_array, NULL)

/* Tensor #104 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_32_output_0_output, AI_STATIC,
  104, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Mul_32_output_0_output_array, NULL)

/* Tensor #105 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_33_output_0_output, AI_STATIC,
  105, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_33_output_0_output_array, NULL)

/* Tensor #106 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_33_output_0_scale, AI_STATIC,
  106, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_33_output_0_scale_array, NULL)

/* Tensor #107 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_34_output_0_output, AI_STATIC,
  107, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Mul_34_output_0_output_array, NULL)

/* Tensor #108 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_35_output_0_output, AI_STATIC,
  108, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Mul_35_output_0_output_array, NULL)

/* Tensor #109 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_3_output_0_output, AI_STATIC,
  109, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_3_output_0_output_array, NULL)

/* Tensor #110 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_4_output_0_output, AI_STATIC,
  110, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_4_output_0_output_array, NULL)

/* Tensor #111 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_5_output_0_output, AI_STATIC,
  111, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_5_output_0_output_array, NULL)

/* Tensor #112 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_6_output_0_output, AI_STATIC,
  112, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Mul_6_output_0_output_array, NULL)

/* Tensor #113 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_7_output_0_output, AI_STATIC,
  113, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_Mul_7_output_0_output_array, NULL)

/* Tensor #114 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_8_output_0_output, AI_STATIC,
  114, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Mul_8_output_0_output_array, NULL)

/* Tensor #115 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_8_output_0_scale, AI_STATIC,
  115, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Mul_8_output_0_scale_array, NULL)

/* Tensor #116 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_9_output_0_bias, AI_STATIC,
  116, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Mul_9_output_0_bias_array, NULL)

/* Tensor #117 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_9_output_0_output, AI_STATIC,
  117, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Mul_9_output_0_output_array, NULL)

/* Tensor #118 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_9_output_0_scale, AI_STATIC,
  118, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Mul_9_output_0_scale_array, NULL)

/* Tensor #119 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_output_0_bias, AI_STATIC,
  119, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_output_0_bias_array, NULL)

/* Tensor #120 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_output_0_output, AI_STATIC,
  120, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_output_0_output_array, NULL)

/* Tensor #121 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_output_0_scale, AI_STATIC,
  121, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Mul_output_0_scale_array, NULL)

/* Tensor #122 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_10_output_0_output, AI_STATIC,
  122, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_10_output_0_output_array, NULL)

/* Tensor #123 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_11_output_0_output, AI_STATIC,
  123, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_11_output_0_output_array, NULL)

/* Tensor #124 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_1_output_0_output, AI_STATIC,
  124, 0x0,
  AI_SHAPE_INIT(4, 1, 11, 1, 1), AI_STRIDE_INIT(4, 4, 4, 44, 44),
  1, &_Slice_1_output_0_output_array, NULL)

/* Tensor #125 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_2_output_0_output, AI_STATIC,
  125, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_2_output_0_output_array, NULL)

/* Tensor #126 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_3_output_0_output, AI_STATIC,
  126, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_3_output_0_output_array, NULL)

/* Tensor #127 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_4_output_0_output, AI_STATIC,
  127, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_4_output_0_output_array, NULL)

/* Tensor #128 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_5_output_0_output, AI_STATIC,
  128, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_5_output_0_output_array, NULL)

/* Tensor #129 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_6_output_0_output, AI_STATIC,
  129, 0x0,
  AI_SHAPE_INIT(4, 1, 4, 1, 1), AI_STRIDE_INIT(4, 4, 4, 16, 16),
  1, &_Slice_6_output_0_output_array, NULL)

/* Tensor #130 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_7_output_0_output, AI_STATIC,
  130, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_7_output_0_output_array, NULL)

/* Tensor #131 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_8_output_0_output, AI_STATIC,
  131, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_8_output_0_output_array, NULL)

/* Tensor #132 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_9_output_0_output, AI_STATIC,
  132, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Slice_9_output_0_output_array, NULL)

/* Tensor #133 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_output_0_output, AI_STATIC,
  133, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Slice_output_0_output_array, NULL)

/* Tensor #134 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_1_output_0_output, AI_STATIC,
  134, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Sub_1_output_0_output_array, NULL)

/* Tensor #135 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_2_output_0_output, AI_STATIC,
  135, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Sub_2_output_0_output_array, NULL)

/* Tensor #136 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_3_output_0_output, AI_STATIC,
  136, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Sub_3_output_0_output_array, NULL)

/* Tensor #137 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_4_output_0_output, AI_STATIC,
  137, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Sub_4_output_0_output_array, NULL)

/* Tensor #138 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_5_output_0_output, AI_STATIC,
  138, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &_Sub_5_output_0_output_array, NULL)

/* Tensor #139 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_6_output_0_output, AI_STATIC,
  139, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Sub_6_output_0_output_array, NULL)

/* Tensor #140 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_7_output_0_output, AI_STATIC,
  140, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Sub_7_output_0_output_array, NULL)

/* Tensor #141 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_8_output_0_output, AI_STATIC,
  141, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &_Sub_8_output_0_output_array, NULL)

/* Tensor #142 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_9_output_0_output, AI_STATIC,
  142, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_Sub_9_output_0_output_array, NULL)

/* Tensor #143 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_output_0_output, AI_STATIC,
  143, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &_Sub_output_0_output_array, NULL)

/* Tensor #144 */
AI_TENSOR_OBJ_DECLARE(
  _base_l0_Gemm_output_0_bias, AI_STATIC,
  144, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_base_l0_Gemm_output_0_bias_array, NULL)

/* Tensor #145 */
AI_TENSOR_OBJ_DECLARE(
  _base_l0_Gemm_output_0_output, AI_STATIC,
  145, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_base_l0_Gemm_output_0_output_array, NULL)

/* Tensor #146 */
AI_TENSOR_OBJ_DECLARE(
  _base_l0_Gemm_output_0_weights, AI_STATIC,
  146, 0x0,
  AI_SHAPE_INIT(4, 186, 128, 1, 1), AI_STRIDE_INIT(4, 4, 744, 95232, 95232),
  1, &_base_l0_Gemm_output_0_weights_array, NULL)

/* Tensor #147 */
AI_TENSOR_OBJ_DECLARE(
  _base_l2_Gemm_output_0_bias, AI_STATIC,
  147, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_base_l2_Gemm_output_0_bias_array, NULL)

/* Tensor #148 */
AI_TENSOR_OBJ_DECLARE(
  _base_l2_Gemm_output_0_output, AI_STATIC,
  148, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_base_l2_Gemm_output_0_output_array, NULL)

/* Tensor #149 */
AI_TENSOR_OBJ_DECLARE(
  _base_l2_Gemm_output_0_weights, AI_STATIC,
  149, 0x0,
  AI_SHAPE_INIT(4, 128, 64, 1, 1), AI_STRIDE_INIT(4, 4, 512, 32768, 32768),
  1, &_base_l2_Gemm_output_0_weights_array, NULL)

/* Tensor #150 */
AI_TENSOR_OBJ_DECLARE(
  _base_l4_Gemm_output_0_bias, AI_STATIC,
  150, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_base_l4_Gemm_output_0_bias_array, NULL)

/* Tensor #151 */
AI_TENSOR_OBJ_DECLARE(
  _base_l4_Gemm_output_0_output, AI_STATIC,
  151, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_base_l4_Gemm_output_0_output_array, NULL)

/* Tensor #152 */
AI_TENSOR_OBJ_DECLARE(
  _base_l4_Gemm_output_0_weights, AI_STATIC,
  152, 0x0,
  AI_SHAPE_INIT(4, 64, 6, 1, 1), AI_STRIDE_INIT(4, 4, 256, 1536, 1536),
  1, &_base_l4_Gemm_output_0_weights_array, NULL)

/* Tensor #153 */
AI_TENSOR_OBJ_DECLARE(
  _elu_1_Elu_output_0_output, AI_STATIC,
  153, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_elu_1_Elu_output_0_output_array, NULL)

/* Tensor #154 */
AI_TENSOR_OBJ_DECLARE(
  _elu_2_Elu_output_0_output, AI_STATIC,
  154, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_elu_2_Elu_output_0_output_array, NULL)

/* Tensor #155 */
AI_TENSOR_OBJ_DECLARE(
  _elu_3_Elu_output_0_output, AI_STATIC,
  155, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_elu_3_Elu_output_0_output_array, NULL)

/* Tensor #156 */
AI_TENSOR_OBJ_DECLARE(
  _elu_Elu_output_0_output, AI_STATIC,
  156, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_elu_Elu_output_0_output_array, NULL)

/* Tensor #157 */
AI_TENSOR_OBJ_DECLARE(
  _normh_l0_Gemm_output_0_bias, AI_STATIC,
  157, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_normh_l0_Gemm_output_0_bias_array, NULL)

/* Tensor #158 */
AI_TENSOR_OBJ_DECLARE(
  _normh_l0_Gemm_output_0_output, AI_STATIC,
  158, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_normh_l0_Gemm_output_0_output_array, NULL)

/* Tensor #159 */
AI_TENSOR_OBJ_DECLARE(
  _normh_l0_Gemm_output_0_weights, AI_STATIC,
  159, 0x0,
  AI_SHAPE_INIT(4, 186, 64, 1, 1), AI_STRIDE_INIT(4, 4, 744, 47616, 47616),
  1, &_normh_l0_Gemm_output_0_weights_array, NULL)

/* Tensor #160 */
AI_TENSOR_OBJ_DECLARE(
  _normh_l2_Gemm_output_0_bias, AI_STATIC,
  160, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_normh_l2_Gemm_output_0_bias_array, NULL)

/* Tensor #161 */
AI_TENSOR_OBJ_DECLARE(
  _normh_l2_Gemm_output_0_output, AI_STATIC,
  161, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_normh_l2_Gemm_output_0_output_array, NULL)

/* Tensor #162 */
AI_TENSOR_OBJ_DECLARE(
  _normh_l2_Gemm_output_0_weights, AI_STATIC,
  162, 0x0,
  AI_SHAPE_INIT(4, 64, 6, 1, 1), AI_STRIDE_INIT(4, 4, 256, 1536, 1536),
  1, &_normh_l2_Gemm_output_0_weights_array, NULL)

/* Tensor #163 */
AI_TENSOR_OBJ_DECLARE(
  _stand_l0_Gemm_output_0_bias, AI_STATIC,
  163, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_stand_l0_Gemm_output_0_bias_array, NULL)

/* Tensor #164 */
AI_TENSOR_OBJ_DECLARE(
  _stand_l0_Gemm_output_0_output, AI_STATIC,
  164, 0x0,
  AI_SHAPE_INIT(4, 1, 64, 1, 1), AI_STRIDE_INIT(4, 4, 4, 256, 256),
  1, &_stand_l0_Gemm_output_0_output_array, NULL)

/* Tensor #165 */
AI_TENSOR_OBJ_DECLARE(
  _stand_l0_Gemm_output_0_weights, AI_STATIC,
  165, 0x0,
  AI_SHAPE_INIT(4, 192, 64, 1, 1), AI_STRIDE_INIT(4, 4, 768, 49152, 49152),
  1, &_stand_l0_Gemm_output_0_weights_array, NULL)

/* Tensor #166 */
AI_TENSOR_OBJ_DECLARE(
  _stand_l2_Gemm_output_0_bias, AI_STATIC,
  166, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_stand_l2_Gemm_output_0_bias_array, NULL)

/* Tensor #167 */
AI_TENSOR_OBJ_DECLARE(
  _stand_l2_Gemm_output_0_output, AI_STATIC,
  167, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_stand_l2_Gemm_output_0_output_array, NULL)

/* Tensor #168 */
AI_TENSOR_OBJ_DECLARE(
  _stand_l2_Gemm_output_0_weights, AI_STATIC,
  168, 0x0,
  AI_SHAPE_INIT(4, 64, 6, 1, 1), AI_STRIDE_INIT(4, 4, 256, 1536, 1536),
  1, &_stand_l2_Gemm_output_0_weights_array, NULL)

/* Tensor #169 */
AI_TENSOR_OBJ_DECLARE(
  action_output, AI_STATIC,
  169, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &action_output_array, NULL)

/* Tensor #170 */
AI_TENSOR_OBJ_DECLARE(
  b_left, AI_STATIC,
  170, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &b_left_array, NULL)

/* Tensor #171 */
AI_TENSOR_OBJ_DECLARE(
  b_right, AI_STATIC,
  171, 0x0,
  AI_SHAPE_INIT(4, 1, 5, 1, 1), AI_STRIDE_INIT(4, 4, 4, 20, 20),
  1, &b_right_array, NULL)

/* Tensor #172 */
AI_TENSOR_OBJ_DECLARE(
  c_norm_mean, AI_STATIC,
  172, 0x0,
  AI_SHAPE_INIT(4, 1, 175, 1, 1), AI_STRIDE_INIT(4, 4, 4, 700, 700),
  1, &c_norm_mean_array, NULL)

/* Tensor #173 */
AI_TENSOR_OBJ_DECLARE(
  jp_gain, AI_STATIC,
  173, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &jp_gain_array, NULL)

/* Tensor #174 */
AI_TENSOR_OBJ_DECLARE(
  obs_output, AI_STATIC,
  174, 0x0,
  AI_SHAPE_INIT(4, 1, 186, 1, 1), AI_STRIDE_INIT(4, 4, 4, 744, 744),
  1, &obs_output_array, NULL)

/* Tensor #175 */
AI_TENSOR_OBJ_DECLARE(
  onnxMax_380, AI_STATIC,
  175, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &onnxMax_380_array, NULL)

/* Tensor #176 */
AI_TENSOR_OBJ_DECLARE(
  onnxMax_385, AI_STATIC,
  176, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &onnxMax_385_array, NULL)

/* Tensor #177 */
AI_TENSOR_OBJ_DECLARE(
  onnxMin_381, AI_STATIC,
  177, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &onnxMin_381_array, NULL)

/* Tensor #178 */
AI_TENSOR_OBJ_DECLARE(
  onnxMin_386, AI_STATIC,
  178, 0x0,
  AI_SHAPE_INIT(4, 1, 1, 1, 1), AI_STRIDE_INIT(4, 4, 4, 4, 4),
  1, &onnxMin_386_array, NULL)

/* Tensor #179 */
AI_TENSOR_OBJ_DECLARE(
  wheel_mask, AI_STATIC,
  179, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &wheel_mask_array, NULL)



/**  Layer declarations section  **********************************************/


AI_TENSOR_CHAIN_OBJ_DECLARE(
  action_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_34_output_0_output, &_Mul_35_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &action_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  action_layer, 201,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &action_chain,
  NULL, &action_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_35_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_normh_l2_Gemm_output_0_output, &_Cast_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_35_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_35_output_0_layer, 200,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_35_output_0_chain,
  NULL, &action_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _normh_l2_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_elu_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_normh_l2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_normh_l2_Gemm_output_0_weights, &_normh_l2_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _normh_l2_Gemm_output_0_layer, 198,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_normh_l2_Gemm_output_0_chain,
  NULL, &_Mul_35_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _elu_3_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _elu_3_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _elu_3_Elu_output_0_nl_params_data, _elu_3_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _elu_3_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_normh_l0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_elu_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _elu_3_Elu_output_0_layer, 197,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_elu_3_Elu_output_0_chain,
  NULL, &_normh_l2_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_elu_3_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _normh_l0_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_3_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_normh_l0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_normh_l0_Gemm_output_0_weights, &_normh_l0_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _normh_l0_Gemm_output_0_layer, 196,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_normh_l0_Gemm_output_0_chain,
  NULL, &_elu_3_Elu_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Concat_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Clip_6_output_0_output, &_Slice_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_3_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Concat_3_output_0_layer, 195,
  CONCAT_TYPE, 0x0, NULL,
  concat, forward_concat,
  &_Concat_3_output_0_chain,
  NULL, &_normh_l0_Gemm_output_0_layer, AI_STATIC, 
  .axis = AI_SHAPE_CHANNEL, 
)


AI_STATIC_CONST ai_float _Clip_6_output_0_nl_params_data[] = { -10.0, 10.0 };
AI_ARRAY_OBJ_DECLARE(
    _Clip_6_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _Clip_6_output_0_nl_params_data, _Clip_6_output_0_nl_params_data, 2, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Clip_6_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_33_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_6_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Clip_6_output_0_layer, 194,
  NL_TYPE, 0x0, NULL,
  nl, forward_clip,
  &_Clip_6_output_0_chain,
  NULL, &_Concat_3_output_0_layer, AI_STATIC, 
  .nl_params = &_Clip_6_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_33_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_33_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_33_output_0_scale, &_Mul_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_33_output_0_layer, 191,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_33_output_0_chain,
  NULL, &_Clip_6_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_34_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Add_11_output_0_output, &_Sub_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_34_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_34_output_0_layer, 199,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_34_output_0_chain,
  NULL, &_Mul_33_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_11_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_31_output_0_output, &_Mul_32_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_11_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_11_output_0_layer, 190,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_11_output_0_chain,
  NULL, &_Mul_34_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_31_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Add_10_output_0_output, &_Sub_9_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_31_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_31_output_0_layer, 188,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_31_output_0_chain,
  NULL, &_Add_11_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_10_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_27_output_0_output, &_Mul_28_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_10_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_10_output_0_layer, 178,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_10_output_0_chain,
  NULL, &_Mul_31_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_27_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Add_9_output_0_output, &_Sub_8_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_27_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_27_output_0_layer, 176,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_27_output_0_chain,
  NULL, &_Add_10_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_9_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_base_l4_Gemm_output_0_output, &_Mul_24_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_9_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_9_output_0_layer, 165,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_9_output_0_chain,
  NULL, &_Mul_27_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_24_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_23_output_0_output, &_Sub_7_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_24_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_24_output_0_layer, 164,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_24_output_0_chain,
  NULL, &_Add_9_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_7_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Min_1_output_0_output, &_base_l4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_7_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_7_output_0_layer, 163,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_7_output_0_chain,
  NULL, &_Mul_24_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_28_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Min_1_output_0_output, &_Mul_26_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_28_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_28_output_0_layer, 177,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_28_output_0_chain,
  NULL, &_Sub_7_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Min_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Max_output_0_output, &onnxMin_381),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Min_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Min_1_output_0_layer, 162,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Min_1_output_0_chain,
  NULL, &_Mul_28_output_0_layer, AI_STATIC, 
  .operation = ai_min_f32, 
  .buffer_operation = ai_min_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Max_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_stand_l2_Gemm_output_0_output, &onnxMax_380),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Max_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Max_output_0_layer, 161,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Max_output_0_chain,
  NULL, &_Min_1_output_0_layer, AI_STATIC, 
  .operation = ai_max_f32, 
  .buffer_operation = ai_max_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_32_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Min_2_output_0_output, &_Mul_30_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_32_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_32_output_0_layer, 189,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_32_output_0_chain,
  NULL, &_Max_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Min_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Max_1_output_0_output, &onnxMin_386),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Min_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Min_2_output_0_layer, 185,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Min_2_output_0_chain,
  NULL, &_Mul_32_output_0_layer, AI_STATIC, 
  .operation = ai_min_f32, 
  .buffer_operation = ai_min_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Max_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_stand_l2_Gemm_output_0_output, &onnxMax_385),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Max_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Max_1_output_0_layer, 184,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Max_1_output_0_chain,
  NULL, &_Min_2_output_0_layer, AI_STATIC, 
  .operation = ai_max_f32, 
  .buffer_operation = ai_max_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _stand_l2_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_elu_2_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_stand_l2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_stand_l2_Gemm_output_0_weights, &_stand_l2_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _stand_l2_Gemm_output_0_layer, 152,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_stand_l2_Gemm_output_0_chain,
  NULL, &_Max_1_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _elu_2_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _elu_2_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _elu_2_Elu_output_0_nl_params_data, _elu_2_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _elu_2_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_stand_l0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_elu_2_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _elu_2_Elu_output_0_layer, 151,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_elu_2_Elu_output_0_chain,
  NULL, &_stand_l2_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_elu_2_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _stand_l0_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_2_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_stand_l0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_stand_l0_Gemm_output_0_weights, &_stand_l0_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _stand_l0_Gemm_output_0_layer, 150,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_stand_l0_Gemm_output_0_chain,
  NULL, &_elu_2_Elu_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Concat_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 3, &_Clip_1_output_0_output, &_Slice_1_output_0_output, &_base_l4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Concat_2_output_0_layer, 149,
  CONCAT_TYPE, 0x0, NULL,
  concat, forward_concat,
  &_Concat_2_output_0_chain,
  NULL, &_stand_l0_Gemm_output_0_layer, AI_STATIC, 
  .axis = AI_SHAPE_CHANNEL, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _base_l4_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_elu_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_base_l4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_base_l4_Gemm_output_0_weights, &_base_l4_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _base_l4_Gemm_output_0_layer, 148,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_base_l4_Gemm_output_0_chain,
  NULL, &_Concat_2_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _elu_1_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _elu_1_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _elu_1_Elu_output_0_nl_params_data, _elu_1_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _elu_1_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_base_l2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_elu_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _elu_1_Elu_output_0_layer, 147,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_elu_1_Elu_output_0_chain,
  NULL, &_base_l4_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_elu_1_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _base_l2_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_19_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_base_l2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_base_l2_Gemm_output_0_weights, &_base_l2_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _base_l2_Gemm_output_0_layer, 146,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_base_l2_Gemm_output_0_chain,
  NULL, &_elu_1_Elu_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_19_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_elu_Elu_output_0_output, &_Add_8_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_19_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_19_output_0_layer, 145,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_19_output_0_chain,
  NULL, &_base_l2_Gemm_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)


AI_STATIC_CONST ai_float _elu_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _elu_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _elu_Elu_output_0_nl_params_data, _elu_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _elu_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_5_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_elu_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _elu_Elu_output_0_layer, 144,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_elu_Elu_output_0_chain,
  NULL, &_Mul_19_output_0_layer, AI_STATIC, 
  .nl_params = &_elu_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_5_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Add_4_output_0_output, &_MatMul_7_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_5_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_5_output_0_layer, 136,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_5_output_0_chain,
  NULL, &_elu_Elu_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_4_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Add_3_output_0_output, &_MatMul_6_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_4_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_4_output_0_layer, 134,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_4_output_0_chain,
  NULL, &_Add_5_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_base_l0_Gemm_output_0_output, &_MatMul_5_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_3_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_3_output_0_layer, 132,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_3_output_0_chain,
  NULL, &_Add_4_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _base_l0_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_base_l0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_base_l0_Gemm_output_0_weights, &_base_l0_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _base_l0_Gemm_output_0_layer, 130,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_base_l0_Gemm_output_0_chain,
  NULL, &_Add_3_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_7_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_17_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_7_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_7_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_7_output_0_layer, 135,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_7_output_0_chain,
  NULL, &_base_l0_Gemm_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_17_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_MatMul_4_output_0_output, &_Mul_16_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_17_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_17_output_0_layer, 129,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_17_output_0_chain,
  NULL, &_MatMul_7_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_4_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_4_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_4_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_4_output_0_layer, 128,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_4_output_0_chain,
  NULL, &_Mul_17_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_6_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_12_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_6_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_6_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_6_output_0_layer, 133,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_6_output_0_chain,
  NULL, &_MatMul_4_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_12_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_MatMul_2_output_0_output, &_MatMul_3_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_12_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_12_output_0_layer, 98,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_12_output_0_chain,
  NULL, &_MatMul_6_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_2_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_2_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_2_output_0_layer, 96,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_2_output_0_chain,
  NULL, &_Mul_12_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_5_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_7_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_5_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_5_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_5_output_0_layer, 131,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_5_output_0_chain,
  NULL, &_MatMul_2_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_7_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_MatMul_output_0_output, &_MatMul_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_7_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_7_output_0_layer, 74,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_7_output_0_chain,
  NULL, &_MatMul_5_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_output_0_layer, 72,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_output_0_chain,
  NULL, &_Mul_7_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Concat_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Add_1_output_0_output, &_Slice_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Concat_output_0_layer, 46,
  CONCAT_TYPE, 0x0, NULL,
  concat, forward_concat,
  &_Concat_output_0_chain,
  NULL, &_MatMul_output_0_layer, AI_STATIC, 
  .axis = AI_SHAPE_CHANNEL, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_2_output_0_output, &_Mul_5_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_1_output_0_layer, 45,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_1_output_0_chain,
  NULL, &_Concat_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_5_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Sub_1_output_0_output, &_Add_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_5_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_5_output_0_layer, 44,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_5_output_0_chain,
  NULL, &_Add_1_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_3_output_0_output, &_Mul_4_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_output_0_layer, 43,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_output_0_chain,
  NULL, &_Mul_5_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_4_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Sub_2_output_0_output, &_Clip_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_4_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_4_output_0_layer, 42,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_4_output_0_chain,
  NULL, &_Add_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)


AI_STATIC_CONST ai_float _Clip_1_output_0_nl_params_data[] = { -10.0, 10.0 };
AI_ARRAY_OBJ_DECLARE(
    _Clip_1_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _Clip_1_output_0_nl_params_data, _Clip_1_output_0_nl_params_data, 2, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Clip_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Clip_1_output_0_layer, 35,
  NL_TYPE, 0x0, NULL,
  nl, forward_clip,
  &_Clip_1_output_0_chain,
  NULL, &_Mul_4_output_0_layer, AI_STATIC, 
  .nl_params = &_Clip_1_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_1_output_0_scale, &_Mul_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_1_output_0_layer, 32,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_1_output_0_chain,
  NULL, &_Clip_1_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Cast_1_output_0_output, &_Clip_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_3_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_3_output_0_layer, 39,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_3_output_0_chain,
  NULL, &_Mul_1_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)


AI_STATIC_CONST ai_float _Clip_output_0_nl_params_data[] = { -10.0, 10.0 };
AI_ARRAY_OBJ_DECLARE(
    _Clip_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _Clip_output_0_nl_params_data, _Clip_output_0_nl_params_data, 2, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Clip_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Clip_output_0_layer, 31,
  NL_TYPE, 0x0, NULL,
  nl, forward_clip,
  &_Clip_output_0_chain,
  NULL, &_Mul_3_output_0_layer, AI_STATIC, 
  .nl_params = &_Clip_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Cast_output_0_output, &_Mul_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_2_output_0_layer, 36,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_2_output_0_chain,
  NULL, &_Clip_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_output_0_scale, &_Mul_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_output_0_layer, 28,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_output_0_chain,
  NULL, &_Mul_2_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_output_0_output, &c_norm_mean),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_output_0_layer, 27,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_output_0_chain,
  NULL, &_Mul_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_8_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Add_7_output_0_output, &_Mul_18_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_8_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_8_output_0_layer, 143,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_8_output_0_chain,
  NULL, &_Sub_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_7_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_MatMul_8_output_0_output, &_MatMul_9_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_7_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_7_output_0_layer, 141,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_7_output_0_chain,
  NULL, &_Add_8_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_9_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_11_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_9_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_9_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_9_output_0_layer, 140,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_9_output_0_chain,
  NULL, &_Add_7_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_11_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_3_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_3_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_3_output_0_layer, 97,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_3_output_0_chain,
  NULL, &_MatMul_9_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_11_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Clip_3_output_0_output, &_Slice_4_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_11_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_11_output_0_layer, 95,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_11_output_0_chain,
  NULL, &_MatMul_3_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)


AI_STATIC_CONST ai_float _Clip_3_output_0_nl_params_data[] = { 0.0, 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _Clip_3_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _Clip_3_output_0_nl_params_data, _Clip_3_output_0_nl_params_data, 2, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Clip_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_10_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_3_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Clip_3_output_0_layer, 94,
  NL_TYPE, 0x0, NULL,
  nl, forward_clip,
  &_Clip_3_output_0_chain,
  NULL, &_Mul_11_output_0_layer, AI_STATIC, 
  .nl_params = &_Clip_3_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_10_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_5_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_10_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_10_output_0_scale, &_Mul_9_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_10_output_0_layer, 91,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_10_output_0_chain,
  NULL, &_Clip_3_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_5_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Clip_2_output_0_output, &_Constant_47_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_5_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_5_output_0_layer, 89,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_5_output_0_chain,
  NULL, &_Mul_10_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)


AI_STATIC_CONST ai_float _Clip_2_output_0_nl_params_data[] = { 0.0, 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _Clip_2_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _Clip_2_output_0_nl_params_data, _Clip_2_output_0_nl_params_data, 2, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Clip_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Min_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Clip_2_output_0_layer, 87,
  NL_TYPE, 0x0, NULL,
  nl, forward_clip,
  &_Clip_2_output_0_chain,
  NULL, &_Sub_5_output_0_layer, AI_STATIC, 
  .nl_params = &_Clip_2_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Min_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_8_output_0_output, &_Mul_9_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Min_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Min_output_0_layer, 84,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Min_output_0_chain,
  NULL, &_Clip_2_output_0_layer, AI_STATIC, 
  .operation = ai_min_f32, 
  .buffer_operation = ai_min_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_8_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_3_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_8_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_8_output_0_scale, &_Mul_9_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_8_output_0_layer, 81,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_8_output_0_chain,
  NULL, &_Min_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_8_output_0_output, &b_left),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_3_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_3_output_0_layer, 80,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_3_output_0_chain,
  NULL, &_Mul_8_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_9_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_4_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_9_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_9_output_0_scale, &_Mul_9_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_9_output_0_layer, 83,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_9_output_0_chain,
  NULL, &_Sub_3_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_4_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &b_right, &_Slice_8_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_4_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_4_output_0_layer, 82,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_4_output_0_chain,
  NULL, &_Mul_9_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_18_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_16_output_0_output, &jp_gain),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_18_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_18_output_0_layer, 142,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_18_output_0_chain,
  NULL, &_Sub_4_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_9_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Constant_76_output_0_2D, &_Mul_30_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_9_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_9_output_0_layer, 187,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_9_output_0_chain,
  NULL, &_Mul_18_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_30_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_29_output_0_output, &wheel_mask),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_30_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_30_output_0_layer, 183,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_30_output_0_chain,
  NULL, &_Sub_9_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)


AI_STATIC_CONST ai_u8 _Slice_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_output_0_axes_data, _Slice_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_output_0_starts_data[] = { 0 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_output_0_starts_data, _Slice_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_output_0_ends_data[] = { 175 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_output_0_ends_data, _Slice_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_output_0_layer, 5,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_output_0_chain,
  NULL, &_Mul_30_output_0_layer, AI_STATIC, 
  .axes = &_Slice_output_0_axes, 
  .starts = &_Slice_output_0_starts, 
  .ends = &_Slice_output_0_ends, 
)


AI_STATIC_CONST ai_u8 _Slice_1_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_1_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_1_output_0_axes_data, _Slice_1_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_1_output_0_starts_data[] = { 175 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_1_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_1_output_0_starts_data, _Slice_1_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_1_output_0_ends_data[] = { 186 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_1_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_1_output_0_ends_data, _Slice_1_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_1_output_0_layer, 10,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_1_output_0_chain,
  NULL, &_Slice_output_0_layer, AI_STATIC, 
  .axes = &_Slice_1_output_0_axes, 
  .starts = &_Slice_1_output_0_starts, 
  .ends = &_Slice_1_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Constant_22_output_0_2D, &_Cast_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_1_output_0_layer, 38,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_1_output_0_chain,
  NULL, &_Slice_1_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Cast_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Cast_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Cast_output_0_layer, 18,
  CAST_TYPE, 0x0, NULL,
  cast, forward_cast,
  &_Cast_output_0_chain,
  NULL, &_Sub_1_output_0_layer, AI_STATIC, 
  .to_format = AI_ARRAY_FORMAT_FLOAT, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Greater_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_2_output_0_output, &_Constant_12_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Greater_output_0_layer, 17,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Greater_output_0_chain,
  NULL, &_Cast_output_0_layer, AI_STATIC, 
  .operation = ai_greater, 
  .buffer_operation = ai_greater_buffer, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_1_output_0_weights),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_1_output_0_layer, 73,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_1_output_0_chain,
  NULL, &_Greater_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Concat_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 4, &_Slice_2_output_0_output, &_Mul_6_output_0_output, &_Slice_4_output_0_output, &_Slice_5_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Concat_1_output_0_layer, 71,
  CONCAT_TYPE, 0x0, NULL,
  concat, forward_concat,
  &_Concat_1_output_0_chain,
  NULL, &_MatMul_1_output_0_layer, AI_STATIC, 
  .axis = AI_SHAPE_CHANNEL, 
)


AI_STATIC_CONST ai_u8 _Slice_2_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_2_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_2_output_0_axes_data, _Slice_2_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_2_output_0_starts_data[] = { 175 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_2_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_2_output_0_starts_data, _Slice_2_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_2_output_0_ends_data[] = { 176 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_2_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_2_output_0_ends_data, _Slice_2_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_2_output_0_layer, 15,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_2_output_0_chain,
  NULL, &_Concat_1_output_0_layer, AI_STATIC, 
  .axes = &_Slice_2_output_0_axes, 
  .starts = &_Slice_2_output_0_starts, 
  .ends = &_Slice_2_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Constant_23_output_0_2D, &_Cast_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_2_output_0_layer, 41,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_2_output_0_chain,
  NULL, &_Slice_2_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Cast_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Cast_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Cast_1_output_0_layer, 26,
  CAST_TYPE, 0x0, NULL,
  cast, forward_cast,
  &_Cast_1_output_0_chain,
  NULL, &_Sub_2_output_0_layer, AI_STATIC, 
  .to_format = AI_ARRAY_FORMAT_FLOAT, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Greater_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_3_output_0_output, &_Constant_17_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Greater_1_output_0_layer, 25,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Greater_1_output_0_chain,
  NULL, &_Cast_1_output_0_layer, AI_STATIC, 
  .operation = ai_greater, 
  .buffer_operation = ai_greater_buffer, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_6_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_3_output_0_output, &_Cast_2_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_6_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_6_output_0_layer, 70,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_6_output_0_chain,
  NULL, &_Greater_1_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_23_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_22_output_0_output, &_Clip_5_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_23_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_23_output_0_layer, 160,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_23_output_0_chain,
  NULL, &_Mul_6_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_22_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_21_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_22_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_22_output_0_scale, &_Mul_14_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_22_output_0_layer, 159,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_22_output_0_chain,
  NULL, &_Mul_23_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_21_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_20_output_0_output, &_Slice_7_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_21_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_21_output_0_layer, 154,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_21_output_0_chain,
  NULL, &_Mul_22_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_20_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_3_output_0_output, &_Slice_9_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_20_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_20_output_0_layer, 153,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_20_output_0_chain,
  NULL, &_Mul_21_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)


AI_STATIC_CONST ai_u8 _Slice_3_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_3_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_3_output_0_axes_data, _Slice_3_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_3_output_0_starts_data[] = { 176 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_3_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_3_output_0_starts_data, _Slice_3_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_3_output_0_ends_data[] = { 177 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_3_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_3_output_0_ends_data, _Slice_3_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_3_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_3_output_0_layer, 23,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_3_output_0_chain,
  NULL, &_Mul_20_output_0_layer, AI_STATIC, 
  .axes = &_Slice_3_output_0_axes, 
  .starts = &_Slice_3_output_0_starts, 
  .ends = &_Slice_3_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_16_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_13_output_0_output, &_Add_2_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_16_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_16_output_0_layer, 127,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_16_output_0_chain,
  NULL, &_Slice_3_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_13_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_4_output_0_output, &_Cast_3_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_13_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_13_output_0_layer, 102,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_13_output_0_chain,
  NULL, &_Mul_16_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_8_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Constant_74_output_0_2D, &_Mul_26_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_8_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_8_output_0_layer, 175,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_8_output_0_chain,
  NULL, &_Mul_13_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_26_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_25_output_0_output, &_Cast_3_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_26_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_26_output_0_layer, 173,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_26_output_0_chain,
  NULL, &_Sub_8_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_29_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_25_output_0_output, &_Cast_6_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_29_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_29_output_0_layer, 182,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_29_output_0_chain,
  NULL, &_Mul_26_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_25_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Cast_4_output_0_output, &_Cast_5_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_25_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_25_output_0_layer, 172,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_25_output_0_chain,
  NULL, &_Mul_29_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Cast_4_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_3_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Cast_4_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Cast_4_output_0_layer, 168,
  CAST_TYPE, 0x0, NULL,
  cast, forward_cast,
  &_Cast_4_output_0_chain,
  NULL, &_Mul_25_output_0_layer, AI_STATIC, 
  .to_format = AI_ARRAY_FORMAT_FLOAT, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Greater_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_4_output_0_output, &_Constant_72_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_3_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Greater_3_output_0_layer, 167,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Greater_3_output_0_chain,
  NULL, &_Cast_4_output_0_layer, AI_STATIC, 
  .operation = ai_greater, 
  .buffer_operation = ai_greater_buffer, 
)


AI_STATIC_CONST ai_u8 _Slice_4_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_4_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_4_output_0_axes_data, _Slice_4_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_4_output_0_starts_data[] = { 177 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_4_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_4_output_0_starts_data, _Slice_4_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_4_output_0_ends_data[] = { 178 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_4_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_4_output_0_ends_data, _Slice_4_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_4_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_4_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_4_output_0_layer, 51,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_4_output_0_chain,
  NULL, &_Greater_3_output_0_layer, AI_STATIC, 
  .axes = &_Slice_4_output_0_axes, 
  .starts = &_Slice_4_output_0_starts, 
  .ends = &_Slice_4_output_0_ends, 
)


AI_STATIC_CONST ai_u8 _Slice_5_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_5_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_5_output_0_axes_data, _Slice_5_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_5_output_0_starts_data[] = { 178 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_5_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_5_output_0_starts_data, _Slice_5_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_5_output_0_ends_data[] = { 179 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_5_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_5_output_0_ends_data, _Slice_5_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_5_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_5_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_5_output_0_layer, 56,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_5_output_0_chain,
  NULL, &_Slice_4_output_0_layer, AI_STATIC, 
  .axes = &_Slice_5_output_0_axes, 
  .starts = &_Slice_5_output_0_starts, 
  .ends = &_Slice_5_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _MatMul_8_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_6_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_MatMul_8_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_MatMul_8_output_0_weights, &_MatMul_8_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _MatMul_8_output_0_layer, 139,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_MatMul_8_output_0_chain,
  NULL, &_Slice_5_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_u8 _Slice_6_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_6_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_6_output_0_axes_data, _Slice_6_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_6_output_0_starts_data[] = { 175 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_6_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_6_output_0_starts_data, _Slice_6_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_6_output_0_ends_data[] = { 179 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_6_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_6_output_0_ends_data, _Slice_6_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_6_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_6_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_6_output_0_layer, 61,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_6_output_0_chain,
  NULL, &_MatMul_8_output_0_layer, AI_STATIC, 
  .axes = &_Slice_6_output_0_axes, 
  .starts = &_Slice_6_output_0_starts, 
  .ends = &_Slice_6_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Cast_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_2_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Cast_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Cast_2_output_0_layer, 69,
  CAST_TYPE, 0x0, NULL,
  cast, forward_cast,
  &_Cast_2_output_0_chain,
  NULL, &_Slice_6_output_0_layer, AI_STATIC, 
  .to_format = AI_ARRAY_FORMAT_FLOAT, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Greater_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_7_output_0_output, &_Constant_40_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Greater_2_output_0_layer, 68,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Greater_2_output_0_chain,
  NULL, &_Cast_2_output_0_layer, AI_STATIC, 
  .operation = ai_greater, 
  .buffer_operation = ai_greater_buffer, 
)


AI_STATIC_CONST ai_u8 _Slice_7_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_7_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_7_output_0_axes_data, _Slice_7_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_7_output_0_starts_data[] = { 185 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_7_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_7_output_0_starts_data, _Slice_7_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_7_output_0_ends_data[] = { 186 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_7_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_7_output_0_ends_data, _Slice_7_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_7_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_7_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_7_output_0_layer, 66,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_7_output_0_chain,
  NULL, &_Greater_2_output_0_layer, AI_STATIC, 
  .axes = &_Slice_7_output_0_axes, 
  .starts = &_Slice_7_output_0_starts, 
  .ends = &_Slice_7_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Cast_3_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_GreaterOrEqual_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Cast_3_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Cast_3_output_0_layer, 101,
  CAST_TYPE, 0x0, NULL,
  cast, forward_cast,
  &_Cast_3_output_0_chain,
  NULL, &_Slice_7_output_0_layer, AI_STATIC, 
  .to_format = AI_ARRAY_FORMAT_FLOAT, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _GreaterOrEqual_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_8_output_0_output, &_Constant_51_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_GreaterOrEqual_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _GreaterOrEqual_output_0_layer, 100,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_GreaterOrEqual_output_0_chain,
  NULL, &_Cast_3_output_0_layer, AI_STATIC, 
  .operation = ai_greater_or_equal, 
  .buffer_operation = ai_greater_or_equal_buffer, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Cast_6_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_GreaterOrEqual_1_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Cast_6_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Cast_6_output_0_layer, 181,
  CAST_TYPE, 0x0, NULL,
  cast, forward_cast,
  &_Cast_6_output_0_chain,
  NULL, &_GreaterOrEqual_output_0_layer, AI_STATIC, 
  .to_format = AI_ARRAY_FORMAT_FLOAT, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _GreaterOrEqual_1_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_8_output_0_output, &_Constant_75_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_GreaterOrEqual_1_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _GreaterOrEqual_1_output_0_layer, 180,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_GreaterOrEqual_1_output_0_chain,
  NULL, &_Cast_6_output_0_layer, AI_STATIC, 
  .operation = ai_greater_or_equal, 
  .buffer_operation = ai_greater_or_equal_buffer, 
)


AI_STATIC_CONST ai_u8 _Slice_8_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_8_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_8_output_0_axes_data, _Slice_8_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_8_output_0_starts_data[] = { 184 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_8_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_8_output_0_starts_data, _Slice_8_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_8_output_0_ends_data[] = { 185 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_8_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_8_output_0_ends_data, _Slice_8_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_8_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_8_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_8_output_0_layer, 79,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_8_output_0_chain,
  NULL, &_GreaterOrEqual_1_output_0_layer, AI_STATIC, 
  .axes = &_Slice_8_output_0_axes, 
  .starts = &_Slice_8_output_0_starts, 
  .ends = &_Slice_8_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Add_2_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_9_output_0_output, &_Mul_15_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Add_2_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Add_2_output_0_layer, 126,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Add_2_output_0_chain,
  NULL, &_Slice_8_output_0_layer, AI_STATIC, 
  .operation = ai_sum_f32, 
  .buffer_operation = ai_sum_buffer_f32, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Cast_5_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_4_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Cast_5_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Cast_5_output_0_layer, 171,
  CAST_TYPE, 0x0, NULL,
  cast, forward_cast,
  &_Cast_5_output_0_chain,
  NULL, &_Add_2_output_0_layer, AI_STATIC, 
  .to_format = AI_ARRAY_FORMAT_FLOAT, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Greater_4_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_9_output_0_output, &_Constant_73_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Greater_4_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Greater_4_output_0_layer, 170,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Greater_4_output_0_chain,
  NULL, &_Cast_5_output_0_layer, AI_STATIC, 
  .operation = ai_greater, 
  .buffer_operation = ai_greater_buffer, 
)


AI_STATIC_CONST ai_u8 _Slice_9_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_9_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_9_output_0_axes_data, _Slice_9_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_9_output_0_starts_data[] = { 182 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_9_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_9_output_0_starts_data, _Slice_9_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_9_output_0_ends_data[] = { 183 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_9_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_9_output_0_ends_data, _Slice_9_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_9_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_9_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_9_output_0_layer, 107,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_9_output_0_chain,
  NULL, &_Greater_4_output_0_layer, AI_STATIC, 
  .axes = &_Slice_9_output_0_axes, 
  .starts = &_Slice_9_output_0_starts, 
  .ends = &_Slice_9_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_15_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_10_output_0_output, &_Clip_4_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_15_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_15_output_0_layer, 125,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Mul_15_output_0_chain,
  NULL, &_Slice_9_output_0_layer, AI_STATIC, 
  .operation = ai_mul_f32, 
  .buffer_operation = ai_mul_buffer_f32, 
)


AI_STATIC_CONST ai_u8 _Slice_10_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_10_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_10_output_0_axes_data, _Slice_10_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_10_output_0_starts_data[] = { 181 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_10_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_10_output_0_starts_data, _Slice_10_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_10_output_0_ends_data[] = { 182 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_10_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_10_output_0_ends_data, _Slice_10_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_10_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_10_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_10_output_0_layer, 112,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_10_output_0_chain,
  NULL, &_Mul_15_output_0_layer, AI_STATIC, 
  .axes = &_Slice_10_output_0_axes, 
  .starts = &_Slice_10_output_0_starts, 
  .ends = &_Slice_10_output_0_ends, 
)


AI_STATIC_CONST ai_float _Clip_4_output_0_nl_params_data[] = { 0.0, 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _Clip_4_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _Clip_4_output_0_nl_params_data, _Clip_4_output_0_nl_params_data, 2, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Clip_4_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_14_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_4_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Clip_4_output_0_layer, 124,
  NL_TYPE, 0x0, NULL,
  nl, forward_clip,
  &_Clip_4_output_0_chain,
  NULL, &_Slice_10_output_0_layer, AI_STATIC, 
  .nl_params = &_Clip_4_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_14_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_6_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_14_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_14_output_0_scale, &_Mul_14_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_14_output_0_layer, 121,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_14_output_0_chain,
  NULL, &_Clip_4_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_6_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_11_output_0_output, &_Constant_64_output_0_2D),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_6_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_6_output_0_layer, 119,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_6_output_0_chain,
  NULL, &_Mul_14_output_0_layer, AI_STATIC, 
  .operation = ai_sub_f32, 
  .buffer_operation = ai_sub_buffer_f32, 
)


AI_STATIC_CONST ai_float _Clip_5_output_0_nl_params_data[] = { 0.0, 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _Clip_5_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _Clip_5_output_0_nl_params_data, _Clip_5_output_0_nl_params_data, 2, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Clip_5_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_11_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_5_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Clip_5_output_0_layer, 157,
  NL_TYPE, 0x0, NULL,
  nl, forward_clip,
  &_Clip_5_output_0_chain,
  NULL, &_Sub_6_output_0_layer, AI_STATIC, 
  .nl_params = &_Clip_5_output_0_nl_params, 
)


AI_STATIC_CONST ai_u8 _Slice_11_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_11_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_11_output_0_axes_data, _Slice_11_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_11_output_0_starts_data[] = { 183 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_11_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_11_output_0_starts_data, _Slice_11_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_11_output_0_ends_data[] = { 184 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_11_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_11_output_0_ends_data, _Slice_11_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_11_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &obs_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_11_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_11_output_0_layer, 117,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_11_output_0_chain,
  NULL, &_Clip_5_output_0_layer, AI_STATIC, 
  .axes = &_Slice_11_output_0_axes, 
  .starts = &_Slice_11_output_0_starts, 
  .ends = &_Slice_11_output_0_ends, 
)


#if (AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 341916, 1, 1),
    341916, NULL, NULL),
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 5648, 1, 1),
    5648, NULL, NULL),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_FOURMODER_IN_NUM, &obs_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_FOURMODER_OUT_NUM, &action_output),
  &_Slice_11_output_0_layer, 0x11e1cdd6, NULL)

#else

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 341916, 1, 1),
      341916, NULL, NULL)
  ),
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 5648, 1, 1),
      5648, NULL, NULL)
  ),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_FOURMODER_IN_NUM, &obs_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_FOURMODER_OUT_NUM, &action_output),
  &_Slice_11_output_0_layer, 0x11e1cdd6, NULL)

#endif	/*(AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)*/



/******************************************************************************/
AI_DECLARE_STATIC
ai_bool fourmoder_configure_activations(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_activations_map(g_fourmoder_activations_map, 1, params)) {
    /* Updating activations (byte) offsets */
    
    obs_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2116);
    obs_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2116);
    _Slice_11_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Slice_11_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Clip_5_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2860);
    _Clip_5_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2860);
    _Sub_6_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Sub_6_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Mul_14_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Mul_14_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Clip_4_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Clip_4_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Slice_10_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Slice_10_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Mul_15_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Mul_15_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Slice_9_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Slice_9_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Greater_4_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2868);
    _Greater_4_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2868);
    _Cast_5_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2108);
    _Cast_5_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2108);
    _Add_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Add_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Slice_8_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2868);
    _Slice_8_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2868);
    _GreaterOrEqual_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _GreaterOrEqual_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _Cast_6_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2104);
    _Cast_6_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2104);
    _GreaterOrEqual_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _GreaterOrEqual_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _Cast_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2100);
    _Cast_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2100);
    _Slice_7_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _Slice_7_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _Greater_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2876);
    _Greater_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2876);
    _Cast_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2096);
    _Cast_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2096);
    _Slice_6_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2876);
    _Slice_6_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2876);
    _MatMul_8_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2892);
    _MatMul_8_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2892);
    _Slice_5_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2876);
    _Slice_5_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2876);
    _Slice_4_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2880);
    _Slice_4_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2880);
    _Greater_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2884);
    _Greater_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2884);
    _Cast_4_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Cast_4_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Mul_25_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2884);
    _Mul_25_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2884);
    _Mul_29_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2108);
    _Mul_29_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2108);
    _Mul_26_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2104);
    _Mul_26_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2104);
    _Sub_8_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2884);
    _Sub_8_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2884);
    _Mul_13_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Mul_13_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Mul_16_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2100);
    _Mul_16_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2100);
    _Slice_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Slice_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Mul_20_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Mul_20_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Mul_21_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Mul_21_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Mul_22_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _Mul_22_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _Mul_23_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2860);
    _Mul_23_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2860);
    _Mul_6_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Mul_6_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Greater_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2096);
    _Greater_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2096);
    _Cast_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _Cast_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2872);
    _Sub_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Sub_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2864);
    _Slice_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Slice_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Concat_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2084);
    _Concat_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2084);
    _MatMul_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 3404);
    _MatMul_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 3404);
    _Greater_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Greater_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Cast_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2876);
    _Cast_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2876);
    _Sub_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Sub_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2112);
    _Slice_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 3532);
    _Slice_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 3532);
    _Slice_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Slice_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_30_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2116);
    _Mul_30_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2116);
    _Sub_9_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2140);
    _Sub_9_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2140);
    _Mul_18_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2164);
    _Mul_18_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2164);
    _Sub_4_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Sub_4_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Mul_9_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2696);
    _Mul_9_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2696);
    _Sub_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Sub_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Mul_8_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2716);
    _Mul_8_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2716);
    _Min_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Min_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Clip_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2696);
    _Clip_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2696);
    _Sub_5_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Sub_5_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Mul_10_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Mul_10_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2676);
    _Clip_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2840);
    _Clip_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2840);
    _Mul_11_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2820);
    _Mul_11_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2820);
    _MatMul_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 3576);
    _MatMul_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 3576);
    _MatMul_9_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 888);
    _MatMul_9_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 888);
    _Add_7_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 888);
    _Add_7_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 888);
    _Add_8_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 3736);
    _Add_8_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 3736);
    _Sub_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 700);
    _Sub_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 700);
    _Mul_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 4248);
    _Mul_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 4248);
    _Clip_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Clip_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Mul_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Clip_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Clip_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Mul_4_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 4948);
    _Mul_4_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 4948);
    _Add_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Add_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_5_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 4948);
    _Mul_5_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 4948);
    _Add_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Add_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Concat_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 4248);
    _Concat_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 4248);
    _MatMul_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _MatMul_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_7_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1528);
    _Mul_7_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1528);
    _MatMul_5_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2164);
    _MatMul_5_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2164);
    _MatMul_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _MatMul_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_12_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1560);
    _Mul_12_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1560);
    _MatMul_6_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _MatMul_6_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _MatMul_4_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _MatMul_4_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_17_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1432);
    _Mul_17_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1432);
    _MatMul_7_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1464);
    _MatMul_7_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1464);
    _base_l0_Gemm_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 4992);
    _base_l0_Gemm_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 4992);
    _Add_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 4248);
    _Add_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 4248);
    _Add_4_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2164);
    _Add_4_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2164);
    _Add_5_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _Add_5_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2888);
    _elu_Elu_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _elu_Elu_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_19_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 2164);
    _Mul_19_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 2164);
    _base_l2_Gemm_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _base_l2_Gemm_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _elu_1_Elu_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1656);
    _elu_1_Elu_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1656);
    _base_l4_Gemm_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _base_l4_Gemm_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Concat_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 3576);
    _Concat_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 3576);
    _stand_l0_Gemm_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _stand_l0_Gemm_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _elu_2_Elu_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 256);
    _elu_2_Elu_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 256);
    _stand_l2_Gemm_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _stand_l2_Gemm_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Max_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _Max_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _Min_2_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Min_2_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Mul_32_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _Mul_32_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _Max_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Max_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Min_1_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Min_1_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Mul_28_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Mul_28_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Sub_7_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 72);
    _Sub_7_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 72);
    _Mul_24_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Mul_24_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Add_9_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 72);
    _Add_9_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 72);
    _Mul_27_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Mul_27_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Add_10_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 72);
    _Add_10_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 72);
    _Mul_31_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Mul_31_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Add_11_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Add_11_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Mul_34_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Mul_34_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 0);
    _Mul_33_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Mul_33_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 1400);
    _Clip_6_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _Clip_6_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _Concat_3_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 724);
    _Concat_3_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 724);
    _normh_l0_Gemm_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _normh_l0_Gemm_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _elu_3_Elu_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 280);
    _elu_3_Elu_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 280);
    _normh_l2_Gemm_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _normh_l2_Gemm_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 24);
    _Mul_35_output_0_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 48);
    _Mul_35_output_0_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 48);
    action_output_array.data = AI_PTR(g_fourmoder_activations_map[0] + 24);
    action_output_array.data_start = AI_PTR(g_fourmoder_activations_map[0] + 24);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_ACTIVATIONS);
  return false;
}




/******************************************************************************/
AI_DECLARE_STATIC
ai_bool fourmoder_configure_weights(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_weights_map(g_fourmoder_weights_map, 1, params)) {
    /* Updating weights (byte) offsets */
    
    _Constant_12_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_12_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 0);
    _Constant_12_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 0);
    _Constant_17_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_17_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 4);
    _Constant_17_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 4);
    _Constant_22_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_22_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 8);
    _Constant_22_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 8);
    _Constant_23_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_23_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 12);
    _Constant_23_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 12);
    _Constant_40_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_40_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 16);
    _Constant_40_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 16);
    _Constant_47_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_47_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 20);
    _Constant_47_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 20);
    _Constant_51_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_51_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 24);
    _Constant_51_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 24);
    _Constant_64_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_64_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 28);
    _Constant_64_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 28);
    _Constant_72_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_72_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 32);
    _Constant_72_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 32);
    _Constant_73_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_73_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 36);
    _Constant_73_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 36);
    _Constant_74_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_74_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 40);
    _Constant_74_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 40);
    _Constant_75_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_75_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 44);
    _Constant_75_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 44);
    _Constant_76_output_0_2D_array.format |= AI_FMT_FLAG_CONST;
    _Constant_76_output_0_2D_array.data = AI_PTR(g_fourmoder_weights_map[0] + 48);
    _Constant_76_output_0_2D_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 48);
    _Mul_14_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_14_output_0_scale_array.data = AI_PTR(g_fourmoder_weights_map[0] + 52);
    _Mul_14_output_0_scale_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 52);
    _Mul_14_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _Mul_14_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 56);
    _Mul_14_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 56);
    _MatMul_8_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_8_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 60);
    _MatMul_8_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 60);
    _MatMul_8_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_8_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 2108);
    _MatMul_8_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 2108);
    _Mul_22_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_22_output_0_scale_array.data = AI_PTR(g_fourmoder_weights_map[0] + 2620);
    _Mul_22_output_0_scale_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 2620);
    _MatMul_1_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_1_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 2624);
    _MatMul_1_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 2624);
    onnxMin_386_array.format |= AI_FMT_FLAG_CONST;
    onnxMin_386_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3136);
    onnxMin_386_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3136);
    onnxMax_385_array.format |= AI_FMT_FLAG_CONST;
    onnxMax_385_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3140);
    onnxMax_385_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3140);
    wheel_mask_array.format |= AI_FMT_FLAG_CONST;
    wheel_mask_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3144);
    wheel_mask_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3144);
    onnxMin_381_array.format |= AI_FMT_FLAG_CONST;
    onnxMin_381_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3168);
    onnxMin_381_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3168);
    onnxMax_380_array.format |= AI_FMT_FLAG_CONST;
    onnxMax_380_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3192);
    onnxMax_380_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3192);
    jp_gain_array.format |= AI_FMT_FLAG_CONST;
    jp_gain_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3216);
    jp_gain_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3216);
    b_right_array.format |= AI_FMT_FLAG_CONST;
    b_right_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3728);
    b_right_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3728);
    _Mul_9_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_9_output_0_scale_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3748);
    _Mul_9_output_0_scale_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3748);
    _Mul_9_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _Mul_9_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3768);
    _Mul_9_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3768);
    b_left_array.format |= AI_FMT_FLAG_CONST;
    b_left_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3788);
    b_left_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3788);
    _Mul_8_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_8_output_0_scale_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3808);
    _Mul_8_output_0_scale_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3808);
    _Mul_10_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_10_output_0_scale_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3828);
    _Mul_10_output_0_scale_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3828);
    _MatMul_3_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_3_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 3848);
    _MatMul_3_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 3848);
    _MatMul_9_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_9_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 4648);
    _MatMul_9_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 4648);
    c_norm_mean_array.format |= AI_FMT_FLAG_CONST;
    c_norm_mean_array.data = AI_PTR(g_fourmoder_weights_map[0] + 7208);
    c_norm_mean_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 7208);
    _Mul_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_output_0_scale_array.data = AI_PTR(g_fourmoder_weights_map[0] + 7908);
    _Mul_output_0_scale_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 7908);
    _Mul_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _Mul_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 8608);
    _Mul_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 8608);
    _Mul_1_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_1_output_0_scale_array.data = AI_PTR(g_fourmoder_weights_map[0] + 9308);
    _Mul_1_output_0_scale_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 9308);
    _MatMul_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 10008);
    _MatMul_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 10008);
    _MatMul_5_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_5_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 33816);
    _MatMul_5_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 33816);
    _MatMul_2_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_2_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 50200);
    _MatMul_2_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 50200);
    _MatMul_6_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_6_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 79960);
    _MatMul_6_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 79960);
    _MatMul_4_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_4_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 100440);
    _MatMul_4_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 100440);
    _MatMul_7_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _MatMul_7_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 106392);
    _MatMul_7_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 106392);
    _base_l0_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _base_l0_Gemm_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 110488);
    _base_l0_Gemm_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 110488);
    _base_l0_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _base_l0_Gemm_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 205720);
    _base_l0_Gemm_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 205720);
    _base_l2_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _base_l2_Gemm_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 206232);
    _base_l2_Gemm_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 206232);
    _base_l2_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _base_l2_Gemm_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 239000);
    _base_l2_Gemm_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 239000);
    _base_l4_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _base_l4_Gemm_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 239256);
    _base_l4_Gemm_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 239256);
    _base_l4_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _base_l4_Gemm_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 240792);
    _base_l4_Gemm_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 240792);
    _stand_l0_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _stand_l0_Gemm_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 240816);
    _stand_l0_Gemm_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 240816);
    _stand_l0_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _stand_l0_Gemm_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 289968);
    _stand_l0_Gemm_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 289968);
    _stand_l2_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _stand_l2_Gemm_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 290224);
    _stand_l2_Gemm_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 290224);
    _stand_l2_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _stand_l2_Gemm_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 291760);
    _stand_l2_Gemm_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 291760);
    _Mul_33_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_33_output_0_scale_array.data = AI_PTR(g_fourmoder_weights_map[0] + 291784);
    _Mul_33_output_0_scale_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 291784);
    _normh_l0_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _normh_l0_Gemm_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 292484);
    _normh_l0_Gemm_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 292484);
    _normh_l0_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _normh_l0_Gemm_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 340100);
    _normh_l0_Gemm_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 340100);
    _normh_l2_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _normh_l2_Gemm_output_0_weights_array.data = AI_PTR(g_fourmoder_weights_map[0] + 340356);
    _normh_l2_Gemm_output_0_weights_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 340356);
    _normh_l2_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _normh_l2_Gemm_output_0_bias_array.data = AI_PTR(g_fourmoder_weights_map[0] + 341892);
    _normh_l2_Gemm_output_0_bias_array.data_start = AI_PTR(g_fourmoder_weights_map[0] + 341892);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_WEIGHTS);
  return false;
}


/**  PUBLIC APIs SECTION  *****************************************************/



AI_DEPRECATED
AI_API_ENTRY
ai_bool ai_fourmoder_get_info(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_FOURMODER_MODEL_NAME,
      .model_signature   = AI_FOURMODER_MODEL_SIGNATURE,
      .model_datetime    = AI_TOOLS_DATE_TIME,
      
      .compile_datetime  = AI_TOOLS_COMPILE_TIME,
      
      .runtime_revision  = ai_platform_runtime_get_revision(),
      .runtime_version   = ai_platform_runtime_get_version(),

      .tool_revision     = AI_TOOLS_REVISION_ID,
      .tool_version      = {AI_TOOLS_VERSION_MAJOR, AI_TOOLS_VERSION_MINOR,
                            AI_TOOLS_VERSION_MICRO, 0x0},
      .tool_api_version  = AI_STRUCT_INIT,

      .api_version            = ai_platform_api_get_version(),
      .interface_api_version  = ai_platform_interface_api_get_version(),
      
      .n_macc            = 91616,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .params            = AI_STRUCT_INIT,
      .activations       = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0x11e1cdd6,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}



AI_API_ENTRY
ai_bool ai_fourmoder_get_report(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_FOURMODER_MODEL_NAME,
      .model_signature   = AI_FOURMODER_MODEL_SIGNATURE,
      .model_datetime    = AI_TOOLS_DATE_TIME,
      
      .compile_datetime  = AI_TOOLS_COMPILE_TIME,
      
      .runtime_revision  = ai_platform_runtime_get_revision(),
      .runtime_version   = ai_platform_runtime_get_version(),

      .tool_revision     = AI_TOOLS_REVISION_ID,
      .tool_version      = {AI_TOOLS_VERSION_MAJOR, AI_TOOLS_VERSION_MINOR,
                            AI_TOOLS_VERSION_MICRO, 0x0},
      .tool_api_version  = AI_STRUCT_INIT,

      .api_version            = ai_platform_api_get_version(),
      .interface_api_version  = ai_platform_interface_api_get_version(),
      
      .n_macc            = 91616,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .map_signature     = AI_MAGIC_SIGNATURE,
      .map_weights       = AI_STRUCT_INIT,
      .map_activations   = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0x11e1cdd6,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}


AI_API_ENTRY
ai_error ai_fourmoder_get_error(ai_handle network)
{
  return ai_platform_network_get_error(network);
}


AI_API_ENTRY
ai_error ai_fourmoder_create(
  ai_handle* network, const ai_buffer* network_config)
{
  return ai_platform_network_create(
    network, network_config, 
    AI_CONTEXT_OBJ(&AI_NET_OBJ_INSTANCE),
    AI_TOOLS_API_VERSION_MAJOR, AI_TOOLS_API_VERSION_MINOR, AI_TOOLS_API_VERSION_MICRO);
}


AI_API_ENTRY
ai_error ai_fourmoder_create_and_init(
  ai_handle* network, const ai_handle activations[], const ai_handle weights[])
{
  ai_error err;
  ai_network_params params;

  err = ai_fourmoder_create(network, AI_FOURMODER_DATA_CONFIG);
  if (err.type != AI_ERROR_NONE) {
    return err;
  }
  
  if (ai_fourmoder_data_params_get(&params) != true) {
    err = ai_fourmoder_get_error(*network);
    return err;
  }
#if defined(AI_FOURMODER_DATA_ACTIVATIONS_COUNT)
  /* set the addresses of the activations buffers */
  for (ai_u16 idx=0; activations && idx<params.map_activations.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_activations, idx, activations[idx]);
  }
#endif
#if defined(AI_FOURMODER_DATA_WEIGHTS_COUNT)
  /* set the addresses of the weight buffers */
  for (ai_u16 idx=0; weights && idx<params.map_weights.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_weights, idx, weights[idx]);
  }
#endif
  if (ai_fourmoder_init(*network, &params) != true) {
    err = ai_fourmoder_get_error(*network);
  }
  return err;
}


AI_API_ENTRY
ai_buffer* ai_fourmoder_inputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_inputs_get(network, n_buffer);
}


AI_API_ENTRY
ai_buffer* ai_fourmoder_outputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_outputs_get(network, n_buffer);
}


AI_API_ENTRY
ai_handle ai_fourmoder_destroy(ai_handle network)
{
  return ai_platform_network_destroy(network);
}


AI_API_ENTRY
ai_bool ai_fourmoder_init(
  ai_handle network, const ai_network_params* params)
{
  ai_network* net_ctx = AI_NETWORK_OBJ(ai_platform_network_init(network, params));
  ai_bool ok = true;

  if (!net_ctx) return false;
  ok &= fourmoder_configure_weights(net_ctx, params);
  ok &= fourmoder_configure_activations(net_ctx, params);

  ok &= ai_platform_network_post_init(network);

  return ok;
}


AI_API_ENTRY
ai_i32 ai_fourmoder_run(
  ai_handle network, const ai_buffer* input, ai_buffer* output)
{
  return ai_platform_network_process(network, input, output);
}


AI_API_ENTRY
ai_i32 ai_fourmoder_forward(ai_handle network, const ai_buffer* input)
{
  return ai_platform_network_process(network, input, NULL);
}



#undef AI_FOURMODER_MODEL_SIGNATURE
#undef AI_NET_OBJ_INSTANCE
#undef AI_TOOLS_DATE_TIME
#undef AI_TOOLS_COMPILE_TIME

