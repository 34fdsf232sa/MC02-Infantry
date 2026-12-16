/**
  ******************************************************************************
  * @file    full_actor.c
  * @author  AST Embedded Analytics Research Platform
  * @date    2026-12-11T20:48:44+0800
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


#include "full_actor.h"
#include "full_actor_data.h"

#include "ai_platform.h"
#include "ai_platform_interface.h"
#include "ai_math_helpers.h"

#include "core_common.h"
#include "core_convert.h"

#include "layers.h"



#undef AI_NET_OBJ_INSTANCE
#define AI_NET_OBJ_INSTANCE g_full_actor
 
#undef AI_FULL_ACTOR_MODEL_SIGNATURE
#define AI_FULL_ACTOR_MODEL_SIGNATURE     "0x633b3d4acb3c70953c9707e6d041b042"

#ifndef AI_TOOLS_REVISION_ID
#define AI_TOOLS_REVISION_ID     ""
#endif

#undef AI_TOOLS_DATE_TIME
#define AI_TOOLS_DATE_TIME   "2026-12-11T20:48:44+0800"

#undef AI_TOOLS_COMPILE_TIME
#define AI_TOOLS_COMPILE_TIME    __DATE__ " " __TIME__

#undef AI_FULL_ACTOR_N_BATCHES
#define AI_FULL_ACTOR_N_BATCHES         (1)

static ai_ptr g_full_actor_activations_map[1] = AI_C_ARRAY_INIT;
static ai_ptr g_full_actor_weights_map[1] = AI_C_ARRAY_INIT;



/**  Array declarations section  **********************************************/
/* Array#0 */
AI_ARRAY_OBJ_DECLARE(
  obs_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 145, AI_STATIC)

/* Array#1 */
AI_ARRAY_OBJ_DECLARE(
  _Sub_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 145, AI_STATIC)

/* Array#2 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 145, AI_STATIC)

/* Array#3 */
AI_ARRAY_OBJ_DECLARE(
  _Clip_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 145, AI_STATIC)

/* Array#4 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 256, AI_STATIC)

/* Array#5 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_1_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 256, AI_STATIC)

/* Array#6 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#7 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_3_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#8 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#9 */
AI_ARRAY_OBJ_DECLARE(
  _Slice_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 29, AI_STATIC)

/* Array#10 */
AI_ARRAY_OBJ_DECLARE(
  _Concat_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 61, AI_STATIC)

/* Array#11 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 512, AI_STATIC)

/* Array#12 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_1_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 512, AI_STATIC)

/* Array#13 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 256, AI_STATIC)

/* Array#14 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_3_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 256, AI_STATIC)

/* Array#15 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#16 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_5_Elu_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#17 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_6_Gemm_output_0_output_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/* Array#18 */
AI_ARRAY_OBJ_DECLARE(
  action_output_array, AI_ARRAY_FORMAT_FLOAT|AI_FMT_FLAG_IS_IO,
  NULL, NULL, 6, AI_STATIC)

/* Array#19 */
AI_ARRAY_OBJ_DECLARE(
  obs_mean_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 145, AI_STATIC)

/* Array#20 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_output_0_scale_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 145, AI_STATIC)

/* Array#21 */
AI_ARRAY_OBJ_DECLARE(
  _Mul_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 145, AI_STATIC)

/* Array#22 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_LUT8_FLOAT,
  NULL, NULL, 37120, AI_STATIC)

/* Array#23 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 256, AI_STATIC)

/* Array#24 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_LUT8_FLOAT,
  NULL, NULL, 32768, AI_STATIC)

/* Array#25 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#26 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 4096, AI_STATIC)

/* Array#27 */
AI_ARRAY_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 32, AI_STATIC)

/* Array#28 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_LUT8_FLOAT,
  NULL, NULL, 31232, AI_STATIC)

/* Array#29 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 512, AI_STATIC)

/* Array#30 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_LUT8_FLOAT,
  NULL, NULL, 131072, AI_STATIC)

/* Array#31 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 256, AI_STATIC)

/* Array#32 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_LUT8_FLOAT,
  NULL, NULL, 32768, AI_STATIC)

/* Array#33 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 128, AI_STATIC)

/* Array#34 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_6_Gemm_output_0_weights_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 768, AI_STATIC)

/* Array#35 */
AI_ARRAY_OBJ_DECLARE(
  _actor_actor_6_Gemm_output_0_bias_array, AI_ARRAY_FORMAT_FLOAT,
  NULL, NULL, 6, AI_STATIC)

/**  Tensor declarations section  *********************************************/
/* Tensor #0 */
AI_TENSOR_OBJ_DECLARE(
  _Clip_output_0_output, AI_STATIC,
  0, 0x0,
  AI_SHAPE_INIT(4, 1, 145, 1, 1), AI_STRIDE_INIT(4, 4, 4, 580, 580),
  1, &_Clip_output_0_output_array, NULL)

/* Tensor #1 */
AI_TENSOR_OBJ_DECLARE(
  _Concat_output_0_output, AI_STATIC,
  1, 0x0,
  AI_SHAPE_INIT(4, 1, 61, 1, 1), AI_STRIDE_INIT(4, 4, 4, 244, 244),
  1, &_Concat_output_0_output_array, NULL)

/* Tensor #2 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_output_0_bias, AI_STATIC,
  2, 0x0,
  AI_SHAPE_INIT(4, 1, 145, 1, 1), AI_STRIDE_INIT(4, 4, 4, 580, 580),
  1, &_Mul_output_0_bias_array, NULL)

/* Tensor #3 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_output_0_output, AI_STATIC,
  3, 0x0,
  AI_SHAPE_INIT(4, 1, 145, 1, 1), AI_STRIDE_INIT(4, 4, 4, 580, 580),
  1, &_Mul_output_0_output_array, NULL)

/* Tensor #4 */
AI_TENSOR_OBJ_DECLARE(
  _Mul_output_0_scale, AI_STATIC,
  4, 0x0,
  AI_SHAPE_INIT(4, 1, 145, 1, 1), AI_STRIDE_INIT(4, 4, 4, 580, 580),
  1, &_Mul_output_0_scale_array, NULL)

/* Tensor #5 */
AI_TENSOR_OBJ_DECLARE(
  _Slice_output_0_output, AI_STATIC,
  5, 0x0,
  AI_SHAPE_INIT(4, 1, 29, 1, 1), AI_STRIDE_INIT(4, 4, 4, 116, 116),
  1, &_Slice_output_0_output_array, NULL)

/* Tensor #6 */
AI_TENSOR_OBJ_DECLARE(
  _Sub_output_0_output, AI_STATIC,
  6, 0x0,
  AI_SHAPE_INIT(4, 1, 145, 1, 1), AI_STRIDE_INIT(4, 4, 4, 580, 580),
  1, &_Sub_output_0_output_array, NULL)

/* Tensor #7 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_bias, AI_STATIC,
  7, 0x0,
  AI_SHAPE_INIT(4, 1, 512, 1, 1), AI_STRIDE_INIT(4, 4, 4, 2048, 2048),
  1, &_actor_actor_0_Gemm_output_0_bias_array, NULL)

/* Tensor #8 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_output, AI_STATIC,
  8, 0x0,
  AI_SHAPE_INIT(4, 1, 512, 1, 1), AI_STRIDE_INIT(4, 4, 4, 2048, 2048),
  1, &_actor_actor_0_Gemm_output_0_output_array, NULL)

/* Tensor #9 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_weights, AI_STATIC,
  9, 0x0,
  AI_SHAPE_INIT(4, 61, 512, 1, 1), AI_STRIDE_INIT(4, 1, 61, 31232, 31232),
  1, &_actor_actor_0_Gemm_output_0_weights_array, NULL)

/* Tensor #10 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_1_Elu_output_0_output, AI_STATIC,
  10, 0x0,
  AI_SHAPE_INIT(4, 1, 512, 1, 1), AI_STRIDE_INIT(4, 4, 4, 2048, 2048),
  1, &_actor_actor_1_Elu_output_0_output_array, NULL)

/* Tensor #11 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_bias, AI_STATIC,
  11, 0x0,
  AI_SHAPE_INIT(4, 1, 256, 1, 1), AI_STRIDE_INIT(4, 4, 4, 1024, 1024),
  1, &_actor_actor_2_Gemm_output_0_bias_array, NULL)

/* Tensor #12 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_output, AI_STATIC,
  12, 0x0,
  AI_SHAPE_INIT(4, 1, 256, 1, 1), AI_STRIDE_INIT(4, 4, 4, 1024, 1024),
  1, &_actor_actor_2_Gemm_output_0_output_array, NULL)

/* Tensor #13 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_weights, AI_STATIC,
  13, 0x0,
  AI_SHAPE_INIT(4, 512, 256, 1, 1), AI_STRIDE_INIT(4, 1, 512, 131072, 131072),
  1, &_actor_actor_2_Gemm_output_0_weights_array, NULL)

/* Tensor #14 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_3_Elu_output_0_output, AI_STATIC,
  14, 0x0,
  AI_SHAPE_INIT(4, 1, 256, 1, 1), AI_STRIDE_INIT(4, 4, 4, 1024, 1024),
  1, &_actor_actor_3_Elu_output_0_output_array, NULL)

/* Tensor #15 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_bias, AI_STATIC,
  15, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_actor_actor_4_Gemm_output_0_bias_array, NULL)

/* Tensor #16 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_output, AI_STATIC,
  16, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_actor_actor_4_Gemm_output_0_output_array, NULL)

/* Tensor #17 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_weights, AI_STATIC,
  17, 0x0,
  AI_SHAPE_INIT(4, 256, 128, 1, 1), AI_STRIDE_INIT(4, 1, 256, 32768, 32768),
  1, &_actor_actor_4_Gemm_output_0_weights_array, NULL)

/* Tensor #18 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_5_Elu_output_0_output, AI_STATIC,
  18, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_actor_actor_5_Elu_output_0_output_array, NULL)

/* Tensor #19 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_6_Gemm_output_0_bias, AI_STATIC,
  19, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_actor_actor_6_Gemm_output_0_bias_array, NULL)

/* Tensor #20 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_6_Gemm_output_0_output, AI_STATIC,
  20, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &_actor_actor_6_Gemm_output_0_output_array, NULL)

/* Tensor #21 */
AI_TENSOR_OBJ_DECLARE(
  _actor_actor_6_Gemm_output_0_weights, AI_STATIC,
  21, 0x0,
  AI_SHAPE_INIT(4, 128, 6, 1, 1), AI_STRIDE_INIT(4, 4, 512, 3072, 3072),
  1, &_actor_actor_6_Gemm_output_0_weights_array, NULL)

/* Tensor #22 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_bias, AI_STATIC,
  22, 0x0,
  AI_SHAPE_INIT(4, 1, 256, 1, 1), AI_STRIDE_INIT(4, 4, 4, 1024, 1024),
  1, &_encoder_encoder_0_Gemm_output_0_bias_array, NULL)

/* Tensor #23 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_output, AI_STATIC,
  23, 0x0,
  AI_SHAPE_INIT(4, 1, 256, 1, 1), AI_STRIDE_INIT(4, 4, 4, 1024, 1024),
  1, &_encoder_encoder_0_Gemm_output_0_output_array, NULL)

/* Tensor #24 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_weights, AI_STATIC,
  24, 0x0,
  AI_SHAPE_INIT(4, 145, 256, 1, 1), AI_STRIDE_INIT(4, 1, 145, 37120, 37120),
  1, &_encoder_encoder_0_Gemm_output_0_weights_array, NULL)

/* Tensor #25 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_1_Elu_output_0_output, AI_STATIC,
  25, 0x0,
  AI_SHAPE_INIT(4, 1, 256, 1, 1), AI_STRIDE_INIT(4, 4, 4, 1024, 1024),
  1, &_encoder_encoder_1_Elu_output_0_output_array, NULL)

/* Tensor #26 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_bias, AI_STATIC,
  26, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_encoder_encoder_2_Gemm_output_0_bias_array, NULL)

/* Tensor #27 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_output, AI_STATIC,
  27, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_encoder_encoder_2_Gemm_output_0_output_array, NULL)

/* Tensor #28 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_weights, AI_STATIC,
  28, 0x0,
  AI_SHAPE_INIT(4, 256, 128, 1, 1), AI_STRIDE_INIT(4, 1, 256, 32768, 32768),
  1, &_encoder_encoder_2_Gemm_output_0_weights_array, NULL)

/* Tensor #29 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_3_Elu_output_0_output, AI_STATIC,
  29, 0x0,
  AI_SHAPE_INIT(4, 1, 128, 1, 1), AI_STRIDE_INIT(4, 4, 4, 512, 512),
  1, &_encoder_encoder_3_Elu_output_0_output_array, NULL)

/* Tensor #30 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_bias, AI_STATIC,
  30, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_encoder_encoder_4_Gemm_output_0_bias_array, NULL)

/* Tensor #31 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_output, AI_STATIC,
  31, 0x0,
  AI_SHAPE_INIT(4, 1, 32, 1, 1), AI_STRIDE_INIT(4, 4, 4, 128, 128),
  1, &_encoder_encoder_4_Gemm_output_0_output_array, NULL)

/* Tensor #32 */
AI_TENSOR_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_weights, AI_STATIC,
  32, 0x0,
  AI_SHAPE_INIT(4, 128, 32, 1, 1), AI_STRIDE_INIT(4, 4, 512, 16384, 16384),
  1, &_encoder_encoder_4_Gemm_output_0_weights_array, NULL)

/* Tensor #33 */
AI_TENSOR_OBJ_DECLARE(
  action_output, AI_STATIC,
  33, 0x0,
  AI_SHAPE_INIT(4, 1, 6, 1, 1), AI_STRIDE_INIT(4, 4, 4, 24, 24),
  1, &action_output_array, NULL)

/* Tensor #34 */
AI_TENSOR_OBJ_DECLARE(
  obs_mean, AI_STATIC,
  34, 0x0,
  AI_SHAPE_INIT(4, 1, 145, 1, 1), AI_STRIDE_INIT(4, 4, 4, 580, 580),
  1, &obs_mean_array, NULL)

/* Tensor #35 */
AI_TENSOR_OBJ_DECLARE(
  obs_output, AI_STATIC,
  35, 0x0,
  AI_SHAPE_INIT(4, 1, 145, 1, 1), AI_STRIDE_INIT(4, 4, 4, 580, 580),
  1, &obs_output_array, NULL)



/**  Layer declarations section  **********************************************/


AI_TENSOR_CHAIN_OBJ_DECLARE(
  action_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_6_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &action_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  action_layer, 24,
  NL_TYPE, 0x0, NULL,
  nl, forward_tanh,
  &action_chain,
  NULL, &action_layer, AI_STATIC, 
  .nl_params = NULL, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_6_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_5_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_6_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_actor_actor_6_Gemm_output_0_weights, &_actor_actor_6_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _actor_actor_6_Gemm_output_0_layer, 23,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_actor_actor_6_Gemm_output_0_chain,
  NULL, &action_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _actor_actor_5_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _actor_actor_5_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _actor_actor_5_Elu_output_0_nl_params_data, _actor_actor_5_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_5_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_5_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _actor_actor_5_Elu_output_0_layer, 22,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_actor_actor_5_Elu_output_0_chain,
  NULL, &_actor_actor_6_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_actor_actor_5_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_actor_actor_4_Gemm_output_0_weights, &_actor_actor_4_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _actor_actor_4_Gemm_output_0_layer, 21,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_actor_actor_4_Gemm_output_0_chain,
  NULL, &_actor_actor_5_Elu_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _actor_actor_3_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _actor_actor_3_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _actor_actor_3_Elu_output_0_nl_params_data, _actor_actor_3_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_3_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _actor_actor_3_Elu_output_0_layer, 20,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_actor_actor_3_Elu_output_0_chain,
  NULL, &_actor_actor_4_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_actor_actor_3_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_actor_actor_2_Gemm_output_0_weights, &_actor_actor_2_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _actor_actor_2_Gemm_output_0_layer, 19,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_actor_actor_2_Gemm_output_0_chain,
  NULL, &_actor_actor_3_Elu_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _actor_actor_1_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _actor_actor_1_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _actor_actor_1_Elu_output_0_nl_params_data, _actor_actor_1_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_1_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _actor_actor_1_Elu_output_0_layer, 18,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_actor_actor_1_Elu_output_0_chain,
  NULL, &_actor_actor_2_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_actor_actor_1_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_actor_actor_0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_actor_actor_0_Gemm_output_0_weights, &_actor_actor_0_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _actor_actor_0_Gemm_output_0_layer, 17,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_actor_actor_0_Gemm_output_0_chain,
  NULL, &_actor_actor_1_Elu_output_0_layer, AI_STATIC, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Concat_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Slice_output_0_output, &_encoder_encoder_4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Concat_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Concat_output_0_layer, 16,
  CONCAT_TYPE, 0x0, NULL,
  concat, forward_concat,
  &_Concat_output_0_chain,
  NULL, &_actor_actor_0_Gemm_output_0_layer, AI_STATIC, 
  .axis = AI_SHAPE_CHANNEL, 
)


AI_STATIC_CONST ai_u8 _Slice_output_0_axes_data[] = { 2 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_axes, AI_ARRAY_FORMAT_U8,
    _Slice_output_0_axes_data, _Slice_output_0_axes_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_output_0_starts_data[] = { 116 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_starts, AI_ARRAY_FORMAT_S16,
    _Slice_output_0_starts_data, _Slice_output_0_starts_data, 1, AI_STATIC_CONST)

AI_STATIC_CONST ai_i16 _Slice_output_0_ends_data[] = { 145 };
AI_ARRAY_OBJ_DECLARE(
    _Slice_output_0_ends, AI_ARRAY_FORMAT_S16,
    _Slice_output_0_ends_data, _Slice_output_0_ends_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Slice_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Slice_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Slice_output_0_layer, 10,
  SLICE_TYPE, 0x0, NULL,
  slice, forward_slice,
  &_Slice_output_0_chain,
  NULL, &_Concat_output_0_layer, AI_STATIC, 
  .axes = &_Slice_output_0_axes, 
  .starts = &_Slice_output_0_starts, 
  .ends = &_Slice_output_0_ends, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_4_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_encoder_encoder_4_Gemm_output_0_weights, &_encoder_encoder_4_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_4_Gemm_output_0_layer, 15,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_encoder_encoder_4_Gemm_output_0_chain,
  NULL, &_Slice_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _encoder_encoder_3_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _encoder_encoder_3_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _encoder_encoder_3_Elu_output_0_nl_params_data, _encoder_encoder_3_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_3_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_3_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_3_Elu_output_0_layer, 14,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_encoder_encoder_3_Elu_output_0_chain,
  NULL, &_encoder_encoder_4_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_encoder_encoder_3_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_2_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_encoder_encoder_2_Gemm_output_0_weights, &_encoder_encoder_2_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_2_Gemm_output_0_layer, 13,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_encoder_encoder_2_Gemm_output_0_chain,
  NULL, &_encoder_encoder_3_Elu_output_0_layer, AI_STATIC, 
)


AI_STATIC_CONST ai_float _encoder_encoder_1_Elu_output_0_nl_params_data[] = { 1.0 };
AI_ARRAY_OBJ_DECLARE(
    _encoder_encoder_1_Elu_output_0_nl_params, AI_ARRAY_FORMAT_FLOAT,
    _encoder_encoder_1_Elu_output_0_nl_params_data, _encoder_encoder_1_Elu_output_0_nl_params_data, 1, AI_STATIC_CONST)
AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_1_Elu_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_1_Elu_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_1_Elu_output_0_layer, 12,
  NL_TYPE, 0x0, NULL,
  nl, forward_elu,
  &_encoder_encoder_1_Elu_output_0_chain,
  NULL, &_encoder_encoder_2_Gemm_output_0_layer, AI_STATIC, 
  .nl_params = &_encoder_encoder_1_Elu_output_0_nl_params, 
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Clip_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_encoder_encoder_0_Gemm_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_encoder_encoder_0_Gemm_output_0_weights, &_encoder_encoder_0_Gemm_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _encoder_encoder_0_Gemm_output_0_layer, 11,
  DENSE_TYPE, 0x0, NULL,
  dense, forward_dense,
  &_encoder_encoder_0_Gemm_output_0_chain,
  NULL, &_encoder_encoder_1_Elu_output_0_layer, AI_STATIC, 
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
  _Clip_output_0_layer, 5,
  NL_TYPE, 0x0, NULL,
  nl, forward_clip,
  &_Clip_output_0_chain,
  NULL, &_encoder_encoder_0_Gemm_output_0_layer, AI_STATIC,
  .nl_params = &_Clip_output_0_nl_params,
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Mul_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Mul_output_0_output),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &_Mul_output_0_scale, &_Mul_output_0_bias),
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Mul_output_0_layer, 2,
  BN_TYPE, 0x0, NULL,
  bn, forward_bn,
  &_Mul_output_0_chain,
  NULL, &_Clip_output_0_layer, AI_STATIC,
)

AI_TENSOR_CHAIN_OBJ_DECLARE(
  _Sub_output_0_chain, AI_STATIC_CONST, 4,
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 2, &obs_output, &obs_mean),
  AI_TENSOR_LIST_OBJ_INIT(AI_FLAG_NONE, 1, &_Sub_output_0_output),
  AI_TENSOR_LIST_OBJ_EMPTY,
  AI_TENSOR_LIST_OBJ_EMPTY
)

AI_LAYER_OBJ_DECLARE(
  _Sub_output_0_layer, 1,
  ELTWISE_TYPE, 0x0, NULL,
  eltwise, forward_eltwise,
  &_Sub_output_0_chain,
  NULL, &_Mul_output_0_layer, AI_STATIC,
  .operation = ai_sub_f32,
  .buffer_operation = ai_sub_buffer_f32,
)


#if (AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 296548, 1, 1),
    296548, NULL, NULL),
  AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
    AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 3072, 1, 1),
    3072, NULL, NULL),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_FULL_ACTOR_IN_NUM, &obs_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_FULL_ACTOR_OUT_NUM, &action_output),
  &_Sub_output_0_layer, 0x4d36c1d4, NULL)

#else

AI_NETWORK_OBJ_DECLARE(
  AI_NET_OBJ_INSTANCE, AI_STATIC,
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 296548, 1, 1),
      296548, NULL, NULL)
  ),
  AI_BUFFER_ARRAY_OBJ_INIT_STATIC(
  	AI_FLAG_NONE, 1,
    AI_BUFFER_INIT(AI_FLAG_NONE,  AI_BUFFER_FORMAT_U8,
      AI_BUFFER_SHAPE_INIT(AI_SHAPE_BCWH, 4, 1, 3072, 1, 1),
      3072, NULL, NULL)
  ),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_FULL_ACTOR_IN_NUM, &obs_output),
  AI_TENSOR_LIST_IO_OBJ_INIT(AI_FLAG_NONE, AI_FULL_ACTOR_OUT_NUM, &action_output),
  &_Sub_output_0_layer, 0x4d36c1d4, NULL)

#endif	/*(AI_TOOLS_API_VERSION < AI_TOOLS_API_VERSION_1_5)*/



/******************************************************************************/
AI_DECLARE_STATIC
ai_bool full_actor_configure_activations(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_activations_map(g_full_actor_activations_map, 1, params)) {
    /* Updating activations (byte) offsets */
    
    obs_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 780);
    obs_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 780);
    _Sub_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 780);
    _Sub_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 780);
    _Mul_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 780);
    _Mul_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 780);
    _Clip_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 780);
    _Clip_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 780);
    _encoder_encoder_0_Gemm_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 1360);
    _encoder_encoder_0_Gemm_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 1360);
    _encoder_encoder_1_Elu_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 1360);
    _encoder_encoder_1_Elu_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 1360);
    _encoder_encoder_2_Gemm_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 2384);
    _encoder_encoder_2_Gemm_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 2384);
    _encoder_encoder_3_Elu_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 1360);
    _encoder_encoder_3_Elu_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 1360);
    _encoder_encoder_4_Gemm_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 1872);
    _encoder_encoder_4_Gemm_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 1872);
    _Slice_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 1360);
    _Slice_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 1360);
    _Concat_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 780);
    _Concat_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 780);
    _actor_actor_0_Gemm_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 1024);
    _actor_actor_0_Gemm_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 1024);
    _actor_actor_1_Elu_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 1024);
    _actor_actor_1_Elu_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 1024);
    _actor_actor_2_Gemm_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 0);
    _actor_actor_2_Gemm_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 0);
    _actor_actor_3_Elu_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 1024);
    _actor_actor_3_Elu_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 1024);
    _actor_actor_4_Gemm_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 0);
    _actor_actor_4_Gemm_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 0);
    _actor_actor_5_Elu_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 512);
    _actor_actor_5_Elu_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 512);
    _actor_actor_6_Gemm_output_0_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 0);
    _actor_actor_6_Gemm_output_0_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 0);
    action_output_array.data = AI_PTR(g_full_actor_activations_map[0] + 24);
    action_output_array.data_start = AI_PTR(g_full_actor_activations_map[0] + 24);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_ACTIVATIONS);
  return false;
}




/******************************************************************************/
AI_DECLARE_STATIC
ai_bool full_actor_configure_weights(
  ai_network* net_ctx, const ai_network_params* params)
{
  AI_ASSERT(net_ctx)

  if (ai_platform_get_weights_map(g_full_actor_weights_map, 1, params)) {
    /* Updating weights (byte) offsets */
    
    obs_mean_array.format |= AI_FMT_FLAG_CONST;
    obs_mean_array.data = AI_PTR(g_full_actor_weights_map[0] + 0);
    obs_mean_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 0);
    _Mul_output_0_scale_array.format |= AI_FMT_FLAG_CONST;
    _Mul_output_0_scale_array.data = AI_PTR(g_full_actor_weights_map[0] + 580);
    _Mul_output_0_scale_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 580);
    _Mul_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _Mul_output_0_bias_array.data = AI_PTR(g_full_actor_weights_map[0] + 1160);
    _Mul_output_0_bias_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 1160);
    _encoder_encoder_0_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_0_Gemm_output_0_weights_array.data = AI_PTR(g_full_actor_weights_map[0] + 2764);
    _encoder_encoder_0_Gemm_output_0_weights_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 1740);
    _encoder_encoder_0_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_0_Gemm_output_0_bias_array.data = AI_PTR(g_full_actor_weights_map[0] + 39884);
    _encoder_encoder_0_Gemm_output_0_bias_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 39884);
    _encoder_encoder_2_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_2_Gemm_output_0_weights_array.data = AI_PTR(g_full_actor_weights_map[0] + 41932);
    _encoder_encoder_2_Gemm_output_0_weights_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 40908);
    _encoder_encoder_2_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_2_Gemm_output_0_bias_array.data = AI_PTR(g_full_actor_weights_map[0] + 74700);
    _encoder_encoder_2_Gemm_output_0_bias_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 74700);
    _encoder_encoder_4_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_4_Gemm_output_0_weights_array.data = AI_PTR(g_full_actor_weights_map[0] + 75212);
    _encoder_encoder_4_Gemm_output_0_weights_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 75212);
    _encoder_encoder_4_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _encoder_encoder_4_Gemm_output_0_bias_array.data = AI_PTR(g_full_actor_weights_map[0] + 91596);
    _encoder_encoder_4_Gemm_output_0_bias_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 91596);
    _actor_actor_0_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_0_Gemm_output_0_weights_array.data = AI_PTR(g_full_actor_weights_map[0] + 92748);
    _actor_actor_0_Gemm_output_0_weights_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 91724);
    _actor_actor_0_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_0_Gemm_output_0_bias_array.data = AI_PTR(g_full_actor_weights_map[0] + 123980);
    _actor_actor_0_Gemm_output_0_bias_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 123980);
    _actor_actor_2_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_2_Gemm_output_0_weights_array.data = AI_PTR(g_full_actor_weights_map[0] + 127052);
    _actor_actor_2_Gemm_output_0_weights_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 126028);
    _actor_actor_2_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_2_Gemm_output_0_bias_array.data = AI_PTR(g_full_actor_weights_map[0] + 258124);
    _actor_actor_2_Gemm_output_0_bias_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 258124);
    _actor_actor_4_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_4_Gemm_output_0_weights_array.data = AI_PTR(g_full_actor_weights_map[0] + 260172);
    _actor_actor_4_Gemm_output_0_weights_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 259148);
    _actor_actor_4_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_4_Gemm_output_0_bias_array.data = AI_PTR(g_full_actor_weights_map[0] + 292940);
    _actor_actor_4_Gemm_output_0_bias_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 292940);
    _actor_actor_6_Gemm_output_0_weights_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_6_Gemm_output_0_weights_array.data = AI_PTR(g_full_actor_weights_map[0] + 293452);
    _actor_actor_6_Gemm_output_0_weights_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 293452);
    _actor_actor_6_Gemm_output_0_bias_array.format |= AI_FMT_FLAG_CONST;
    _actor_actor_6_Gemm_output_0_bias_array.data = AI_PTR(g_full_actor_weights_map[0] + 296524);
    _actor_actor_6_Gemm_output_0_bias_array.data_start = AI_PTR(g_full_actor_weights_map[0] + 296524);
    return true;
  }
  AI_ERROR_TRAP(net_ctx, INIT_FAILED, NETWORK_WEIGHTS);
  return false;
}


/**  PUBLIC APIs SECTION  *****************************************************/



AI_DEPRECATED
AI_API_ENTRY
ai_bool ai_full_actor_get_info(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_FULL_ACTOR_MODEL_NAME,
      .model_signature   = AI_FULL_ACTOR_MODEL_SIGNATURE,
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
      
      .n_macc            = 286007,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .params            = AI_STRUCT_INIT,
      .activations       = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0x4d36c1d4,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}



AI_API_ENTRY
ai_bool ai_full_actor_get_report(
  ai_handle network, ai_network_report* report)
{
  ai_network* net_ctx = AI_NETWORK_ACQUIRE_CTX(network);

  if (report && net_ctx)
  {
    ai_network_report r = {
      .model_name        = AI_FULL_ACTOR_MODEL_NAME,
      .model_signature   = AI_FULL_ACTOR_MODEL_SIGNATURE,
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
      
      .n_macc            = 286007,
      .n_inputs          = 0,
      .inputs            = NULL,
      .n_outputs         = 0,
      .outputs           = NULL,
      .map_signature     = AI_MAGIC_SIGNATURE,
      .map_weights       = AI_STRUCT_INIT,
      .map_activations   = AI_STRUCT_INIT,
      .n_nodes           = 0,
      .signature         = 0x4d36c1d4,
    };

    if (!ai_platform_api_get_network_report(network, &r)) return false;

    *report = r;
    return true;
  }
  return false;
}


AI_API_ENTRY
ai_error ai_full_actor_get_error(ai_handle network)
{
  return ai_platform_network_get_error(network);
}


AI_API_ENTRY
ai_error ai_full_actor_create(
  ai_handle* network, const ai_buffer* network_config)
{
  return ai_platform_network_create(
    network, network_config, 
    AI_CONTEXT_OBJ(&AI_NET_OBJ_INSTANCE),
    AI_TOOLS_API_VERSION_MAJOR, AI_TOOLS_API_VERSION_MINOR, AI_TOOLS_API_VERSION_MICRO);
}


AI_API_ENTRY
ai_error ai_full_actor_create_and_init(
  ai_handle* network, const ai_handle activations[], const ai_handle weights[])
{
  ai_error err;
  ai_network_params params;

  err = ai_full_actor_create(network, AI_FULL_ACTOR_DATA_CONFIG);
  if (err.type != AI_ERROR_NONE) {
    return err;
  }
  
  if (ai_full_actor_data_params_get(&params) != true) {
    err = ai_full_actor_get_error(*network);
    return err;
  }
#if defined(AI_FULL_ACTOR_DATA_ACTIVATIONS_COUNT)
  /* set the addresses of the activations buffers */
  for (ai_u16 idx=0; activations && idx<params.map_activations.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_activations, idx, activations[idx]);
  }
#endif
#if defined(AI_FULL_ACTOR_DATA_WEIGHTS_COUNT)
  /* set the addresses of the weight buffers */
  for (ai_u16 idx=0; weights && idx<params.map_weights.size; idx++) {
    AI_BUFFER_ARRAY_ITEM_SET_ADDRESS(&params.map_weights, idx, weights[idx]);
  }
#endif
  if (ai_full_actor_init(*network, &params) != true) {
    err = ai_full_actor_get_error(*network);
  }
  return err;
}


AI_API_ENTRY
ai_buffer* ai_full_actor_inputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_inputs_get(network, n_buffer);
}


AI_API_ENTRY
ai_buffer* ai_full_actor_outputs_get(ai_handle network, ai_u16 *n_buffer)
{
  if (network == AI_HANDLE_NULL) {
    network = (ai_handle)&AI_NET_OBJ_INSTANCE;
    AI_NETWORK_OBJ(network)->magic = AI_MAGIC_CONTEXT_TOKEN;
  }
  return ai_platform_outputs_get(network, n_buffer);
}


AI_API_ENTRY
ai_handle ai_full_actor_destroy(ai_handle network)
{
  return ai_platform_network_destroy(network);
}


AI_API_ENTRY
ai_bool ai_full_actor_init(
  ai_handle network, const ai_network_params* params)
{
  ai_network* net_ctx = AI_NETWORK_OBJ(ai_platform_network_init(network, params));
  ai_bool ok = true;

  if (!net_ctx) return false;
  ok &= full_actor_configure_weights(net_ctx, params);
  ok &= full_actor_configure_activations(net_ctx, params);

  ok &= ai_platform_network_post_init(network);

  return ok;
}


AI_API_ENTRY
ai_i32 ai_full_actor_run(
  ai_handle network, const ai_buffer* input, ai_buffer* output)
{
  return ai_platform_network_process(network, input, output);
}


AI_API_ENTRY
ai_i32 ai_full_actor_forward(ai_handle network, const ai_buffer* input)
{
  return ai_platform_network_process(network, input, NULL);
}



#undef AI_FULL_ACTOR_MODEL_SIGNATURE
#undef AI_NET_OBJ_INSTANCE
#undef AI_TOOLS_DATE_TIME
#undef AI_TOOLS_COMPILE_TIME

