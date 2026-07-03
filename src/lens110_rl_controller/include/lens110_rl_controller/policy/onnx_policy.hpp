/*
 * @Description: ONNX policy wrapper — loads ONNX model and runs CPU inference.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef LENS110_RL_CONTROLLER__POLICY__ONNX_POLICY_HPP_
#define LENS110_RL_CONTROLLER__POLICY__ONNX_POLICY_HPP_

#include <onnxruntime/onnxruntime_cxx_api.h>

#include <cstddef>
#include <string>
#include <vector>

namespace lens110_rl_controller {

class OnnxPolicy {
public:
  /// Construct and load the ONNX model from @p model_path.
  /// @throws std::runtime_error on any failure.
  explicit OnnxPolicy(const std::string & model_path);

  /// Run inference.  @p policy_input must be exactly input_dim() floats.
  /// Returns output_dim() floats (12 for L110).
  std::vector<float> infer(const std::vector<float> & policy_input);

  // ---- Accessors ----
  std::size_t inputDim() const { return input_dim_; }
  std::size_t outputDim() const { return output_dim_; }
  int frameStack() const { return frame_stack_; }
  int singleFrameDim() const { return single_frame_dim_; }

private:
  Ort::Env env_;
  Ort::SessionOptions session_opts_;
  Ort::Session session_;
  Ort::AllocatorWithDefaultOptions allocator_;

  std::string input_name_;
  std::string output_name_;

  std::size_t input_dim_{0};
  std::size_t output_dim_{0};
  int frame_stack_{0};
  int single_frame_dim_{0};

  std::vector<int64_t> input_shape_;
  std::vector<int64_t> output_shape_;
};

}  // namespace lens110_rl_controller

#endif  // LENS110_RL_CONTROLLER__POLICY__ONNX_POLICY_HPP_
