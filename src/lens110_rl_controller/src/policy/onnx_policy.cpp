/*
 * @Description: ONNX policy implementation.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include "lens110_rl_controller/policy/onnx_policy.hpp"

#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace lens110_rl_controller {

// ======================================================================
//  Helper: read shape info via the C API (avoids C++ ABI issues)
// ======================================================================
namespace {
struct ShapeInfo {
  std::vector<int64_t> shape;
  std::size_t element_count;
};

ShapeInfo readShapeInfo(const Ort::Session & session,
                        Ort::AllocatorWithDefaultOptions & /*alloc*/,
                        bool is_input,
                        std::string & name_out)
{
  const OrtApi * api = OrtGetApiBase()->GetApi(ORT_API_VERSION);

  OrtTypeInfo * type_info = nullptr;
  const OrtTensorTypeAndShapeInfo * tensor_info = nullptr;

  if (is_input) {
    Ort::ThrowOnError(
        api->SessionGetInputTypeInfo(session, 0, &type_info));
  } else {
    Ort::ThrowOnError(
        api->SessionGetOutputTypeInfo(session, 0, &type_info));
  }
  Ort::ThrowOnError(api->CastTypeInfoToTensorInfo(type_info, &tensor_info));

  // Read dimension count
  size_t ndim = 0;
  Ort::ThrowOnError(api->GetDimensionsCount(tensor_info, &ndim));

  // Read dimensions
  ShapeInfo info;
  info.shape.resize(ndim);
  Ort::ThrowOnError(
      api->GetDimensions(tensor_info, info.shape.data(), ndim));

  // Compute element count (handle dynamic dims)
  info.element_count = 1;
  for (auto s : info.shape) {
    if (s <= 0) {
      info.element_count = 0;
      break;
    }
    info.element_count *= static_cast<std::size_t>(s);
  }

  // Read name
  OrtAllocator * ort_alloc = nullptr;
  Ort::ThrowOnError(api->GetAllocatorWithDefaultOptions(&ort_alloc));
  char * c_name = nullptr;
  if (is_input) {
    Ort::ThrowOnError(
        api->SessionGetInputName(session, 0, ort_alloc, &c_name));
  } else {
    Ort::ThrowOnError(
        api->SessionGetOutputName(session, 0, ort_alloc, &c_name));
  }
  name_out = c_name;
  api->AllocatorFree(ort_alloc, c_name);

  // Clean up
  api->ReleaseTypeInfo(type_info);

  return info;
}
}  // anonymous namespace

// ======================================================================
//  Constructor
// ======================================================================

OnnxPolicy::OnnxPolicy(const std::string & model_path)
    : env_(ORT_LOGGING_LEVEL_WARNING, "OnnxPolicy"),
      session_(env_, model_path.c_str(), session_opts_)
{
  // --- Read input shape ---
  auto in_info = readShapeInfo(session_, allocator_, true, input_name_);
  input_shape_ = std::move(in_info.shape);
  input_dim_   = in_info.element_count;

  // --- Read output shape ---
  auto out_info = readShapeInfo(session_, allocator_, false, output_name_);
  output_shape_ = std::move(out_info.shape);
  output_dim_   = out_info.element_count;

  // --- Validate shapes ---
  if (input_shape_.size() != 2 || input_shape_[0] != 1) {
    throw std::runtime_error(
        "OnnxPolicy: expected input shape [1, N], got rank=" +
        std::to_string(input_shape_.size()) +
        (input_shape_.size() > 0 ? ", batch=" + std::to_string(input_shape_[0])
                                 : ""));
  }

  if (input_dim_ == 0) {
    throw std::runtime_error(
        "OnnxPolicy: input has dynamic dimensions — cannot determine "
        "frame_stack");
  }

  if (input_dim_ % 48 != 0) {
    throw std::runtime_error(
        "OnnxPolicy: input_dim (" + std::to_string(input_dim_) +
        ") is not divisible by 48 (single-frame obs size)");
  }

  frame_stack_       = static_cast<int>(input_dim_ / 48);
  single_frame_dim_  = 48;

  if (output_dim_ != 12) {
    throw std::runtime_error(
        "OnnxPolicy: expected output_dim=12, got " +
        std::to_string(output_dim_));
  }

  std::cout << "[OnnxPolicy] Model loaded: " << model_path << std::endl;
  std::cout << "  input:  [" << input_shape_[0] << ", " << input_shape_[1]
            << "]  (frame_stack=" << frame_stack_
            << ", single_frame=" << single_frame_dim_ << ")" << std::endl;
  std::cout << "  output: [" << output_shape_[0] << ", " << output_shape_[1]
            << "]" << std::endl;
}

std::vector<float> OnnxPolicy::infer(const std::vector<float> & policy_input) {
  if (policy_input.size() != input_dim_) {
    throw std::runtime_error(
        "OnnxPolicy::infer: expected input size " + std::to_string(input_dim_) +
        ", got " + std::to_string(policy_input.size()));
  }

  // Memory info for CPU
  Ort::MemoryInfo mem_info =
      Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

  // Input tensor
  Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
      mem_info,
      const_cast<float *>(policy_input.data()),
      policy_input.size(),
      input_shape_.data(),
      input_shape_.size());

  // Run
  const char * in_name  = input_name_.c_str();
  const char * out_name = output_name_.c_str();
  auto output_tensors = session_.Run(
      Ort::RunOptions{nullptr},
      &in_name,
      &input_tensor,
      1,
      &out_name,
      1);

  // Copy output
  const float * output_data =
      static_cast<const float *>(output_tensors[0].GetTensorRawData());
  std::vector<float> result(output_data, output_data + output_dim_);

  return result;
}

}  // namespace lens110_rl_controller
