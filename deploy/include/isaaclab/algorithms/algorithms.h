// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "onnxruntime_cxx_api.h"
#include <algorithm>
#include <cmath>
#include <mutex>
#include <map>
#include <unordered_map>
#include <string>

namespace isaaclab
{

class Algorithms
{
public:
    virtual ~Algorithms() = default;
    virtual std::vector<float> act(std::unordered_map<std::string, std::vector<float>> obs) = 0;
    virtual std::map<std::string, std::vector<float>> forward(std::unordered_map<std::string, std::vector<float>>) { return {}; }
    
    std::vector<float> get_action()
    {
        std::lock_guard<std::mutex> lock(act_mtx_);
        return action;
    }
    
    std::vector<float> action;
protected:
    std::mutex act_mtx_;
};

class OrtRunner : public Algorithms
{
public:
    OrtRunner(const Ort::Env& env, const std::string& model_path,
              std::size_t observation_size, std::size_t action_size)
    {
        // Init Model
        session_options.SetIntraOpNumThreads(1);
        session_options.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);

        session = std::make_unique<Ort::Session>(env, model_path.c_str(), session_options);

        if (session->GetInputCount() != 1 ||
            std::string(session->GetInputNameAllocated(0, allocator).get()) != "obs") {
            throw std::runtime_error("ONNX model must have one input named obs");
        }
        const auto input = session->GetInputTypeInfo(0);
        const auto info = input.GetTensorTypeAndShapeInfo();
        input_shapes.push_back(info.GetShape());
        if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            input_shapes[0] != std::vector<int64_t>{1, static_cast<int64_t>(observation_size)}) {
            throw std::runtime_error("ONNX obs must be float32 with shape [1, 225]");
        }
        input_names.push_back("obs");
        input_sizes.push_back(observation_size);

        bool actions_found = false;
        for (std::size_t i = 0; i < session->GetOutputCount(); ++i) {
            const std::string name = session->GetOutputNameAllocated(i, allocator).get();
            if (name != "actions" && name != "weights" && name != "latent") continue;
            const auto output = session->GetOutputTypeInfo(i);
            const auto type = output.GetTensorTypeAndShapeInfo();
            if (name == "actions") {
                if (type.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
                    type.GetShape() != std::vector<int64_t>{1, static_cast<int64_t>(action_size)}) {
                    throw std::runtime_error("ONNX actions must be float32 with shape [1, 12]");
                }
                actions_found = true;
                action.resize(action_size);
                output_names.push_back("actions");
            } else if (type.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
                output_names.push_back(name == "weights" ? "weights" : "latent");
            }
        }
        if (!actions_found) throw std::runtime_error("ONNX model must have an output named actions");
    }

    std::vector<float> act(std::unordered_map<std::string, std::vector<float>> obs) override
    {
        auto results = forward(obs);
        if (results.count("actions")) {
            return results["actions"];
        } else if (!results.empty()) {
            return results.begin()->second;
        }
        return {};
    }

    std::map<std::string, std::vector<float>> forward(std::unordered_map<std::string, std::vector<float>> obs) override
    {
        auto memory_info = Ort::MemoryInfo::CreateCpu(OrtDeviceAllocator, OrtMemTypeCPU);

        // Make sure all model input names exist in obs
        for (const auto& name : input_names) {
            if (obs.find(name) == obs.end()) {
                throw std::runtime_error(std::string("Input name '") + name + "' not found in observations.");
            }
        }

        // Create input tensors in model input order
        std::vector<Ort::Value> input_tensors;
        for(size_t i = 0; i < input_names.size(); ++i)
        {
            auto& input_data = obs.at(input_names[i]);
            if (input_data.size() != input_sizes[i] ||
                !std::all_of(input_data.begin(), input_data.end(), [](float x) { return std::isfinite(x); })) {
                throw std::runtime_error("Invalid ONNX input size or non-finite observation");
            }
            auto input_tensor = Ort::Value::CreateTensor<float>(memory_info, input_data.data(), input_sizes[i], input_shapes[i].data(), input_shapes[i].size());
            input_tensors.push_back(std::move(input_tensor));
        }

        auto output_tensors = session->Run(Ort::RunOptions{nullptr}, input_names.data(), input_tensors.data(), input_tensors.size(), output_names.data(), output_names.size());
        
        std::map<std::string, std::vector<float>> results;
        for(size_t i=0; i<output_tensors.size(); i++) {
            auto floatarr = output_tensors[i].GetTensorMutableData<float>();
            auto type_info = output_tensors[i].GetTensorTypeAndShapeInfo();
            auto shape = type_info.GetShape();
            size_t count = 1;
            for(auto s : shape) count *= s;
            
            std::vector<float> val(floatarr, floatarr + count);
            if (!std::all_of(val.begin(), val.end(), [](float x) { return std::isfinite(x); })) {
                throw std::runtime_error("Policy returned non-finite Go1 actions");
            }
            results[output_names[i]] = std::move(val);
        }
        
        if(results.count("actions")) {
             std::lock_guard<std::mutex> lock(act_mtx_);
             action = results["actions"];
        }
        
        return results;
    }

private:
    Ort::SessionOptions session_options;
    std::unique_ptr<Ort::Session> session;
    Ort::AllocatorWithDefaultOptions allocator;

    std::vector<const char*> input_names;
    std::vector<const char*> output_names;

    std::vector<std::vector<int64_t>> input_shapes;
    std::vector<std::size_t> input_sizes;
};

}
