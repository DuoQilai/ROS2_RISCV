#pragma once
#include <onnxruntime_cxx_api.h>
#include <opencv2/dnn.hpp>

class Model {
  cv::dnn::Net net;
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "yolo"};
  Ort::Session session{nullptr};

public:
  Model(const std::string &path, bool use_ort)
  {
    if (use_ort) {
      Ort::SessionOptions opts;
      opts.SetIntraOpNumThreads(4);
      session = Ort::Session(env, path.c_str(), opts);
    } else {
      net = cv::dnn::readNetFromONNX(path);
    }
  }

  cv::Mat predict(const cv::Mat &image)
  {
    auto blob = cv::dnn::blobFromImage(image, 1./255, {640,640}, {}, true);
    if (!net.empty()) {
      net.setInput(blob);
      cv::Mat output = net.forward();
      CV_Assert(output.total() == 84*8400);
      return output.reshape(1, 84).t();
    }
    const int64_t dims[] = {1, 3, 640, 640};
    auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto tensor = Ort::Value::CreateTensor<float>(mem, blob.ptr<float>(), blob.total(), dims, 4);
    const char *input = "images", *output = "output0";
    auto result = session.Run(Ort::RunOptions{nullptr}, &input, &tensor, 1, &output, 1);
    CV_Assert(result[0].GetTensorTypeAndShapeInfo().GetShape() == std::vector<int64_t>({1,84,8400}));
    return cv::Mat(84, 8400, CV_32F, result[0].GetTensorMutableData<float>()).t();
  }
};
