#include "model.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

using Image = sensor_msgs::msg::Image;
using Detections = vision_msgs::msg::Detection2DArray;

cv::Rect green_region(const cv::Mat &image)
{
  cv::Mat hsv, mask;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  cv::inRange(hsv, cv::Scalar(35,50,50), cv::Scalar(85,255,255), mask);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  cv::Rect best;
  for (const auto &c : contours)
    if (cv::contourArea(c) > std::max(500, best.area())) best = cv::boundingRect(c);
  return best;
}

void detect(Model &model, cv::Mat &image, cv::Rect roi, float threshold, Detections &msg)
{
  if (roi.empty()) return;
  auto rows = model.predict(image(roi));
  std::vector<cv::Rect> boxes;
  std::vector<float> scores;
  std::vector<int> classes, keep;
  for (int i = 0; i < rows.rows; ++i) {
    auto p = rows.ptr<float>(i);
    auto score = std::max_element(p+4, p+84);
    if (*score < threshold) continue;
    const float sx = roi.width/640.f, sy = roi.height/640.f;
    cv::Rect box(roi.x + cvRound((p[0]-p[2]/2)*sx), roi.y + cvRound((p[1]-p[3]/2)*sy),
                 cvRound(p[2]*sx), cvRound(p[3]*sy));
    boxes.push_back(box & roi);
    scores.push_back(*score);
    classes.push_back(score - (p+4));
  }
  cv::dnn::NMSBoxesBatched(boxes, scores, classes, threshold, 0.45, keep);
  for (int i : keep) {
    auto &d = msg.detections.emplace_back();
    d.header = msg.header;
    auto &hyp = d.results.emplace_back().hypothesis;
    hyp.class_id = std::to_string(classes[i]);
    hyp.score = scores[i];
    const auto b = boxes[i];
    d.bbox.center.position.x = b.x + b.width/2.;
    d.bbox.center.position.y = b.y + b.height/2.;
    d.bbox.size_x = b.width;
    d.bbox.size_y = b.height;
    cv::rectangle(image, b, {0,190,255}, 2);
    cv::putText(image, cv::format("COCO %d %.2f", classes[i], scores[i]),
                b.tl()+cv::Point(0,16), 0, 0.5, {20,20,255}, 2);
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("yolo_detector");
  const auto path = node->declare_parameter<std::string>("model_path", "yolov8n.onnx");
  const auto threshold = node->declare_parameter("conf_threshold", 0.5);
  const bool fusion = node->declare_parameter("fusion", false);
  Model model(path, node->declare_parameter("use_onnxruntime", false));
  auto pub = node->create_publisher<Detections>("/yolo/detections", 10);
  auto view = node->create_publisher<Image>("/yolo/annotated", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 1, [&](Image::ConstSharedPtr input) {
    auto frame = cv_bridge::toCvCopy(input, "bgr8");
    auto &image = frame->image;
    auto roi = fusion ? green_region(image) : cv::Rect(0,0,image.cols,image.rows);
    Detections msg;
    msg.header = input->header;
    const auto start = std::chrono::steady_clock::now();
    detect(model, image, roi, threshold, msg);
    double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    RCLCPP_INFO(node->get_logger(), "ROI %d,%d %dx%d detections=%zu time=%.3fs",
                roi.x, roi.y, roi.width, roi.height, msg.detections.size(), seconds);
    pub->publish(msg);
    view->publish(*frame->toImageMsg());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
