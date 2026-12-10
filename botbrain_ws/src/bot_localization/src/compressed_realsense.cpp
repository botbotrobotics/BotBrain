#include "bot_localization/compressed_realsense.hpp"

#include <rclcpp/qos.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace bot_localization
{

CompressedRealsenseNode::CompressedRealsenseNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("realsense_compressed_node", options)
{
  RCLCPP_INFO(get_logger(), "Lifecycle node created. Awaiting configuration...");
}

CompressedRealsenseNode::~CompressedRealsenseNode()
{
  cleanup_resources();
}

CompressedRealsenseNode::CallbackReturn
CompressedRealsenseNode::on_configure(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Configuring...");

  if (!this->has_parameter("jpeg_quality")) {
    this->declare_parameter("jpeg_quality", jpeg_quality_);
  }
  jpeg_quality_ = this->get_parameter("jpeg_quality").as_int();
  jpeg_quality_ = std::clamp(jpeg_quality_, 0, 100);

  pub_front_ = create_publisher<sensor_msgs::msg::CompressedImage>("compressed_camera", 1);
  pub_back_  = create_publisher<sensor_msgs::msg::CompressedImage>("compressed_back_camera", 1);

  RCLCPP_INFO(get_logger(), "Configured. JPEG quality=%d", jpeg_quality_);
  return CallbackReturn::SUCCESS;
}

CompressedRealsenseNode::CallbackReturn
CompressedRealsenseNode::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Activating...");

  pub_front_->on_activate();
  pub_back_->on_activate();

  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

  sub_front_ = create_subscription<sensor_msgs::msg::Image>(
    "front_camera/color/image_raw", qos,
    [this](const sensor_msgs::msg::Image::SharedPtr msg) { image_callback_front(msg); });

  sub_back_ = create_subscription<sensor_msgs::msg::Image>(
    "/back_camera/color/image_raw", qos,
    [this](const sensor_msgs::msg::Image::SharedPtr msg) { image_callback_back(msg); });

  RCLCPP_INFO(get_logger(), "Active. Streaming JPEG compressed images.");
  return CallbackReturn::SUCCESS;
}

CompressedRealsenseNode::CallbackReturn
CompressedRealsenseNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Deactivating...");
  sub_front_.reset();
  sub_back_.reset();
  pub_front_->on_deactivate();
  pub_back_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

CompressedRealsenseNode::CallbackReturn
CompressedRealsenseNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  cleanup_resources();
  return CallbackReturn::SUCCESS;
}

CompressedRealsenseNode::CallbackReturn
CompressedRealsenseNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  cleanup_resources();
  return CallbackReturn::SUCCESS;
}

void CompressedRealsenseNode::cleanup_resources()
{
  sub_front_.reset();
  sub_back_.reset();
  pub_front_.reset();
  pub_back_.reset();
}

void CompressedRealsenseNode::image_callback_front(const sensor_msgs::msg::Image::SharedPtr msg)
{
  encode_and_publish(pub_front_, msg, buf_front_);
}

void CompressedRealsenseNode::image_callback_back(const sensor_msgs::msg::Image::SharedPtr msg)
{
  encode_and_publish(pub_back_, msg, buf_back_);
}

void CompressedRealsenseNode::encode_and_publish(
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub,
  const sensor_msgs::msg::Image::SharedPtr & msg,
  std::vector<uint8_t> & buf)
{
  if (!pub || !pub->is_activated()) return;

  const int h = static_cast<int>(msg->height);
  const int w = static_cast<int>(msg->width);

  // Wrap raw data — zero-copy, no memcpy
  cv::Mat frame(h, w, CV_8UC3, const_cast<uint8_t *>(msg->data.data()));

  // Convert to BGR for imencode if encoding is RGB8
  cv::Mat bgr;
  if (msg->encoding == "rgb8") {
    cv::cvtColor(frame, bgr, cv::COLOR_RGB2BGR);
  } else {
    // bgr8 or compatible — use directly
    bgr = frame;
  }

  const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_};
  if (!cv::imencode(".jpg", bgr, buf, params)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "JPEG encode failed");
    return;
  }

  sensor_msgs::msg::CompressedImage out;
  out.header = msg->header;
  out.format = "jpeg";
  // Move buffer data into message — avoids second copy
  out.data = std::move(buf);
  pub->publish(out);

  // Reclaim buffer capacity for next frame (move leaves buf empty but keeps capacity)
  buf = std::move(out.data);
  buf.clear();
}

}  // namespace bot_localization
