#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include <vector>

namespace bot_localization
{

class CompressedRealsenseNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit CompressedRealsenseNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~CompressedRealsenseNode() override;

  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;

private:
  void image_callback_front(const sensor_msgs::msg::Image::SharedPtr msg);
  void image_callback_back(const sensor_msgs::msg::Image::SharedPtr msg);
  void encode_and_publish(
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub,
    const sensor_msgs::msg::Image::SharedPtr & msg,
    std::vector<uint8_t> & buf);
  void cleanup_resources();

  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_front_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_back_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_front_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_back_;

  // JPEG quality [0–100]: 75 balances qualidade e CPU para 640x480
  int jpeg_quality_{20};

  // Per-stream reusable encode buffers — evita alocação heap por frame
  std::vector<uint8_t> buf_front_;
  std::vector<uint8_t> buf_back_;
};

}  // namespace bot_localization
