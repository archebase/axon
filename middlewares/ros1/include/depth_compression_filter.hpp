// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef ROS1_DEPTH_COMPRESSION_FILTER_HPP
#define ROS1_DEPTH_COMPRESSION_FILTER_HPP

#include <depth_compressor.hpp>
#include <functional>
#include <string>
#include <vector>

namespace ros1_plugin {

/**
 * @brief Depth compression configuration
 */
struct DepthCompressionConfig {
  bool enabled = false;
  std::string level = "medium";  // fast, medium, max
};

/**
 * @brief Depth image compression filter
 *
 * Used in ROS1 plugin to compress sensor_msgs/Image (16UC1) to
 * sensor_msgs/CompressedImage format.
 */
class DepthCompressionFilter {
public:
  /**
   * @brief Processed message callback type
   */
  using ProcessedCallback = std::function<void(
    const std::string& topic, const std::string& message_type, const std::vector<uint8_t>& data,
    uint64_t timestamp
  )>;

  /**
   * @brief Constructor
   * @param config Depth compression configuration
   */
  explicit DepthCompressionFilter(const DepthCompressionConfig& config);

  /**
   * @brief Filter and process message
   *
   * @param topic Topic name
   * @param message_type Message type
   * @param data Raw message data (ROS serialized sensor_msgs/Image)
   * @param timestamp Timestamp in nanoseconds
   * @param callback Processed message callback
   */
  void filter_and_process(
    const std::string& topic, const std::string& message_type, const std::vector<uint8_t>& data,
    uint64_t timestamp, ProcessedCallback callback
  );

private:
  struct DepthImageData {
    std::vector<uint8_t> data;
    size_t width = 0;
    size_t height = 0;
    uint64_t stamp_ns = 0;
    std::string frame_id;
  };

  DepthCompressionConfig config_;
  axon::depth::DepthCompressor compressor_;

  /**
   * @brief Extract depth data from ROS Image message
   * @return Decoded depth image payload and original header fields
   */
  DepthImageData extract_depth_data(const std::vector<uint8_t>& image_msg);

  /**
   * @brief Build CompressedImage message
   */
  std::vector<uint8_t> build_compressed_image_msg(
    const std::string& format, const std::vector<uint8_t>& compressed_data,
    uint64_t header_stamp_ns, const std::string& frame_id
  );
};

}  // namespace ros1_plugin

#endif  // ROS1_DEPTH_COMPRESSION_FILTER_HPP
