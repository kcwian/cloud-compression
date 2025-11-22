/*
 * Copyright 2025 Davide Faconti
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "draco_helper.hpp"

// #ifdef DRACO_FOUND

#include <draco/compression/decode.h>
#include <draco/compression/encode.h>
#include <draco/compression/expert_encode.h>
//#include <draco/core/data_type.h>
#include <draco/core/decoder_buffer.h>
#include <draco/point_cloud/point_cloud_builder.h>

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <string>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_ros/conversion_utils.hpp"
#include "draco_helper.hpp"
#include "zstd.h"

void compressDraco(
    const sensor_msgs::msg::PointCloud2& msg, const Cloudini::EncodingInfo& encoding_info, StatsData& stats,
    int quantization, std::vector<char>& compressed_data) {
  // DRACO doesn't allow NaN points, so we should filter them out first.
  sensor_msgs::msg::PointCloud2 filtered_msg = msg;
  // Remove NAN points
  filtered_msg.width = 0;
  filtered_msg.height = 1;
  filtered_msg.data.clear();
  for (size_t i = 0; i < msg.data.size(); i += encoding_info.point_step) {
    const float* x_ptr = reinterpret_cast<const float*>(msg.data.data() + i + encoding_info.fields[0].offset);
    const float* y_ptr = reinterpret_cast<const float*>(msg.data.data() + i + encoding_info.fields[1].offset);
    const float* z_ptr = reinterpret_cast<const float*>(msg.data.data() + i + encoding_info.fields[2].offset);
    if (!std::isnan(*x_ptr) && !std::isnan(*y_ptr) && !std::isnan(*z_ptr)) {
      filtered_msg.data.insert(
          filtered_msg.data.end(), msg.data.begin() + i, msg.data.begin() + i + encoding_info.point_step);
      filtered_msg.width++;
    }
  }

  const size_t num_points = filtered_msg.width * filtered_msg.height;

  if (encoding_info.fields.size() < 3) {
    return;  // Need at least 3 fields for XYZ
  }

  // Create Draco point cloud
  draco::PointCloudBuilder builder;
  builder.Start(num_points);

  // First 3 fields are always POSITION (x, y, z)
  const int pos_att_id = builder.AddAttribute(draco::GeometryAttribute::POSITION, 3, draco::DT_FLOAT32);

  // Helper lambda to map Cloudini field type to Draco data type
  auto toDracoType = [](Cloudini::FieldType type) -> draco::DataType {
    switch (type) {
      case Cloudini::FieldType::FLOAT32:
        return draco::DT_FLOAT32;
      case Cloudini::FieldType::FLOAT64:
        return draco::DT_FLOAT64;
      case Cloudini::FieldType::INT8:
        return draco::DT_INT8;
      case Cloudini::FieldType::UINT8:
        return draco::DT_UINT8;
      case Cloudini::FieldType::INT16:
        return draco::DT_INT16;
      case Cloudini::FieldType::UINT16:
        return draco::DT_UINT16;
      case Cloudini::FieldType::INT32:
        return draco::DT_INT32;
      case Cloudini::FieldType::UINT32:
        return draco::DT_UINT32;
      case Cloudini::FieldType::UINT64:
        return draco::DT_UINT64;
      case Cloudini::FieldType::INT64:
        return draco::DT_INT64;
      default:
        return draco::DT_FLOAT32;
    }
  };

  // Store attribute IDs for remaining fields (starting from 4th field)
  std::vector<int> generic_att_ids;

  for (size_t i = 3; i < encoding_info.fields.size(); ++i) {
    const auto& field = encoding_info.fields[i];
    draco::DataType draco_type = toDracoType(field.type);
    int att_id = builder.AddAttribute(draco::GeometryAttribute::GENERIC, 1, draco_type);
    generic_att_ids.push_back(att_id);
  }

  // Use SetAttributeValuesForAllPoints with stride (no need to de-interleave!)
  const size_t stride = encoding_info.point_step;
  const uint8_t* data_ptr = filtered_msg.data.data();

  // Verify we have enough data
  const size_t expected_size = num_points * stride;
  if (filtered_msg.data.size() < expected_size) {
    std::cerr << "Error: Point cloud data size mismatch. Expected at least " << expected_size << " bytes, got "
              << filtered_msg.data.size() << " bytes" << std::endl;
    return;
  }

  // Set position (XYZ) - pointer to first field offset (x, y, z are first 3 fields)
  const uint8_t* xyz_ptr = data_ptr + encoding_info.fields[0].offset;
  builder.SetAttributeValuesForAllPoints(pos_att_id, xyz_ptr, stride);

  // Set remaining fields - pointer to field offset
  for (size_t i = 3; i < encoding_info.fields.size(); ++i) {
    const auto& field = encoding_info.fields[i];
    const size_t attr_idx = i - 3;
    const uint8_t* field_ptr = data_ptr + field.offset;
    builder.SetAttributeValuesForAllPoints(generic_att_ids[attr_idx], field_ptr, stride);
  }

  std::unique_ptr<draco::PointCloud> draco_pc = builder.Finalize(false);
  if (!draco_pc) {
    std::cerr << "Error: Failed to finalize Draco point cloud" << std::endl;
    return;
  }

  // Encode the point cloud with 16-bit quantization and sequential encoding
  draco::ExpertEncoder encoder(*draco_pc);
  encoder.SetAttributeQuantization(draco::GeometryAttribute::POSITION, quantization);

  // Set quantization for all generic attributes (if any)
  if (!generic_att_ids.empty()) {
    encoder.SetAttributeQuantization(draco::GeometryAttribute::GENERIC, quantization);
  }

  encoder.SetEncodingMethod(draco::POINT_CLOUD_SEQUENTIAL_ENCODING);

  static draco::EncoderBuffer buffer;
  buffer.Clear();  // Ensure buffer is initialized

  // ---- Measure Draco encoding ----
  auto t1 = std::chrono::high_resolution_clock::now();
  encoder.EncodeToBuffer(&buffer);
  auto t2 = std::chrono::high_resolution_clock::now();

  auto draco_time_us = std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();
  auto draco_size = buffer.size();
  const char* draco_data = buffer.data();

  // ---- Compute Draco-only ratio ----
  double draco_ratio = double(draco_size) / double(filtered_msg.data.size());

  // ---- Measure ZSTD compression ----
  auto t3 = std::chrono::high_resolution_clock::now();
  std::vector<char> final_data;
  uint32_t chunk_size = 0;

  {
    size_t max_compressed_size = ZSTD_compressBound(draco_size);
    final_data.resize(max_compressed_size);
    size_t comp_size = ZSTD_compress(final_data.data(), max_compressed_size, draco_data, draco_size, /*level=*/3);
    if (ZSTD_isError(comp_size)) {
      throw std::runtime_error("ZSTD compression failed after Draco");
    }
    final_data.resize(comp_size);
    chunk_size = static_cast<uint32_t>(comp_size);
  }
  auto t4 = std::chrono::high_resolution_clock::now();

  auto zstd_time_us = std::chrono::duration_cast<std::chrono::microseconds>(t4 - t3).count();
  auto total_time_us = draco_time_us + zstd_time_us;

  // ---- Compute final ratio ----
  double final_ratio = double(chunk_size) / double(filtered_msg.data.size());

  // ---- Update stats ----
  stats.total_time_usec += draco_time_us;
  stats.total_time_zstd_usec += total_time_us;
  stats.total_ratio += draco_ratio;
  stats.total_ratio_zstd += final_ratio;
  stats.total_uncompressed_size += double(filtered_msg.data.size());
  stats.total_compressed_size += double(draco_size);
  stats.total_compressed_zstd_size += double(chunk_size);

  compressed_data.assign(buffer.data(), buffer.data() + buffer.size());

  // ---- Print comparison ----
  // std::cout << std::fixed << std::setprecision(5)
  //          << "[Draco only " << quantization << "]  ratio: " << draco_ratio
  //          << " time (usec): " << draco_time_us
  //          << " compressed size: " << draco_size / (1024.0*1024.0) << " MB"
  //          << std::endl;

  // std::cout << "[Draco+ZSTD " << quantization << "]  ratio: " << final_ratio
  //           << " time (usec): " << total_time_us
  //           << " compressed size: " << chunk_size / (1024.0*1024.0) << " MB"
  //           << std::endl;
}

void decompressDraco(
    const std::vector<char>& compressed_data, sensor_msgs::msg::PointCloud2& output_msg, StatsData& stats) {
  // ---- Measure Draco decoding ----
  draco::Decoder decoder;
  draco::DecoderBuffer buffer;
  buffer.Init(compressed_data.data(), compressed_data.size());

  auto t1 = std::chrono::high_resolution_clock::now();
  auto status_or_point_cloud = decoder.DecodePointCloudFromBuffer(&buffer);
  auto t2 = std::chrono::high_resolution_clock::now();

  if (!status_or_point_cloud.ok()) {
    throw std::runtime_error("Draco decoding failed: " + status_or_point_cloud.status().error_msg_string());
  }

  auto draco_pc = std::move(status_or_point_cloud).value();
  auto draco_time_us = std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();

  // ---- Convert Draco point cloud to sensor_msgs::msg::PointCloud2 ----
  const int num_points = draco_pc->num_points();
  const int num_attributes = draco_pc->num_attributes();

  output_msg.data.clear();
  output_msg.fields.clear();
  output_msg.width = num_points;
  output_msg.height = 1;  // Assume unorganized point cloud
  output_msg.is_dense = true;

auto dracoToRosType = [](draco::DataType t) -> uint8_t {
    using PF = sensor_msgs::msg::PointField;

    switch (t) {
        case draco::DT_INT8:    return PF::INT8;
        case draco::DT_UINT8:   return PF::UINT8;
        case draco::DT_INT16:   return PF::INT16;
        case draco::DT_UINT16:  return PF::UINT16;
        case draco::DT_INT32:   return PF::INT32;
        case draco::DT_UINT32:  return PF::UINT32;
        case draco::DT_FLOAT32: return PF::FLOAT32;
        case draco::DT_FLOAT64: return PF::FLOAT64;
        case draco::DT_INT64:   return PF::INT32;   // map 64-bit to 32-bit
        case draco::DT_UINT64:  return PF::UINT32;  // map 64-bit to 32-bit
        default:
            std::cerr << "Warning: Unsupported Draco datatype " << static_cast<int>(t)
                      << ", mapping to FLOAT32" << std::endl;
            return PF::FLOAT32;
    }
};

  // Extract attributes
  size_t point_step = 0;
  for (int i = 0; i < num_attributes; ++i) {
    const auto* attribute = draco_pc->attribute(i);
    const int num_components = attribute->num_components();
    const draco::DataType data_type = attribute->data_type();
    const size_t data_size = draco::DataTypeLength(data_type);

    sensor_msgs::msg::PointField field;
    field.name = "attribute_" + std::to_string(i);  // Use a generic name for attributes
    field.offset = point_step;
    field.datatype = dracoToRosType(data_type);
    field.count = num_components;

    output_msg.fields.push_back(field);
    point_step += num_components * data_size;
  }

/*  size_t expected = 0;
  for (auto& f : output_msg.fields) {
    expected += f.count * rosDatatypeSize(f.datatype);
  }

  if (expected != point_step) {
    std::cerr << "ERROR: expected point_step=" << expected << " but point_step=" << point_step << "\n";
  }
*/
  output_msg.point_step = point_step;
  output_msg.row_step = point_step * output_msg.width;
  output_msg.data.resize(output_msg.row_step * output_msg.height);

  // Populate the data buffer
  for (int i = 0; i < num_attributes; ++i) {
    const auto* attribute = draco_pc->attribute(i);
    const int num_components = attribute->num_components();
    const draco::DataType data_type = attribute->data_type();
    const size_t data_size = draco::DataTypeLength(data_type);

    std::vector<uint8_t> attribute_data(num_points * num_components * data_size);

    for (int p = 0; p < num_points; ++p) {
      // Pobierz wartość atrybutu dla punktu
      attribute->GetValue(draco::AttributeValueIndex(p), &attribute_data[p * num_components * data_size]);
    }

    for (int p = 0; p < num_points; ++p) {
      std::memcpy(
          &output_msg.data[p * output_msg.point_step + output_msg.fields[i].offset],
          &attribute_data[p * num_components * data_size], num_components * data_size);
    }
  }

  // ---- Update stats ----
  stats.total_time_decompress_usec += draco_time_us;

  std::cout << "Draco decompression time (usec): " << draco_time_us << std::endl;

  // ---- Save the decompressed point cloud as a .pcd file ----
  //   savePointCloudToPCD2(output_msg, folder, filename);
}

uint8_t dracoToRosType(draco::DataType t) {
  using PF = sensor_msgs::msg::PointField;

  switch (t) {
    case draco::DT_INT8:
      return PF::INT8;
    case draco::DT_UINT8:
      return PF::UINT8;
    case draco::DT_INT16:
      return PF::INT16;
    case draco::DT_UINT16:
      return PF::UINT16;
    case draco::DT_INT32:
      return PF::INT32;
    case draco::DT_UINT32:
      return PF::UINT32;
    case draco::DT_FLOAT32:
      return PF::FLOAT32;
    default:
      throw std::runtime_error("Unsupported Draco datatype");
  }
}

size_t rosDatatypeSize(uint8_t datatype) {
  using PF = sensor_msgs::msg::PointField;

  switch (datatype) {
    case PF::INT8:
    case PF::UINT8:
      return 1;
    case PF::INT16:
    case PF::UINT16:
      return 2;
    case PF::INT32:
    case PF::UINT32:
    case PF::FLOAT32:
      return 4;
    case PF::FLOAT64:
      return 8;
    default:
      throw std::runtime_error("Unknown ROS datatype");
  }
}

// #endif  // DRACO_FOUND
