/*
 * Copyright 2025 Davide Faconti
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * You may not use this file except in compliance with the License.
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

#include "rosbag_benchmark.hpp"
#include "cloudini_ros/PointOS1_128.h"
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <stdio.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cstdlib>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>  // for std::setprecision
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_cpp/typesupport_helpers.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_ros/conversion_utils.hpp"
#include "draco_helper.hpp"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/uniform_sampling.h>
#include <pcl/filters/random_sample.h>

struct Statistics {
  int count = 0;
  StatsData lz4_only;
  StatsData zstd_only;
  StatsData lossy;
  StatsData lossy_0p001_no_zstd;
  StatsData lossy_0p01_no_zstd;
  StatsData lossy_0p1_no_zstd;
  StatsData lossy_0p2_no_zstd;
  StatsData lossy_0p5_no_zstd;
  StatsData lossy_lz4;
  StatsData lossy_zstd;
  StatsData lossy_0p001;
  StatsData lossy_0p01;
  StatsData lossy_0p1;
  StatsData lossy_0p2;
  StatsData lossy_0p5;
  StatsData voxel_0p01;
  StatsData voxel_0p02;
  StatsData voxel_0p05;
  StatsData voxel_0p1;
  StatsData voxel_0p2;
  StatsData voxel_0p5;
  StatsData uniform_0p01;
  StatsData uniform_0p02;
  StatsData uniform_0p05;
  StatsData uniform_0p1;
  StatsData uniform_0p2;
  StatsData uniform_0p5;
  StatsData random_0p1;
  StatsData random_0p2;
  StatsData random_0p3;
  StatsData random_0p4;
  StatsData random_0p6;
  StatsData random_0p8;
  StatsData gpcc_0p001;
  StatsData gpcc_0p005;
  StatsData gpcc_0p01;
  StatsData gpcc_0p05;
  StatsData gpcc_0p1;
  StatsData gpcc_0p5;
#ifdef DRACO_FOUND
  StatsData draco_16;
  StatsData draco_14;
  StatsData draco_12;
  StatsData draco_10;
  StatsData draco_8;
  StatsData draco_6;
#endif
};

using PointT = loam::PointOS1_128;
using CloudT = pcl::PointCloud<PointT>;
using CloudTPtr = CloudT::Ptr;

sensor_msgs::msg::PointCloud2 applyVoxelGrid(const sensor_msgs::msg::PointCloud2& ros_cloud, float leaf, StatsData& stats) {

  CloudTPtr cloud(new CloudT);
  pcl::fromROSMsg(ros_cloud, *cloud);
          
  pcl::VoxelGrid<PointT> voxel;
  voxel.setInputCloud(cloud);
  CloudTPtr cloud_out(new CloudT);
  voxel.setLeafSize(leaf, leaf, leaf);

  auto t1 = std::chrono::high_resolution_clock::now();
  voxel.filter(*cloud_out);
  auto t2 = std::chrono::high_resolution_clock::now();

  // Convert to ros msg for size comparison
//   pcl::PointCloud<loam::PointOS1_128_packed> cloud_in_packed = copyCloudToPacked(*cloud);
//   pcl::PointCloud<loam::PointOS1_128_packed> cloud_out_packed = copyCloudToPacked(*cloud_out);

  sensor_msgs::msg::PointCloud2 ros_cloud_in = makeXYZOnlyPointCloud2(*cloud, ros_cloud.header);
  sensor_msgs::msg::PointCloud2 ros_cloud_out = makeXYZOnlyPointCloud2(*cloud_out, ros_cloud.header);

  stats.total_time_usec += std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();
//   stats.total_uncompressed_size += cloud->size() * sizeof(PointT);
  stats.total_uncompressed_size += double(ros_cloud_in.data.size());
  //   stats.total_compressed_size += cloud_out->size() * sizeof(PointT);
  stats.total_compressed_size += ros_cloud_out.data.size();
  stats.total_ratio += static_cast<double>(ros_cloud_out.data.size()) / ros_cloud_in.data.size();

  return ros_cloud_out;
}

sensor_msgs::msg::PointCloud2 applyUniformSampling(const sensor_msgs::msg::PointCloud2& ros_cloud, float radius, StatsData& stats) {

  CloudTPtr cloud(new CloudT);
  pcl::fromROSMsg(ros_cloud, *cloud);

  pcl::UniformSampling<PointT> uniform;
  uniform.setInputCloud(cloud);
  CloudTPtr cloud_out(new CloudT);
  uniform.setRadiusSearch(radius);

  auto t1 = std::chrono::high_resolution_clock::now();
  uniform.filter(*cloud_out);
  auto t2 = std::chrono::high_resolution_clock::now();

//     // Convert to ros msg for size comparison
//   pcl::PointCloud<loam::PointOS1_128_packed> cloud_in_packed = copyCloudToPacked(*cloud);
//   pcl::PointCloud<loam::PointOS1_128_packed> cloud_out_packed = copyCloudToPacked(*cloud_out);
  
  sensor_msgs::msg::PointCloud2 ros_cloud_in = makeXYZOnlyPointCloud2(*cloud, ros_cloud.header);
  sensor_msgs::msg::PointCloud2 ros_cloud_out = makeXYZOnlyPointCloud2(*cloud_out, ros_cloud.header);

  stats.total_time_usec += std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();
  stats.total_uncompressed_size += double(ros_cloud_in.data.size());
  stats.total_compressed_size += ros_cloud_out.data.size();
  stats.total_ratio += static_cast<double>(ros_cloud_out.data.size()) / ros_cloud_in.data.size();

  return ros_cloud_out;
}

sensor_msgs::msg::PointCloud2 applyRandomSampling(const sensor_msgs::msg::PointCloud2& ros_cloud, float r, StatsData& stats) {

  CloudTPtr cloud(new CloudT);
  pcl::fromROSMsg(ros_cloud, *cloud);

  pcl::RandomSample<PointT> random;
  random.setInputCloud(cloud);

  int sample_count = std::max(1, static_cast<int>(r * cloud->size()));
  random.setSample(sample_count);
  CloudTPtr cloud_out(new CloudT);

  auto t1 = std::chrono::high_resolution_clock::now();
  random.filter(*cloud_out);
  auto t2 = std::chrono::high_resolution_clock::now();

      // Convert to ros msg for size comparison
//    pcl::PointCloud<loam::PointOS1_128_packed> cloud_in_packed = copyCloudToPacked(*cloud);
//    pcl::PointCloud<loam::PointOS1_128_packed> cloud_out_packed = copyCloudToPacked(*cloud_out);
   
sensor_msgs::msg::PointCloud2 ros_cloud_in = makeXYZOnlyPointCloud2(*cloud, ros_cloud.header);
sensor_msgs::msg::PointCloud2 ros_cloud_out = makeXYZOnlyPointCloud2(*cloud_out, ros_cloud.header);

  stats.total_time_usec += std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();
  stats.total_uncompressed_size += double(ros_cloud_in.data.size());
  stats.total_compressed_size += ros_cloud_out.data.size();
  stats.total_ratio += static_cast<double>(ros_cloud_out.data.size()) / ros_cloud_in.data.size();

  return ros_cloud_out;
}

void savePCLCloudToPLY(const CloudTPtr& pcl_cloud, const std::string& filename) {
    if (pcl::io::savePLYFileBinary(filename, *pcl_cloud) == 0) {
      std::cout << "Point cloud saved to " << filename << std::endl;
    } else {
      std::cerr << "Failed to save point cloud to " << filename << std::endl;
    }
  }

  struct TimedCommandResult {
  long duration_usec;
  int exit_code;
};

TimedCommandResult runCommandTimed(const std::string& cmd) {
  auto t1 = std::chrono::high_resolution_clock::now();
  int ret = std::system(cmd.c_str());
  auto t2 = std::chrono::high_resolution_clock::now();
  return {std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count(), ret};
}

void applyGPCC(const sensor_msgs::msg::PointCloud2& msg, float r, StatsData& stats, int idx, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub,
    rosbag2_cpp::Writer& rosbag_writer) {

  idx = 123;

//   CloudTPtr cloud(new CloudT);
    // Na wejściu enkodera muszą być tylko pola xyz ewentualnie reflectane / color
  pcl::PointCloud<PointXYZReflectance>::Ptr cloud(new pcl::PointCloud<PointXYZReflectance>()); 
  pcl::fromROSMsg(msg, *cloud);

  std::cout << "Input msg.data.size(): " << (double) msg.data.size() / 1024 / 1024 << std::endl;

  // Zapisz chmurę jako .ply (wejściową)
  std::string ply_filename = "gpcc_output_" + std::to_string(idx) + ".ply";
//   savePCLCloudToPLY(cloud, ply_filename);
  if (pcl::io::savePLYFileBinary(ply_filename, *cloud) == 0) {
    std::cout << "Point cloud saved to " << ply_filename << std::endl;
  } else {
    std::cerr << "Failed to save point cloud to " << ply_filename << std::endl;
  }
  std::uintmax_t input_ply_size = std::filesystem::file_size(ply_filename);
  std::cout << "Input PLY file size " << (double)  input_ply_size / 1024 / 1024 << std::endl;

  // Ścieżki wynikowe dla kodera/dekodera
  std::string encoded_path = "gpcc_encoded_" + std::to_string(r) + "_cloud" + std::to_string(idx) + ".bin";
  std::string decoded_ply = "output_folder/gpcc_decoded_" + std::to_string(r) + "_cloud" + std::to_string(idx) + ".ply";
  // Ścieżka do pakietu cloudini_ros (share) -> g-pcc
  std::filesystem::path gpcc_dir = std::filesystem::path(ament_index_cpp::get_package_share_directory("cloudini_ros")) /
                                   "g-pcc";
  std::filesystem::path encode_script = gpcc_dir / "run_encode.sh";
  std::filesystem::path decode_script = gpcc_dir / "run_decode.sh";

  // Uruchom encode z pomiarem czasu
  std::string encode_cmd = "bash " + encode_script.string() + " " + ply_filename + " " + std::to_string(r) + " " + encoded_path;
  auto encode_result = runCommandTimed(encode_cmd);
  
  std::uintmax_t encoded_size = std::filesystem::file_size(encoded_path);
  std::cout << "Encoded Bin file size " << (double) encoded_size / 1024 / 1024 << std::endl;


  // Uruchom decode z pomiarem czasu
  std::string decode_cmd = "bash " + decode_script.string() + " " + encoded_path + " " + decoded_ply;
  auto decode_result = runCommandTimed(decode_cmd);

  std::uintmax_t decoded_size = std::filesystem::file_size(decoded_ply);
  std::cout << "Decoded PLY file size " << (double) decoded_size / 1024 / 1024 << std::endl;

  // Wczytaj zdekompresowany PLY
//   CloudTPtr decoded_cloud(new CloudT);
  pcl::PointCloud<PointXYZReflectance>::Ptr decoded_cloud(new pcl::PointCloud<PointXYZReflectance>());
  if (pcl::io::loadPLYFile(decoded_ply, *decoded_cloud) != 0) {
    std::cerr << "Failed to load decoded PLY file: " << decoded_ply << std::endl;
    return;
  }
  
  CloudTPtr decoded_cloud_OS1(new CloudT);
  decoded_cloud_OS1->resize(decoded_cloud->size());
  for (size_t i = 0; i < decoded_cloud->size(); ++i) {
    const auto& src = (*decoded_cloud)[i];
    auto& dst = (*decoded_cloud_OS1)[i];
    dst.x = src.x;
    dst.y = src.y;
    dst.z = src.z;
    double t_us = src.refc * 1e6;
    t_us = std::fmod(t_us, 4e9);
    dst.t = static_cast<uint32_t>(t_us);
  }
  decoded_cloud_OS1->width  = decoded_cloud_OS1->size();
  decoded_cloud_OS1->height = 1;
  decoded_cloud_OS1->is_dense = false;  // lub true jeśli wiesz

  sensor_msgs::msg::PointCloud2 out_ros_msg;
  pcl::toROSMsg(*decoded_cloud_OS1, out_ros_msg);
  out_ros_msg.header = msg.header;
  // Konwersja z powrotem do ROS message (jeśli potrzebna dalej)
//   pcl::PointCloud<loam::PointOS1_128_packed> cloud_out_packed = copyCloudToPacked(*decoded_cloud);
//   sensor_msgs::msg::PointCloud2 ros_cloud_out = makePackedPointCloud2(*decoded_cloud, msg.header);
//   (void)ros_cloud_out;  // currently unused
//   std::cout << "Decoded msg.data.size(): " << (double) out_ros_msg.data.size() / 1024 / 1024 << std::endl;

  // Aktualizuj statystyki czasowe (kodowanie + dekodowanie)
  stats.total_time_usec += encode_result.duration_usec;
  stats.total_time_decompress_usec += decode_result.duration_usec;
  stats.total_ratio += double(encoded_size) / double(input_ply_size);
  stats.total_uncompressed_size += double(input_ply_size);
  stats.total_compressed_size += double(encoded_size);

  //pub->publish(out_ros_msg);

//  rclcpp::SerializedMessage serialized_msg;
 // rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serializer;
 // serializer.serialize_message(&out_ros_msg, &serialized_msg);

//uint64_t timestamp =
//  static_cast<uint64_t>(out_ros_msg.header.stamp.sec) * 1'000'000'000ULL +
//  out_ros_msg.header.stamp.nanosec;

rclcpp::Time t_ros(out_ros_msg.header.stamp.sec, out_ros_msg.header.stamp.nanosec);
sensor_msgs::msg::PointCloud2 msg_copy = out_ros_msg;
std::string topic_name;
if (r == 0.001f) topic_name = "/gpcc_0p001";
else if (r == 0.005f) topic_name = "/gpcc_0p005";
else if (r == 0.01f)  topic_name = "/gpcc_0p01";
else if (r == 0.05f)  topic_name = "/gpcc_0p05";
else if (r == 0.1f)   topic_name = "/gpcc_0p1";
else if (r == 0.5f)   topic_name = "/gpcc_0p5";

rosbag_writer.write(
  msg_copy,
  topic_name,
  t_ros
);


//  rosbag2_storage::SerializedBagMessage bag_msg;
  //bag_msg.serialized_data = std::make_shared<rcutils_uint8_array_t>(*serialized_msg.get_rcl_serialized_message());
//    auto serialized = std::make_shared<rcutils_uint8_array_t>();
//    *serialized = serialized_msg.get_rcl_serialized_message();
//    bag_msg.serialized_data = serialized;
//  bag_msg.topic_name = "/points_os1";
 // bag_msg.recv_timestamp = static_cast<uint64_t>(out_ros_msg.header.stamp.sec) * 1'000'000'000ULL + out_ros_msg.header.stamp.nanosec;

 // rosbag_writer.write(bag_msg);
}

sensor_msgs::msg::PointCloud2 decimatePointCloud2(const sensor_msgs::msg::PointCloud2& input, int step_factor) {
  if (step_factor <= 0) {
    throw std::runtime_error("step_factor must be > 0");
  }

  pcl::PCLPointCloud2 pcl_input;
  pcl_conversions::toPCL(input, pcl_input);

  if (pcl_input.point_step == 0) {
    throw std::runtime_error("point_step is zero. Input cloud is empty or invalid");
  }

  pcl::PCLPointCloud2 pcl_output;
  pcl_output.header = pcl_input.header;
  pcl_output.fields = pcl_input.fields;
  pcl_output.is_bigendian = pcl_input.is_bigendian;
  pcl_output.point_step = pcl_input.point_step;
  pcl_output.height = 1;
  pcl_output.is_dense = pcl_input.is_dense;

  size_t point_step = pcl_input.point_step;
  size_t total_points = pcl_input.width * pcl_input.height;

  pcl_output.data.reserve(pcl_input.data.size() / step_factor);

  for (size_t i = 0; i < total_points; i += step_factor) {
    const uint8_t* src = &pcl_input.data[i * point_step];
    pcl_output.data.insert(pcl_output.data.end(), src, src + point_step);
  }

  pcl_output.width = pcl_output.data.size() / point_step;
  pcl_output.row_step = pcl_output.width * pcl_output.point_step;

  sensor_msgs::msg::PointCloud2 output;
  pcl_conversions::moveFromPCL(pcl_output, output);

  return output;
}

void savePCLCloudToPCD(const CloudTPtr& pcl_cloud, const std::string& folder, const std::string& filename) {
  // Create the full path for the file
  std::string full_path = folder + "/" + filename;

  pcl::PCDWriter writer;
  if (writer.writeBinary(full_path, *pcl_cloud) == 0) {
  } else {
    std::cerr << "Failed to save point cloud to " << full_path << std::endl;
  }
}

void savePointCloudToPCD2(
    const sensor_msgs::msg::PointCloud2& ros_cloud, const std::string& folder, const std::string& filename) {
  pcl::PCLPointCloud2 pcl_pc2;

  // Convert from ROS PointCloud2 to PCLPointCloud2
  pcl_conversions::toPCL(ros_cloud, pcl_pc2);

  // Create the full path for the file
  std::string full_path = folder + "/" + filename;

  pcl::PCDWriter writer;
  if (writer.writeBinary(full_path, pcl_pc2) == 0) {
    // std::cout << "Point cloud saved to " << full_path << std::endl;
  } else {
    std::cerr << "Failed to save point cloud to " << full_path << std::endl;
  }
}

void savePointCloudToPCD(const sensor_msgs::msg::PointCloud2& ros_cloud, const std::string& filename) {
  // Tworzenie obiektu PCL PointCloud
  pcl::PointCloud<pcl::PointXYZ> pcl_cloud;

  // Konwersja z sensor_msgs::msg::PointCloud2 na pcl::PointCloud<pcl::PointXYZ>
  pcl::fromROSMsg(ros_cloud, pcl_cloud);

  // Zapis do pliku .pcd
  if (pcl::io::savePCDFile(filename, pcl_cloud) == 0) {
    std::cout << "Point cloud saved to " << filename << std::endl;
  } else {
    std::cerr << "Failed to save point cloud to " << filename << std::endl;
  }
}

void decompress(const std::vector<uint8_t>& compressed_data, sensor_msgs::msg::PointCloud2& msg, StatsData& stats);

void compress(
    const sensor_msgs::msg::PointCloud2& msg, const Cloudini::EncodingInfo& encoding_info, StatsData& stats,
    const std::string& folder, const std::string& method_name, int cnt) {
  Cloudini::PointcloudEncoder encoder(encoding_info);
  static std::vector<uint8_t> compressed_data;
  compressed_data.clear();
  compressed_data.reserve(msg.data.size());
  Cloudini::ConstBufferView input(msg.data.data(), msg.data.size());

  auto t1 = std::chrono::high_resolution_clock::now();
  encoder.encode(input, compressed_data);
  auto t2 = std::chrono::high_resolution_clock::now();

  // Example usage after compression
  sensor_msgs::msg::PointCloud2 decompressed_msg;
  decompress(compressed_data, decompressed_msg, stats);

  // Generate a unique filename
  std::string filename = method_name + "_" + std::to_string(cnt) + ".pcd";

  // Save the decompressed point cloud to the specified folder
  savePointCloudToPCD2(decompressed_msg, folder, filename);

  stats.total_time_usec += std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();
  stats.total_ratio += double(compressed_data.size()) / double(msg.data.size());
  stats.total_uncompressed_size += double(msg.data.size());
  stats.total_compressed_size += double(compressed_data.size());
}

void decompress(const std::vector<uint8_t>& compressed_data, sensor_msgs::msg::PointCloud2& msg, StatsData& stats) {
  Cloudini::PointcloudDecoder decoder;

  // Create a ConstBufferView for the compressed data
  Cloudini::ConstBufferView input(compressed_data.data(), compressed_data.size());

  // Decode the header first
  Cloudini::EncodingInfo decoded_info = Cloudini::DecodeHeader(input);

  // Ensure the output buffer is large enough
  msg.data.resize(decoded_info.width * decoded_info.height * decoded_info.point_step);

  // Set metadata for the PointCloud2 message
  msg.width = decoded_info.width;
  msg.height = decoded_info.height;
  msg.is_dense = true;  // Assuming no NaN points
  msg.point_step = decoded_info.point_step;
  msg.row_step = msg.point_step * msg.width;

  // Convert Cloudini::PointField to sensor_msgs::msg::PointField
  msg.fields.clear();
  for (const auto& field : decoded_info.fields) {
    sensor_msgs::msg::PointField ros_field;
    ros_field.name = field.name;
    ros_field.offset = field.offset;
    ros_field.datatype = static_cast<uint8_t>(field.type);
    ros_field.count = 1;
    msg.fields.push_back(ros_field);
  }

  // Create a BufferView for the output
  Cloudini::BufferView output(msg.data.data(), msg.data.size());

  // Perform the decompression
  auto t1 = std::chrono::high_resolution_clock::now();
  decoder.decode(decoded_info, input, output);  // Use the updated input after decoding the header
  auto t2 = std::chrono::high_resolution_clock::now();

  stats.total_time_decompress_usec += std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();
}

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "Usage: " << argv[0] << " <bag>  <g-pcc resolution> (choose from 0.001, 0.005, 0.01, 0.05, 0.1, 0.5)"  << std::endl;
    return 1;
  }

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("rosbag_benchmark");
  auto pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/gpcc_points", rclcpp::SensorDataQoS());

    rosbag2_cpp::Writer rosbag_writer;

    std::string bag_name = std::string("gpcc_cloud_bag_") + argv[2];
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = bag_name;
    storage_options.storage_id = "mcap";   // albo "mcap"

    rosbag2_cpp::ConverterOptions converter_options;
    converter_options.input_serialization_format = "cdr";
    converter_options.output_serialization_format = "cdr";

    rosbag_writer.open(storage_options, converter_options);


    std::vector<std::string> topics;
    float gpcc_resolution = std::stof(argv[2]);

    if (gpcc_resolution == 0.001) {
        topics = {"/gpcc_0p001"};
    } else if (gpcc_resolution == 0.005) {
        topics = {"/gpcc_0p005"};
    } else if (gpcc_resolution == 0.01) {
        topics = {"/gpcc_0p01"};
    } else if (gpcc_resolution == 0.05) {
        topics = {"/gpcc_0p05"};
    } else if (gpcc_resolution == 0.1) {
        topics = {"/gpcc_0p1"};
    } else if (gpcc_resolution == 0.5) {
        topics = {"/gpcc_0p5"};
    }

for (const auto& t : topics) {
    rosbag2_storage::TopicMetadata topic;
    topic.name = t;
    topic.type = "sensor_msgs/msg/PointCloud2";
    topic.serialization_format = rmw_get_serialization_format();
    topic.offered_qos_profiles = {};  // pusty wektor, nie trzeba
    rosbag_writer.create_topic(topic);
}

std::string imu_topic_name = "/os_cloud_node/imu"; // IMU from Ouster - OK
    rosbag2_storage::TopicMetadata imu_topic;
    imu_topic.name = imu_topic_name; 
    imu_topic.type = "sensor_msgs/msg/Imu";
    imu_topic.serialization_format = rmw_get_serialization_format();
    imu_topic.offered_qos_profiles = {};
    rosbag_writer.create_topic(imu_topic);

  rosbag2_cpp::Reader reader;
  reader.open(argv[1]);

  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serialization;

  std::unordered_map<std::string, Statistics> statistics_by_topic;

  int cnt = 0;
  bool imu_found = false;
  for (const auto& it : reader.get_all_topics_and_types()) {
    if (it.type == "sensor_msgs/msg/PointCloud2") {
      std::cout << "Found PointCloud2 topic: " << it.name << std::endl;
      statistics_by_topic[it.name] = Statistics();
    }
    if (it.name == imu_topic_name && it.type == "sensor_msgs/msg/Imu") {
      imu_found = true;
      std::cout << "Found IMU topic" << std::endl;
    }
  }

  std::vector<int> decimation_factors = {1};

  while (rclcpp::ok() && reader.has_next()) {
    rosbag2_storage::SerializedBagMessageSharedPtr msg = reader.read_next();

    // if (msg->topic_name == "/os_cloud_node/imu") {
    //     rosbag_writer.write(msg);
    //     continue;
    //   }

      if (msg->topic_name == "/os_cloud_node/imu") {
        // Skopiuj wiadomość do nowego wskaźnika
        auto msg_copy = std::make_shared<rosbag2_storage::SerializedBagMessage>();
        msg_copy->topic_name = msg->topic_name;
        msg_copy->serialized_data = std::vector<uint8_t>(msg->serialized_data->begin(),
                                                         msg->serialized_data->end());
        msg_copy->time_stamp = msg->time_stamp;

        // teraz możesz bezpiecznie zapisać
        rosbag_writer.write(msg_copy);
        continue;
    }

    if (!statistics_by_topic.contains(msg->topic_name)) {
      continue;
    }

//    if (cnt++ % 10 != 0) {
//      continue;
//    }

    rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);
    auto ros_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    serialization.deserialize_message(&serialized_msg, ros_msg.get());

    for (int factor : decimation_factors) {
      sensor_msgs::msg::PointCloud2 decimated_cloud2 = decimatePointCloud2(*ros_msg, factor);

     CloudTPtr pcl_xyzitd(new CloudT);
        pcl::fromROSMsg(decimated_cloud2, *pcl_xyzitd);

//      Wyświetlenie rozmiaru oryginalnego ROS2
      std::cout << "Original ROS2 PointCloud2 size: " << decimated_cloud2.data.size() << " bytes" << std::endl;

      sensor_msgs::msg::PointCloud2 ros_cloud_xyz_only = makeXYZReflectancePointCloud2(*pcl_xyzitd, decimated_cloud2.header);
      std::cout << "ROS2 PointCloud2 XYZ onlysize: " << ros_cloud_xyz_only.data.size() << " bytes" << std::endl;
      static int cnt1 = 0;
      //savePointCloudToPCD2(ros_cloud_xyz_only, "output_folder", "xyz_only_" + std::to_string(cnt1++) + ".pcd");
      sensor_msgs::msg::PointCloud2 & decimated_cloud  = ros_cloud_xyz_only;

      // Create virtual topic name
      std::stringstream virtual_topic_name;
      virtual_topic_name << msg->topic_name << "_decim_" << factor;
      // Ensure Statistics object exists
      if (!statistics_by_topic.contains(virtual_topic_name.str())) {
        statistics_by_topic[virtual_topic_name.str()] = Statistics();
      }
      auto& statistics = statistics_by_topic[virtual_topic_name.str()];
      // 100 microns resolution!
      Cloudini::EncodingInfo encoding_info = Cloudini::ConvertToEncodingInfo(decimated_cloud, 0.0001F);

      if (statistics.count == 0) {
        std::cout << "Topic [" << virtual_topic_name.str() << "] has fields:\n";
        for (const auto& field : encoding_info.fields) {
          std::cout << " - " << field.name << " (" << Cloudini::ToString(field.type) << ")\n";
        }
        std::cout << std::endl;
      }

    //   encoding_info.encoding_opt = Cloudini::EncodingOptions::NONE;
    //   encoding_info.compression_opt = Cloudini::CompressionOption::LZ4;
    //   compress(decimated_cloud, encoding_info, statistics.lz4_only, "output_folder", "lz4_only", statistics.count);

    //   encoding_info.encoding_opt = Cloudini::EncodingOptions::NONE;
    //   encoding_info.compression_opt = Cloudini::CompressionOption::ZSTD;
    //   compress(decimated_cloud, encoding_info, statistics.zstd_only, "output_folder", "zstd_only", statistics.count);

    //   encoding_info.encoding_opt = Cloudini::EncodingOptions::LOSSY;
    //   encoding_info.compression_opt = Cloudini::CompressionOption::LZ4;
    //   compress(
    //       decimated_cloud, encoding_info, statistics.lossy_lz4, "output_folder", "cloudini_0p0001_lz4",
    //       statistics.count);

    //   encoding_info.encoding_opt = Cloudini::EncodingOptions::LOSSY;
    //   encoding_info.compression_opt = Cloudini::CompressionOption::ZSTD;
    //   compress(
    //       decimated_cloud, encoding_info, statistics.lossy_zstd, "output_folder", "cloudini_0p0001_zstd",
    //       statistics.count);

    //   encoding_info.compression_opt = Cloudini::CompressionOption::NONE;
    //   compress(
    //       decimated_cloud, encoding_info, statistics.lossy, "output_folder", "cloudini_0p0001_none", statistics.count);

    //   Cloudini::EncodingInfo encoding_info_0p001 = Cloudini::ConvertToEncodingInfo(decimated_cloud, 0.001F);
    //   encoding_info_0p001.encoding_opt = Cloudini::EncodingOptions::LOSSY;
    //   encoding_info_0p001.compression_opt = Cloudini::CompressionOption::ZSTD;
    //   compress(
    //       decimated_cloud, encoding_info_0p001, statistics.lossy_0p001, "output_folder", "cloudini_0p001_zstd",
    //       statistics.count);

    //   encoding_info_0p001.compression_opt = Cloudini::CompressionOption::NONE;
    //   compress(
    //       decimated_cloud, encoding_info_0p001, statistics.lossy_0p001_no_zstd, "output_folder",
    //       "cloudini_0p001_no_zstd", statistics.count);

    //   Cloudini::EncodingInfo encoding_info_0p01 = Cloudini::ConvertToEncodingInfo(decimated_cloud, 0.01F);
    //   encoding_info_0p01.encoding_opt = Cloudini::EncodingOptions::LOSSY;
    //   encoding_info_0p01.compression_opt = Cloudini::CompressionOption::ZSTD;
    //   compress(
    //       decimated_cloud, encoding_info_0p01, statistics.lossy_0p01, "output_folder", "cloudini_0p01_zstd",
    //       statistics.count);

    //   encoding_info_0p01.compression_opt = Cloudini::CompressionOption::NONE;
    //   compress(
    //       decimated_cloud, encoding_info_0p01, statistics.lossy_0p01_no_zstd, "output_folder", "cloudini_0p01_no_zstd",
    //       statistics.count);

    //   Cloudini::EncodingInfo encoding_info_0p1 = Cloudini::ConvertToEncodingInfo(decimated_cloud, 0.1F);
    //   encoding_info_0p1.encoding_opt = Cloudini::EncodingOptions::LOSSY;
    //   encoding_info_0p1.compression_opt = Cloudini::CompressionOption::ZSTD;
    //   compress(
    //       decimated_cloud, encoding_info_0p1, statistics.lossy_0p1, "output_folder", "cloudini_0p1_zstd",
    //       statistics.count);

    //   encoding_info_0p1.compression_opt = Cloudini::CompressionOption::NONE;
    //   compress(
    //       decimated_cloud, encoding_info_0p1, statistics.lossy_0p1_no_zstd, "output_folder", "cloudini_0p1_no_zstd",
    //       statistics.count);

    //   Cloudini::EncodingInfo encoding_info_0p2 = Cloudini::ConvertToEncodingInfo(decimated_cloud, 0.2F);
    //   encoding_info_0p2.encoding_opt = Cloudini::EncodingOptions::LOSSY;
    //   encoding_info_0p2.compression_opt = Cloudini::CompressionOption::ZSTD;
    //   compress(
    //       decimated_cloud, encoding_info_0p2, statistics.lossy_0p2, "output_folder", "cloudini_0p2_zstd",
    //       statistics.count);

    //   encoding_info_0p2.compression_opt = Cloudini::CompressionOption::NONE;
    //   compress(
    //       decimated_cloud, encoding_info_0p2, statistics.lossy_0p2_no_zstd, "output_folder", "cloudini_0p2_no_zstd",
    //       statistics.count);

    //   Cloudini::EncodingInfo encoding_info_0p5 = Cloudini::ConvertToEncodingInfo(decimated_cloud, 0.5F);
    //   encoding_info_0p5.encoding_opt = Cloudini::EncodingOptions::LOSSY;
    //   encoding_info_0p5.compression_opt = Cloudini::CompressionOption::ZSTD;
    //   compress(
    //       decimated_cloud, encoding_info_0p5, statistics.lossy_0p5, "output_folder", "cloudini_0p5_zstd",
    //       statistics.count);

    //   encoding_info_0p5.compression_opt = Cloudini::CompressionOption::NONE;
    //   compress(
    //       decimated_cloud, encoding_info_0p5, statistics.lossy_0p5_no_zstd, "output_folder", "cloudini_0p5_no_zstd",
    //       statistics.count);

    //   // Voxel filters
    //   struct VoxelJob {
    //     float leaf_size;
    //     StatsData* stats;
    //   };
    //   VoxelJob voxel_jobs[] = {
    //       {0.01, &statistics.voxel_0p01},
    //       {0.02, &statistics.voxel_0p02},
    //       {0.05, &statistics.voxel_0p05},
    //       {0.1, &statistics.voxel_0p1},
    //       {0.2, &statistics.voxel_0p2},
    //       {0.5, &statistics.voxel_0p5}
    //   };

    //   for (const auto& job : voxel_jobs) {
    //     sensor_msgs::msg::PointCloud2 voxel_cloud = applyVoxelGrid(decimated_cloud, job.leaf_size, *job.stats);
    //     savePointCloudToPCD2(
    //         voxel_cloud, "output_folder",
    //         "voxel_" + std::to_string(job.leaf_size) + "_cloud" + std::to_string(statistics.count) + ".pcd");
    //   }

    //   struct UniformJob {
    //     float leaf_size;
    //     StatsData* stats;
    //   };
    //   UniformJob uniform_jobs[] = {
    //       {0.01, &statistics.uniform_0p01},
    //       {0.02, &statistics.uniform_0p02},
    //       {0.05, &statistics.uniform_0p05},
    //       {0.1, &statistics.uniform_0p1},
    //       {0.2, &statistics.uniform_0p2},
    //       {0.5, &statistics.uniform_0p5},
    //   };
    //   for (const auto& job : uniform_jobs) {
    //     sensor_msgs::msg::PointCloud2 uniform_cloud = applyUniformSampling(decimated_cloud, job.leaf_size, *job.stats);
    //     savePointCloudToPCD2(
    //         uniform_cloud, "output_folder",
    //         "uniform_" + std::to_string(job.leaf_size) + "_cloud" + std::to_string(statistics.count) + ".pcd");
    //   }

    //   struct RandomJob {
    //     float leaf_size;
    //     StatsData* stats;
    //   };
    //   RandomJob random_jobs[] = {
    //     {0.1, &statistics.random_0p1},
    //     {0.2, &statistics.random_0p2},
    //     {0.3, &statistics.random_0p3},
    //     {0.4, &statistics.random_0p4},
    //     {0.6, &statistics.random_0p6},
    //     {0.8, &statistics.random_0p8},
    //   };

    //     for (const auto& job : random_jobs) {
    //     sensor_msgs::msg::PointCloud2 random_cloud = applyRandomSampling(decimated_cloud, job.leaf_size, *job.stats);
    //     savePointCloudToPCD2(
    //         random_cloud, "output_folder",
    //         "random_" + std::to_string(job.leaf_size) + "_cloud" + std::to_string(statistics.count) + ".pcd");
    //   }

      StatsData gpcc_0p001;
      StatsData gpcc_0p005;
      StatsData gpcc_0p01;
      StatsData gpcc_0p05;
      StatsData gpcc_0p1;
      StatsData gpcc_0p5;

      struct GPCCJob {
        float quant_scale;
        StatsData* stats;
      };
      GPCCJob gpcc_jobs[] = {
        {0.001, &statistics.gpcc_0p001},
        {0.005, &statistics.gpcc_0p005},
        {0.01, &statistics.gpcc_0p01},
        {0.05, &statistics.gpcc_0p05},
        {0.1, &statistics.gpcc_0p1},
        {0.5, &statistics.gpcc_0p5},
      };

      for (const auto& job : gpcc_jobs) {
        if (std::abs(gpcc_resolution - job.quant_scale) < 1e-9)
            applyGPCC(decimated_cloud, job.quant_scale, *job.stats, statistics.count, pub, rosbag_writer);
      }

      // #ifdef DRACO_FOUND

    //   struct DracoJob {
    //     int quant_level;
    //     StatsData* stats;
    //   };

    //   DracoJob jobs[] = {
    //       {16, &statistics.draco_16}, {14, &statistics.draco_14}, {12, &statistics.draco_12},
    //       {10, &statistics.draco_10}, {8, &statistics.draco_8},   {6, &statistics.draco_6},
    //   };

    //   // Loop over all jobs
    //   for (const auto& job : jobs) {
    //     try {
    //       std::vector<char> compressed_data;

    //       // Compress
    //       compressDraco(decimated_cloud, encoding_info, *job.stats, job.quant_level, compressed_data);

    //       // Decompress
    //       sensor_msgs::msg::PointCloud2 decompressed_msg;
    //       decompressDraco(compressed_data, decompressed_msg, *job.stats);

    //       // Save decompressed point cloud
    //       savePointCloudToPCD2(
    //           decompressed_msg, "output_folder",
    //           "draco_" + std::to_string(job.quant_level) + "_decompressed_cloud" + std::to_string(statistics.count) +
    //               ".pcd");

    //     } catch (const std::exception& e) {
    //       std::cerr << "Error during compression/decompression for quant level " << job.quant_level << ": " << e.what()
    //                 << std::endl;
    //     }
    //   }

      statistics.count++;
    }
  }

  //------------------------------------------------------------
  for (const auto& [topic, stat] : statistics_by_topic) {
    // Skip topics with zero count (not processed)
    if (stat.count == 0) {
      continue;
    }

    double dcount = double(stat.count);
    std::cout << "Topic: " << topic << std::endl;
    std::cout << "  Count: " << stat.count << std::endl;
    // printf(
    //     "  [LZ4 only]      ratio: %.3f time (usec): %ld decompression time (usec): %ld uncompressed size: %.2f "
    //     "compressed size: %.2f\n",
    //     stat.lz4_only.total_ratio / dcount, stat.lz4_only.total_time_usec / stat.count,
    //     stat.lz4_only.total_time_decompress_usec / stat.count,
    //     stat.lz4_only.total_uncompressed_size / dcount / 1024 / 1024,
    //     stat.lz4_only.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [ZSTD only]     ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: %.2f\n",
    //     stat.zstd_only.total_ratio / dcount, stat.zstd_only.total_time_usec / stat.count,
    //     stat.zstd_only.total_time_decompress_usec / stat.count,
    //     stat.zstd_only.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Cloudini only]  ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: %.2f\n",
    //     stat.lossy.total_ratio / dcount, stat.lossy.total_time_usec / stat.count,
    //     stat.lossy.total_time_decompress_usec / stat.count, stat.lossy.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Cloudini-LZ4]   ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: %.2f\n",
    //     stat.lossy_lz4.total_ratio / dcount, stat.lossy_lz4.total_time_usec / stat.count,
    //     stat.lossy_lz4.total_time_decompress_usec / stat.count,
    //     stat.lossy_lz4.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Cloudini-ZSTD 0p0001]  ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: "
    //     "%.2f\n",
    //     stat.lossy_zstd.total_ratio / dcount, stat.lossy_zstd.total_time_usec / stat.count,
    //     stat.lossy_zstd.total_time_decompress_usec / stat.count,
    //     stat.lossy_zstd.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Cloudini-ZSTD  0p001]  ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: "
    //     "%.2f\n",
    //     stat.lossy_0p001.total_ratio / dcount, stat.lossy_0p001.total_time_usec / stat.count,
    //     stat.lossy_0p001.total_time_decompress_usec / stat.count,
    //     stat.lossy_0p001.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Cloudini-ZSTD 0p01]  ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: %.2f\n",
    //     stat.lossy_0p01.total_ratio / dcount, stat.lossy_0p01.total_time_usec / stat.count,
    //     stat.lossy_0p01.total_time_decompress_usec / stat.count,
    //     stat.lossy_0p01.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Cloudini-ZSTD 0p1]  ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: %.2f\n",
    //     stat.lossy_0p1.total_ratio / dcount, stat.lossy_0p1.total_time_usec / stat.count,
    //     stat.lossy_0p1.total_time_decompress_usec / stat.count,
    //     stat.lossy_0p1.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Cloudini-ZSTD 0p2]  ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: %.2f\n",
    //     stat.lossy_0p2.total_ratio / dcount, stat.lossy_0p2.total_time_usec / stat.count,
    //     stat.lossy_0p2.total_time_decompress_usec / stat.count,
    //     stat.lossy_0p2.total_compressed_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Cloudini-ZSTD 0p5]  ratio: %.3f time (usec): %ld decompression time (usec): %ld compressed size: %.2f\n",
    //     stat.lossy_0p5.total_ratio / dcount, stat.lossy_0p5.total_time_usec / stat.count,
    //     stat.lossy_0p5.total_time_decompress_usec / stat.count,
    //     stat.lossy_0p5.total_compressed_size / dcount / 1024 / 1024);

    // printf("PCL stats written to file only due to large output\n");

#ifdef DRACO_FOUND
    // printf(
    //     "  [Draco 16]     ratio: %.3f time (usec): %ld compressed size: %.2f\n  Draco 16 + ZSTD ratio: %.3f time "
    //     "(usec): %ld compressed size: %.2f\n",
    //     stat.draco_16.total_ratio / dcount, stat.draco_16.total_time_usec / stat.count,
    //     stat.draco_16.total_compressed_size / dcount / 1024 / 1024, stat.draco_16.total_ratio_zstd / dcount,
    //     stat.draco_16.total_time_zstd_usec / stat.count,
    //     stat.draco_16.total_compressed_zstd_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Draco 14]     ratio: %.3f time (usec): %ld compressed size: %.2f\n  Draco 14 + ZSTD ratio: %.3f time "
    //     "(usec): %ld compressed size: %.2f\n",
    //     stat.draco_14.total_ratio / dcount, stat.draco_14.total_time_usec / stat.count,
    //     stat.draco_14.total_compressed_size / dcount / 1024 / 1024, stat.draco_14.total_ratio_zstd / dcount,
    //     stat.draco_14.total_time_zstd_usec / stat.count,
    //     stat.draco_14.total_compressed_zstd_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Draco 12]     ratio: %.3f time (usec): %ld compressed size: %.2f\n Draco 12 + ZSTD ratio: %.3f time "
    //     "(usec): %ld compressed size: %.2f\n",
    //     stat.draco_12.total_ratio / dcount, stat.draco_12.total_time_usec / stat.count,
    //     stat.draco_12.total_compressed_size / dcount / 1024 / 1024, stat.draco_12.total_ratio_zstd / dcount,
    //     stat.draco_12.total_time_zstd_usec / stat.count,
    //     stat.draco_12.total_compressed_zstd_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Draco 10]     ratio: %.3f time (usec): %ld compressed size: %.2f\n Draco 10 + ZSTD ratio: %.3f time "
    //     "(usec): %ld compressed size: %.2f\n",
    //     stat.draco_10.total_ratio / dcount, stat.draco_10.total_time_usec / stat.count,
    //     stat.draco_10.total_compressed_size / dcount / 1024 / 1024, stat.draco_10.total_ratio_zstd / dcount,
    //     stat.draco_10.total_time_zstd_usec / stat.count,
    //     stat.draco_10.total_compressed_zstd_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Draco 8]     ratio: %.3f time (usec): %ld compressed size: %.2f\n Draco 8 + ZSTD ratio: %.3f time "
    //     "(usec): "
    //     "%ld compressed size: %.2f\n",
    //     stat.draco_8.total_ratio / dcount, stat.draco_8.total_time_usec / stat.count,
    //     stat.draco_8.total_compressed_size / dcount / 1024 / 1024, stat.draco_8.total_ratio_zstd / dcount,
    //     stat.draco_8.total_time_zstd_usec / stat.count, stat.draco_8.total_compressed_zstd_size / dcount / 1024 / 1024);
    // printf(
    //     "  [Draco 6]     ratio: %.3f time (usec): %ld compressed size: %.2f\n Draco 6 + ZSTD ratio: %.3f time "
    //     "(usec): "
    //     "%ld compressed size: %.2f\n",
    //     stat.draco_6.total_ratio / dcount, stat.draco_6.total_time_usec / stat.count,
    //     stat.draco_6.total_compressed_size / dcount / 1024 / 1024, stat.draco_6.total_ratio_zstd / dcount,
    //     stat.draco_6.total_time_zstd_usec / stat.count, stat.draco_6.total_compressed_zstd_size / dcount / 1024 / 1024);

#endif
    std::cout << std::endl;
  }

//   {
//     std::ofstream csv("compression_stats.csv");
//     csv << "topic,method,ratio,time_usec,decompress_usec,uncompressed_MB,compressed_MB\n";

//     for (const auto& [topic, stat] : statistics_by_topic) {
//       if (stat.count == 0) {
//         continue;  // skip invalid topics
//       }

//       double dcount = static_cast<double>(stat.count);

//       // Helper lambda for Cloudini / other methods
//       auto write_method = [&](const std::string& method_name, const auto& m) {
//         csv << topic << "," << method_name << "," << (m.total_ratio / dcount) << "," << (m.total_time_usec / stat.count)
//             << "," << (m.total_time_decompress_usec / stat.count) << ","
//             << (m.total_uncompressed_size / dcount / 1024.0 / 1024.0) << ","
//             << (m.total_compressed_size / dcount / 1024.0 / 1024.0) << "\n";
//       };

//       // Cloudini / Cloudini-LZ4 / Cloudini-ZSTD variants
//       write_method("ZSTD only", stat.zstd_only);
//       write_method("LZ4 only", stat.lz4_only);
//       write_method("Cloudini 0p0001", stat.lossy);
//       write_method("Cloudini 0p001", stat.lossy_0p001_no_zstd);
//       write_method("Cloudini 0p01", stat.lossy_0p01_no_zstd);
//       write_method("Cloudini 0p1", stat.lossy_0p1_no_zstd);
//       write_method("Cloudini 0p2", stat.lossy_0p2_no_zstd);
//       write_method("Cloudini 0p5", stat.lossy_0p5_no_zstd);
//       write_method("Cloudini-LZ4 0p0001", stat.lossy_lz4);
//       write_method("Cloudini-ZSTD 0p0001", stat.lossy_zstd);
//       write_method("Cloudini-ZSTD 0p001", stat.lossy_0p001);
//       write_method("Cloudini-ZSTD 0p01", stat.lossy_0p01);
//       write_method("Cloudini-ZSTD 0p1", stat.lossy_0p1);
//       write_method("Cloudini-ZSTD 0p2", stat.lossy_0p2);
//       write_method("Cloudini-ZSTD 0p5", stat.lossy_0p5);

//       auto write_draco = [&](const auto& draco_stat, int bits) {
//         // Draco without ZSTD
//         csv << topic << ",Draco " << bits << "," << (draco_stat.total_ratio / dcount) << ","
//             << (draco_stat.total_time_usec / stat.count) << "," << (draco_stat.total_time_decompress_usec / stat.count)
//             << "," << (draco_stat.total_uncompressed_size / dcount / 1024.0 / 1024.0) << ","
//             << (draco_stat.total_compressed_size / dcount / 1024.0 / 1024.0) << "\n";

//         // Draco + ZSTD
//         csv << topic << ",Draco " << bits << " + ZSTD," << (draco_stat.total_ratio_zstd / dcount) << ","
//             << (draco_stat.total_time_zstd_usec / stat.count) << ","
//             << ((draco_stat.total_time_decompress_usec + draco_stat.total_time_decompress_zstd_only_usec) / stat.count)
//             << "," << (draco_stat.total_uncompressed_size / dcount / 1024.0 / 1024.0) << ","
//             << (draco_stat.total_compressed_zstd_size / dcount / 1024.0 / 1024.0) << "\n";
//       };

//       write_draco(stat.draco_16, 16);
//       write_draco(stat.draco_14, 14);
//       write_draco(stat.draco_12, 12);
//       write_draco(stat.draco_10, 10);
//       write_draco(stat.draco_8, 8);
//       write_draco(stat.draco_6, 6);

//     auto write_pcl_stats = [&](const StatsData& pcl_stat, const std::string& method_name, float filter_size) {
//       csv << topic << "," << method_name << " " << filter_size << "," << (pcl_stat.total_ratio / dcount) << ","
//         << (pcl_stat.total_time_usec / stat.count) << "," << (pcl_stat.total_time_decompress_usec / stat.count)
//         << "," << (pcl_stat.total_uncompressed_size / dcount / 1024.0 / 1024.0) << ","
//         << (pcl_stat.total_compressed_size / dcount / 1024.0 / 1024.0) << "\n";
//       std::cout << "  [" << method_name << " " << filter_size << "]"
//             << " ratio: " << (pcl_stat.total_ratio / dcount)
//             << " time (usec): " << (pcl_stat.total_time_usec / stat.count)
//             << " decompress_usec: " << (pcl_stat.total_time_decompress_usec / stat.count)
//             << " uncompressed_MB: " << (pcl_stat.total_uncompressed_size / dcount / 1024.0 / 1024.0)
//             << " compressed_MB: " << (pcl_stat.total_compressed_size / dcount / 1024.0 / 1024.0)
//             << std::endl;
//     };

//       write_pcl_stats(stat.voxel_0p01, "voxel", 0.01f);
//       write_pcl_stats(stat.voxel_0p02, "voxel", 0.02f);
//       write_pcl_stats(stat.voxel_0p05, "voxel", 0.05f);
//       write_pcl_stats(stat.voxel_0p1, "voxel", 0.1f);
//       write_pcl_stats(stat.voxel_0p2, "voxel", 0.2f);
//       write_pcl_stats(stat.voxel_0p5, "voxel", 0.5f);

//       write_pcl_stats(stat.uniform_0p01, "uniform", 0.01f);
//       write_pcl_stats(stat.uniform_0p02, "uniform", 0.02f);
//       write_pcl_stats(stat.uniform_0p05, "uniform", 0.05f);
//       write_pcl_stats(stat.uniform_0p1, "uniform", 0.1f);
//       write_pcl_stats(stat.uniform_0p2, "uniform", 0.2f);
//       write_pcl_stats(stat.uniform_0p5, "uniform", 0.5f);

//       write_pcl_stats(stat.random_0p1, "random", 0.1f);
//       write_pcl_stats(stat.random_0p2, "random", 0.2f);
//       write_pcl_stats(stat.random_0p3, "random", 0.3f);
//       write_pcl_stats(stat.random_0p4, "random", 0.4f);
//       write_pcl_stats(stat.random_0p6, "random", 0.6f);
//       write_pcl_stats(stat.random_0p8, "random", 0.8f);

//       write_pcl_stats(stat.gpcc_0p001, "g-pcc", 0.001f);
//       write_pcl_stats(stat.gpcc_0p005, "g-pcc", 0.005f);
//       write_pcl_stats(stat.gpcc_0p01, "g-pcc", 0.01f);
//       write_pcl_stats(stat.gpcc_0p05, "g-pcc", 0.05f);
//       write_pcl_stats(stat.gpcc_0p1, "g-pcc", 0.1f);
//       write_pcl_stats(stat.gpcc_0p5, "g-pcc", 0.5f);

//     }

//     csv.close();
//     std::cout << "Saved statistics to compression_stats.csv\n";
//   }
  return 0;
}
