#pragma once

#define PCL_NO_PRECOMPILE

#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>
#include <Eigen/Core>
#include <cstdint>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/uniform_sampling.h>
#include <pcl/filters/random_sample.h>
#include <pcl/filters/filter.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace loam {

struct EIGEN_ALIGN16 PointOS1_128
{
    PCL_ADD_POINT4D;  // x, y, z, padding
    float intensity;
    uint32_t t;
    uint16_t reflectivity;
    uint8_t ring;
    uint16_t ambient;
    uint32_t range;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    static inline PointOS1_128 make(float x, float y, float z, float intensity,
                                    uint32_t t, uint16_t reflectivity, uint8_t ring,
                                    uint16_t ambient, uint32_t range)
    {
        PointOS1_128 pt;
        pt.x = x;
        pt.y = y;
        pt.z = z;
        pt.intensity = intensity;
        pt.t = t;
        pt.reflectivity = reflectivity;
        pt.ring = ring;
        pt.ambient = ambient;
        pt.range = range;
        return pt;
    }
};

struct __attribute__((packed)) PointOS1_128_packed {
    float x;
    float y;
    float z;
    float intensity;
    uint32_t t;
    uint16_t reflectivity;
    uint8_t ring;
    uint16_t ambient;
    uint32_t range;
};

} // namespace loam

// Rejestracja typu w PCL
POINT_CLOUD_REGISTER_POINT_STRUCT(
    loam::PointOS1_128,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (uint32_t, t, t)
    (uint16_t, reflectivity, reflectivity)
    (uint8_t, ring, ring)
    (uint16_t, ambient, ambient)
    (uint32_t, range, range)
)

struct EIGEN_ALIGN16 PointXYZReflectance
{
  PCL_ADD_POINT4D;
  uint32_t reflectance;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

POINT_CLOUD_REGISTER_POINT_STRUCT(
    PointXYZReflectance,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (uint16_t, reflectance, reflectance)
)

// Funkcja: kopiowanie z klasycznego Cloud -> packed (np. do serializacji)
inline pcl::PointCloud<loam::PointOS1_128_packed> copyCloudToPacked(const pcl::PointCloud<loam::PointOS1_128>& src) {
    pcl::PointCloud<loam::PointOS1_128_packed> out;
    out.header = src.header;
    out.width = src.width;
    out.height = src.height;
    out.is_dense = src.is_dense;
    out.reserve(src.size());
    for (const auto& pt : src) {
        loam::PointOS1_128_packed pkt;
        pkt.x = pt.x;
        pkt.y = pt.y;
        pkt.z = pt.z;
        pkt.intensity = pt.intensity;
        pkt.t = pt.t;
        pkt.reflectivity = pt.reflectivity;
        pkt.ring = pt.ring;
        pkt.ambient = pt.ambient;
        pkt.range = pt.range;
        out.emplace_back(pkt);
    }
    return out;
}
// Funkcja: kopiowanie z packed -> klasycznego (np. po odczycie binarnym)
inline pcl::PointCloud<loam::PointOS1_128> copyCloudFromPacked(const pcl::PointCloud<loam::PointOS1_128_packed>& src) {
    pcl::PointCloud<loam::PointOS1_128> out;
    out.header = src.header;
    out.width = src.width;
    out.height = src.height;
    out.is_dense = src.is_dense;
    out.reserve(src.size());
    for (const auto& pt : src) {
        loam::PointOS1_128 pkt;
        pkt.x = pt.x;
        pkt.y = pt.y;
        pkt.z = pt.z;
        pkt.intensity = pt.intensity;
        pkt.t = pt.t;
        pkt.reflectivity = pt.reflectivity;
        pkt.ring = pt.ring;
        pkt.ambient = pt.ambient;
        pkt.range = pt.range;
        // UWAGA: Jeśli używasz wersji z PCL_ADD_POINT4D, może być potrzeba pkt.data[3] = 1.f;
        out.emplace_back(pkt);
    }
    return out;
}

// Funkcja: manualnie buduje PointCloud2 bez paddingu
inline sensor_msgs::msg::PointCloud2 makePackedPointCloud2(const pcl::PointCloud<loam::PointOS1_128_packed>& pcl_cloud, const std_msgs::msg::Header& header) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header = header;
    msg.height = 1;
    msg.width = pcl_cloud.size();
    msg.is_dense = pcl_cloud.is_dense;

    size_t offset = 0;
    auto add_field = [&](const std::string& name, uint8_t datatype, uint32_t count, size_t size) {
        sensor_msgs::msg::PointField field;
        field.name = name;
        field.offset = offset;
        field.datatype = datatype;
        field.count = count;
        msg.fields.push_back(field);
        offset += count * size;
    };
    add_field("x", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
    add_field("y", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
    add_field("z", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
    add_field("intensity", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
    add_field("t", sensor_msgs::msg::PointField::UINT32, 1, 4);
    add_field("reflectivity", sensor_msgs::msg::PointField::UINT16, 1, 2);
    add_field("ring", sensor_msgs::msg::PointField::UINT8, 1, 1);
    add_field("ambient", sensor_msgs::msg::PointField::UINT16, 1, 2);
    add_field("range", sensor_msgs::msg::PointField::UINT32, 1, 4);

    msg.point_step = offset; // 29 bajtów
    msg.row_step = msg.point_step * msg.width;
    msg.data.resize(msg.row_step * msg.height);

    for (size_t i = 0; i < pcl_cloud.size(); ++i) {
        uint8_t* ptr = &msg.data[i * msg.point_step];
        const auto& pt = pcl_cloud[i];
        size_t ofs = 0;
        memcpy(ptr + ofs, &pt.x, 4); ofs += 4;
        memcpy(ptr + ofs, &pt.y, 4); ofs += 4;
        memcpy(ptr + ofs, &pt.z, 4); ofs += 4;
        memcpy(ptr + ofs, &pt.intensity, 4); ofs += 4;
        memcpy(ptr + ofs, &pt.t, 4); ofs += 4;
        memcpy(ptr + ofs, &pt.reflectivity, 2); ofs += 2;
        memcpy(ptr + ofs, &pt.ring, 1); ofs += 1;
        memcpy(ptr + ofs, &pt.ambient, 2); ofs += 2;
        memcpy(ptr + ofs, &pt.range, 4); ofs += 4;
    }
    return msg;
}


// Funkcja: manualnie buduje PointCloud2 tylko z XYZ (bez paddingu i dodatkowych pól)
inline sensor_msgs::msg::PointCloud2 makeXYZOnlyPointCloud2(const pcl::PointCloud<loam::PointOS1_128>& pcl_cloud,
                                                             const std_msgs::msg::Header& header)
{
    sensor_msgs::msg::PointCloud2 msg;
    msg.header = header;
    msg.height = 1;
    msg.width  = pcl_cloud.size();
    msg.is_dense = pcl_cloud.is_dense;

    size_t offset = 0;
    auto add_field = [&](const std::string& name, uint8_t datatype, uint32_t count, size_t size) {
        sensor_msgs::msg::PointField field;
        field.name     = name;
        field.offset   = offset;
        field.datatype = datatype;
        field.count    = count;
        msg.fields.push_back(field);
        offset += count * size;
    };

    // Dodajemy tylko pola XYZ
    add_field("x", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
    add_field("y", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
    add_field("z", sensor_msgs::msg::PointField::FLOAT32, 1, 4);

    msg.point_step = offset; // 12 bajtów na punkt
    msg.row_step   = msg.point_step * msg.width;
    msg.data.resize(msg.row_step * msg.height);

    for (size_t i = 0; i < pcl_cloud.size(); ++i) {
        uint8_t* ptr = &msg.data[i * msg.point_step];
        const auto& pt = pcl_cloud[i];
        size_t ofs = 0;
        memcpy(ptr + ofs, &pt.x, 4); ofs += 4;
        memcpy(ptr + ofs, &pt.y, 4); ofs += 4;
        memcpy(ptr + ofs, &pt.z, 4); ofs += 4;
    }

    return msg;
}

// Funkcja: manualnie buduje PointCloud2 tylko z XYZ (bez paddingu i dodatkowych pól)
inline sensor_msgs::msg::PointCloud2 makeXYZReflectancePointCloud2(const pcl::PointCloud<loam::PointOS1_128>& pcl_cloud,
    const std_msgs::msg::Header& header)
{
sensor_msgs::msg::PointCloud2 msg;
msg.header = header;
msg.height = 1;
msg.width  = pcl_cloud.size();
msg.is_dense = pcl_cloud.is_dense;

size_t offset = 0;
auto add_field = [&](const std::string& name, uint8_t datatype, uint32_t count, size_t size) {
sensor_msgs::msg::PointField field;
field.name     = name;
field.offset   = offset;
field.datatype = datatype;
field.count    = count;
msg.fields.push_back(field);
offset += count * size;
};

// Dodajemy tylko pola XYZ
add_field("x", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
add_field("y", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
add_field("z", sensor_msgs::msg::PointField::FLOAT32, 1, 4);
add_field("reflectance", sensor_msgs::msg::PointField::UINT16, 1, 2); // W kodzie TMC reflectance jest uint16_t

msg.point_step = offset; // 16 bajtów na punkt
msg.row_step   = msg.point_step * msg.width;
msg.data.resize(msg.row_step * msg.height);

for (size_t i = 0; i < pcl_cloud.size(); ++i) {
uint8_t* ptr = &msg.data[i * msg.point_step];
const auto& pt = pcl_cloud[i];
size_t ofs = 0;
memcpy(ptr + ofs, &pt.x, 4); ofs += 4;
memcpy(ptr + ofs, &pt.y, 4); ofs += 4;
memcpy(ptr + ofs, &pt.z, 4); ofs += 4;
uint16_t t_ms = static_cast<uint16_t>(pt.t / 1e6);
memcpy(ptr + ofs, &t_ms, 2); ofs += 2;
}

return msg;
}
