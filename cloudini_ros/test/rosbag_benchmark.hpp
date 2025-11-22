#pragma once

struct StatsData {
  long total_time_usec = 0;
  long total_time_zstd_usec = 0;
  long total_time_decompress_usec = 0;
  double total_ratio = 0;
  double total_ratio_zstd = 0;
  double total_uncompressed_size = 0;
  double total_compressed_size = 0;
  double total_compressed_zstd_size = 0;
};
