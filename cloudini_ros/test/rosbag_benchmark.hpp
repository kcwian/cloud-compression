#pragma once

struct StatsData {
  long total_time_usec = 0;
  long total_time_zstd_usec = 0;  // Only for draco - it is total time draco + zstd
  long total_time_decompress_usec =
      0;  // For cloudini it is total time with/without zstd. For draco it's only without zstd time
  long total_time_decompress_zstd_only_usec = 0;  // Only for draco, only zstd decompression time
  double total_ratio = 0;
  double total_ratio_zstd = 0;
  double total_uncompressed_size = 0;
  double total_compressed_size = 0;
  double total_compressed_zstd_size = 0;
};
