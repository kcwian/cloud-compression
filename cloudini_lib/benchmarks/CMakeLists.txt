find_package(benchmark REQUIRED)
cmake_minimum_required(VERSION 3.28)

find_package(PCL QUIET)
find_package(Draco QUIET)
set(Draco_FOUND FALSE)

if(PCL_FOUND)
  message(STATUS "PCL found, using system include")

  add_executable(pcd_benchmark pcd_benchmark.cpp)

  target_include_directories(pcd_benchmark
    PRIVATE
      ${PCL_INCLUDE_DIRS}
      ${DRACO_INCLUDE_DIRS}
      ${CMAKE_CURRENT_SOURCE_DIR}/../include
      ${CMAKE_CURRENT_SOURCE_DIR}/../build/include    # <-- Add this line
  )

  link_directories(${CMAKE_CURRENT_SOURCE_DIR}/../build)

  target_link_libraries(pcd_benchmark
    PRIVATE
      benchmark
      ${PCL_LIBRARIES}
      ${DRACO_LIBRARIES}
      ${CMAKE_CURRENT_SOURCE_DIR}/../build/libcloudini_lib.so  # Explicitly link to your built library

  )

  if(Draco_FOUND)
    message(STATUS "Draco found")
    target_compile_definitions(pcd_benchmark PRIVATE DRACO_FOUND)
  else()
    message(STATUS "Draco not found, not using it in benchmarks")
  endif()

else()
  message(STATUS "PCL not found, skipping pcd_benchmark")
endif()
