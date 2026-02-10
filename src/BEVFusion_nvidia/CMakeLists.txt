cmake_minimum_required(VERSION 3.5)
project(bevfusion)

add_definitions(-DENABLE_TEXT_BACKEND_STB)

add_definitions(-w)
set(CMAKE_BUILD_TYPE "Release")
# set(CMAKE_BUILD_TYPE "Debug")

add_compile_options(-W)
#add_compile_options(-std=c++17)

set(CMAKE_CXX_STANDARD 17)
set(arch ${CMAKE_HOST_SYSTEM_PROCESSOR})

set(PROJECT_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(THIRD_PARTY_DIR ${PROJECT_ROOT_DIR}/third_party)
set(SPCONV_DIR ${THIRD_PARTY_DIR}/3DSparseConvolution/libspconv_cuda12)

set(spconv_include ${SPCONV_DIR}/include)
set(spconv_lib ${SPCONV_DIR}/lib/aarch64/libspconv.so)

#新修改
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -DNDEBUG -DENABLE_TEXT_BACKEND_STB")
#set(CUDA_NVCC_FLAGS_RELEASE 
#        "-O3"
#        "-Xcompiler -std=c++17,-Wall,-Wextra"
#        "-DENABLE_TEXT_BACKEND_STB"
#        "--expt-extended-lambda"
#        "--expt-relaxed-constexpr"
#       "--generate-code=arch=compute_87,code=sm_87"
#        "--generate-code=arch=compute_87,code=compute_87"
#    )

set(CUDA_NVCC_FLAGS_RELEASE 
        "-O3"
        "-Xcompiler -std=c++17,-Wall,-Wextra"
        "-DENABLE_TEXT_BACKEND_STB"
        "--expt-extended-lambda"
        "--expt-relaxed-constexpr"
        "--generate-code=arch=compute_75,code=sm_75"
        "--generate-code=arch=compute_75,code=compute_75"
        "--generate-code=arch=compute_87,code=sm_87"
        "--generate-code=arch=compute_87,code=compute_87"
    )
set(CMAKE_CXX_FLAGS "-std=c++17 -O3 -g -DENABLE_TEXT_BACKEND_STB")
#set(CMAKE_CXX_FLAGS "-O2 -g -ggdb -fPIC" )

# set(CMAKE_CXX_FLAGS_RELEASE "-std=c++14 -Wextra -Wall -Wno-missing-field-initializers -Wno-deprecated-declarations -O3 -DENABLE_TEXT_BACKEND_STB")
# set(CMAKE_CXX_FLAGS_DEBUG   "-std=c++14 -O0 -g -DENABLE_TEXT_BACKEND_STB")

#set(CUDA_NVCC_FLAGS_RELEASE "-Werror=all-warnings -Xcompiler -std=c++17,-Wextra,-Wall,-Wno-deprecated-declarations,-O3 -DENABLE_TEXT_BACKEND_STB")
#set(CUDA_NVCC_FLAGS_DEBUG   "-std=c++14 -O0 -g -DENABLE_TEXT_BACKEND_STB")

#set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} 
  # -gencode arch=compute_$ENV{CUDASM},code=compute_$ENV{CUDASM}
#  -gencode arch=compute_87,code=compute_87
#)
set(CMAKE_BUILD_PYTHON $ENV{USE_Python})
message(STATUS "spconv_lib = ${spconv_lib}")
# ----------------x86-----------------


# cuda
set(CUDA_INCLUDE_DIRS /usr/local/cuda-12.6/targets/aarch64-linux/include)
set(CUDA_LIBS /usr/local/cuda-12.6/targets/aarch64-linux/lib)
# TENSORRT
set(TensorRT_ROOT /usr/local/TensorRT-10.3.0.30)
# set(TensorRT_ROOT ~/share/software/TensorRT-8.5.3.1)
#set(TensorRT_INCLUDE_DIRS ${TensorRT_ROOT}/include)
#set(TensorRT_LIBS ${TensorRT_ROOT}/lib/)
# ------------------------------------

# ----------------orin-----------------
# # cuda
# set(CUDA_INCLUDE_DIRS /usr/local/cuda-11.4/include)
# set(CUDA_LIBS /usr/local/cuda-11.4/targets/aarch64-linux/lib)

# # tensorrt
set(TensorRT_INCLUDE_DIRS /usr/include)
set(TensorRT_LIBS /usr/lib/aarch64-linux-gnu)
# # ------------------------------------

find_package(CUDA REQUIRED)
find_package(Protobuf  REQUIRED)
find_package(OpenCV 4.0.8 REQUIRED)
find_package(PCL 1.12 REQUIRED)

# ros依赖 find dependencies
find_package(ament_cmake REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclpy REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(Freetype REQUIRED)
find_package(visualization_msgs REQUIRED)
# 或
set(CUOSD_TEXT_BACKEND "CUDATrueType" CACHE STRING "Text backend")
if(BUILD_TESTING)
	find_package(ament_lint_auto REQUIRED)
	ament_lint_auto_find_test_dependencies()
endif()
ament_package()

include_directories(
  ${TensorRT_INCLUDE_DIRS}
  ${Protobuf_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  third_party/dlpack/include
  third_party/pybind11/include
  third_party/stb
  third_party/cuOSD/src
  ${spconv_include}
  src/common
  src/
  include_plugin
  include_ros
)



link_directories(
  ${TensorRT_LIBS}
  ${CUDA_LIBS}
  ${spconv_lib}
  $ENV{Python_Lib}
  
)

file(GLOB_RECURSE CORE_FILES 
  src/bevfusion/*.cu 
  src/bevfusion/*.cpp
  src/common/tensor.cu
  src/common/tensorrt.cpp
  src/onnx/*.cpp
)

file(GLOB_RECURSE VISUALIZE_FILES 
  third_party/cuOSD/src/*.cpp
  third_party/cuOSD/src/*.cu
  src/common/visualize.cu
)


####################### bevfusion program #############################

cuda_add_executable(bevfusion_node
  src_ros/main.cpp 
  src_ros/bevfusion_node.cpp 
  src_plugin/bevfusion_plugin.cpp
  
  ${VISUALIZE_FILES}
  ${CORE_FILES}
)
cuda_add_library(custom_layernorm SHARED
  src/plugins/custom_layernorm.cu
)

target_link_libraries(bevfusion_node
  libnvinfer.so
   ${spconv_lib}
  ${Protobuf_LIBRARIES}
  libnvinfer_plugin.so
  libcudart.so
  libcublasLt.so
  ${OpenCV_LIBS}
  ${PCL_LIBRARIES}
)

ament_target_dependencies(bevfusion_node
	rclcpp
	std_msgs
	sensor_msgs
	cv_bridge
  message_filters
  pcl_conversions
  visualization_msgs
)


install(TARGETS
  bevfusion_node
  DESTINATION lib/${PROJECT_NAME}
)
install(
 FILES  ${spconv_lib}
 DESTINATION share/${PROJECT_NAME}/lib
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY configs
  DESTINATION share/${PROJECT_NAME}
)  

# install(DIRECTORY model
#   DESTINATION share/${PROJECT_NAME}
# ) 

