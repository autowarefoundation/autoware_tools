# Copyright 2026 The Autoware Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Loading all of PCL pulls in VTK and MPI C even in C++-only consumers.
if(NOT TARGET pcl_common)
  include(CMakeFindDependencyMacro)
  find_dependency(PCL COMPONENTS common)
  # Allow ament to discover the remaining components when a consumer later finds pcl_ros.
  unset(PCL_FOUND)
endif()

# CustomPCDWriter needs the I/O library, but the pcl_io target can pull in MPI C through VTK.
find_library(autoware_pointcloud_divider_PCL_IO_LIBRARY NAMES pcl_io HINTS ${PCL_LIBRARY_DIRS} REQUIRED)
target_link_libraries(autoware_pointcloud_divider::autoware_pointcloud_divider INTERFACE
  "${autoware_pointcloud_divider_PCL_IO_LIBRARY}"
)
list(APPEND autoware_pointcloud_divider_INCLUDE_DIRS ${PCL_COMMON_INCLUDE_DIRS})
list(APPEND autoware_pointcloud_divider_LIBRARIES
  pcl_common "${autoware_pointcloud_divider_PCL_IO_LIBRARY}"
)
