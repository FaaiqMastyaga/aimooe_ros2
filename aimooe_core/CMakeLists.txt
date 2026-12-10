cmake_minimum_required(VERSION 3.8)
project(aimooe_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- Find Dependencies ---
find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED)

# --- Build wrapper into a shared library ---
add_library(${PROJECT_NAME} SHARED
  src/aimooe_tracker.cpp
  src/libusb_null_guard.cpp   # Stops the SDK crashing when the USB camera is absent
)

# --- Include Directories ---
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)

# --- Link the Proprietary Aimooe Library & OpenCV ---
target_link_libraries(${PROJECT_NAME} PUBLIC 
  ${CMAKE_CURRENT_SOURCE_DIR}/lib/libAimPosition.so
  ${OpenCV_LIBS}
  ${CMAKE_DL_LIBS}
)

# Install the proprietary library so it is available at runtime
install(DIRECTORY lib/
  DESTINATION lib
  FILES_MATCHING PATTERN "*.so*"
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_usb_unplugged test/test_usb_unplugged.cpp)
  target_link_libraries(test_usb_unplugged ${PROJECT_NAME})
  # Export the test's own libusb_open_device_with_vid_pid so the SDK calls it (camera "unplugged")
  set_target_properties(test_usb_unplugged PROPERTIES ENABLE_EXPORTS ON)
endif()

# Export the include directories and libraries for the ROS 2 package to use
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

ament_package()