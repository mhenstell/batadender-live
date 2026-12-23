cmake_minimum_required(VERSION 3.16)
project(batadender-live CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(Threads REQUIRED)
find_package(nlohmann_json 3 REQUIRED)

# The effect engine, shared by the live program and the command-line tool
add_library(fx STATIC fx.cpp)
target_include_directories(fx PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fx PUBLIC nlohmann_json::nlohmann_json Threads::Threads)

# batadender-fx: one file through an effect chain, like batadender does it (for testing against sox)
add_executable(batadender-fx fx_tool.cpp)
target_link_libraries(batadender-fx PRIVATE fx)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LIVE REQUIRED IMPORTED_TARGET glfw3 epoxy libturbojpeg libdrm gbm
                    libavformat libavcodec libavutil libswscale)

  # The control page, compiled in as kPage
  set(PAGE_SRC ${CMAKE_CURRENT_SOURCE_DIR}/web/index.html)
  set(PAGE_H ${CMAKE_CURRENT_BINARY_DIR}/page.h)
  add_custom_command(
    OUTPUT ${PAGE_H}
    COMMAND ${CMAKE_COMMAND} -DIN=${PAGE_SRC} -DOUT=${PAGE_H} -P ${CMAKE_CURRENT_SOURCE_DIR}/embed_page.cmake
    DEPENDS ${PAGE_SRC} ${CMAKE_CURRENT_SOURCE_DIR}/embed_page.cmake
    COMMENT "Embedding web/index.html")

  add_executable(batadender-live batadender_live.cpp ${PAGE_H})
  target_include_directories(batadender-live PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
  target_link_libraries(batadender-live PRIVATE fx PkgConfig::LIVE ${CMAKE_DL_LIBS})
  install(TARGETS batadender-live batadender-fx RUNTIME DESTINATION bin)
else()
  message(STATUS "Not Linux: building only batadender-fx (batadender-live needs V4L2 and DRM)")
endif()
