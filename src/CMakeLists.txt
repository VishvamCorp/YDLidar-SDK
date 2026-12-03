include_directories(..)
include_directories(.)
aux_include_directory(. HDRS)
# Not aux_source_directory: that lists the directory only when CMake configures, so an existing build directory
# never saw a .cpp added later (TriangleFrameParser.cpp: undefined references at link). CONFIGURE_DEPENDS re-lists
# it at every build.
file(GLOB SRCS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
add_to_ydlidar_headers(${HDRS})
add_to_ydlidar_sources(${SRCS})

include_directories( ${CMAKE_CURRENT_SOURCE_DIR})
subdirlist(SUBDIRS ${CMAKE_CURRENT_SOURCE_DIR})
foreach(subdir ${SUBDIRS})
    include_directories( ${CMAKE_CURRENT_SOURCE_DIR}/${subdir} )
    add_subdirectory(${subdir})
endforeach()
