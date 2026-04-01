cmake_minimum_required(VERSION 3.27)
message(STATUS "driver_vd56g3")

add_library(driver_vd56g3 OBJECT)
target_sources(driver_vd56g3
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/vd56g3.c
)
target_include_directories(driver_vd56g3 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(driver_vd56g3 PRIVATE ${EXTRA_WARN_FLAG})
target_link_libraries(driver_vd56g3 PUBLIC img_sensor_ll)

set_property(TARGET driver_vd56g3
    APPEND PROPERTY RELEASE_SOURCE_CONTENT
    ${CMAKE_CURRENT_SOURCE_DIR}/vd56g3.c
    ${CMAKE_CURRENT_SOURCE_DIR}/vd56g3.h
    ${CMAKE_CURRENT_SOURCE_DIR}/LICENSE.md
    ${CMAKE_CURRENT_SOURCE_DIR}/README.md
    ${CMAKE_CURRENT_SOURCE_DIR}/CHANGELOG.md
)
