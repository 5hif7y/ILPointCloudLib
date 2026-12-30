cmake_minimum_required(VERSION 3.16)
project(ILPointCloudLib LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(ILPointCloudLib SHARED
    src/il_point_cloud.c
)
target_include_directories(ILPointCloudLib PUBLIC include)
if(MSVC)
    target_compile_definitions(ILPointCloudLib PRIVATE _CRT_SECURE_NO_WARNINGS IL_PC_BUILD_DLL)
endif()

add_executable(test_il_point_cloud tests/test_il_point_cloud.c src/il_point_cloud.c)
target_include_directories(test_il_point_cloud PRIVATE include)
if(MSVC)
    target_compile_definitions(test_il_point_cloud PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_link_libraries(test_il_point_cloud PRIVATE m)
endif()
