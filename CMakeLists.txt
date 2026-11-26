cmake_minimum_required(VERSION 3.20)
project(SubHz VERSION 2.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(SUBHZ_ENABLE_ASIO "Enable Steinberg ASIO support using a local ASIO SDK directory" OFF)
set(SUBHZ_ASIO_SDK_DIR "" CACHE PATH "Path to local Steinberg ASIO SDK root (must contain common/asio.h)")
option(SUBHZ_BUILD_TESTS "Build SubHz offline verification test suite" ON)
option(SUBHZ_WERROR "Treat compiler warnings as errors on SubHz targets" OFF)

# Legal guard: validate local ASIO SDK presence BEFORE FetchContent so CMake never
# attempts an automatic download of Steinberg proprietary files.
if(SUBHZ_ENABLE_ASIO)
    if(NOT WIN32)
        message(FATAL_ERROR "SUBHZ_ENABLE_ASIO=ON is only supported on Windows.")
    endif()
    if(NOT SUBHZ_ASIO_SDK_DIR
       OR NOT EXISTS "${SUBHZ_ASIO_SDK_DIR}/common/asio.h"
       OR NOT EXISTS "${SUBHZ_ASIO_SDK_DIR}/host/asiodrivers.cpp")
        message(FATAL_ERROR
            "SUBHZ_ENABLE_ASIO=ON requires SUBHZ_ASIO_SDK_DIR pointing to a local "
            "Steinberg ASIO SDK folder (containing common/asio.h and host/asiodrivers.cpp). "
            "Steinberg licensing prohibits redistributing or auto-downloading the SDK in this repository.")
    endif()
    message(STATUS "SubHz: ASIO enabled via local SDK at ${SUBHZ_ASIO_SDK_DIR} (distributing ASIO binaries requires compliance with Steinberg ASIO License or GPLv3).")
else()
    message(STATUS "SubHz: ASIO disabled (default MIT-clean build; pass -DSUBHZ_ENABLE_ASIO=ON -DSUBHZ_ASIO_SDK_DIR=... to enable locally).")
endif()

include(FetchContent)

# PortAudio v19.7.0 uses an older cmake_minimum_required; allow CMake 4.x compatibility.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)

set(PA_BUILD_SHARED OFF CACHE BOOL "" FORCE)
set(PA_BUILD_STATIC ON  CACHE BOOL "" FORCE)
set(PA_BUILD_TESTS  OFF CACHE BOOL "" FORCE)
set(PA_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(PA_DLL_LINK_WITH_STATIC_RUNTIME OFF CACHE BOOL "" FORCE)

if(WIN32)
    set(PA_USE_WASAPI ON  CACHE BOOL "" FORCE)
    set(PA_USE_DS     OFF CACHE BOOL "" FORCE)
    set(PA_USE_WMME   OFF CACHE BOOL "" FORCE)
    set(PA_USE_WDMKS  OFF CACHE BOOL "" FORCE)
    set(PA_USE_WDMKS_DEVICE_INFO OFF CACHE BOOL "" FORCE)
    if(SUBHZ_ENABLE_ASIO)
        set(PA_USE_ASIO ON CACHE BOOL "" FORCE)
        set(ASIOSDK_ROOT_DIR "${SUBHZ_ASIO_SDK_DIR}" CACHE PATH "" FORCE)
    else()
        set(PA_USE_ASIO OFF CACHE BOOL "" FORCE)
    endif()
elseif(APPLE)
    set(PA_USE_COREAUDIO ON CACHE BOOL "" FORCE)
else()
    set(PA_USE_ALSA ON CACHE BOOL "" FORCE)
    set(PA_USE_JACK ON CACHE BOOL "" FORCE)
endif()

FetchContent_Declare(
    portaudio
    GIT_REPOSITORY https://github.com/PortAudio/portaudio.git
    GIT_TAG        v19.7.0
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(portaudio)

if(TARGET portaudio_static AND (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang"))
    target_compile_options(portaudio_static PRIVATE -w)
endif()

if(TARGET portaudio_static)
    set(SUBHZ_PA_TARGET portaudio_static)
elseif(TARGET portaudio)
    set(SUBHZ_PA_TARGET portaudio)
else()
    message(FATAL_ERROR "PortAudio target not found after FetchContent_MakeAvailable(portaudio).")
endif()

# Locate Raylib cross-platform
find_package(raylib CONFIG QUIET)
if(NOT TARGET raylib)
    find_path(RAYLIB_INCLUDE_DIR raylib.h)
    find_library(RAYLIB_LIBRARY raylib)
    if(NOT RAYLIB_INCLUDE_DIR OR NOT RAYLIB_LIBRARY)
        message(FATAL_ERROR "Raylib not found. Install Raylib (e.g. mingw-w64-ucrt-x86_64-raylib via MSYS2, brew install raylib, or libraylib-dev).")
    endif()
    add_library(raylib UNKNOWN IMPORTED)
    set_target_properties(raylib PROPERTIES
        IMPORTED_LOCATION "${RAYLIB_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${RAYLIB_INCLUDE_DIR}"
    )
endif()

function(subhz_configure_common target_name)
    target_include_directories(${target_name} PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${portaudio_SOURCE_DIR}/include"
    )
    target_link_libraries(${target_name} PRIVATE ${SUBHZ_PA_TARGET})
    if(SUBHZ_ENABLE_ASIO)
        target_compile_definitions(${target_name} PRIVATE SUBHZ_HAS_ASIO=1)
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target_name} PRIVATE -Wall -Wextra)
        if(SUBHZ_WERROR)
            target_compile_options(${target_name} PRIVATE -Werror)
        endif()
    elseif(MSVC)
        target_compile_options(${target_name} PRIVATE /W4)
    endif()
    if(WIN32)
        target_link_libraries(${target_name} PRIVATE winmm ole32 uuid setupapi ksuser avrt)
        if(MINGW)
            target_link_options(${target_name} PRIVATE
                -static-libgcc -static-libstdc++
                "-Wl,-Bstatic,--whole-archive" -lwinpthread "-Wl,--no-whole-archive,-Bdynamic"
            )
        endif()
    elseif(APPLE)
        find_library(COREAUDIO_FW CoreAudio)
        find_library(AUDIOTOOLBOX_FW AudioToolbox)
        find_library(AUDIOUNIT_FW AudioUnit)
        find_library(COREFOUNDATION_FW CoreFoundation)
        find_library(CORESERVICES_FW CoreServices)
        target_link_libraries(${target_name} PRIVATE
            ${COREAUDIO_FW} ${AUDIOTOOLBOX_FW} ${AUDIOUNIT_FW}
            ${COREFOUNDATION_FW} ${CORESERVICES_FW}
        )
    else()
        find_package(Threads REQUIRED)
        target_link_libraries(${target_name} PRIVATE Threads::Threads m dl)
    endif()
endfunction()

add_executable(SubHz
    main.cpp
    subhz_portaudio_backend.cpp
)
subhz_configure_common(SubHz)
target_link_libraries(SubHz PRIVATE raylib)
if(WIN32)
    target_link_libraries(SubHz PRIVATE opengl32 gdi32)
endif()

if(SUBHZ_BUILD_TESTS)
    enable_testing()
    add_executable(subhz_tests
        tests.cpp
        subhz_portaudio_backend.cpp
    )
    subhz_configure_common(subhz_tests)
    add_test(NAME subhz_tests COMMAND subhz_tests)
endif()
