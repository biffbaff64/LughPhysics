cmake_minimum_required(VERSION 3.15)
project(lughbox2d LANGUAGES CXX)

# Box2D 2.4.x source tree: the folder that contains include/box2d/box2d.h and src/
set(BOX2D_DIR "" CACHE PATH "Path to the Box2D 2.4.2 source tree")

if (NOT EXISTS "${BOX2D_DIR}/include/box2d/box2d.h")
    message(FATAL_ERROR "Set -DBOX2D_DIR=<path to box2d-2.4.2> (expected ${BOX2D_DIR}/include/box2d/box2d.h)")
endif ()

if (NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif ()

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

file(GLOB_RECURSE BOX2D_SOURCES CONFIGURE_DEPENDS "${BOX2D_DIR}/src/*.cpp")

# Box2D 2.4 chain shapes are one-sided (solid only on the right-hand side of each segment),
# whereas gdx-box2d / Box2D 2.3 chains were two-sided. With this option ON (the default) a
# patched COPY of b2_chain_shape.cpp is compiled, so the Box2D source tree is left untouched.
# Trade-off: two-sided edges ignore the ghost vertices, so objects sliding along a long flat
# chain can occasionally catch on an internal vertex ("ghost collisions"). Turn it OFF if you
# prefer Box2D 2.4's native behaviour, and wind your chain vertices counter-clockwise
# (i.e. right-to-left along the top of terrain).
option(LUGH_TWO_SIDED_CHAINS "Make chain shapes collide from both sides (gdx-box2d behaviour)" ON)

if (LUGH_TWO_SIDED_CHAINS)
    set(LUGH_CHAIN_FILE "${BOX2D_DIR}/src/collision/b2_chain_shape.cpp")
    if (EXISTS "${LUGH_CHAIN_FILE}")
        file(READ "${LUGH_CHAIN_FILE}" LUGH_CHAIN_SRC)
        string(REGEX REPLACE "m_oneSided[ \t]*=[ \t]*true" "m_oneSided = false" LUGH_CHAIN_PATCHED "${LUGH_CHAIN_SRC}")

        if (LUGH_CHAIN_PATCHED STREQUAL LUGH_CHAIN_SRC)
            message(WARNING "LUGH_TWO_SIDED_CHAINS: could not find 'm_oneSided = true' in b2_chain_shape.cpp; chains stay ONE-SIDED")
        else ()
            set(LUGH_PATCH_DIR "${CMAKE_CURRENT_BINARY_DIR}/patched")
            file(WRITE "${LUGH_PATCH_DIR}/b2_chain_shape.cpp" "${LUGH_CHAIN_PATCHED}")
            list(FILTER BOX2D_SOURCES EXCLUDE REGEX "b2_chain_shape\\.cpp$")
            list(APPEND BOX2D_SOURCES "${LUGH_PATCH_DIR}/b2_chain_shape.cpp")
            message(STATUS "lughbox2d: chains are TWO-SIDED (patched copy of b2_chain_shape.cpp)")
        endif ()
    else ()
        message(WARNING "LUGH_TWO_SIDED_CHAINS: ${LUGH_CHAIN_FILE} not found; chains stay ONE-SIDED")
    endif ()
else ()
    message(STATUS "lughbox2d: chains are ONE-SIDED (Box2D 2.4 default)")
endif ()

add_library(lughbox2d SHARED
        src/lugh_box2d_support.cpp
        src/lugh_box2d_generated.cpp
        ${BOX2D_SOURCES})

target_include_directories(lughbox2d PRIVATE src "${BOX2D_DIR}/include" "${BOX2D_DIR}/src")

set_target_properties(lughbox2d PROPERTIES
        CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON
        POSITION_INDEPENDENT_CODE ON)

if (WIN32)
    set_target_properties(lughbox2d PROPERTIES PREFIX "")   # -> lughbox2d.dll (matches .NET probing)
endif ()

# ---- output: native/runtimes/<rid>/native/ (the layout NuGet and Box2D.Init() expect) ----
if (WIN32)
    set(LUGH_OS win)
elseif (APPLE)
    set(LUGH_OS osx)
else ()
    set(LUGH_OS linux)
endif ()

string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" LUGH_PROC)
if (LUGH_PROC MATCHES "arm64|aarch64")
    set(LUGH_ARCH arm64)
elseif (LUGH_PROC MATCHES "^arm")
    set(LUGH_ARCH arm)
elseif (CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(LUGH_ARCH x64)
else ()
    set(LUGH_ARCH x86)
endif ()

set(LUGH_OUT "${CMAKE_CURRENT_SOURCE_DIR}/runtimes/${LUGH_OS}-${LUGH_ARCH}/native")
set_target_properties(lughbox2d PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "${LUGH_OUT}"
        RUNTIME_OUTPUT_DIRECTORY "${LUGH_OUT}")
foreach (cfg DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
    set_target_properties(lughbox2d PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY_${cfg} "${LUGH_OUT}"
            RUNTIME_OUTPUT_DIRECTORY_${cfg} "${LUGH_OUT}")
endforeach ()

message(STATUS "lughbox2d -> ${LUGH_OUT}")
