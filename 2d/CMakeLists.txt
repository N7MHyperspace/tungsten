cmake_minimum_required(VERSION 3.24)

project(Box2DWasm
    VERSION 1.0.0
    LANGUAGES C
)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

include(FetchContent)

# --------------------------------------------------
# Box2D
# --------------------------------------------------

set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX2D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX2D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX2D_DOCS OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    box2d
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG v3.2.0
    GIT_SHALLOW TRUE
)

FetchContent_MakeAvailable(box2d)

# --------------------------------------------------
# Flecs (entity component system)
# --------------------------------------------------

set(FLECS_STATIC ON CACHE BOOL "" FORCE)
set(FLECS_SHARED OFF CACHE BOOL "" FORCE)
set(FLECS_TESTS OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    flecs
    GIT_REPOSITORY https://github.com/SanderMertens/flecs.git
    GIT_TAG v4.2.0
    GIT_SHALLOW TRUE
)

FetchContent_MakeAvailable(flecs)

# --------------------------------------------------
# SDL2
# --------------------------------------------------

if(NOT EMSCRIPTEN)
    find_package(SDL2 CONFIG REQUIRED)
endif()

# --------------------------------------------------
# Application
# --------------------------------------------------

add_executable(box2d_app
    src/main.c
    src/application.c
    src/physics.c
    src/renderer.c
    src/audio.c
    src/input.c
    src/scene.c
    src/material.c
    src/impact_sound.c
    src/contact.c
    src/vibration.c
    src/contact_sound.c
    src/acoustics.c
)

target_include_directories(box2d_app PRIVATE
    include
)

target_link_libraries(box2d_app PRIVATE
    box2d
    flecs::flecs_static
)

option(BOX2D_APP_EMSCRIPTEN_CONSOLE
    "Use Emscripten's default page (logo header and text console) instead of the full-window page"
    OFF
)

if(EMSCRIPTEN)

    # The SDL2 port must be enabled for compilation (headers) and linking.
    target_compile_options(box2d_app PRIVATE
        "--use-port=sdl2"
    )

    target_link_options(box2d_app PRIVATE
        "--use-port=sdl2"
        "-sALLOW_MEMORY_GROWTH=1"
        "-sINITIAL_MEMORY=32MB"
        "-sMAXIMUM_MEMORY=256MB"
        # Emscripten's default stack is only 64 KB; Flecs' ecs_init()
        # alone needs more. 1 MB matches typical native defaults.
        "-sSTACK_SIZE=1MB"
        "-sASSERTIONS=1"
        "-sWASM=1"
    )

    set_target_properties(box2d_app PROPERTIES
        SUFFIX ".html"
    )

    if(NOT BOX2D_APP_EMSCRIPTEN_CONSOLE)
        # Full-window page without the Emscripten header and console.
        set(BOX2D_APP_SHELL "${CMAKE_CURRENT_SOURCE_DIR}/web/shell.html")

        target_link_options(box2d_app PRIVATE
            "SHELL:--shell-file \"${BOX2D_APP_SHELL}\""
        )

        # Relink when the page template changes.
        set_property(TARGET box2d_app APPEND PROPERTY
            LINK_DEPENDS "${BOX2D_APP_SHELL}"
        )
    endif()

else()

    # SDL2main provides the platform entry point on Windows.
    if(TARGET SDL2::SDL2main)
        target_link_libraries(box2d_app PRIVATE SDL2::SDL2main)
    endif()

    target_link_libraries(box2d_app PRIVATE
        SDL2::SDL2
    )

    if(UNIX AND NOT APPLE)
        target_link_libraries(box2d_app PRIVATE m)
    endif()

endif()
