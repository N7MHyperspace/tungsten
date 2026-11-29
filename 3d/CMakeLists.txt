cmake_minimum_required(VERSION 3.24)

project(Tungsten
    VERSION 0.1.0
    LANGUAGES C
)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# --------------------------------------------------
# Physics library (pure C: no SDL, no OpenGL)
# --------------------------------------------------

add_library(tungsten_physics STATIC
    src/physics/material.c
    src/physics/contact_model.c
    src/physics/tetmesh.c
    src/physics/neohookean.c
    src/physics/world.c
    src/physics/collision.c
    src/physics/incremental.c
    src/physics/solver_xpbd.c
    src/physics/solver_implicit.c
    src/physics/solver_vbd.c
    src/physics/thermal.c
    src/physics/shape.c
    src/physics/modal.c
    src/physics/solver_rigid.c
)

target_include_directories(tungsten_physics PUBLIC src)

# Sound: modal analysis of the meshes and the acoustics engine (no SDL).
add_library(tungsten_sound STATIC
    src/sound/acoustics.c
    src/sound/sound_scene.c
)

target_link_libraries(tungsten_sound PUBLIC tungsten_physics)

if(UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
    target_link_libraries(tungsten_physics PUBLIC m)
endif()

# --------------------------------------------------
# Application
# --------------------------------------------------

add_executable(tungsten
    src/app/main.c
    src/app/app.c
    src/platform/gl_loader.c
    src/render/renderer.c
    src/render/mesh.c
    src/view/camera.c
    src/input/input.c
    src/world/room.c
    src/world/scene.c
    src/world/workshop.c
    src/audio/audio.c
)

target_include_directories(tungsten PRIVATE src)
target_link_libraries(tungsten PRIVATE tungsten_sound tungsten_physics)

if(EMSCRIPTEN)

    # The SDL2 port must be enabled for compilation (headers) and linking.
    target_compile_options(tungsten PRIVATE "--use-port=sdl2")

    target_link_options(tungsten PRIVATE
        "--use-port=sdl2"
        # WebGL2 = OpenGL ES 3.0
        "-sMIN_WEBGL_VERSION=2"
        "-sMAX_WEBGL_VERSION=2"
        "-sALLOW_MEMORY_GROWTH=1"
        "-sINITIAL_MEMORY=64MB"
        "-sMAXIMUM_MEMORY=512MB"
        # Emscripten's default 64 KB stack is too small for simulation code.
        "-sSTACK_SIZE=1MB"
        "-sASSERTIONS=1"
    )

    set_target_properties(tungsten PROPERTIES SUFFIX ".html")

    option(TUNGSTEN_EMSCRIPTEN_CONSOLE
        "Use Emscripten's default page (logo header and text console) instead of the full-window page"
        OFF
    )

    if(NOT TUNGSTEN_EMSCRIPTEN_CONSOLE)
        set(TUNGSTEN_SHELL "${CMAKE_CURRENT_SOURCE_DIR}/web/shell.html")

        target_link_options(tungsten PRIVATE "SHELL:--shell-file \"${TUNGSTEN_SHELL}\"")
        set_property(TARGET tungsten APPEND PROPERTY LINK_DEPENDS "${TUNGSTEN_SHELL}")
    endif()

else()

    find_package(SDL2 CONFIG REQUIRED)
    find_package(OpenGL REQUIRED)

    # SDL2main provides the platform entry point on Windows.
    if(TARGET SDL2::SDL2main)
        target_link_libraries(tungsten PRIVATE SDL2::SDL2main)
    endif()

    target_link_libraries(tungsten PRIVATE SDL2::SDL2 OpenGL::GL)

    if(UNIX AND NOT APPLE)
        target_link_libraries(tungsten PRIVATE m)
    endif()

endif()

# --------------------------------------------------
# Tests (native only): cmake --build build && ctest --test-dir build
# --------------------------------------------------

if(NOT EMSCRIPTEN)
    enable_testing()

    add_executable(camera_test
        tests/camera_test.c
        src/view/camera.c
        src/world/room.c
        src/render/mesh.c
        src/platform/gl_loader.c
    )

    target_include_directories(camera_test PRIVATE src)
    target_link_libraries(camera_test PRIVATE SDL2::SDL2 OpenGL::GL)

    if(UNIX AND NOT APPLE)
        target_link_libraries(camera_test PRIVATE m)
    endif()

    add_test(NAME camera COMMAND camera_test)

    add_executable(physics_test tests/physics_test.c)
    target_link_libraries(physics_test PRIVATE tungsten_physics)

    add_test(NAME physics COMMAND physics_test)

    add_executable(thermal_test tests/thermal_test.c)
    target_link_libraries(thermal_test PRIVATE tungsten_physics)

    add_test(NAME thermal COMMAND thermal_test)

    add_executable(phase5_test tests/phase5_test.c src/world/workshop.c)
    target_link_libraries(phase5_test PRIVATE tungsten_physics)

    add_test(NAME phase5 COMMAND phase5_test)

    add_executable(validation_test tests/validation_test.c tests/lab.c src/world/workshop.c)
    target_link_libraries(validation_test PRIVATE tungsten_sound tungsten_physics)

    add_executable(drag_test tests/drag_test.c src/world/workshop.c)
    target_link_libraries(drag_test PRIVATE tungsten_physics)
    add_test(NAME drag COMMAND drag_test)

    add_executable(sound_test tests/sound_test.c)
    target_link_libraries(sound_test PRIVATE tungsten_sound tungsten_physics)

    add_test(NAME sound COMMAND sound_test)
endif()
