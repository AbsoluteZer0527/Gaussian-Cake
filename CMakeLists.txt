cmake_minimum_required(VERSION 3.16)
project(menv LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(GC_BUILD_APP "Build the GLFW/OpenGL desktop editor" ON)
option(GC_BUILD_TESTS "Build headless tests" ON)
find_package(Threads REQUIRED)

add_library(gc_settings INTERFACE)
target_compile_features(gc_settings INTERFACE cxx_std_17)
target_include_directories(gc_settings INTERFACE external external/Eigen third_party)
foreach(module core io mesh transport morph splats particles director)
    target_include_directories(gc_settings INTERFACE src/${module})
endforeach()
target_compile_definitions(gc_settings INTERFACE GLM_ENABLE_EXPERIMENTAL _USE_MATH_DEFINES NOMINMAX)
if(MSVC)
    target_compile_options(gc_settings INTERFACE /bigobj /utf-8)
endif()
target_link_libraries(gc_settings INTERFACE Threads::Threads)

# CPU math, geometry, source loaders, baking and playback. No graphics/UI dependencies.
add_library(gc_core STATIC
    src/io/OBJLoader.cpp
    src/io/PlyLoader.cpp
    src/io/MeshData.cpp
    src/io/Texture.cpp
    src/io/GltfLoader.cpp
    src/io/PlyMeshLoader.cpp
    src/mesh/MeshTopology.cpp
    src/mesh/MeshSampler.cpp
    src/mesh/SurfaceQuery.cpp
    src/mesh/SurfaceColor.cpp
    src/mesh/MeshFitter.cpp
    src/mesh/Laplacian.cpp
    src/mesh/GeometryTools.cpp
    src/mesh/SphereMap.cpp
    src/transport/Gaussian.cpp
    src/transport/GaussianMixture.cpp
    src/transport/OptimalTransport.cpp
    src/transport/TransportAnimator.cpp
    src/morph/SDFMorph.cpp
    src/morph/PiecewiseMorph.cpp
    src/morph/RigidInterp.cpp
    src/splats/SplatGenerator.cpp
    src/splats/SplatHeat.cpp
    src/splats/SplatBake.cpp
    src/splats/SplatPlayback.cpp
    src/splats/HybridMorph.cpp
    src/splats/FormTransport.cpp
    src/particles/Particle.cpp
    src/director/MorphCurve.cpp
    src/director/MorphStyle.cpp
    src/director/MorphSpring.cpp
    src/director/MorphTimeline.cpp
    src/director/MorphDirector.cpp
    src/director/Picking.cpp
    src/mesh/CornerUV.cpp
    src/morph/MorphBake.cpp
    src/morph/MorphPlayback.cpp
    src/morph/FormLibrary.cpp
)
target_link_libraries(gc_core PUBLIC gc_settings)
add_library(gc_io STATIC src/io/Project.cpp src/io/GlbExporter.cpp src/io/SplatExporter.cpp src/io/FormLibraryIO.cpp src/io/FormTransportIO.cpp src/io/AtomicFile.cpp)
target_link_libraries(gc_io PUBLIC gc_core)
add_executable(gc_cli src/cli/main.cpp)
target_link_libraries(gc_cli PRIVATE gc_io)
if(MINGW)
    target_link_options(gc_cli PRIVATE -municode)
endif()

if(GC_BUILD_APP)
    find_package(OpenGL REQUIRED)
    add_library(glad STATIC third_party/glad/src/gl.c)
    target_include_directories(glad PUBLIC third_party/glad/include)
    option(GC_SYSTEM_GLFW "Use an installed GLFW (find_package) instead of downloading it" OFF)
    if(MSVC AND EXISTS "${PROJECT_SOURCE_DIR}/external/lib/glfw3.lib")
        add_library(glfw STATIC IMPORTED)
        set_target_properties(glfw PROPERTIES
            IMPORTED_LOCATION "${PROJECT_SOURCE_DIR}/external/lib/glfw3.lib"
            INTERFACE_INCLUDE_DIRECTORIES "${PROJECT_SOURCE_DIR}/external")
    elseif(GC_SYSTEM_GLFW)
        find_package(glfw3 3.3 REQUIRED)
    else()
        include(FetchContent)
        set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)
        FetchContent_Declare(glfw
            GIT_REPOSITORY https://github.com/glfw/glfw.git
            GIT_TAG        3.3.8
            GIT_SHALLOW    TRUE)
        FetchContent_MakeAvailable(glfw)
    endif()

    set(IMGUI_DIR ${PROJECT_SOURCE_DIR}/external/imgui)
    set(
        IMGUI_SOURCES
        ${IMGUI_DIR}/imgui.cpp
        ${IMGUI_DIR}/imgui_demo.cpp
        ${IMGUI_DIR}/imgui_draw.cpp
        ${IMGUI_DIR}/imgui_tables.cpp
        ${IMGUI_DIR}/imgui_widgets.cpp
        ${IMGUI_DIR}/imgui_impl_glfw.cpp
        ${IMGUI_DIR}/imgui_impl_opengl3.cpp
    )


    add_library(gc_gl STATIC
        src/core/Shader.cpp
        src/core/TextureCache.cpp
        src/mesh/TexturedMeshRenderer.cpp
        src/mesh/MeshRenderer.cpp
        src/mesh/MorphTexturedRenderer.cpp
        src/morph/GpuSDFMorph.cpp
        src/splats/SplatRenderer.cpp
        src/particles/ParticleSystem.cpp
    )
    target_link_libraries(gc_gl PUBLIC gc_core glad glfw OpenGL::GL ${CMAKE_DL_LIBS})
    add_executable(menv
        src/app/main.cpp
        src/app/Window.cpp
        src/app/Camera.cpp
        src/app/PerfModel.cpp
        src/app/FilePicker.cpp
        src/app/FormStateGraph.cpp
        src/app/FormLibraryPreview.cpp
        src/director/DirectorWidgets.cpp
        ${IMGUI_SOURCES}
    )
    target_include_directories(menv PRIVATE src/app ${IMGUI_DIR})
    target_link_libraries(menv PRIVATE gc_gl gc_io)
    if(WIN32)
        target_link_libraries(menv PRIVATE ole32 shell32 uuid)
    endif()
    add_custom_target(CopyShaders ALL COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${PROJECT_SOURCE_DIR}/shaders" "${CMAKE_BINARY_DIR}/shaders")
    add_dependencies(menv CopyShaders)
endif()

if(EXISTS "${CMAKE_SOURCE_DIR}/meshes")
    add_custom_target(CopyMeshes ALL COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${PROJECT_SOURCE_DIR}/meshes" "${CMAKE_BINARY_DIR}/meshes")
    if(GC_BUILD_APP)
        add_dependencies(menv CopyMeshes)
    endif()
endif()

if(GC_BUILD_TESTS)
    enable_testing()
    add_executable(gc_geometry_tests tests/geometry_tests.cpp)
    target_link_libraries(gc_geometry_tests PRIVATE gc_io)
    add_test(NAME gc_geometry_tests COMMAND gc_geometry_tests WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
    add_executable(gc_tests tests/tests.cpp)
    target_link_libraries(gc_tests PRIVATE gc_core)
    add_test(NAME gc_tests COMMAND gc_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    add_executable(gc_export_tests tests/export_tests.cpp)
    target_link_libraries(gc_export_tests PRIVATE gc_io)
    add_test(NAME gc_export_tests COMMAND gc_export_tests WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
    add_executable(gc_splat_export_tests tests/splat_export_tests.cpp)
    target_link_libraries(gc_splat_export_tests PRIVATE gc_io)
    add_test(NAME gc_splat_export_tests COMMAND gc_splat_export_tests WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
    add_executable(gc_form_library_tests tests/form_library_tests.cpp)
    target_link_libraries(gc_form_library_tests PRIVATE gc_io)
    add_test(NAME gc_form_library_tests COMMAND gc_form_library_tests WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
    add_executable(gc_form_transport_tests tests/form_transport_tests.cpp)
    target_link_libraries(gc_form_transport_tests PRIVATE gc_io)
    target_compile_definitions(gc_form_transport_tests PRIVATE
        GC_FORM_TRANSPORT_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}/form_transport_test_data")
    add_test(NAME gc_form_transport_tests COMMAND gc_form_transport_tests WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
    set(GC_GODOT_EXECUTABLE "" CACHE FILEPATH "Optional Godot 4 executable for cross-language cache tests")
    if(GC_GODOT_EXECUTABLE)
        add_test(NAME gc_godot_splat_reader COMMAND "${GC_GODOT_EXECUTABLE}" --headless
            --path "${CMAKE_SOURCE_DIR}/examples/godot" --script res://verify_splats.gd
            --log-file "${CMAKE_BINARY_DIR}/godot-splat-test.log" --
            "--cache=${CMAKE_BINARY_DIR}/splat_test_data/clip.gcsplat")
        set_tests_properties(gc_godot_splat_reader PROPERTIES DEPENDS gc_splat_export_tests)
        add_test(NAME gc_godot_splat_scene COMMAND "${GC_GODOT_EXECUTABLE}" --headless
            --path "${CMAKE_SOURCE_DIR}/examples/godot" --script res://verify_splat_scene.gd
            --log-file "${CMAKE_BINARY_DIR}/godot-splat-scene-test.log" --
            "--cache=${CMAKE_BINARY_DIR}/splat_test_data/clip.gcsplat")
        set_tests_properties(gc_godot_splat_scene PROPERTIES DEPENDS gc_splat_export_tests)
    endif()
endif()
