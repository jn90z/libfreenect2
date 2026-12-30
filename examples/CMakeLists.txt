CMAKE_MINIMUM_REQUIRED(VERSION 3.16)

if(WIN32 AND NOT MINGW)
  if(NOT DEFINED CMAKE_DEBUG_POSTFIX)
    set(CMAKE_DEBUG_POSTFIX "d")
  endif()
endif()

IF(NOT DEFINED CMAKE_BUILD_TYPE)
  # No effect for multi-configuration generators (e.g. for Visual Studio)
  SET(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Choose: RelWithDebInfo Release Debug MinSizeRel None")
ENDIF()

PROJECT(libfreenect2_examples)

SET(MY_DIR ${libfreenect2_examples_SOURCE_DIR})
SET(DEPENDS_DIR "${MY_DIR}/../depends" CACHE STRING "Dependency directory")

OPTION(ENABLE_OPENGL "Enable OpenGL support" ON)

# The example build system is standalone and will work out-of-tree with these files copied
SET(freenect2_ROOT_DIR ${MY_DIR}/..)
SET(flextGL_SOURCES ${freenect2_ROOT_DIR}/src/flextGL.cpp)
SET(flextGL_INCLUDE_DIRS ${freenect2_ROOT_DIR}/src) # for flextGL.h

FIND_PACKAGE(PkgConfig)    # try find PKGConfig as it will be used if found
LIST(APPEND CMAKE_MODULE_PATH ${freenect2_ROOT_DIR}/cmake_modules) # FindGLFW3.cmake

IF(TARGET freenect2)
  MESSAGE(STATUS "Using in-tree freenect2 target")
  SET(freenect2_LIBRARIES freenect2)
  SET(freenect2_DLLS ${LIBFREENECT2_DLLS})
ELSE()
  FIND_PACKAGE(freenect2 REQUIRED)
  # Out-of-tree build will have to have DLLs manually copied.
ENDIF()

INCLUDE_DIRECTORIES(
  ${freenect2_INCLUDE_DIR}
)

SET(Protonect_src
  Protonect.cpp
)

SET(Protonect_LIBRARIES
  ${freenect2_LIBRARIES}
)

SET(Protonect_DLLS
  ${freenect2_DLLS}
)

IF(ENABLE_OPENGL)
  FIND_PACKAGE(GLFW3)
  FIND_PACKAGE(OpenGL)
  IF(GLFW3_FOUND AND OPENGL_FOUND)
    INCLUDE_DIRECTORIES(
      ${GLFW3_INCLUDE_DIRS}
      ${flextGL_INCLUDE_DIRS}
    )

    LIST(APPEND Protonect_DLLS ${GLFW3_DLL})
    LIST(APPEND Protonect_src
      viewer.cpp
      ${flextGL_SOURCES}
    )
    LIST(APPEND Protonect_LIBRARIES
      ${GLFW3_LIBRARIES}
      OpenGL::GL
    )
    ADD_DEFINITIONS(-DEXAMPLES_WITH_OPENGL_SUPPORT=1)
  ENDIF()
ENDIF(ENABLE_OPENGL)

ADD_EXECUTABLE(Protonect
  ${Protonect_src}
)

target_compile_features(Protonect PRIVATE cxx_std_17)

TARGET_LINK_LIBRARIES(Protonect
  ${Protonect_LIBRARIES}
)

# The scan session executable uses only C++17 and the existing PLY format.
# Keep it cross-platform and separate from the eventual optional reconstruction backend.
add_executable(ComponentFinderScan component_finder/ComponentFinderScan.cpp component_finder/scan_session.h component_finder/fixture_profile.h component_finder/pose_tracking.h component_finder/scan_io.h component_finder/hardware_report.h)
target_compile_features(ComponentFinderScan PRIVATE cxx_std_17)
find_package(Threads REQUIRED)
target_link_libraries(ComponentFinderScan PRIVATE Threads::Threads)
if(WIN32)
  target_link_libraries(ComponentFinderScan PRIVATE dxgi)
endif()
if(MINGW)
  target_link_options(ComponentFinderScan PRIVATE -municode)
endif()
install(TARGETS ComponentFinderScan DESTINATION bin)

# Optional experimental native marker adapter, isolated from the portable
# baseline. Pin the API version used in CI; do not bundle OpenCV DLLs yet.
option(COMPONENT_FINDER_OPEN3D "Build experimental offline Open3D CPU mesh finalizer" OFF)
option(COMPONENT_FINDER_OPENCV "Build experimental OpenCV marker observer" OFF)
if(COMPONENT_FINDER_OPEN3D AND NOT COMPONENT_FINDER_OPENCV)
  message(FATAL_ERROR "COMPONENT_FINDER_OPEN3D requires COMPONENT_FINDER_OPENCV")
endif()
if(COMPONENT_FINDER_OPENCV)
  find_package(OpenCV 4.6.0 EXACT REQUIRED COMPONENTS core imgproc aruco)
  add_executable(ComponentFinderObserve component_finder/ComponentFinderObserve.cpp
    component_finder/camera_profile.h component_finder/camera_io.h
    component_finder/marker_observation.h component_finder/aruco_observer.h)
  target_compile_features(ComponentFinderObserve PRIVATE cxx_std_17)
  target_include_directories(ComponentFinderObserve PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(ComponentFinderObserve PRIVATE ${OpenCV_LIBS})
  if(MINGW)
    target_link_options(ComponentFinderObserve PRIVATE -municode)
  endif()
  add_executable(ComponentFinderLive component_finder/ComponentFinderLive.cpp
    component_finder/live_scan.h)
  target_compile_features(ComponentFinderLive PRIVATE cxx_std_17)
  target_include_directories(ComponentFinderLive PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(ComponentFinderLive PRIVATE ${OpenCV_LIBS} ${freenect2_LIBRARIES} Threads::Threads)
  if(MINGW)
    target_link_options(ComponentFinderLive PRIVATE -municode)
  endif()
  add_executable(ComponentFinderReplay component_finder/ComponentFinderReplay.cpp component_finder/keyframe_archive.h)
  target_compile_features(ComponentFinderReplay PRIVATE cxx_std_17)
  target_include_directories(ComponentFinderReplay PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(ComponentFinderReplay PRIVATE ${OpenCV_LIBS} Threads::Threads)
  if(MINGW)
    target_link_options(ComponentFinderReplay PRIVATE -municode)
  endif()
  add_executable(ComponentFinderFinalize component_finder/ComponentFinderFinalize.cpp
    component_finder/surface_consensus.h component_finder/consensus_io.h)
  target_compile_features(ComponentFinderFinalize PRIVATE cxx_std_17)
  target_include_directories(ComponentFinderFinalize PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(ComponentFinderFinalize PRIVATE ${OpenCV_LIBS} Threads::Threads)
  if(MINGW)
    target_link_options(ComponentFinderFinalize PRIVATE -municode)
  endif()
  if(COMPONENT_FINDER_OPEN3D)
    find_package(Open3D 0.18.0 EXACT CONFIG REQUIRED)
    add_executable(ComponentFinderMesh component_finder/ComponentFinderFinalize.cpp
      component_finder/fusion_input.h component_finder/open3d_fusion.h component_finder/fusion_keyframes.h component_finder/mesh_evidence.h component_finder/mesh_visibility.h component_finder/rescan_guidance.h component_finder/fusion_tiles.h component_finder/seam_geometry.h)
    target_compile_features(ComponentFinderMesh PRIVATE cxx_std_17)
    target_compile_definitions(ComponentFinderMesh PRIVATE CF_OPEN3D_FUSION=1)
    target_include_directories(ComponentFinderMesh PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(ComponentFinderMesh PRIVATE Open3D::Open3D ${OpenCV_LIBS} Threads::Threads)
    # Imported Open3D targets are scoped to this directory. Define the geometry
    # regression here and register it with CTest in the root CMakeLists.
    add_executable(component_mesh_geometry_test ../tests/component_mesh_geometry_test.cpp)
    target_include_directories(component_mesh_geometry_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_features(component_mesh_geometry_test PRIVATE cxx_std_17)
    target_link_libraries(component_mesh_geometry_test PRIVATE Open3D::Open3D Threads::Threads)
    if(MINGW)
      target_link_options(ComponentFinderMesh PRIVATE -municode)
    endif()
  endif()
  # No install rule until Windows dependency and notice packaging is validated.
endif()


IF(WIN32)
  find_package(Threads REQUIRED)
  find_package(zstd 1.4 CONFIG REQUIRED)
  if(TARGET zstd::libzstd_shared)
    set(recording_zstd zstd::libzstd_shared)
  else()
    set(recording_zstd zstd::libzstd_static)
  endif()
  add_executable(KinectV2Viewer WIN32 KinectV2Viewer.cpp frame_view.h snapshot_bmp.h data_export.h point_cloud.h measurement.h recording.h playback.h stream_health.h capture_settings.h viewer_preferences.h recycle_pool.h preview_builder.h preview_budget.h component_finder/camera_profile.h component_finder/camera_io.h)
  target_compile_features(KinectV2Viewer PRIVATE cxx_std_17)
  target_link_libraries(KinectV2Viewer PRIVATE ${freenect2_LIBRARIES} Threads::Threads user32 gdi32 comdlg32 comctl32 ${recording_zstd})
  if(TARGET zstd::libzstd_shared)
    add_custom_command(TARGET KinectV2Viewer POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:zstd::libzstd_shared> $<TARGET_FILE_DIR:KinectV2Viewer>
      VERBATIM)
    INSTALL(FILES $<TARGET_FILE:zstd::libzstd_shared> DESTINATION bin)
  endif()
  find_package(SQLite3 REQUIRED)
  add_executable(ComponentFinder WIN32 component_finder/ComponentFinder.cpp component_finder/project.h component_finder/catalog.h component_finder/model_library.h)
  target_compile_features(ComponentFinder PRIVATE cxx_std_17)
  target_link_libraries(ComponentFinder PRIVATE user32 gdi32 comdlg32 ole32 windowscodecs SQLite::SQLite3)
  INSTALL(TARGETS Protonect KinectV2Viewer ComponentFinder DESTINATION bin)
  LIST(REMOVE_DUPLICATES Protonect_DLLS)
  FOREACH(FILEI ${Protonect_DLLS})
    IF(NOT EXISTS "${FILEI}")
      CONTINUE()
    ENDIF()
    ADD_CUSTOM_COMMAND(TARGET KinectV2Viewer POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different ${FILEI} $<TARGET_FILE_DIR:KinectV2Viewer>
    )
    ADD_CUSTOM_COMMAND(TARGET Protonect POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different ${FILEI} $<TARGET_FILE_DIR:Protonect>
    )
  ENDFOREACH(FILEI)
  FOREACH(FILEI ${Protonect_DLLS})
    IF(EXISTS "${FILEI}")
      INSTALL(FILES "${FILEI}" DESTINATION bin)
    ENDIF()
  ENDFOREACH()
ENDIF()
