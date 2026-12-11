include_directories(${CMAKE_SOURCE_DIR}/include)

rock_library(abstract_collision_detection
    SOURCES abstract/AbstractCollisionDetection.cpp
    DEPS_PKGCONFIG
        base-types
        kdl_parser
        srdfdom
        eigen3
        ccd
        octomap
    DEPS_CMAKE
        assimp
)
# a minimum, also for the libraries linking to it (the compiler's default can be newer)
target_compile_features(abstract_collision_detection PUBLIC cxx_std_14)

# FCL Wrapper
rock_library(fcl_wrapper
    SOURCES fcl_wrapper/FCLCollisionDetection.cpp
            fcl_wrapper/CollisionObjectAssociatedData.cpp
    DEPS_PKGCONFIG
        fcl
        ccd
        base-types
    DEPS
        abstract_collision_detection
)

rock_library(collision_detection
    SOURCES CollisionFactory.cpp
    DEPS
        fcl_wrapper
)

set(TARGET_NAME ${PROJECT_NAME})
set(PROJECT_DESCRIPTION "Collection of collision detection libraries")
set(PKGCONFIG_LIBS "${PKGCONFIG_LIBS} -labstract_collision_detection -lfcl_wrapper")
# The installed headers include FCL. Export it without "Requires: fcl": fcl.pc of FCL 0.7.0
# (e.g. Ubuntu's libfcl-dev) has "Cflags: -std=c++11", which would downgrade the C++ standard of
# consumers that pass the Cflags on (pkg_check_modules targets, orogen). Its own dependencies
# (ccd, eigen3, octomap) are in PKGCONFIG_REQUIRES.
pkg_get_variable(FCL_PC_INCLUDEDIR fcl includedir)
pkg_get_variable(FCL_PC_LIBDIR fcl libdir)
set(PKGCONFIG_CFLAGS "${PKGCONFIG_CFLAGS} -I${FCL_PC_INCLUDEDIR}")
set(PKGCONFIG_LIBS "${PKGCONFIG_LIBS} -L${FCL_PC_LIBDIR} -lfcl")
set(PKGCONFIG_REQUIRES "base-types base-logging srdfdom ccd eigen3 octomap")

configure_file("${PROJECT_NAME}.pc.custom.in" "${PROJECT_NAME}.pc" @ONLY)

install(DIRECTORY ${CMAKE_SOURCE_DIR}/include/collision_detection DESTINATION include)

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.pc
                DESTINATION lib/pkgconfig)




