vcpkg_check_linkage(ONLY_STATIC_LIBRARY)

vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO xiaodaxia-2008/Raven
    REF 5ed9078b8b8d404605625a8c08f10b6c038c1165
    SHA512 70eb4d7a7780ebf881a96e6963cc2968c016fb5cd1ec15ae56052c8d9b31c241e672a1ee4eba1e6944c2e2d7d5d312c59c7ded2c669d8a19f11e422713e55bba
    HEAD_REF main
)

vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        -DRAVEN_BUILD_SHARED=OFF
        -DRAVEN_BUILD_EXAMPLES=OFF
        -DRAVEN_BUILD_TESTS=OFF
        -DRAVEN_BUILD_TOOLS=OFF
        -DRAVEN_BUILD_INSTALLER=OFF
        -DRAVEN_BUILD_WEB=OFF
        -DRAVEN_BACKEND_VULKAN=ON
        -DRAVEN_FETCH_VULKAN_HEADERS=OFF
        -DVULKAN_INCLUDE_DIR=${CURRENT_INSTALLED_DIR}/include
)

vcpkg_cmake_install()
vcpkg_cmake_config_fixup(PACKAGE_NAME raven CONFIG_PATH lib/cmake/raven)
vcpkg_fixup_pkgconfig()

file(REMOVE_RECURSE
    "${CURRENT_PACKAGES_DIR}/debug/include"
    "${CURRENT_PACKAGES_DIR}/debug/share"
    "${CURRENT_PACKAGES_DIR}/share/raven/docs"
    "${CURRENT_PACKAGES_DIR}/share/raven/bindings"
    "${CURRENT_PACKAGES_DIR}/share/raven/README.md"
    "${CURRENT_PACKAGES_DIR}/share/raven/THIRD_PARTY.md"
)

vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
