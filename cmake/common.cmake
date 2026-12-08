#
# To reduce typing.
#
set(CDIR "${CMAKE_CURRENT_LIST_DIR}")

# This must be first.
#
include(${CDIR}/directories.cmake)

include(GNUInstallDirs)
include(FindPackageHandleStandardArgs)

include(${CDIR}/macros.cmake)
include(${CDIR}/libraries.cmake)
include(${CDIR}/compiler_options.cmake)
include(${CDIR}/modules.cmake)
include(${CDIR}/install_dirs.cmake)
