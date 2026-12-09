#
# TileDB support, through the CMake package that TileDB installs
# (TileDBConfig.cmake).
#
# No version is passed to find_package(): TileDB's package version file
# only accepts requests for the same major.minor version, so asking for
# 2.18.0 would reject 2.19 and newer. The minimum is checked below instead.
#
set(PDAL_TILEDB_MIN_VERSION 2.18.0)
find_package(TileDB CONFIG REQUIRED)

set_package_properties(TileDB PROPERTIES
        TYPE OPTIONAL
        URL "https://www.tiledb.com"
        PURPOSE "TileDB support")

if (TileDB_VERSION VERSION_LESS PDAL_TILEDB_MIN_VERSION)
    message(FATAL_ERROR "TileDB ${PDAL_TILEDB_MIN_VERSION} or newer is required; "
        "found ${TileDB_VERSION} in ${TileDB_DIR}.")
endif()

# TileDB >= 2.20 defines TileDB::tiledb for both shared and static builds.
# Older releases only export TileDB::tiledb_shared or TileDB::tiledb_static.
if (NOT TARGET TileDB::tiledb)
    if (TARGET TileDB::tiledb_shared)
        add_library(TileDB::tiledb ALIAS TileDB::tiledb_shared)
    elseif (TARGET TileDB::tiledb_static)
        add_library(TileDB::tiledb ALIAS TileDB::tiledb_static)
    else()
        message(FATAL_ERROR "TileDB's CMake package in ${TileDB_DIR} "
            "defines none of the targets TileDB::tiledb, "
            "TileDB::tiledb_shared or TileDB::tiledb_static.")
    endif()
endif()
