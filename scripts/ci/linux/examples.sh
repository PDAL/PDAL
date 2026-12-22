#!/bin/bash
#
# Build the examples against the PDAL installed into $CONDA_PREFIX.
#
# "writing" links the imported target PDAL::PDAL; the plugin examples
# use the PDAL_LIBRARIES / PDAL_INCLUDE_DIRS variables. Together they
# cover both ways downstream projects consume PDAL's CMake package.
#
# This script is sourced by a step that does not run with "bash -e", so
# a failing example must stop the script explicitly; otherwise only the
# result of the last example would decide the step.

export BASE=`pwd`
for EXAMPLE in writing writing-filter writing-kernel \
    writing-reader writing-writer
do
    cd $BASE/examples/$EXAMPLE
    rm -rf _build
    rm -rf build
    mkdir -p _build || exit 1
    cd _build || exit 1
    cmake -G "Ninja" .. -DPDAL_DIR=$CONDA_PREFIX/lib/cmake/PDAL || exit 1
    cmake --build . -v || exit 1
done
cd $BASE
