#############################################################################
#
# ViSP, open source Visual Servoing Platform software.
# Copyright (C) 2005 - 2024 by Inria. All rights reserved.
#
# This software is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 2 of the License, or
# (at your option) any later version.
# See the file LICENSE.txt at the root directory of this source
# distribution for additional information about the GNU GPL.
#
# For using ViSP with software that can not be combined with the GNU
# GPL, please contact Inria about acquiring a ViSP Professional
# Edition License.
#
# See https://visp.inria.fr for more information.
#
# This software was developed at:
# Inria Rennes - Bretagne Atlantique
# Campus Universitaire de Beaulieu
# 35042 Rennes Cedex
# France
#
# If you have questions regarding the use of this file, please contact
# Inria at visp@inria.fr
#
# This file is provided AS IS with NO WARRANTY OF ANY KIND, INCLUDING THE
# WARRANTY OF DESIGN, MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE.
#
# Description:
# Try to find Panda3D framework.
#
# Panda3D_FOUND
# Panda3D_INCLUDE_DIRS
# Panda3D_LIBRARIES
#
#############################################################################


set(Panda3D_SEARCH_HINTS
  ${Panda3D_DIR}
  ${Panda3D_DIR_HINT} # Panda3D_DIR value set by the user before being reset by find_package(Panda3D) in config mode
  $ENV{Panda3D_DIR}
)
set(Panda3D_SEARCH_PATHS "")
if(APPLE)
  list(APPEND Panda3D_SEARCH_PATHS /Library/Developer/Panda3D)
endif()

set(PANDA3D_LIBS
  panda p3framework pandaexpress
  p3dtoolconfig p3dtool p3direct
  #pandaegg
  #p3ffmpeg p3interrogatedb p3tinydisplay p3vision
  #pandaai pandafx pandaphysics pandaskel
)

# Fetch all libraries
set(Panda3D_LIBRARIES "")
set(ALL_LIBS_FOUND TRUE)
foreach(lib_name ${PANDA3D_LIBS})
  find_library(Panda3D_${lib_name}_LIBRARY
    NAMES "lib${lib_name}" ${lib_name}
    HINTS ${Panda3D_SEARCH_HINTS}
    PATHS ${Panda3D_SEARCH_PATHS}
    PATH_SUFFIXES panda3d lib lib/panda3d built/lib bin
  )
  if(NOT Panda3D_${lib_name}_LIBRARY)
    set(ALL_LIBS_FOUND FALSE)
  else()
    list(APPEND Panda3D_LIBRARIES ${Panda3D_${lib_name}_LIBRARY})
  endif()

  mark_as_advanced(Panda3D_${lib_name}_LIBRARY)
endforeach()

find_path(Panda3D_INCLUDE_DIRS panda.h
  HINTS ${Panda3D_SEARCH_HINTS}
  PATHS ${Panda3D_SEARCH_PATHS}
  PATH_SUFFIXES panda3d include include/panda3d built/include
)

include(FindPackageHandleStandardArgs)
# Handle the QUIETLY and REQUIRED arguments and set the Panda3D_FOUND to TRUE
# if all listed variables are TRUE
find_package_handle_standard_args(MyPanda3D DEFAULT_MSG ALL_LIBS_FOUND Panda3D_INCLUDE_DIRS)

if(MyPanda3D_FOUND)
  set(Panda3D_FOUND TRUE)
  vp_parse_header2(Panda3D "${Panda3D_INCLUDE_DIRS}/pandaVersion.h" PANDA_VERSION_STR)

  # On macOS, the conda-forge panda3d package installs each library twice, as two regular files:
  # lib<name>.dylib (used by ViSP) and lib<name>.<major>.<minor>.dylib (used by the other Panda3D libraries).
  # Both copies are then loaded at runtime, which leads to "Invalid TypeHandle index" and an abort as soon as
  # the renderer is initialized. Detect this layout and explain how to fix it.
  if(APPLE AND Panda3D_VERSION_MAJOR AND (NOT Panda3D_VERSION_MINOR STREQUAL ""))
    set(Panda3D_SOVERSION "${Panda3D_VERSION_MAJOR}.${Panda3D_VERSION_MINOR}")
    set(Panda3D_DUPLICATED_LIBS "")
    foreach(lib_name ${PANDA3D_LIBS})
      set(lib_path "${Panda3D_${lib_name}_LIBRARY}")
      get_filename_component(lib_dir "${lib_path}" DIRECTORY)
      set(lib_versioned "${lib_dir}/lib${lib_name}.${Panda3D_SOVERSION}.dylib")
      if(lib_path MATCHES "/lib${lib_name}\\.dylib$" AND NOT IS_SYMLINK "${lib_path}"
         AND EXISTS "${lib_versioned}" AND NOT IS_SYMLINK "${lib_versioned}")
        list(APPEND Panda3D_DUPLICATED_LIBS "${lib_path}")
      endif()
    endforeach()
    if(Panda3D_DUPLICATED_LIBS)
      list(GET Panda3D_DUPLICATED_LIBS 0 lib_path)
      get_filename_component(lib_dir "${lib_path}" DIRECTORY)
      string(REPLACE ";" "\n  " dup_list "${Panda3D_DUPLICATED_LIBS}")
      message(WARNING
        "The following Panda3D libraries are regular files instead of symbolic links to their "
        "lib<name>.${Panda3D_SOVERSION}.dylib counterpart:\n  ${dup_list}\n"
        "With this layout (for example with the conda-forge panda3d package), two copies of each Panda3D library are loaded at "
        "runtime and any binary using Panda3D aborts with \"Invalid TypeHandle index\". "
        "To fix it, replace each unversioned library with a symbolic link (ViSP does not need to be rebuilt):\n"
        "  cd ${lib_dir}\n"
        "  for v in lib*.${Panda3D_SOVERSION}.dylib; do u=\${v%.${Panda3D_SOVERSION}.dylib}.dylib; "
        "[ -f \"$u\" ] && [ ! -L \"$u\" ] && ln -sf \"$v\" \"$u\"; done\n"
        "See \"Invalid TypeHandle index with Panda3D installed by Conda on macOS\" in the Panda3D tutorial.")
    endif()
    unset(Panda3D_SOVERSION)
  endif()
endif()

mark_as_advanced(Panda3D_INCLUDE_DIRS)
