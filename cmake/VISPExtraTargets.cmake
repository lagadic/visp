# ############################################################################
#
# ViSP, open source Visual Servoing Platform software.
# Copyright (C) 2005 - 2025 by Inria. All rights reserved.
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
# ############################################################################

# ----------------------------------------------------------------------------
# Uninstall target, for "make uninstall"
# ----------------------------------------------------------------------------
configure_file(
  cmake/templates/cmake_uninstall.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
  IMMEDIATE @ONLY)

add_custom_target(uninstall
  "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake")

if(ENABLE_SOLUTION_FOLDERS)
  set_target_properties(uninstall PROPERTIES FOLDER "CMakeTargets")
endif()

# ----------------------------------------------------------------------------
# Doxygen documentation target, for "make visp_doc" and "make html-doc" (to keep compat with previous versions)
# ----------------------------------------------------------------------------
if(DOXYGEN_FOUND)
  # 1. Ask Doxygen itself to dump its current default templates
  execute_process(
    COMMAND ${DOXYGEN_EXECUTABLE} -w html
            ${DOXY_HEADER_RAW} ${DOXY_FOOTER_RAW} ${DOXY_CSS_RAW}
  )

  # 2. Patch the header: inject the <script> tag right before </head>
  file(READ ${DOXY_HEADER_RAW} DOXY_HEADER_CONTENT)
  string(REPLACE
    "</head>"
    "<script type=\"text/javascript\" src=\"$relpath^tabs-content.js\"></script>\n</head>"
    DOXY_HEADER_CONTENT
    "${DOXY_HEADER_CONTENT}"
  )
  file(WRITE ${DOXY_HEADER_FINAL} "${DOXY_HEADER_CONTENT}")

  # 3. Dump the default layout; the java module adds a tab to it when BUILD_JAVA_DOC is ON
  execute_process(
    COMMAND ${DOXYGEN_EXECUTABLE} -l ${DOXY_LAYOUT}
  )

  add_custom_target(html-doc
    COMMAND "${DOXYGEN_EXECUTABLE}" "${VISP_DOC_DIR}/config-doxygen"
    COMMAND ${CMAKE_COMMAND} "-DVISP_DOC_DIR=${VISP_DOC_DIR}" -P "${VISP_SOURCE_DIR}/cmake/VISPLinkPythonDoc.cmake"
    DEPENDS "${VISP_DOC_DIR}/config-doxygen"
  ) # for compat with previous versions
  add_custom_target(visp_doc
    COMMAND "${DOXYGEN_EXECUTABLE}" "${VISP_DOC_DIR}/config-doxygen"
    COMMAND ${CMAKE_COMMAND} "-DVISP_DOC_DIR=${VISP_DOC_DIR}" -P "${VISP_SOURCE_DIR}/cmake/VISPLinkPythonDoc.cmake"
    DEPENDS "${VISP_DOC_DIR}/config-doxygen"
  )
  add_custom_target(visp_doc_xml
    COMMAND "${DOXYGEN_EXECUTABLE}" "${VISP_DOC_DIR}/config-doxygen-xml"
    DEPENDS "${VISP_DOC_DIR}/config-doxygen-xml"
  )

  if(CMAKE_GENERATOR MATCHES "Xcode")
    add_dependencies(visp_doc man) # developer_scripts not available when Xcode
    add_dependencies(visp_doc man)
  elseif(UNIX AND NOT ANDROID) # man target available only on unix
    add_dependencies(visp_doc man developer_scripts)
    add_dependencies(visp_doc_xml man developer_scripts)
  elseif(NOT(MINGW OR IOS))
    add_dependencies(visp_doc developer_scripts)
    add_dependencies(visp_doc_xml developer_scripts)
  endif()

  if(ENABLE_SOLUTION_FOLDERS)
    set_target_properties(visp_doc PROPERTIES FOLDER "extra")
    set_target_properties(visp_doc_xml PROPERTIES FOLDER "extra")
    set_target_properties(html-doc PROPERTIES FOLDER "extra")
  endif()
endif()

# ----------------------------------------------------------------------------
# Documentation installation targets, for "make install_doc" and "make uninstall_doc"
# Install the C++, Java and Python documentation already generated with "make visp_doc", "make visp_javadoc" and
# "make visp_python_bindings_doc". The Java documentation is in a subfolder of the C++ one.
# EXCLUDE_FROM_ALL: the documentation is not installed by "make install"
# ----------------------------------------------------------------------------
install(CODE "if(NOT EXISTS \"${VISP_DOC_DIR}/html\" AND NOT EXISTS \"${VISP_DOC_DIR}/python\")
    message(FATAL_ERROR \"Documentation not found in ${VISP_DOC_DIR}. Build first visp_doc, visp_javadoc or visp_python_bindings_doc target.\")
  endif()"
  COMPONENT doc EXCLUDE_FROM_ALL
)
install(DIRECTORY "${VISP_DOC_DIR}/html" "${VISP_DOC_DIR}/python"
  DESTINATION "${VISP_DOC_INSTALL_PATH}"
  COMPONENT doc EXCLUDE_FROM_ALL
  OPTIONAL
  MESSAGE_NEVER
)
add_custom_target(install_doc
  COMMAND ${CMAKE_COMMAND} -DCMAKE_INSTALL_COMPONENT=doc -P "${CMAKE_BINARY_DIR}/cmake_install.cmake"
  COMMENT "Installing documentation in ${CMAKE_INSTALL_PREFIX}/${VISP_DOC_INSTALL_PATH}"
)
# "make uninstall" doesn't remove the documentation that has its own manifest
add_custom_target(uninstall_doc
  COMMAND ${CMAKE_COMMAND} "-DINSTALL_MANIFEST=${CMAKE_BINARY_DIR}/install_manifest_doc.txt" -P "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
)
if(ENABLE_SOLUTION_FOLDERS)
  set_target_properties(install_doc uninstall_doc PROPERTIES FOLDER "extra")
endif()

# ----------------------------------------------------------------------------
# Tests target, for make visp_apps
# ----------------------------------------------------------------------------
if(BUILD_APPS)
  add_custom_target(visp_apps)

  if(ENABLE_SOLUTION_FOLDERS)
    set_target_properties(visp_apps PROPERTIES FOLDER "extra")
  endif()
endif()

# ----------------------------------------------------------------------------
# Tests target, for make visp_tests
# ----------------------------------------------------------------------------
if(BUILD_TESTS)
  add_custom_target(visp_tests)

  if(ENABLE_SOLUTION_FOLDERS)
    set_target_properties(visp_tests PROPERTIES FOLDER "extra")
  endif()
endif()

# ----------------------------------------------------------------------------
# Tests target, for make visp_examples
# ----------------------------------------------------------------------------
if(BUILD_EXAMPLES)
  add_custom_target(visp_examples)

  if(ENABLE_SOLUTION_FOLDERS)
    set_target_properties(visp_examples PROPERTIES FOLDER "extra")
  endif()
endif()

# ----------------------------------------------------------------------------
# Tests target, for make visp_demos
# ----------------------------------------------------------------------------
if(BUILD_DEMOS)
  add_custom_target(visp_demos)

  if(ENABLE_SOLUTION_FOLDERS)
    set_target_properties(visp_demos PROPERTIES FOLDER "extra")
  endif()
endif()

# ----------------------------------------------------------------------------
# Tests target, for make visp_tutorials
# ----------------------------------------------------------------------------
if(BUILD_TUTORIALS)
  add_custom_target(visp_tutorials)

  if(ENABLE_SOLUTION_FOLDERS)
    set_target_properties(visp_tutorials PROPERTIES FOLDER "extra")
  endif()
endif()

# ----------------------------------------------------------------------------
# Target building all ViSP modules
# ----------------------------------------------------------------------------
add_custom_target(visp_modules)

if(ENABLE_SOLUTION_FOLDERS)
  set_target_properties(visp_modules PROPERTIES FOLDER "extra")
endif()

# ----------------------------------------------------------------------------
# Coverage
# ----------------------------------------------------------------------------
if(BUILD_TESTS AND BUILD_COVERAGE)
  # needed for coverage
  find_program(GCOV_COMMAND gcov)
  find_program(GCOVR_COMMAND gcovr)
  find_program(LCOV_COMMAND lcov)
  find_program(GENHTML_COMMAND genhtml)

  if(GCOV_COMMAND)
    set(GCOV_OR_GCOVR_CMD ${GCOV_COMMAND})
  elseif(GCOVR_COMMAND)
    set(GCOV_OR_GCOVR_CMD ${GCOVR_COMMAND})
  endif()

  if(GCOV_OR_GCOVR_CMD AND LCOV_COMMAND AND GENHTML_COMMAND)
    add_custom_target(visp_coverage

      # Cleanup lcov
      COMMAND ${LCOV_COMMAND} --zerocounters --directory .

      # Build
      COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target all

      # Run tests
      COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target test

      # Capturing lcov counters and generating report
      COMMAND ${LCOV_COMMAND} --directory . --capture --ignore mismatch --output-file visp-coverage.info
      COMMAND ${LCOV_COMMAND} --remove visp-coverage.info '/usr/*' --output-file visp-coverage.cleaned
      COMMAND ${GENHTML_COMMAND} -o coverage visp-coverage.cleaned --demangle-cpp --num-spaces 2 --sort --title "ViSP coverage test" --function-coverage --legend
      COMMAND ${CMAKE_COMMAND} -E remove visp-coverage.info visp-coverage.cleaned

      COMMAND ${GCOV_OR_GCOVR_CMD} --xml --root=${CMAKE_SOURCE_DIR} -o coverage.xml

      WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
      COMMENT "Run code coverage"
    )
  endif()
endif()
