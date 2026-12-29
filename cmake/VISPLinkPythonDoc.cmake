# ----------------------------------------------------------------------------
# Script called after "make visp_doc" and "make visp_python_bindings_doc".
#
# In the C++ documentation, replace the links to the online Python bindings documentation by relative links when the
# Python bindings documentation is also available locally. Otherwise, the links are left unchanged.
# Since it is called by both targets, the documentations can be generated in any order.
#
# Usage: cmake -DVISP_DOC_DIR=<build dir>/doc -P VISPLinkPythonDoc.cmake
# ----------------------------------------------------------------------------
if(NOT EXISTS "${VISP_DOC_DIR}/html/index.html" OR NOT EXISTS "${VISP_DOC_DIR}/python/index.html")
  return()
endif()

set(python_doc_url "https://visp-doc.inria.fr/doxygen/visp-python-daily/")

file(GLOB html_files "${VISP_DOC_DIR}/html/*.html")
foreach(html_file ${html_files})
  file(READ "${html_file}" content)
  string(FIND "${content}" "href=\"${python_doc_url}" pos)
  if(NOT pos EQUAL -1)
    # index.html is needed to browse the documentation without web server
    string(REPLACE "href=\"${python_doc_url}\"" "href=\"../python/index.html\"" content "${content}")
    string(REPLACE "href=\"${python_doc_url}" "href=\"../python/" content "${content}")
    file(WRITE "${html_file}" "${content}")
  endif()
endforeach()
