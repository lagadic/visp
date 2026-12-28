#include <visp3/rbt/vpRBInitializationHelper.h>
#include <visp3/rbt/vpRBTracker.h>

#include <visp3/core/vpPoseVector.h>

#include <fstream>
#include <limits>

BEGIN_VISP_NAMESPACE

/*!
 * Skip lines starting with # as comment or empty lines
 * @param fileId : File id.
 */
  void vpRBInitializationHelper::removeCommentsAndEmptyLines(std::ifstream &fileId)
{
  char c;

  fileId.get(c);
  while (!fileId.fail() && ((c == '#') || (c == '\n') || (c == '\r'))) {
    if (c == '#') {
      fileId.ignore(std::numeric_limits<std::streamsize>::max(), fileId.widen('\n'));
    }
    fileId.get(c);
  }
  if (fileId.fail()) {
    throw(vpException(vpException::ioError, "Reached end of file"));
  }
  fileId.unget();
}

void vpRBInitializationHelper::savePose(const std::string &filename) const
{
  vpPoseVector init_pos;
  std::fstream finitpos;
  finitpos.open(filename.c_str(), std::ios::out);

  init_pos.buildFrom(m_cMo);
  finitpos << init_pos;
  finitpos.close();
}

END_VISP_NAMESPACE
