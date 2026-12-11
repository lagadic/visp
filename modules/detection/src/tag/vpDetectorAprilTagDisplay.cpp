/*
 * ViSP, open source Visual Servoing Platform software.
 * Copyright (C) 2005 - 2026 by Inria. All rights reserved.
 *
 * This software is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 * See the file LICENSE.txt at the root directory of this source
 * distribution for additional information about the GNU GPL.
 *
 * For using ViSP with software that can not be combined with the GNU
 * GPL, please contact Inria about acquiring a ViSP Professional
 * Edition License.
 *
 * See https://visp.inria.fr for more information.
 *
 * This software was developed at:
 * Inria Rennes - Bretagne Atlantique
 * Campus Universitaire de Beaulieu
 * 35042 Rennes Cedex
 * France
 *
 * If you have questions regarding the use of this file, please contact
 * Inria at visp@inria.fr
 *
 * This file is provided AS IS with NO WARRANTY OF ANY KIND, INCLUDING THE
 * WARRANTY OF DESIGN, MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE.
 */
/*!
 * \file vpDetectorAprilTagDisplay.cpp
 * \brief Display of the tags detected with vpDetectorAprilTag.
 */

#include <visp3/core/vpDisplay.h>
#include <visp3/core/vpException.h>
#include <visp3/detection/vpDetectorAprilTagDisplay.h>

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
namespace
{
template <class Type>
void vp_apriltag_display_frames(const vpImage<Type> &I, const std::vector<vpHomogeneousMatrix> &cMo_vec,
                                const vpCameraParameters &cam, double size, const vpColor &color,
                                unsigned int thickness)
{
  size_t cmo_vec_size = cMo_vec.size();
  for (size_t i = 0; i < cmo_vec_size; ++i) {
    vpDisplay::displayFrame(I, cMo_vec[i], cam, size, color, thickness);
  }
}

template <class Type>
void vp_apriltag_display_tags(const vpImage<Type> &I, const std::vector<std::vector<vpImagePoint> > &tagsCorners,
                              const vpColor &color, unsigned int thickness)
{
  const vpColor Ox = (color == vpColor::none) ? vpColor::red : color;
  const vpColor Oy = (color == vpColor::none) ? vpColor::green : color;
  const vpColor Ox2 = (color == vpColor::none) ? vpColor::yellow : color;
  const vpColor Oy2 = (color == vpColor::none) ? vpColor::blue : color;
  const size_t nb_corners = 4;
  const unsigned int cornerId0 = 0, cornerId1 = 1, cornerId2 = 2, cornerId3 = 3;
  // The red square drawn around corner 0 is 1/8 of the tag side, but never smaller than min_rect_size pixels,
  // otherwise it is barely visible on small tags
  const unsigned int min_rect_size = 10;

  size_t tagscorners_size = tagsCorners.size();
  for (size_t i = 0; i < tagscorners_size; ++i) {
    const std::vector<vpImagePoint> &corners = tagsCorners[i];
    if (corners.size() != nb_corners) {
      throw(vpException(vpException::dimensionError, "Cannot display tag %d that has %d corners instead of 4",
                        static_cast<int>(i), static_cast<int>(corners.size())));
    }
    const double line0_length_8 = vpImagePoint::distance(corners[cornerId0], corners[cornerId1]) / 8;
    unsigned int rect_size = static_cast<unsigned int>(line0_length_8);
    if (rect_size < min_rect_size) {
      rect_size = min_rect_size;
    }
    vpDisplay::displayRectangle(I, corners[cornerId0], 0, rect_size, rect_size, vpColor::red, thickness);

    // Corner coordinates are truncated to draw the contour
    const int i0 = static_cast<int>(corners[cornerId0].get_i()), j0 = static_cast<int>(corners[cornerId0].get_j());
    const int i1 = static_cast<int>(corners[cornerId1].get_i()), j1 = static_cast<int>(corners[cornerId1].get_j());
    const int i2 = static_cast<int>(corners[cornerId2].get_i()), j2 = static_cast<int>(corners[cornerId2].get_j());
    const int i3 = static_cast<int>(corners[cornerId3].get_i()), j3 = static_cast<int>(corners[cornerId3].get_j());
    vpDisplay::displayLine(I, i0, j0, i1, j1, Ox, thickness);
    vpDisplay::displayLine(I, i0, j0, i3, j3, Oy, thickness);
    vpDisplay::displayLine(I, i1, j1, i2, j2, Ox2, thickness);
    vpDisplay::displayLine(I, i2, j2, i3, j3, Oy2, thickness);
  }
}
} // namespace
#endif // DOXYGEN_SHOULD_SKIP_THIS

void vpDetectorAprilTagDisplay::displayFrames(const vpImage<unsigned char> &I,
                                              const std::vector<vpHomogeneousMatrix> &cMo_vec,
                                              const vpCameraParameters &cam, double size, const vpColor &color,
                                              unsigned int thickness)
{
  vp_apriltag_display_frames(I, cMo_vec, cam, size, color, thickness);
}

void vpDetectorAprilTagDisplay::displayFrames(const vpImage<vpRGBa> &I, const std::vector<vpHomogeneousMatrix> &cMo_vec,
                                              const vpCameraParameters &cam, double size, const vpColor &color,
                                              unsigned int thickness)
{
  vp_apriltag_display_frames(I, cMo_vec, cam, size, color, thickness);
}

void vpDetectorAprilTagDisplay::displayTags(const vpImage<unsigned char> &I,
                                            const std::vector<std::vector<vpImagePoint> > &tagsCorners,
                                            const vpColor &color, unsigned int thickness)
{
  vp_apriltag_display_tags(I, tagsCorners, color, thickness);
}

void vpDetectorAprilTagDisplay::displayTags(const vpImage<vpRGBa> &I,
                                            const std::vector<std::vector<vpImagePoint> > &tagsCorners,
                                            const vpColor &color, unsigned int thickness)
{
  vp_apriltag_display_tags(I, tagsCorners, color, thickness);
}

END_VISP_NAMESPACE
