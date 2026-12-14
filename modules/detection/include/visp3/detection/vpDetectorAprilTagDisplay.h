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
 * \file vpDetectorAprilTagDisplay.h
 * \brief Display of the tags detected with vpDetectorAprilTag.
 */

#ifndef VP_DETECTOR_APRILTAG_DISPLAY_H
#define VP_DETECTOR_APRILTAG_DISPLAY_H

#include <vector>

#include <visp3/core/vpCameraParameters.h>
#include <visp3/core/vpColor.h>
#include <visp3/core/vpConfig.h>
#include <visp3/core/vpHomogeneousMatrix.h>
#include <visp3/core/vpImage.h>
#include <visp3/core/vpImagePoint.h>
#include <visp3/core/vpRGBa.h>

BEGIN_VISP_NAMESPACE

/*!
 * \class vpDetectorAprilTagDisplay
 * \ingroup group_detection_tag
 *
 * \brief Display of the tags detected with vpDetectorAprilTag.
 *
 * This class gathers static functions that separate the display from the detection done in vpDetectorAprilTag.
 * They are always available, even when ViSP is built without the embedded display
 * (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that `VISP_BUILD_EMBEDDED_DISPLAY` macro is not
 * defined in vpConfig.h).
 *
 * \code
 * vpDetectorAprilTag detector;
 * std::vector<vpHomogeneousMatrix> cMo_vec;
 * while (...) {
 *   vpDisplay::display(I);
 *   detector.detect(I, tag_size, cam, cMo_vec);
 *   vpDetectorAprilTagDisplay::displayTags(I, detector.getTagsCorners());
 *   vpDetectorAprilTagDisplay::displayFrames(I, cMo_vec, cam, tag_size / 2, vpColor::none);
 *   vpDisplay::flush(I);
 * }
 * \endcode
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 *
 * \sa vpDetectorAprilTag
 */
class VISP_EXPORT vpDetectorAprilTagDisplay
{
public:
  /*!
   * Display the tag frames on a grayscale image.
   *
   * \param[in] I : Image used as background. A display must be associated to this image.
   * \param[in] cMo_vec : Vector of tag poses, as returned by vpDetectorAprilTag::detect().
   * \param[in] cam : Camera intrinsic parameters.
   * \param[in] size : Size of the frame axes, in meter.
   * \param[in] color : Color used to draw the frames. If vpColor::none, the X-axis is red, the Y-axis green and
   * the Z-axis blue.
   * \param[in] thickness : Thickness of the lines.
   */
  static void displayFrames(const vpImage<unsigned char> &I, const std::vector<vpHomogeneousMatrix> &cMo_vec,
                            const vpCameraParameters &cam, double size, const vpColor &color = vpColor::none,
                            unsigned int thickness = 1);

  /*!
   * Display the tag frames on a color image.
   *
   * \param[in] I : Image used as background. A display must be associated to this image.
   * \param[in] cMo_vec : Vector of tag poses, as returned by vpDetectorAprilTag::detect().
   * \param[in] cam : Camera intrinsic parameters.
   * \param[in] size : Size of the frame axes, in meter.
   * \param[in] color : Color used to draw the frames. If vpColor::none, the X-axis is red, the Y-axis green and
   * the Z-axis blue.
   * \param[in] thickness : Thickness of the lines.
   */
  static void displayFrames(const vpImage<vpRGBa> &I, const std::vector<vpHomogeneousMatrix> &cMo_vec,
                            const vpCameraParameters &cam, double size, const vpColor &color = vpColor::none,
                            unsigned int thickness = 1);

  /*!
   * Display the tag contours on a grayscale image. A red square is also drawn around the first corner of each tag.
   *
   * \param[in] I : Image used as background. A display must be associated to this image.
   * \param[in] tagsCorners : Vector of tag corners, as returned by vpDetectorAprilTag::getTagsCorners(). Each tag
   * has 4 corners.
   * \param[in] color : Color used to draw the contours. If vpColor::none, the 4 sides are drawn in red, green,
   * yellow and blue.
   * \param[in] thickness : Thickness of the lines.
   */
  static void displayTags(const vpImage<unsigned char> &I, const std::vector<std::vector<vpImagePoint> > &tagsCorners,
                          const vpColor &color = vpColor::none, unsigned int thickness = 1);

  /*!
   * Display the tag contours on a color image. A red square is also drawn around the first corner of each tag.
   *
   * \param[in] I : Image used as background. A display must be associated to this image.
   * \param[in] tagsCorners : Vector of tag corners, as returned by vpDetectorAprilTag::getTagsCorners(). Each tag
   * has 4 corners.
   * \param[in] color : Color used to draw the contours. If vpColor::none, the 4 sides are drawn in red, green,
   * yellow and blue.
   * \param[in] thickness : Thickness of the lines.
   */
  static void displayTags(const vpImage<vpRGBa> &I, const std::vector<std::vector<vpImagePoint> > &tagsCorners,
                          const vpColor &color = vpColor::none, unsigned int thickness = 1);
};

END_VISP_NAMESPACE

#endif
