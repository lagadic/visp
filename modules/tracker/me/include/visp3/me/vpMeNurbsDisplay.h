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
 * \file vpMeNurbsDisplay.h
 * \brief Display and interactive initialization of an edge tracked with vpMeNurbs.
 */

#ifndef VP_ME_NURBS_DISPLAY_H
#define VP_ME_NURBS_DISPLAY_H

#include <list>

#include <visp3/core/vpColor.h>
#include <visp3/core/vpConfig.h>
#include <visp3/core/vpImage.h>
#include <visp3/core/vpImagePoint.h>
#include <visp3/core/vpRGBa.h>
#include <visp3/me/vpMeNurbs.h>
#include <visp3/me/vpMeTrackerDisplay.h>
#include <visp3/me/vpNurbs.h>

BEGIN_VISP_NAMESPACE

/*!
 * \class vpMeNurbsDisplay
 * \ingroup module_me
 *
 * \brief Display and interactive initialization of an edge tracked with vpMeNurbs.
 *
 * This class gathers static functions that separate the display from the tracking done in vpMeNurbs.
 * They are always available, even when ViSP is built without the display embedded in the trackers
 * (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that `VISP_BUILD_EMBEDDED_DISPLAY` macro is not
 * defined in vpConfig.h).
 *
 * The display of the moving-edges sites is inherited from vpMeTrackerDisplay.
 *
 * \code
 * vpMeNurbs nurbs;
 * nurbs.setMe(&me);
 * vpMeNurbsDisplay::initTracking(I, nurbs); // Initialization by user clicks
 * while (...) {
 *   vpDisplay::display(I);
 *   vpMeNurbsDisplay::displayMeSitesRange(I, nurbs); // Search range, before tracking
 *   nurbs.track(I);
 *   vpMeNurbsDisplay::display(I, nurbs, vpColor::green);
 *   vpMeNurbsDisplay::displayMeSitesResult(I, nurbs); // Tracking result
 *   vpMeNurbsDisplay::displayCandidateSites(I, nurbs); // Sites added to fill the holes and extend the extremities
 *   vpMeNurbsDisplay::displayCannyDetection(I, nurbs); // Only useful when the canny detection is enabled
 *   vpDisplay::flush(I);
 * }
 * \endcode
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 */
class VISP_EXPORT vpMeNurbsDisplay : public vpMeTrackerDisplay
{
public:
  /*!
   * Display the edge tracked by a vpMeNurbs with crosses along the nurbs.
   *
   * \param[in] I : Image in which the edge appears.
   * \param[in] nurbs : The nurbs tracker.
   * \param[in] color : Color of the displayed nurbs.
   * \param[in] thickness : Thickness of the drawings.
   */
  static void display(const vpImage<unsigned char> &I, const vpMeNurbs &nurbs, const vpColor &color,
                      unsigned int thickness = 1);

  /*!
   * Display the edge tracked by a vpMeNurbs with crosses along the nurbs.
   *
   * \param[in] I : Image in which the edge appears.
   * \param[in] nurbs : The nurbs tracker.
   * \param[in] color : Color of the displayed nurbs.
   * \param[in] thickness : Thickness of the drawings.
   */
  static void display(const vpImage<vpRGBa> &I, const vpMeNurbs &nurbs, const vpColor &color,
                      unsigned int thickness = 1);

  /*!
   * Display a nurbs with crosses along the curve.
   *
   * \param[in] I : The image used as background.
   * \param[in] n : Nurbs to display.
   * \param[in] color : Color used to display the nurbs.
   * \param[in] thickness : Thickness of the drawings.
   */
  static void displayNurbs(const vpImage<unsigned char> &I, const vpNurbs &n, const vpColor &color = vpColor::green,
                           unsigned int thickness = 1);

  /*!
   * Display a nurbs with crosses along the curve.
   *
   * \param[in] I : The image used as background.
   * \param[in] n : Nurbs to display.
   * \param[in] color : Color used to display the nurbs.
   * \param[in] thickness : Thickness of the drawings.
   */
  static void displayNurbs(const vpImage<vpRGBa> &I, const vpNurbs &n, const vpColor &color = vpColor::green,
                           unsigned int thickness = 1);

  /*!
   * Display the result of the canny detection used during the last call to vpMeNurbs::track() to seek the
   * extremities of the edge: the regions of interest in which the detection was applied and the detected edge
   * points. Nothing is displayed when the canny detection is disabled (see vpMeNurbs::setEnableCannyDetection())
   * or was not triggered.
   *
   * \param[in] I : The image used as background.
   * \param[in] nurbs : The nurbs tracker.
   * \param[in] roiColor : Color of the regions of interest.
   * \param[in] edgeColor : Color of the detected edge points.
   */
  static void displayCannyDetection(const vpImage<unsigned char> &I, const vpMeNurbs &nurbs,
                                    const vpColor &roiColor = vpColor::green,
                                    const vpColor &edgeColor = vpColor::orange);

  /*!
   * Display the result of the canny detection used during the last call to vpMeNurbs::track() to seek the
   * extremities of the edge: the regions of interest in which the detection was applied and the detected edge
   * points. Nothing is displayed when the canny detection is disabled (see vpMeNurbs::setEnableCannyDetection())
   * or was not triggered.
   *
   * \param[in] I : The image used as background.
   * \param[in] nurbs : The nurbs tracker.
   * \param[in] roiColor : Color of the regions of interest.
   * \param[in] edgeColor : Color of the detected edge points.
   */
  static void displayCannyDetection(const vpImage<vpRGBa> &I, const vpMeNurbs &nurbs,
                                    const vpColor &roiColor = vpColor::green,
                                    const vpColor &edgeColor = vpColor::orange);

  /*!
   * Ask the user to click left on several points along the edge to track and click right at the end, and
   * initialize the tracker with these points calling
   * vpMeNurbs::initTracking(const vpImage<unsigned char> &, const std::list<vpImagePoint> &).
   *
   * \param[in] I : Image in which the edge appears. A display must be associated to this image.
   * \param[inout] nurbs : The nurbs tracker to initialize.
   * \param[out] clickedPoints : If not nullptr, filled with the clicked points that could be used later to
   * initialize the tracker without user interaction.
   *
   * \exception vpException::notInitialized : When less than 4 points are clicked.
   */
  static void initTracking(const vpImage<unsigned char> &I, vpMeNurbs &nurbs,
                           std::list<vpImagePoint> *clickedPoints = nullptr);

  /*!
   * Ask the user to click left on several points along the edge to track and click right at the end.
   *
   * \param[in] I : Image in which the edge appears. A display must be associated to this image.
   * \return The clicked points.
   */
  static std::list<vpImagePoint> getClickedPoints(const vpImage<unsigned char> &I);
};

END_VISP_NAMESPACE

#endif
