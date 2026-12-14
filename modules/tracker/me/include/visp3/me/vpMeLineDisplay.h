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
 * \file vpMeLineDisplay.h
 * \brief Display and interactive initialization of a line tracked with vpMeLine.
 */

#ifndef VP_ME_LINE_DISPLAY_H
#define VP_ME_LINE_DISPLAY_H

#include <list>
#include <vector>

#include <visp3/core/vpColor.h>
#include <visp3/core/vpConfig.h>
#include <visp3/core/vpImage.h>
#include <visp3/core/vpImagePoint.h>
#include <visp3/core/vpRGBa.h>
#include <visp3/me/vpMeLine.h>
#include <visp3/me/vpMeTrackerDisplay.h>

BEGIN_VISP_NAMESPACE

/*!
 * \class vpMeLineDisplay
 * \ingroup module_me
 *
 * \brief Display and interactive initialization of a line tracked with vpMeLine.
 *
 * This class gathers static functions that separate the display from the tracking done in vpMeLine.
 * They are always available, even when ViSP is built without the display embedded in the trackers
 * (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that `VISP_BUILD_EMBEDDED_DISPLAY` macro is not
 * defined in vpConfig.h).
 *
 * The display of the moving-edges sites is inherited from vpMeTrackerDisplay.
 *
 * \code
 * vpMeLine line;
 * line.setMe(&me);
 * vpMeLineDisplay::initTracking(I, line); // Initialization by 2 user clicks
 * while (...) {
 *   vpDisplay::display(I);
 *   vpMeLineDisplay::displayMeSitesRange(I, line); // Search range, before tracking
 *   line.track(I);
 *   vpMeLineDisplay::display(I, line, vpColor::red);
 *   vpMeLineDisplay::displayMeSitesResult(I, line); // Tracking result
 *   vpMeLineDisplay::displayCandidateSites(I, line); // Sites added to fill the holes and extend the extremities
 *   vpDisplay::flush(I);
 * }
 * \endcode
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 */
class VISP_EXPORT vpMeLineDisplay : public vpMeTrackerDisplay
{
public:
  /*!
   * Display the tracked line, the moving-edges sites and the line extremities.
   *
   * The moving-edges sites are displayed with \e color, except the ones that are considered as outliers by the
   * robust estimation that are displayed in green. The extremities, corresponding to the projection on the line of
   * the first and last moving-edges sites, are displayed with green crosses.
   *
   * \param[in] I : Image in which the line appears.
   * \param[in] line : The line tracker.
   * \param[in] color : Color of the displayed line.
   * \param[in] thickness : Thickness of the drawings.
   */
  static void display(const vpImage<unsigned char> &I, const vpMeLine &line, const vpColor &color,
                      unsigned int thickness = 1);

  /*!
   * Display the tracked line, the moving-edges sites and the line extremities.
   *
   * The moving-edges sites are displayed with \e color, except the ones that are considered as outliers by the
   * robust estimation that are displayed in green. The extremities, corresponding to the projection on the line of
   * the first and last moving-edges sites, are displayed with green crosses.
   *
   * \param[in] I : Image in which the line appears.
   * \param[in] line : The line tracker.
   * \param[in] color : Color of the displayed line.
   * \param[in] thickness : Thickness of the drawings.
   */
  static void display(const vpImage<vpRGBa> &I, const vpMeLine &line, const vpColor &color, unsigned int thickness = 1);

  /*!
   * Display of a moving line thanks to its equation parameters and its extremities.
   *
   * \param[in] I : The image used as background.
   * \param[in] PExt1 : First extremity.
   * \param[in] PExt2 : Second extremity.
   * \param[in] A : Parameter a of the line equation a*i + b*j + c = 0.
   * \param[in] B : Parameter b of the line equation a*i + b*j + c = 0.
   * \param[in] C : Parameter c of the line equation a*i + b*j + c = 0.
   * \param[in] color : Color used to display the line.
   * \param[in] thickness : Thickness of the line.
   */
  static void displayLine(const vpImage<unsigned char> &I, const vpMeSite &PExt1, const vpMeSite &PExt2,
                          const double &A, const double &B, const double &C, const vpColor &color = vpColor::green,
                          unsigned int thickness = 1);

  /*!
   * Display of a moving line thanks to its equation parameters and its extremities.
   *
   * \param[in] I : The image used as background.
   * \param[in] PExt1 : First extremity.
   * \param[in] PExt2 : Second extremity.
   * \param[in] A : Parameter a of the line equation a*i + b*j + c = 0.
   * \param[in] B : Parameter b of the line equation a*i + b*j + c = 0.
   * \param[in] C : Parameter c of the line equation a*i + b*j + c = 0.
   * \param[in] color : Color used to display the line.
   * \param[in] thickness : Thickness of the line.
   */
  static void displayLine(const vpImage<vpRGBa> &I, const vpMeSite &PExt1, const vpMeSite &PExt2, const double &A,
                          const double &B, const double &C, const vpColor &color = vpColor::green,
                          unsigned int thickness = 1);

  /*!
   * Display of a moving line thanks to its equation parameters and its extremities with all the site list.
   *
   * \param[in] I : The image used as background.
   * \param[in] PExt1 : First extremity.
   * \param[in] PExt2 : Second extremity.
   * \param[in] site_list : vpMeSite list.
   * \param[in] A : Parameter a of the line equation a*i + b*j + c = 0.
   * \param[in] B : Parameter b of the line equation a*i + b*j + c = 0.
   * \param[in] C : Parameter c of the line equation a*i + b*j + c = 0.
   * \param[in] color : Color used to display the line.
   * \param[in] thickness : Thickness of the line.
   */
  static void displayLine(const vpImage<unsigned char> &I, const vpMeSite &PExt1, const vpMeSite &PExt2,
                          const std::list<vpMeSite> &site_list, const double &A, const double &B, const double &C,
                          const vpColor &color = vpColor::green, unsigned int thickness = 1);

  /*!
   * Display of a moving line thanks to its equation parameters and its extremities with all the site list.
   *
   * \param[in] I : The image used as background.
   * \param[in] PExt1 : First extremity.
   * \param[in] PExt2 : Second extremity.
   * \param[in] site_list : vpMeSite list.
   * \param[in] A : Parameter a of the line equation a*i + b*j + c = 0.
   * \param[in] B : Parameter b of the line equation a*i + b*j + c = 0.
   * \param[in] C : Parameter c of the line equation a*i + b*j + c = 0.
   * \param[in] color : Color used to display the line.
   * \param[in] thickness : Thickness of the line.
   */
  static void displayLine(const vpImage<vpRGBa> &I, const vpMeSite &PExt1, const vpMeSite &PExt2,
                          const std::list<vpMeSite> &site_list, const double &A, const double &B, const double &C,
                          const vpColor &color = vpColor::green, unsigned int thickness = 1);

  /*!
   * Ask the user to click on two points of the line to track, and initialize the tracker with these points calling
   * vpMeLine::initTracking(const vpImage<unsigned char> &, const vpImagePoint &, const vpImagePoint &).
   *
   * \param[in] I : Image in which the line appears. A display must be associated to this image.
   * \param[inout] line : The line tracker to initialize.
   * \param[out] clickedPoints : If not nullptr, filled with the two clicked points that could be used later to
   * initialize the tracker without user interaction.
   */
  static void initTracking(const vpImage<unsigned char> &I, vpMeLine &line,
                           std::vector<vpImagePoint> *clickedPoints = nullptr);

  /*!
   * Ask the user to click on two points of the line to track.
   *
   * \param[in] I : Image in which the line appears. A display must be associated to this image.
   * \return The two clicked points.
   */
  static std::vector<vpImagePoint> getClickedPoints(const vpImage<unsigned char> &I);
};

END_VISP_NAMESPACE

#endif
