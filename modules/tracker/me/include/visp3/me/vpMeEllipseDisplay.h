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
 * \file vpMeEllipseDisplay.h
 * \brief Display and interactive initialization of an ellipse tracked with vpMeEllipse.
 */

#ifndef VP_ME_ELLIPSE_DISPLAY_H
#define VP_ME_ELLIPSE_DISPLAY_H

#include <vector>

#include <visp3/core/vpColor.h>
#include <visp3/core/vpConfig.h>
#include <visp3/core/vpImage.h>
#include <visp3/core/vpImagePoint.h>
#include <visp3/core/vpRGBa.h>
#include <visp3/me/vpMeEllipse.h>
#include <visp3/me/vpMeTrackerDisplay.h>

BEGIN_VISP_NAMESPACE

/*!
 * \class vpMeEllipseDisplay
 * \ingroup module_me
 *
 * \brief Display and interactive initialization of an ellipse, a circle or an arc tracked with vpMeEllipse.
 *
 * This class gathers static functions that separate the display from the tracking done in vpMeEllipse.
 * They are always available, even when ViSP is built without the display embedded in the trackers
 * (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that `VISP_BUILD_EMBEDDED_DISPLAY` macro is not
 * defined in vpConfig.h).
 *
 * The display of the moving-edges sites is inherited from vpMeTrackerDisplay.
 *
 * \code
 * vpMeEllipse ellipse;
 * ellipse.setMe(&me);
 * vpMeEllipseDisplay::initTracking(I, ellipse); // Initialization by 5 user clicks
 * while (...) {
 *   vpDisplay::display(I);
 *   vpMeEllipseDisplay::displayMeSitesRange(I, ellipse); // Search range, before tracking
 *   ellipse.track(I);
 *   vpMeEllipseDisplay::display(I, ellipse, vpColor::red);
 *   vpMeEllipseDisplay::displayMeSitesResult(I, ellipse); // Tracking result
 *   vpMeEllipseDisplay::displayPlugHoles(I, ellipse); // Sites added to fill the holes
 *   // or vpMeEllipseDisplay::displayMeSites(I, ellipse); to display the sites with a color depending on their state
 *   vpDisplay::flush(I);
 * }
 * \endcode
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 */
class VISP_EXPORT vpMeEllipseDisplay : public vpMeTrackerDisplay
{
public:
  /*!
   * Display the ellipse or arc of ellipse that is tracked.
   *
   * \param[in] I : Image in which the ellipse appears.
   * \param[in] ellipse : The ellipse tracker.
   * \param[in] color : Color of the displayed ellipse.
   * \param[in] thickness : Thickness of the drawing.
   */
  static void display(const vpImage<unsigned char> &I, const vpMeEllipse &ellipse, const vpColor &color,
                      unsigned int thickness = 1);

  /*!
   * Display the ellipse or arc of ellipse that is tracked.
   *
   * \param[in] I : Image in which the ellipse appears.
   * \param[in] ellipse : The ellipse tracker.
   * \param[in] color : Color of the displayed ellipse.
   * \param[in] thickness : Thickness of the drawing.
   */
  static void display(const vpImage<vpRGBa> &I, const vpMeEllipse &ellipse, const vpColor &color,
                      unsigned int thickness = 1);

  /*!
   * Display the ellipse or the arc of ellipse thanks to the ellipse parameters.
   *
   * \param[in] I : The image used as background.
   * \param[in] center : Center of the ellipse.
   * \param[in] A : Semi major axis of the ellipse.
   * \param[in] B : Semi minor axis of the ellipse.
   * \param[in] E : Angle made by the major axis and the u axis of the image frame
   * \f$ (u,v) \f$ (in rad).
   * \param[in] smallalpha : Smallest \f$ alpha \f$ angle in rad (0 for a complete ellipse).
   * \param[in] highalpha : Highest \f$ alpha \f$ angle in rad (\f$ 2 \Pi \f$ for a complete ellipse).
   * \param[in] color : Color used to display the ellipse.
   * \param[in] thickness : Thickness of the drawings.
   *
   * \sa vpDisplay::displayEllipse()
   */
  static void displayEllipse(const vpImage<unsigned char> &I, const vpImagePoint &center, const double &A,
                             const double &B, const double &E, const double &smallalpha, const double &highalpha,
                             const vpColor &color = vpColor::green, unsigned int thickness = 1);

  /*!
   * Display the ellipse or the arc of ellipse thanks to the ellipse parameters.
   *
   * \param[in] I : The image used as background.
   * \param[in] center : Center of the ellipse.
   * \param[in] A : Semi major axis of the ellipse.
   * \param[in] B : Semi minor axis of the ellipse.
   * \param[in] E : Angle made by the major axis and the u axis of the image frame
   * \f$ (u,v) \f$ (in rad).
   * \param[in] smallalpha : Smallest \f$ alpha \f$ angle in rad (0 for a complete ellipse).
   * \param[in] highalpha : Highest \f$ alpha \f$ angle in rad (\f$ 2 \Pi \f$ for a complete ellipse).
   * \param[in] color : Color used to display the ellipse.
   * \param[in] thickness : Thickness of the drawings.
   *
   * \sa vpDisplay::displayEllipse()
   */
  static void displayEllipse(const vpImage<vpRGBa> &I, const vpImagePoint &center, const double &A, const double &B,
                             const double &E, const double &smallalpha, const double &highalpha,
                             const vpColor &color = vpColor::green, unsigned int thickness = 1);

  /*!
   * Display the candidate sites that vpMeEllipse::track() tried to add with a shorter search range to fill the
   * holes and the extremities of the moving-edges list (see vpMeEllipse::getPlugHolesQueries()).
   * For each candidate, the search range is displayed with \e rangeColor, then the result of the search is displayed
   * as in vpMeTrackerDisplay::displayMeSiteResult().
   *
   * This function is to call after vpMeEllipse::track().
   *
   * \param[in] I : The image used as background.
   * \param[in] ellipse : The ellipse tracker.
   * \param[in] rangeColor : Color of the search range pixels.
   * \param[in] crossSize : Size of the crosses used to display the result.
   */
  static void displayPlugHoles(const vpImage<unsigned char> &I, const vpMeEllipse &ellipse,
                               const vpColor &rangeColor = vpColor::yellow, unsigned int crossSize = 3);

  /*!
   * Display the candidate sites that vpMeEllipse::track() tried to add with a shorter search range to fill the
   * holes and the extremities of the moving-edges list (see vpMeEllipse::getPlugHolesQueries()).
   * For each candidate, the search range is displayed with \e rangeColor, then the result of the search is displayed
   * as in vpMeTrackerDisplay::displayMeSiteResult().
   *
   * This function is to call after vpMeEllipse::track().
   *
   * \param[in] I : The image used as background.
   * \param[in] ellipse : The ellipse tracker.
   * \param[in] rangeColor : Color of the search range pixels.
   * \param[in] crossSize : Size of the crosses used to display the result.
   */
  static void displayPlugHoles(const vpImage<vpRGBa> &I, const vpMeEllipse &ellipse,
                               const vpColor &rangeColor = vpColor::yellow, unsigned int crossSize = 3);

  /*!
   * Ask the user to click on points located on the ellipse (5 points) or on the circle (3 points) to be
   * tracked and initialize the tracker with these points calling
   * vpMeEllipse::initTracking(const vpImage<unsigned char> &, const std::vector<vpImagePoint> &, bool, bool).
   * Once initialized, the moving-edges sites are displayed.
   *
   * \warning The points should be selected as far as possible from each other.
   * When an arc of an ellipse is tracked, it is recommended to select the points clockwise.
   *
   * \param[in] I : Image in which the ellipse appears. A display must be associated to this image.
   * \param[inout] ellipse : The ellipse tracker to initialize.
   * \param[in] trackCircle : When true, track a circle, when false track an ellipse.
   * \param[in] trackArc : When true track an arc of the ellipse/circle. In that case, first and
   * last points specify the extremities of the arc (clockwise).
   * When false track the complete ellipse/circle.
   * \param[out] clickedPoints : If not nullptr, filled with the clicked points that could be used later to
   * initialize the tracker without user interaction.
   */
  static void initTracking(const vpImage<unsigned char> &I, vpMeEllipse &ellipse, bool trackCircle = false,
                           bool trackArc = false, std::vector<vpImagePoint> *clickedPoints = nullptr);

  /*!
   * Ask the user to click on the points located on the ellipse/circle to track.
   *
   * \param[in] I : Image in which the ellipse appears. A display must be associated to this image.
   * \param[in] trackCircle : When true, 3 points are requested on a circle, when false 5 points on an ellipse.
   * \param[in] trackArc : When true, a message indicates that the first and last points specify the extremities
   * of the arc (clockwise).
   * \return The clicked points.
   */
  static std::vector<vpImagePoint> getClickedPoints(const vpImage<unsigned char> &I, bool trackCircle = false,
                                                    bool trackArc = false);
};

END_VISP_NAMESPACE

#endif
