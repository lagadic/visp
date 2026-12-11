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
 * \file vpDot2Display.h
 * \brief Display and interactive initialization of a blob tracked with vpDot2.
 */

#ifndef VP_DOT2_DISPLAY_H
#define VP_DOT2_DISPLAY_H

#include <list>
#include <string>
#include <vector>

#include <visp3/blob/vpDot2.h>
#include <visp3/core/vpColor.h>
#include <visp3/core/vpConfig.h>
#include <visp3/core/vpImage.h>
#include <visp3/core/vpImagePoint.h>
#include <visp3/core/vpMatrix.h>
#include <visp3/core/vpRGBa.h>

BEGIN_VISP_NAMESPACE

/*!
 * \class vpDot2Display
 * \ingroup module_blob
 *
 * \brief Display and interactive initialization of a blob tracked with vpDot2.
 *
 * This class gathers static functions that separate the display from the tracking done in vpDot2.
 * They are always available, even when ViSP is built without the display embedded in the trackers
 * (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that `VISP_BUILD_EMBEDDED_DISPLAY` macro is not
 * defined in vpConfig.h).
 *
 * \code
 * vpDot2 blob;
 * vpDot2Display::initTracking(I, blob); // Initialization by a user click
 * while (...) {
 *   vpDisplay::display(I);
 *   blob.track(I);
 *   vpDot2Display::display(I, blob, vpColor::red);
 *   vpDisplay::flush(I);
 * }
 * \endcode
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 */
class VISP_EXPORT vpDot2Display
{
public:
  /*!
   * Display in overlay the dot edges and its center of gravity.
   *
   * \param[in] I : Image in which the dot appears.
   * \param[in] dot : The blob tracker.
   * \param[in] color : Color used for the display.
   * \param[in] thickness : Thickness of the displayed cross located at the dot center of gravity.
   */
  static void display(const vpImage<unsigned char> &I, const vpDot2 &dot, const vpColor &color = vpColor::red,
                      unsigned int thickness = 1);

  /*!
   * Display in overlay the dot edges and its center of gravity.
   *
   * \param[in] I : Image in which the dot appears.
   * \param[in] dot : The blob tracker.
   * \param[in] color : Color used for the display.
   * \param[in] thickness : Thickness of the displayed cross located at the dot center of gravity.
   */
  static void display(const vpImage<vpRGBa> &I, const vpDot2 &dot, const vpColor &color = vpColor::red,
                      unsigned int thickness = 1);

  /*!
   * Display a dot center of gravity and its list of edges.
   *
   * \param[in] I : The image used as background.
   * \param[in] cog : The center of gravity.
   * \param[in] edges_list : The list of edges.
   * \param[in] color : Color used to display the dot.
   * \param[in] thickness : Thickness of the displayed cross located at the dot center of gravity.
   */
  static void display(const vpImage<unsigned char> &I, const vpImagePoint &cog,
                      const std::list<vpImagePoint> &edges_list, const vpColor &color = vpColor::red,
                      unsigned int thickness = 1);

  /*!
   * Display a dot center of gravity and its list of edges.
   *
   * \param[in] I : The image used as background.
   * \param[in] cog : The center of gravity.
   * \param[in] edges_list : The list of edges.
   * \param[in] color : Color used to display the dot.
   * \param[in] thickness : Thickness of the displayed cross located at the dot center of gravity.
   */
  static void display(const vpImage<vpRGBa> &I, const vpImagePoint &cog, const std::list<vpImagePoint> &edges_list,
                      const vpColor &color = vpColor::red, unsigned int thickness = 1);

  /*!
   * Display the area of the image in which the dot is searched.
   *
   * \param[in] I : The image used as background.
   * \param[in] dot : The blob tracker.
   * \param[in] color : Color of the rectangle.
   * \param[in] thickness : Thickness of the rectangle.
   *
   * \sa vpDot2::setArea(), vpDot2::searchDotsInArea(), vpDot2::getSearchArea()
   */
  static void displaySearchArea(const vpImage<unsigned char> &I, const vpDot2 &dot,
                                const vpColor &color = vpColor::blue, unsigned int thickness = 1);

  /*!
   * Display the area of the image in which the dot is searched.
   *
   * \param[in] I : The image used as background.
   * \param[in] dot : The blob tracker.
   * \param[in] color : Color of the rectangle.
   * \param[in] thickness : Thickness of the rectangle.
   *
   * \sa vpDot2::setArea(), vpDot2::searchDotsInArea(), vpDot2::getSearchArea()
   */
  static void displaySearchArea(const vpImage<vpRGBa> &I, const vpDot2 &dot, const vpColor &color = vpColor::blue,
                                unsigned int thickness = 1);

  /*!
   * Wait for a user click in the dot to track, and initialize the tracker with this point calling
   * vpDot2::initTracking(const vpImage<unsigned char> &, const vpImagePoint &, unsigned int).
   *
   * \param[in] I : Image in which the dot appears. A display must be associated to this image.
   * \param[inout] dot : The blob tracker to initialize.
   * \param[in] size : Size of the dot to track.
   * \param[out] clickedPoint : If not nullptr, filled with the clicked point that could be used later to
   * initialize the tracker without user interaction.
   */
  static void initTracking(const vpImage<unsigned char> &I, vpDot2 &dot, unsigned int size = 0,
                           vpImagePoint *clickedPoint = nullptr);

  /*!
   * Define a number of dots from a file.
   * If the file does not exist, define it by clicking an image, the dots are then saved into the file.
   *
   * If the dots from the file cannot be tracked in the image, will ask to click them.
   *
   * \param[inout] dot : Array of dots.
   * \param[in] n : Number of dots, array dimension.
   * \param[in] dotFile : Path for the file.
   * \param[in] I : Image. A display must be associated to this image.
   * \param[in] col : Color to print the dots.
   * \param[in] trackDot : If true, tracks the dots in the image and display them in red. If false simply loads
   * the coordinates.
   *
   * \return An nx2 matrix with the coordinates of the dots.
   */
  static vpMatrix defineDots(vpDot2 dot[], const unsigned int &n, const std::string &dotFile, vpImage<unsigned char> &I,
                             const vpColor &col = vpColor::blue, bool trackDot = true);

  /*!
   * Track a number of dots in an image and display their trajectories.
   *
   * \param[inout] dot : Array of dots.
   * \param[in] n : Number of dots, array dimension.
   * \param[in] I : Image. A display must be associated to this image.
   * \param[inout] cogs : Vector of vpImagePoint that will be updated with the new dots, will be displayed in green.
   * \param[in] cogStar : Optional array of vpImagePoint indicating the desired position, will be displayed in red.
   */
  static void trackAndDisplay(vpDot2 dot[], const unsigned int &n, vpImage<unsigned char> &I,
                              std::vector<vpImagePoint> &cogs, vpImagePoint *cogStar = nullptr);

  /*!
   * Wait for a user click in the image.
   *
   * \param[in] I : Image in which the dot appears. A display must be associated to this image.
   * \return The clicked point.
   */
  static vpImagePoint getClickedPoint(const vpImage<unsigned char> &I);
};

END_VISP_NAMESPACE

#endif
