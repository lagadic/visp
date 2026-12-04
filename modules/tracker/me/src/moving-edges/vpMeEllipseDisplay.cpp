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
 * \file vpMeEllipseDisplay.cpp
 * \brief Display and interactive initialization of an ellipse tracked with vpMeEllipse.
 */

#include <iostream>

#include <visp3/core/vpDisplay.h>
#include <visp3/me/vpMeEllipseDisplay.h>

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
namespace
{
template <class Type>
void vp_me_ellipse_display_plug_holes(const vpImage<Type> &I, const vpMeEllipse &ellipse, const vpColor &rangeColor,
                                      unsigned int crossSize)
{
  const std::vector<vpMeSite> &queries = ellipse.getPlugHolesQueries();
  const std::vector<vpMeSite> &results = ellipse.getPlugHolesResults();
  const unsigned int range = ellipse.getPlugHolesRange();
  const size_t nbQueries = queries.size();
  for (size_t i = 0; i < nbQueries; ++i) {
    vpMeTrackerDisplay::displayMeSiteRange(I, queries[i], range, rangeColor);
  }
  const size_t nbResults = results.size();
  for (size_t i = 0; i < nbResults; ++i) {
    vpMeTrackerDisplay::displayMeSiteResult(I, results[i], range, crossSize);
  }
}
} // namespace
#endif // DOXYGEN_SHOULD_SKIP_THIS

void vpMeEllipseDisplay::display(const vpImage<unsigned char> &I, const vpMeEllipse &ellipse, const vpColor &color,
                                 unsigned int thickness)
{
  const vpColVector ABE = ellipse.get_ABE();
  displayEllipse(I, ellipse.getCenter(), ABE[0], ABE[1], ABE[2], ellipse.getArcStartAngle(), ellipse.getArcEndAngle(),
                 color, thickness);
}

void vpMeEllipseDisplay::display(const vpImage<vpRGBa> &I, const vpMeEllipse &ellipse, const vpColor &color,
                                 unsigned int thickness)
{
  const vpColVector ABE = ellipse.get_ABE();
  displayEllipse(I, ellipse.getCenter(), ABE[0], ABE[1], ABE[2], ellipse.getArcStartAngle(), ellipse.getArcEndAngle(),
                 color, thickness);
}

void vpMeEllipseDisplay::displayEllipse(const vpImage<unsigned char> &I, const vpImagePoint &center, const double &A,
                                        const double &B, const double &E, const double &smallalpha,
                                        const double &highalpha, const vpColor &color, unsigned int thickness)
{
  vpDisplay::displayEllipse(I, center, A, B, E, smallalpha, highalpha, false, color, thickness, true, true);
}

void vpMeEllipseDisplay::displayEllipse(const vpImage<vpRGBa> &I, const vpImagePoint &center, const double &A,
                                        const double &B, const double &E, const double &smallalpha,
                                        const double &highalpha, const vpColor &color, unsigned int thickness)
{
  vpDisplay::displayEllipse(I, center, A, B, E, smallalpha, highalpha, false, color, thickness, true, true);
}

void vpMeEllipseDisplay::displayPlugHoles(const vpImage<unsigned char> &I, const vpMeEllipse &ellipse,
                                          const vpColor &rangeColor, unsigned int crossSize)
{
  vp_me_ellipse_display_plug_holes(I, ellipse, rangeColor, crossSize);
}

void vpMeEllipseDisplay::displayPlugHoles(const vpImage<vpRGBa> &I, const vpMeEllipse &ellipse,
                                          const vpColor &rangeColor, unsigned int crossSize)
{
  vp_me_ellipse_display_plug_holes(I, ellipse, rangeColor, crossSize);
}

std::vector<vpImagePoint> vpMeEllipseDisplay::getClickedPoints(const vpImage<unsigned char> &I, bool trackCircle,
                                                               bool trackArc)
{
  const unsigned int nForEllipse = 5;
  const unsigned int nForCircle = 3;
  const unsigned int n = trackCircle ? nForCircle : nForEllipse;
  const std::string shape = trackCircle ? "circle" : "ellipse";
  std::vector<vpImagePoint> iP(n);

  vpDisplay::flush(I);

  if (trackArc) {
    std::cout << (trackCircle ? "First and third" : "First and fifth")
              << " points specify the extremities of the arc of " << shape << " (clockwise)" << std::endl;
  }
  for (unsigned int k = 0; k < n; ++k) {
    std::cout << "Click point " << (k + 1) << "/" << n << " on the " << shape << " " << std::endl;
    vpDisplay::getClick(I, iP[k], true);
    const unsigned int crossSize = 10;
    vpDisplay::displayCross(I, iP[k], crossSize, vpColor::red);
    vpDisplay::flush(I);
    std::cout << iP[k] << std::endl;
  }
  return iP;
}

void vpMeEllipseDisplay::initTracking(const vpImage<unsigned char> &I, vpMeEllipse &ellipse, bool trackCircle,
                                      bool trackArc, std::vector<vpImagePoint> *clickedPoints)
{
  std::vector<vpImagePoint> iP = getClickedPoints(I, trackCircle, trackArc);
  if (clickedPoints != nullptr) {
    *clickedPoints = iP;
  }
  ellipse.initTracking(I, iP, trackCircle, trackArc);
  displayMeSites(I, ellipse);
  vpDisplay::flush(I);
}

END_VISP_NAMESPACE
