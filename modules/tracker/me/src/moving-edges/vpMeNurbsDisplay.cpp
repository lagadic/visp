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
 * \file vpMeNurbsDisplay.cpp
 * \brief Display and interactive initialization of an edge tracked with vpMeNurbs.
 */

#include <vector>

#include <visp3/core/vpDisplay.h>
#include <visp3/core/vpException.h>
#include <visp3/core/vpMouseButton.h>
#include <visp3/core/vpRect.h>
#include <visp3/me/vpMeNurbsDisplay.h>

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
namespace
{
template <class Type>
void vp_me_nurbs_display_nurbs(const vpImage<Type> &I, const vpNurbs &n, const vpColor &color, unsigned int thickness)
{
  // vpNurbs::computeCurvePoint() is not const
  vpNurbs nurbs(n);
  const unsigned int crossSize = 4;
  const double step = 0.01;
  double u = 0.0;
  while (u <= 1) {
    vpDisplay::displayCross(I, nurbs.computeCurvePoint(u), crossSize, color, thickness);
    u += step;
  }
}

template <class Type>
void vp_me_nurbs_display_canny(const vpImage<Type> &I, const vpMeNurbs &nurbs, const vpColor &roiColor,
                               const vpColor &edgeColor)
{
  const std::vector<vpRect> &rois = nurbs.getCannyRois();
  const size_t nbRois = rois.size();
  for (size_t i = 0; i < nbRois; ++i) {
    vpDisplay::displayRectangle(I, rois[i], roiColor);
  }
  const std::vector<vpImagePoint> &edges = nurbs.getCannyEdgePoints();
  const size_t nbEdges = edges.size();
  for (size_t i = 0; i < nbEdges; ++i) {
    vpDisplay::displayPoint(I, edges[i], edgeColor);
  }
}
} // namespace
#endif // DOXYGEN_SHOULD_SKIP_THIS

void vpMeNurbsDisplay::display(const vpImage<unsigned char> &I, const vpMeNurbs &nurbs, const vpColor &color,
                               unsigned int thickness)
{
  vp_me_nurbs_display_nurbs(I, nurbs.getNurbs(), color, thickness);
}

void vpMeNurbsDisplay::display(const vpImage<vpRGBa> &I, const vpMeNurbs &nurbs, const vpColor &color,
                               unsigned int thickness)
{
  vp_me_nurbs_display_nurbs(I, nurbs.getNurbs(), color, thickness);
}

void vpMeNurbsDisplay::displayNurbs(const vpImage<unsigned char> &I, const vpNurbs &n, const vpColor &color,
                                    unsigned int thickness)
{
  vp_me_nurbs_display_nurbs(I, n, color, thickness);
}

void vpMeNurbsDisplay::displayNurbs(const vpImage<vpRGBa> &I, const vpNurbs &n, const vpColor &color,
                                    unsigned int thickness)
{
  vp_me_nurbs_display_nurbs(I, n, color, thickness);
}

void vpMeNurbsDisplay::displayCannyDetection(const vpImage<unsigned char> &I, const vpMeNurbs &nurbs,
                                             const vpColor &roiColor, const vpColor &edgeColor)
{
  vp_me_nurbs_display_canny(I, nurbs, roiColor, edgeColor);
}

void vpMeNurbsDisplay::displayCannyDetection(const vpImage<vpRGBa> &I, const vpMeNurbs &nurbs, const vpColor &roiColor,
                                             const vpColor &edgeColor)
{
  vp_me_nurbs_display_canny(I, nurbs, roiColor, edgeColor);
}

std::list<vpImagePoint> vpMeNurbsDisplay::getClickedPoints(const vpImage<unsigned char> &I)
{
  const unsigned int crossSize = 10;
  std::list<vpImagePoint> ptList;
  vpImagePoint pt;
  vpMouseButton::vpMouseButtonType b;

  while (vpDisplay::getClick(I, pt, b)) {
    if (b == vpMouseButton::button1) {
      ptList.push_back(pt);
      vpDisplay::displayCross(I, pt, crossSize, vpColor::green);
      vpDisplay::flush(I);
    }
    if (b == vpMouseButton::button3) {
      break;
    }
  }
  return ptList;
}

void vpMeNurbsDisplay::initTracking(const vpImage<unsigned char> &I, vpMeNurbs &nurbs,
                                    std::list<vpImagePoint> *clickedPoints)
{
  const size_t minNbPoints = 4;
  std::list<vpImagePoint> ptList = getClickedPoints(I);
  if (clickedPoints != nullptr) {
    *clickedPoints = ptList;
  }
  if (ptList.size() < minNbPoints) {
    throw(vpException(vpException::notInitialized, "Not enough points to initialize the Nurbs"));
  }
  nurbs.initTracking(I, ptList);
}

END_VISP_NAMESPACE
