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
 * \file vpDotDisplay.cpp
 * \brief Display and interactive initialization of a blob tracked with vpDot.
 */

#include <cmath>
#include <iostream>

#include <visp3/blob/vpDotDisplay.h>
#include <visp3/core/vpDisplay.h>
#include <visp3/core/vpIoTools.h>
#include <visp3/core/vpMath.h>

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
namespace
{
template <class Type>
void vp_dot_display(const vpImage<Type> &I, const vpImagePoint &cog, const std::list<vpImagePoint> &edges_list,
                    const vpColor &color, unsigned int thickness)
{
  const unsigned int val_3 = 3;
  const unsigned int val_8 = 8;
  vpDisplay::displayCross(I, cog, (val_3 * thickness) + val_8, color, thickness);

  std::list<vpImagePoint>::const_iterator edges_list_end = edges_list.end();
  for (std::list<vpImagePoint>::const_iterator it = edges_list.begin(); it != edges_list_end; ++it) {
    vpDisplay::displayPoint(I, *it, color);
  }
}
} // namespace
#endif // DOXYGEN_SHOULD_SKIP_THIS

void vpDotDisplay::display(const vpImage<unsigned char> &I, const vpDot &dot, const vpColor &color,
                           unsigned int thickness)
{
  vp_dot_display(I, dot.getCog(), dot.getEdges(), color, thickness);
}

void vpDotDisplay::display(const vpImage<vpRGBa> &I, const vpDot &dot, const vpColor &color, unsigned int thickness)
{
  vp_dot_display(I, dot.getCog(), dot.getEdges(), color, thickness);
}

void vpDotDisplay::display(const vpImage<unsigned char> &I, const vpImagePoint &cog,
                           const std::list<vpImagePoint> &edges_list, const vpColor &color, unsigned int thickness)
{
  vp_dot_display(I, cog, edges_list, color, thickness);
}

void vpDotDisplay::display(const vpImage<vpRGBa> &I, const vpImagePoint &cog, const std::list<vpImagePoint> &edges_list,
                           const vpColor &color, unsigned int thickness)
{
  vp_dot_display(I, cog, edges_list, color, thickness);
}

vpImagePoint vpDotDisplay::getClickedPoint(const vpImage<unsigned char> &I)
{
  vpImagePoint ip;
  while (vpDisplay::getClick(I, ip) != true) {
    // Wait until a click is detected
  }
  return ip;
}

void vpDotDisplay::initTracking(const vpImage<unsigned char> &I, vpDot &dot, vpImagePoint *clickedPoint)
{
  const vpImagePoint ip = getClickedPoint(I);
  if (clickedPoint != nullptr) {
    *clickedPoint = ip;
  }
  dot.initTracking(I, ip);
}

END_VISP_NAMESPACE
