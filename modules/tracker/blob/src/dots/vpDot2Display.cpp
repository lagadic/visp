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
 * \file vpDot2Display.cpp
 * \brief Display and interactive initialization of a blob tracked with vpDot2.
 */

#include <cmath>
#include <iostream>

#include <visp3/blob/vpDot2Display.h>
#include <visp3/core/vpDisplay.h>
#include <visp3/core/vpIoTools.h>
#include <visp3/core/vpMath.h>

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
namespace
{
template <class Type>
void vp_dot2_display(const vpImage<Type> &I, const vpImagePoint &cog, const std::list<vpImagePoint> &edges_list,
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

void vpDot2Display::display(const vpImage<unsigned char> &I, const vpDot2 &dot, const vpColor &color,
                            unsigned int thickness)
{
  vp_dot2_display(I, dot.getCog(), dot.getEdges(), color, thickness);
}

void vpDot2Display::display(const vpImage<vpRGBa> &I, const vpDot2 &dot, const vpColor &color, unsigned int thickness)
{
  vp_dot2_display(I, dot.getCog(), dot.getEdges(), color, thickness);
}

void vpDot2Display::display(const vpImage<unsigned char> &I, const vpImagePoint &cog,
                            const std::list<vpImagePoint> &edges_list, const vpColor &color, unsigned int thickness)
{
  vp_dot2_display(I, cog, edges_list, color, thickness);
}

void vpDot2Display::display(const vpImage<vpRGBa> &I, const vpImagePoint &cog,
                            const std::list<vpImagePoint> &edges_list, const vpColor &color, unsigned int thickness)
{
  vp_dot2_display(I, cog, edges_list, color, thickness);
}

vpImagePoint vpDot2Display::getClickedPoint(const vpImage<unsigned char> &I)
{
  vpImagePoint ip;
  while (vpDisplay::getClick(I, ip) != true) {
    // Wait until a click is detected
  }
  return ip;
}

void vpDot2Display::displaySearchArea(const vpImage<unsigned char> &I, const vpDot2 &dot, const vpColor &color,
                                      unsigned int thickness)
{
  vpDisplay::displayRectangle(I, dot.getSearchArea(), color, false, thickness);
}

void vpDot2Display::displaySearchArea(const vpImage<vpRGBa> &I, const vpDot2 &dot, const vpColor &color,
                                      unsigned int thickness)
{
  vpDisplay::displayRectangle(I, dot.getSearchArea(), color, false, thickness);
}

void vpDot2Display::initTracking(const vpImage<unsigned char> &I, vpDot2 &dot, unsigned int size,
                                 vpImagePoint *clickedPoint)
{
  const vpImagePoint ip = getClickedPoint(I);
  if (clickedPoint != nullptr) {
    *clickedPoint = ip;
  }
  dot.initTracking(I, ip, size);
}

vpMatrix vpDot2Display::defineDots(vpDot2 dot[], const unsigned int &n, const std::string &dotFile,
                                   vpImage<unsigned char> &I, const vpColor &col, bool trackDot)
{
  vpMatrix Cogs(n, 2);
  vpImagePoint cog;
  unsigned int i;
  const unsigned int cross_size = 10;
  bool fromFile = vpIoTools::checkFilename(dotFile.c_str());
  if (fromFile) {
    vpMatrix::loadMatrix(dotFile, Cogs);
    std::cout << Cogs.getRows() << " dots loaded from file " << dotFile << std::endl;
  }

  // test number of cogs in file
  if (Cogs.getRows() < n) {
    std::cout << "Dot file has a wrong number of dots : redefining them" << std::endl;
    fromFile = false;
  }

  // read from file and tracks the dots
  if (fromFile) {
    try {
      for (i = 0; i < n; ++i) {
        cog.set_uv(Cogs[i][0], Cogs[i][1]);
        dot[i].setCog(cog);
        if (trackDot) {
          dot[i].initTracking(I, cog);
          dot[i].track(I);
          display(I, dot[i], vpColor::red);
          vpDisplay::displayCross(I, cog, cross_size, col);
        }
      }
    } catch (...) {
      std::cout << "Cannot track dots from file" << std::endl;
      fromFile = false;
    }
    vpDisplay::flush(I);

    // check that dots are far away ones from the other
    i = 0;
    while ((i < n) && fromFile) {
      double d = sqrt(vpMath::sqr(dot[i].getHeight()) + vpMath::sqr(dot[i].getWidth()));
      unsigned int j = 0;
      while ((j < n) && fromFile) {
        if (j != i) {
          if (dot[i].getDistance(dot[j]) < d) {
            fromFile = false;
            std::cout << "Dots from file seem incoherent" << std::endl;
          }
        }
        ++j;
      }
      ++i;
    }
  }

  if (!fromFile) {
    vpDisplay::display(I);
    vpDisplay::flush(I);

    std::cout << "Click on the " << n << " dots clockwise starting from upper/left dot..." << std::endl;
    for (i = 0; i < n; ++i) {
      if (trackDot) {
        initTracking(I, dot[i]);
        display(I, dot[i], vpColor::red);
        cog = dot[i].getCog();
      } else {
        vpDisplay::getClick(I, cog);
        dot[i].setCog(cog);
      }
      Cogs[i][0] = cog.get_u();
      Cogs[i][1] = cog.get_v();
      vpDisplay::displayCross(I, cog, cross_size, col);
      vpDisplay::flush(I);
    }
  }

  if ((!fromFile) && (dotFile != "")) {
    vpMatrix::saveMatrix(dotFile, Cogs);
    std::cout << Cogs.getRows() << " dots written to file " << dotFile << std::endl;
  }

  return Cogs;
}

void vpDot2Display::trackAndDisplay(vpDot2 dot[], const unsigned int &n, vpImage<unsigned char> &I,
                                    std::vector<vpImagePoint> &cogs, vpImagePoint *cogStar)
{
  // tracking
  for (unsigned int i = 0; i < n; ++i) {
    dot[i].track(I);
    cogs.push_back(dot[i].getCog());
  }
  // trajectories
  unsigned int cogs_size = static_cast<unsigned int>(cogs.size());
  for (unsigned int i = n; i < cogs_size; ++i) {
    const unsigned int circle_size = 4;
    vpDisplay::displayCircle(I, cogs[i], circle_size, vpColor::green, true);
  }
  // initial position
  for (unsigned int i = 0; i < n; ++i) {
    const unsigned int circle_size = 4;
    vpDisplay::displayCircle(I, cogs[i], circle_size, vpColor::blue, true);
  }
  // if exists, desired position
  if (cogStar != nullptr) {
    const unsigned int circle_size = 10;
    for (unsigned int i = 0; i < n; ++i) {
      vpDisplay::displayDotLine(I, cogStar[i], dot[i].getCog(), vpColor::red);
      vpDisplay::displayCircle(I, cogStar[i], circle_size, vpColor::red, true);
    }
  }
  vpDisplay::flush(I);
}

END_VISP_NAMESPACE
