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
 * \file vpMeLineDisplay.cpp
 * \brief Display and interactive initialization of a line tracked with vpMeLine.
 */

#include <cmath>
#include <iostream>

#include <visp3/core/vpDisplay.h>
#include <visp3/me/vpMeLineDisplay.h>

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
namespace
{
template <class Type>
void vp_me_line_display_line(const vpImage<Type> &I, const vpMeSite &PExt1, const vpMeSite &PExt2, const double &A,
                             const double &B, const double &C, const vpColor &color, unsigned int thickness)
{
  vpImagePoint ip1, ip2;

  if (std::fabs(A) < std::fabs(B)) {
    double i1, j1, i2, j2;
    i1 = 0;
    j1 = (-A * i1 - C) / B;
    i2 = I.getHeight() - 1.0;
    j2 = (-A * i2 - C) / B;

    ip1.set_i(i1);
    ip1.set_j(j1);
    ip2.set_i(i2);
    ip2.set_j(j2);
    vpDisplay::displayLine(I, ip1, ip2, color);
  } else {
    double i1, j1, i2, j2;
    j1 = 0;
    i1 = -(B * j1 + C) / A;
    j2 = I.getWidth() - 1.0;
    i2 = -(B * j2 + C) / A;

    ip1.set_i(i1);
    ip1.set_j(j1);
    ip2.set_i(i2);
    ip2.set_j(j2);
    vpDisplay::displayLine(I, ip1, ip2, color);
  }

  const unsigned int crossSize = 10;
  vpMeLine::project(A, B, C, PExt1, ip1);
  vpDisplay::displayCross(I, ip1, crossSize, vpColor::green, thickness);

  vpMeLine::project(A, B, C, PExt2, ip1);
  vpDisplay::displayCross(I, ip1, crossSize, vpColor::green, thickness);
}

template <class Type>
void vp_me_line_display_line(const vpImage<Type> &I, const vpMeSite &PExt1, const vpMeSite &PExt2,
                             const std::list<vpMeSite> &site_list, const double &A, const double &B, const double &C,
                             const vpColor &color, unsigned int thickness)
{
  const unsigned int crossSize = 5;
  std::list<vpMeSite>::const_iterator end = site_list.end();
  for (std::list<vpMeSite>::const_iterator it = site_list.begin(); it != end; ++it) {
    vpImagePoint ip(it->get_ifloat(), it->get_jfloat());
    if (it->getState() == vpMeSite::M_ESTIMATOR) {
      vpDisplay::displayCross(I, ip, crossSize, vpColor::green, thickness);
    } else {
      vpDisplay::displayCross(I, ip, crossSize, color, thickness);
    }
  }

  vp_me_line_display_line(I, PExt1, PExt2, A, B, C, color, thickness);
}

template <class Type>
void vp_me_line_display(const vpImage<Type> &I, const vpMeLine &line, const vpColor &color, unsigned int thickness)
{
  const std::list<vpMeSite> meList = line.getMeList();
  if (meList.empty()) {
    return;
  }
  // After tracking, the line extremities correspond to the first and last moving-edges sites
  const vpColVector abc = line.get_ABC();
  vp_me_line_display_line(I, meList.front(), meList.back(), meList, abc[0], abc[1], abc[2], color, thickness);
}
} // namespace
#endif // DOXYGEN_SHOULD_SKIP_THIS

void vpMeLineDisplay::display(const vpImage<unsigned char> &I, const vpMeLine &line, const vpColor &color,
                              unsigned int thickness)
{
  vp_me_line_display(I, line, color, thickness);
}

void vpMeLineDisplay::display(const vpImage<vpRGBa> &I, const vpMeLine &line, const vpColor &color,
                              unsigned int thickness)
{
  vp_me_line_display(I, line, color, thickness);
}

void vpMeLineDisplay::displayLine(const vpImage<unsigned char> &I, const vpMeSite &PExt1, const vpMeSite &PExt2,
                                  const double &A, const double &B, const double &C, const vpColor &color,
                                  unsigned int thickness)
{
  vp_me_line_display_line(I, PExt1, PExt2, A, B, C, color, thickness);
}

void vpMeLineDisplay::displayLine(const vpImage<vpRGBa> &I, const vpMeSite &PExt1, const vpMeSite &PExt2,
                                  const double &A, const double &B, const double &C, const vpColor &color,
                                  unsigned int thickness)
{
  vp_me_line_display_line(I, PExt1, PExt2, A, B, C, color, thickness);
}

void vpMeLineDisplay::displayLine(const vpImage<unsigned char> &I, const vpMeSite &PExt1, const vpMeSite &PExt2,
                                  const std::list<vpMeSite> &site_list, const double &A, const double &B,
                                  const double &C, const vpColor &color, unsigned int thickness)
{
  vp_me_line_display_line(I, PExt1, PExt2, site_list, A, B, C, color, thickness);
}

void vpMeLineDisplay::displayLine(const vpImage<vpRGBa> &I, const vpMeSite &PExt1, const vpMeSite &PExt2,
                                  const std::list<vpMeSite> &site_list, const double &A, const double &B,
                                  const double &C, const vpColor &color, unsigned int thickness)
{
  vp_me_line_display_line(I, PExt1, PExt2, site_list, A, B, C, color, thickness);
}

std::vector<vpImagePoint> vpMeLineDisplay::getClickedPoints(const vpImage<unsigned char> &I)
{
  const unsigned int nbPoints = 2;
  const unsigned int crossSize = 7;
  std::vector<vpImagePoint> ip(nbPoints);

  vpDisplay::flush(I);

  const char *names[nbPoints] = {"first", "second"};
  for (unsigned int k = 0; k < nbPoints; ++k) {
    std::cout << "Click on the line " << names[k] << " point..." << std::endl;
    while (vpDisplay::getClick(I, ip[k]) != true) {
    }
    vpDisplay::displayCross(I, ip[k], crossSize, vpColor::red);
    vpDisplay::flush(I);
  }
  return ip;
}

void vpMeLineDisplay::initTracking(const vpImage<unsigned char> &I, vpMeLine &line,
                                   std::vector<vpImagePoint> *clickedPoints)
{
  std::vector<vpImagePoint> ip = getClickedPoints(I);
  if (clickedPoints != nullptr) {
    *clickedPoints = ip;
  }
  line.initTracking(I, ip[0], ip[1]);
}

END_VISP_NAMESPACE
