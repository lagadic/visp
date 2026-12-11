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
 * \file vpMeTrackerDisplay.cpp
 * \brief Display of the moving-edges sites handled by a vpMeTracker.
 */

#include <cmath>
#include <list>
#include <vector>

#include <visp3/core/vpDisplay.h>
#include <visp3/core/vpImagePoint.h>
#include <visp3/core/vpMath.h>
#include <visp3/me/vpMe.h>
#include <visp3/me/vpMeTrackerDisplay.h>

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
namespace
{
template <class Type>
void vp_me_display_site(const vpImage<Type> &I, const double &i, const double &j, const vpMeSite::vpMeSiteState &state)
{
  const unsigned int crossSize = 3;
  const unsigned int thickness = 1;
  vpDisplay::displayCross(I, vpImagePoint(i, j), crossSize, vpMeTrackerDisplay::getMeSiteStateColor(state), thickness);
}

template <class Type> void vp_me_display_sites(const vpImage<Type> &I, const vpMeTracker &tracker)
{
  const std::list<vpMeSite> meList = tracker.getMeList();
  std::list<vpMeSite>::const_iterator end = meList.end();
  for (std::list<vpMeSite>::const_iterator it = meList.begin(); it != end; ++it) {
    vp_me_display_site(I, it->get_ifloat(), it->get_jfloat(), it->getState());
  }
}

template <class Type>
void vp_me_display_site_range(const vpImage<Type> &I, const vpMeSite &site, unsigned int range, const vpColor &color)
{
  // Same sampling as in vpMeSite::getQueryList()
  const int r = static_cast<int>(range);
  const unsigned int crossSize = 1;
  const double salpha = sin(site.getAlpha());
  const double calpha = cos(site.getAlpha());
  for (int k = -r; k <= r; ++k) {
    vpImagePoint ip(site.get_ifloat() + (k * salpha), site.get_jfloat() + (k * calpha));
    vpDisplay::displayCross(I, ip, crossSize, color);
  }
}

template <class Type>
void vp_me_display_site_result(const vpImage<Type> &I, const vpMeSite &site, unsigned int range, unsigned int crossSize)
{
  const vpMeSite::vpMeSiteState state = site.getState();
  const vpColor color = vpMeTrackerDisplay::getMeSiteStateColor(state);
  if (state == vpMeSite::NO_SUPPRESSION) {
    // A correspondent was found: the site was moved to its location
    vpDisplay::displayCross(I, vpImagePoint(site.get_i(), site.get_j()), crossSize, color);
  } else if ((state == vpMeSite::CONTRAST) || (state == vpMeSite::THRESHOLD)) {
    // No correspondent: the site was not moved. Same location as the first pixel of the query list
    // in vpMeSite::getQueryList()
    const double r = static_cast<double>(range);
    const double ii = site.get_ifloat() - (r * sin(site.getAlpha()));
    const double jj = site.get_jfloat() - (r * cos(site.getAlpha()));
    vpDisplay::displayCross(I, vpImagePoint(vpMath::round(ii), vpMath::round(jj)), crossSize, color);
  }
}

template <class Type>
void vp_me_display_sites_range(const vpImage<Type> &I, const vpMeTracker &tracker, const vpColor &color)
{
  const vpMe *me = tracker.getMe();
  if (me == nullptr) {
    return;
  }
  const std::list<vpMeSite> meList = tracker.getMeList();
  std::list<vpMeSite>::const_iterator end = meList.end();
  for (std::list<vpMeSite>::const_iterator it = meList.begin(); it != end; ++it) {
    vp_me_display_site_range(I, *it, me->getRange(), color);
  }
}

template <class Type>
void vp_me_display_sites_result(const vpImage<Type> &I, const vpMeTracker &tracker, unsigned int crossSize)
{
  const vpMe *me = tracker.getMe();
  if (me == nullptr) {
    return;
  }
  // Use the sites memorized just after their tracking, since the ones without correspondent are removed from the
  // moving-edges list by the inherited classes
  const std::vector<vpMeSite> &sites = tracker.getTrackedSites();
  const size_t nbSites = sites.size();
  for (size_t i = 0; i < nbSites; ++i) {
    vp_me_display_site_result(I, sites[i], me->getRange(), crossSize);
  }
}

template <class Type>
void vp_me_display_candidate_sites(const vpImage<Type> &I, const vpMeTracker &tracker, const vpColor &rangeColor,
                                   unsigned int crossSize)
{
  const std::vector<vpMeSite> &queries = tracker.getCandidateSitesQueries();
  const std::vector<vpMeSite> &results = tracker.getCandidateSitesResults();
  const unsigned int range = tracker.getCandidateSitesRange();
  const size_t nbQueries = queries.size();
  for (size_t i = 0; i < nbQueries; ++i) {
    vp_me_display_site_range(I, queries[i], range, rangeColor);
  }
  const size_t nbResults = results.size();
  for (size_t i = 0; i < nbResults; ++i) {
    vp_me_display_site_result(I, results[i], range, crossSize);
  }
}
} // namespace
#endif // DOXYGEN_SHOULD_SKIP_THIS

vpColor vpMeTrackerDisplay::getMeSiteStateColor(const vpMeSite::vpMeSiteState &state)
{
  switch (state) {
  case vpMeSite::NO_SUPPRESSION:
    return vpColor::green;
  case vpMeSite::CONTRAST:
    return vpColor::blue;
  case vpMeSite::THRESHOLD:
    return vpColor::purple;
  case vpMeSite::M_ESTIMATOR:
    return vpColor::red;
  case vpMeSite::OUTSIDE_ROI_MASK:
    return vpColor::cyan;
  default:
    return vpColor::yellow;
  }
}

void vpMeTrackerDisplay::displayMeSite(const vpImage<unsigned char> &I, const vpMeSite &site)
{
  vp_me_display_site(I, site.get_ifloat(), site.get_jfloat(), site.getState());
}

void vpMeTrackerDisplay::displayMeSite(const vpImage<vpRGBa> &I, const vpMeSite &site)
{
  vp_me_display_site(I, site.get_ifloat(), site.get_jfloat(), site.getState());
}

void vpMeTrackerDisplay::displayMeSite(const vpImage<unsigned char> &I, const double &i, const double &j,
                                       const vpMeSite::vpMeSiteState &state)
{
  vp_me_display_site(I, i, j, state);
}

void vpMeTrackerDisplay::displayMeSite(const vpImage<vpRGBa> &I, const double &i, const double &j,
                                       const vpMeSite::vpMeSiteState &state)
{
  vp_me_display_site(I, i, j, state);
}

void vpMeTrackerDisplay::displayMeSiteRange(const vpImage<unsigned char> &I, const vpMeSite &site, unsigned int range,
                                            const vpColor &color)
{
  vp_me_display_site_range(I, site, range, color);
}

void vpMeTrackerDisplay::displayMeSiteRange(const vpImage<vpRGBa> &I, const vpMeSite &site, unsigned int range,
                                            const vpColor &color)
{
  vp_me_display_site_range(I, site, range, color);
}

void vpMeTrackerDisplay::displayMeSiteResult(const vpImage<unsigned char> &I, const vpMeSite &site, unsigned int range,
                                             unsigned int crossSize)
{
  vp_me_display_site_result(I, site, range, crossSize);
}

void vpMeTrackerDisplay::displayMeSiteResult(const vpImage<vpRGBa> &I, const vpMeSite &site, unsigned int range,
                                             unsigned int crossSize)
{
  vp_me_display_site_result(I, site, range, crossSize);
}

void vpMeTrackerDisplay::displayMeSites(const vpImage<unsigned char> &I, const vpMeTracker &tracker)
{
  vp_me_display_sites(I, tracker);
}

void vpMeTrackerDisplay::displayMeSites(const vpImage<vpRGBa> &I, const vpMeTracker &tracker)
{
  vp_me_display_sites(I, tracker);
}

void vpMeTrackerDisplay::displayMeSitesRange(const vpImage<unsigned char> &I, const vpMeTracker &tracker,
                                             const vpColor &color)
{
  vp_me_display_sites_range(I, tracker, color);
}

void vpMeTrackerDisplay::displayMeSitesRange(const vpImage<vpRGBa> &I, const vpMeTracker &tracker, const vpColor &color)
{
  vp_me_display_sites_range(I, tracker, color);
}

void vpMeTrackerDisplay::displayMeSitesResult(const vpImage<unsigned char> &I, const vpMeTracker &tracker,
                                              unsigned int crossSize)
{
  vp_me_display_sites_result(I, tracker, crossSize);
}

void vpMeTrackerDisplay::displayMeSitesResult(const vpImage<vpRGBa> &I, const vpMeTracker &tracker,
                                              unsigned int crossSize)
{
  vp_me_display_sites_result(I, tracker, crossSize);
}

void vpMeTrackerDisplay::displayCandidateSites(const vpImage<unsigned char> &I, const vpMeTracker &tracker,
                                               const vpColor &rangeColor, unsigned int crossSize)
{
  vp_me_display_candidate_sites(I, tracker, rangeColor, crossSize);
}

void vpMeTrackerDisplay::displayCandidateSites(const vpImage<vpRGBa> &I, const vpMeTracker &tracker,
                                               const vpColor &rangeColor, unsigned int crossSize)
{
  vp_me_display_candidate_sites(I, tracker, rangeColor, crossSize);
}

END_VISP_NAMESPACE
