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
 * \file vpMeTrackerDisplay.h
 * \brief Display of the moving-edges sites handled by a vpMeTracker.
 */

#ifndef VP_ME_TRACKER_DISPLAY_H
#define VP_ME_TRACKER_DISPLAY_H

#include <visp3/core/vpColor.h>
#include <visp3/core/vpConfig.h>
#include <visp3/core/vpImage.h>
#include <visp3/core/vpRGBa.h>
#include <visp3/me/vpMeSite.h>
#include <visp3/me/vpMeTracker.h>

BEGIN_VISP_NAMESPACE

/*!
 * \class vpMeTrackerDisplay
 * \ingroup module_me
 *
 * \brief Display the moving-edges sites handled by a moving-edges tracker (vpMeTracker and inherited classes).
 *
 * This class gathers static functions that draw the moving-edges sites in an image. Contrary to the display
 * embedded in the trackers, these functions are always available, even when ViSP is built without
 * the embedded display (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that `VISP_BUILD_EMBEDDED_DISPLAY`
 * macro is not defined in vpConfig.h).
 *
 * The moving-edges sites are drawn with a color corresponding to their state:
 * - green: the site is a good point (vpMeSite::NO_SUPPRESSION),
 * - blue: the site is removed because of a contrast problem (vpMeSite::CONTRAST),
 * - purple: the site is removed because of a threshold problem (vpMeSite::THRESHOLD),
 * - red: the site is removed by the robust estimation (vpMeSite::M_ESTIMATOR),
 * - cyan: the site is outside the region of interest mask (vpMeSite::OUTSIDE_ROI_MASK),
 * - yellow otherwise.
 *
 * This color code is given by getMeSiteStateColor() and is also used to display the result of the tracking
 * with displayMeSiteResult() and displayMeSitesResult().
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 *
 * \sa vpMeEllipseDisplay
 */
class VISP_EXPORT vpMeTrackerDisplay
{
public:
  /*!
   * Return the color used to display a moving-edge site depending on its state.
   *
   * \param[in] state : Site state.
   * \return vpColor::green for vpMeSite::NO_SUPPRESSION, vpColor::blue for vpMeSite::CONTRAST, vpColor::purple
   * for vpMeSite::THRESHOLD, vpColor::red for vpMeSite::M_ESTIMATOR, vpColor::cyan for vpMeSite::OUTSIDE_ROI_MASK
   * and vpColor::yellow otherwise.
   */
  static vpColor getMeSiteStateColor(const vpMeSite::vpMeSiteState &state);

  /*!
   * Display the candidate sites that the tracker tried to add during the last call to track() to fill the holes or
   * extend the extremities of the moving-edges list (see vpMeTracker::getCandidateSitesQueries()).
   * For each candidate, the search range is displayed with \e rangeColor, then the result of the search is displayed
   * as in displayMeSiteResult().
   *
   * This function is to call after the track() function of the tracker.
   *
   * \param[in] I : The image used as background.
   * \param[in] tracker : The moving-edges tracker.
   * \param[in] rangeColor : Color of the search range pixels.
   * \param[in] crossSize : Size of the crosses used to display the result.
   */
  static void displayCandidateSites(const vpImage<unsigned char> &I, const vpMeTracker &tracker,
                                    const vpColor &rangeColor = vpColor::yellow, unsigned int crossSize = 3);

  /*!
   * Display the candidate sites that the tracker tried to add during the last call to track() to fill the holes or
   * extend the extremities of the moving-edges list (see vpMeTracker::getCandidateSitesQueries()).
   * For each candidate, the search range is displayed with \e rangeColor, then the result of the search is displayed
   * as in displayMeSiteResult().
   *
   * This function is to call after the track() function of the tracker.
   *
   * \param[in] I : The image used as background.
   * \param[in] tracker : The moving-edges tracker.
   * \param[in] rangeColor : Color of the search range pixels.
   * \param[in] crossSize : Size of the crosses used to display the result.
   */
  static void displayCandidateSites(const vpImage<vpRGBa> &I, const vpMeTracker &tracker,
                                    const vpColor &rangeColor = vpColor::yellow, unsigned int crossSize = 3);

  /*!
   * Display a moving-edge site with a color corresponding to its state.
   *
   * \param[in] I : The image used as background.
   * \param[in] site : The moving-edge site to display.
   */
  static void displayMeSite(const vpImage<unsigned char> &I, const vpMeSite &site);

  /*!
   * Display a moving-edge site with a color corresponding to its state.
   *
   * \param[in] I : The image used as background.
   * \param[in] site : The moving-edge site to display.
   */
  static void displayMeSite(const vpImage<vpRGBa> &I, const vpMeSite &site);

  /*!
   * Display a moving-edge site with a color corresponding to its state.
   *
   * \param[in] I : The image used as background.
   * \param[in] i : Site coordinate along the rows.
   * \param[in] j : Site coordinate along the columns.
   * \param[in] state : Site state.
   */
  static void displayMeSite(const vpImage<unsigned char> &I, const double &i, const double &j,
                            const vpMeSite::vpMeSiteState &state);

  /*!
   * Display a moving-edge site with a color corresponding to its state.
   *
   * \param[in] I : The image used as background.
   * \param[in] i : Site coordinate along the rows.
   * \param[in] j : Site coordinate along the columns.
   * \param[in] state : Site state.
   */
  static void displayMeSite(const vpImage<vpRGBa> &I, const double &i, const double &j,
                            const vpMeSite::vpMeSiteState &state);

  /*!
   * Display the pixels along the normal to the contour in which the correspondent of a moving-edge site is searched,
   * as it was done by the display embedded in vpMeSite::track() with vpMeSite::RANGE or vpMeSite::RANGE_RESULT
   * display type.
   *
   * \param[in] I : The image used as background.
   * \param[in] site : The moving-edge site before its tracking.
   * \param[in] range : The search range, usually vpMe::getRange().
   * \param[in] color : Color of the search range pixels.
   */
  static void displayMeSiteRange(const vpImage<unsigned char> &I, const vpMeSite &site, unsigned int range,
                                 const vpColor &color = vpColor::yellow);

  /*!
   * Display the pixels along the normal to the contour in which the correspondent of a moving-edge site is searched,
   * as it was done by the display embedded in vpMeSite::track() with vpMeSite::RANGE or vpMeSite::RANGE_RESULT
   * display type.
   *
   * \param[in] I : The image used as background.
   * \param[in] site : The moving-edge site before its tracking.
   * \param[in] range : The search range, usually vpMe::getRange().
   * \param[in] color : Color of the search range pixels.
   */
  static void displayMeSiteRange(const vpImage<vpRGBa> &I, const vpMeSite &site, unsigned int range,
                                 const vpColor &color = vpColor::yellow);

  /*!
   * Display the result of the tracking of a moving-edge site, as it was done by the display embedded in
   * vpMeSite::track() with vpMeSite::RESULT or vpMeSite::RANGE_RESULT display type.
   * See displayMeSitesResult() for the location and the color of the cross.
   *
   * \param[in] I : The image used as background.
   * \param[in] site : The moving-edge site after its tracking.
   * \param[in] range : The search range used to track the site, usually vpMe::getRange().
   * \param[in] crossSize : Size of the crosses used to display the result.
   */
  static void displayMeSiteResult(const vpImage<unsigned char> &I, const vpMeSite &site, unsigned int range,
                                  unsigned int crossSize = 3);

  /*!
   * Display the result of the tracking of a moving-edge site, as it was done by the display embedded in
   * vpMeSite::track() with vpMeSite::RESULT or vpMeSite::RANGE_RESULT display type.
   * See displayMeSitesResult() for the location and the color of the cross.
   *
   * \param[in] I : The image used as background.
   * \param[in] site : The moving-edge site after its tracking.
   * \param[in] range : The search range used to track the site, usually vpMe::getRange().
   * \param[in] crossSize : Size of the crosses used to display the result.
   */
  static void displayMeSiteResult(const vpImage<vpRGBa> &I, const vpMeSite &site, unsigned int range,
                                  unsigned int crossSize = 3);

  /*!
   * Display all the moving-edges sites of a tracker with a color corresponding to their state.
   *
   * \param[in] I : The image used as background.
   * \param[in] tracker : The moving-edges tracker.
   */
  static void displayMeSites(const vpImage<unsigned char> &I, const vpMeTracker &tracker);

  /*!
   * Display all the moving-edges sites of a tracker with a color corresponding to their state.
   *
   * \param[in] I : The image used as background.
   * \param[in] tracker : The moving-edges tracker.
   */
  static void displayMeSites(const vpImage<vpRGBa> &I, const vpMeTracker &tracker);

  /*!
   * Display, for each moving-edge site of a tracker, the pixels along the normal to the contour in which
   * the corresponding site will be searched during the next tracking step. The search range is given by
   * vpMe::getRange().
   *
   * \param[in] I : The image used as background.
   * \param[in] tracker : The moving-edges tracker.
   * \param[in] color : Color of the search range pixels.
   */
  static void displayMeSitesRange(const vpImage<unsigned char> &I, const vpMeTracker &tracker,
                                  const vpColor &color = vpColor::yellow);

  /*!
   * Display, for each moving-edge site of a tracker, the pixels along the normal to the contour in which
   * the corresponding site will be searched during the next tracking step. The search range is given by
   * vpMe::getRange().
   *
   * \param[in] I : The image used as background.
   * \param[in] tracker : The moving-edges tracker.
   * \param[in] color : Color of the search range pixels.
   */
  static void displayMeSitesRange(const vpImage<vpRGBa> &I, const vpMeTracker &tracker,
                                  const vpColor &color = vpColor::yellow);

  /*!
   * Display the result of the last tracking step for each moving-edge site of a tracker, as it was done by the
   * display embedded in vpMeSite::track() with vpMeSite::RESULT or vpMeSite::RANGE_RESULT display type:
   * - a green cross at the new site location when a correspondent was found (state vpMeSite::NO_SUPPRESSION),
   * - a blue (state vpMeSite::CONTRAST) or purple (state vpMeSite::THRESHOLD) cross at the first pixel of the
   *   search range when no correspondent was found.
   *
   * The colors are the ones given by getMeSiteStateColor(), as in displayMeSites().
   * Sites in other states are not displayed. This function is to call after vpMeTracker::track().
   * It uses vpMeTracker::getTrackedSites() so that the sites without correspondent are displayed, even if they were
   * removed from the moving-edges list by the tracker.
   *
   * \param[in] I : The image used as background.
   * \param[in] tracker : The moving-edges tracker.
   * \param[in] crossSize : Size of the crosses used to display the result.
   */
  static void displayMeSitesResult(const vpImage<unsigned char> &I, const vpMeTracker &tracker,
                                   unsigned int crossSize = 3);

  /*!
   * Display the result of the last tracking step for each moving-edge site of a tracker, as it was done by the
   * display embedded in vpMeSite::track() with vpMeSite::RESULT or vpMeSite::RANGE_RESULT display type:
   * - a green cross at the new site location when a correspondent was found (state vpMeSite::NO_SUPPRESSION),
   * - a blue (state vpMeSite::CONTRAST) or purple (state vpMeSite::THRESHOLD) cross at the first pixel of the
   *   search range when no correspondent was found.
   *
   * The colors are the ones given by getMeSiteStateColor(), as in displayMeSites().
   * Sites in other states are not displayed. This function is to call after vpMeTracker::track().
   * It uses vpMeTracker::getTrackedSites() so that the sites without correspondent are displayed, even if they were
   * removed from the moving-edges list by the tracker.
   *
   * \param[in] I : The image used as background.
   * \param[in] tracker : The moving-edges tracker.
   * \param[in] crossSize : Size of the crosses used to display the result.
   */
  static void displayMeSitesResult(const vpImage<vpRGBa> &I, const vpMeTracker &tracker, unsigned int crossSize = 3);
};

END_VISP_NAMESPACE

#endif
