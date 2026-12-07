/*
 * ViSP, open source Visual Servoing Platform software.
 * Copyright (C) 2005 - 2025 by Inria. All rights reserved.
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
 *
 * Description:
 * Moving edges.
 */

/*!
 * \file vpMeTracker.h
 * \brief Contains abstract elements for a Distance to Feature type feature.
 */

#ifndef VP_ME_TRACKER_H
#define VP_ME_TRACKER_H

#include <visp3/core/vpColVector.h>
#include <visp3/core/vpTracker.h>
#include <visp3/me/vpMe.h>
#include <visp3/me/vpMeSite.h>

#include <iostream>
#include <list>
#include <math.h>
#include <vector>

BEGIN_VISP_NAMESPACE

/*!
 * \class vpMeTracker
 *
 * \ingroup module_me
 * \brief Contains abstract elements for a Distance to Feature type feature.
 *
 * 2D state = list of points, 3D state = feature
 *
 * <h2 id="header-details" class="groupheader">Tutorials & Examples</h2>
 *
 * <b>Tutorials</b><br>
 * <span style="margin-left:2em"> If you are interested in using a ME tracker in your application, you may have a look at:</span><br>
 *
 * - \ref tutorial-tracking-me
*/
class VISP_EXPORT vpMeTracker : public vpTracker
{
public:
  /*!
   * Default constructor.
   */
  vpMeTracker();

  /*!
   * Copy constructor.
   */
  vpMeTracker(const vpMeTracker &meTracker);

  /*!
   * Destructor.
   */
  virtual ~vpMeTracker() VP_OVERRIDE;

  /** @name Public Member Functions Inherited from vpMeTracker */
  //@{

  /*!
   * Display the moving edge sites with a color corresponding to their state.
   *
   * - If green : The vpMeSite is a good point.
   * - If blue : The point is removed because of the vpMeSite tracking phase (contrast problem).
   * - If purple : The point is removed because of the vpMeSite tracking phase (threshold problem).
   * - If red : The point is removed because of the robust method in the virtual visual servoing (M-Estimator problem).
   * - If cyan : The point is removed because it's too close to another.
   * - Yellow otherwise.
   *
   * \param[in] I : The image.
   */
  void display(const vpImage<unsigned char> &I);

  /*!
   * Display the moving edge sites with a color corresponding to their state.
   *
   * - If green : The vpMeSite is a good point.
   * - If blue : The point is removed because of the vpMeSite tracking phase (contrast problem).
   * - If purple : The point is removed because of the vpMeSite tracking phase (threshold problem).
   * - If red : The point is removed because of the robust method in the virtual visual servoing (M-Estimator problem).
   * - If cyan : The point is removed because it's too close to another.
   * - Yellow otherwise.
   *
   * \param[in] I : The image.
   */
  void display(const vpImage<vpRGBa> &I);

  /*!
   * Displays the status of moving edge sites
   *
   * \param[in] I : The image.
   * \param[in] w : vector
   * \param[in] index_w : index
   */
  void display(const vpImage<unsigned char> &I, vpColVector &w, unsigned int &index_w);

  /*!
   * Test whether the pixel is inside the region of interest mask. Mask values that are set to true
   * are considered in the tracking.
   *
   * \param[in] mask : Mask corresponding to the region of interest in the image or nullptr if not wanted.
   * Mask values that are set to true are considered in the tracking. To disable a pixel, set false.
   * \param[in] i : Pixel coordinate along the rows.
   * \param[in] j : Pixel coordinate along the columns.
   */
  static bool inRoiMask(const vpImage<bool> *mask, unsigned int i, unsigned int j);

  /*!
   * Test whether the moving-edge (ME) is inside the mask of ME candidates for the initialization.
   * Mask values that are set to true and their 8 neighbors are considered for the initialization.
   *
   * \param[in] meMaskCandidates : Mask corresponding the ME location in the image or nullptr if not wanted.
   * Mask values that are set to true are considered for the initialization. To disable a pixel, set false.
   * \param[in] i : ME coordinate along the rows.
   * \param[in] j : ME coordinate along the columns.
   */
  static bool inMeMaskCandidates(const vpImage<bool> *meMaskCandidates, unsigned int i, unsigned int j);

  /*!
   * Return the moving edges initialisation parameters.
   *
   * \return Moving Edges.
   */
  inline vpMe *getMe() { return m_me; }

  /*!
   * Return the moving edges initialisation parameters.
   *
   * \return Moving Edges.
   */
  inline const vpMe *getMe() const { return m_me; }

  /*!
   * Return the list of moving edges
   *
   * \return List of Moving Edges.
   */
  inline std::list<vpMeSite> &getMeList() { return m_meList; }

  /*!
   * Return the list of moving edges
   *
   * \return List of Moving Edges.
   */
  inline std::list<vpMeSite> getMeList() const { return m_meList; }

  /*!
   * Return the number of points that has not been suppressed.
   *
   * \return Number of good points.
   */
  inline int getNbPoints() const { return m_nGoodElement; }

  /*!
   * During the last call to track(), some trackers (vpMeEllipse, vpMeLine) try to add new moving-edges sites to fill
   * the holes or to extend the extremities of the moving-edges list. These candidate sites are searched along a
   * shorter range given by getCandidateSitesRange(). Only the candidates that found a correspondent are added to
   * the list of moving-edges.
   *
   * This function returns the candidate sites before their tracking, which is useful to display their search range.
   *
   * \sa getCandidateSitesResults(), getCandidateSitesRange(), vpMeTrackerDisplay::displayCandidateSites()
   */
  inline const std::vector<vpMeSite> &getCandidateSitesQueries() const { return m_candidateSitesQueries; }

  /*!
   * Returns the candidate sites considered during the last call to track(), after their tracking.
   * Each element corresponds to the one with the same index in getCandidateSitesQueries(). Its state indicates if a
   * correspondent was found (vpMeSite::NO_SUPPRESSION) or not.
   *
   * \sa getCandidateSitesQueries(), getCandidateSitesRange(), vpMeTrackerDisplay::displayCandidateSites()
   */
  inline const std::vector<vpMeSite> &getCandidateSitesResults() const { return m_candidateSitesResults; }

  /*!
   * Returns the range used to search the correspondent of the candidate sites during the last call to track().
   *
   * \sa getCandidateSitesQueries(), getCandidateSitesResults()
   */
  inline unsigned int getCandidateSitesRange() const { return m_candidateSitesRange; }

  /*!
   * Returns the moving-edges sites as they were just after their tracking during the last call to
   * vpMeTracker::track(), before any processing done by the inherited classes.
   *
   * Contrary to getMeList(), this list contains also the sites for which no correspondent was found
   * (state vpMeSite::CONTRAST or vpMeSite::THRESHOLD) or that are outside the mask
   * (state vpMeSite::OUTSIDE_ROI_MASK), since the inherited classes like vpMeLine or vpMeEllipse remove them
   * from the moving-edges list during the estimation of the geometric primitive. Only the sites that were tracked,
   * meaning that were in state vpMeSite::NO_SUPPRESSION before tracking, are considered.
   *
   * \sa vpMeTrackerDisplay::displayMeSitesResult()
   */
  inline const std::vector<vpMeSite> &getTrackedSites() const { return m_trackedSites; }

  /*!
   * Initialize the tracker.
   */
  void init();

  /*!
   * Virtual function that is called by lower classes vpMeEllipse, vpMeLine
   * and vpMeNurbs.
   *
   * \exception vpTrackingException::initializationError : Moving edges not initialized.
   */
  void initTracking(const vpImage<unsigned char> &I);

  /*!
   * Return number of moving-edges that are tracked.
   */
  unsigned int numberOfSignal();

  /*!
   * Copy operator.
   */
  vpMeTracker &operator=(vpMeTracker &meTracker);

  /*!
   * Check if a pixel i,j is out of the image.
   * \param[in] i : Pixel coordinate along the image rows.
   * \param[in] j : Pixel coordinates along the image columns.
   * \param[in] border : Number of pixels along the image border to exclude. When border is set to 0, consider the complete image.
   * \param[in] nrows : Image number of rows.
   * \param[in] ncols : Image number of cols.
   * \return true when the pixel is inside the image minus the border size, false otherwise.
   */
  bool outOfImage(int i, int j, int border, int nrows, int ncols);

  /*!
   * Check if a pixel i,j is out of the image.
   * \param[in] iP : Pixel coordinates.
   * \param[in] border : Number of pixels along the image border to exclude. When border is set to 0, consider the complete image.
   * \param[in] nrows : Image number of rows.
   * \param[in] ncols : Image number of cols.
   * \return true when the pixel is inside the image minus the border size, false otherwise.
   */
  bool outOfImage(const vpImagePoint &iP, int border, int nrows, int ncols);

  /*!
   * Reset the tracker by removing all the moving edges.
   */
  void reset();

  /*!
   * Sample pixels at a given interval.
   */
  virtual void sample(const vpImage<unsigned char> &image, bool doNotTrack = false) = 0;

#if defined(VISP_BUILD_EMBEDDED_DISPLAY)
  /*!
   * Set type of moving-edges display done during the tracking.
   * @param select : Display type selector.
   *
   * \note This function is only available when ViSP is built with `VISP_BUILD_EMBEDDED_DISPLAY`.
   * Use rather vpMeTrackerDisplay::displayMeSitesRange() before the tracking and
   * vpMeTrackerDisplay::displayMeSitesResult() after the tracking, that are always available.
   */
  void setDisplay(vpMeSite::vpMeSiteDisplayType select) { m_selectDisplay = select; }
#endif

  /*!
   * Set the mask.
   *
   * \param mask : Mask.
   */
  virtual void setMask(const vpImage<bool> &mask) { m_mask = &mask; }

  /*!
   * Set the mask of candidates points for initialization.
   *
   * \param[in] maskCandidates : Pointer towards the mask of candidates points for initialization.
   */
  virtual void setMaskCandidates(const vpImage<bool> *maskCandidates) { m_maskCandidates = maskCandidates; }

  /*!
   * Set the moving edges initialisation parameters.
   *
   * \param[in] me : Moving Edges.
   */
  void setMe(vpMe *me) { m_me = me; }

  /*!
   * Set the list of moving edges.
   *
   * \param[in] meList : List of Moving Edges.
   */
  void setMeList(const std::list<vpMeSite> &meList) { m_meList = meList; }

  /*!
   * Return the total number of moving-edges.
   */
  unsigned int totalNumberOfSignal();

  /*!
   * Track moving-edges.
   *
   * \param[in] I : Image.
   *
   * \exception vpTrackingException::initializationError : Moving edges not initialized.
   */
  void track(const vpImage<unsigned char> &I);
  //@}

#if defined(VISP_BUILD_DEPRECATED_FUNCTIONS)
  /*!
    @name Deprecated functions
   */
  //@{
  /*!
   * \deprecated You should rather use inRoiMask().
   * Test whether the pixel is inside the region of interest mask. Mask values that are set to true
   * are considered in the tracking.
   *
   * \param[in] mask : Mask corresponding to the region of interest in the image or nullptr if not wanted.
   * Mask values that are set to true are considered in the tracking. To disable a pixel, set false.
   * \param[in] i : Pixel coordinate along the rows.
   * \param[in] j : Pixel coordinate along the columns.
   */
  VP_DEPRECATED static bool inMask(const vpImage<bool> *mask, unsigned int i, unsigned int j)
  {
    return inRoiMask(mask, i, j);
  }
  //@}
#endif

protected:
  /** @name Protected Attributes Inherited from vpMeTracker */
  //@{
  //! Tracking dependent variables/functions
  //! List of tracked moving edges points.
  std::list<vpMeSite> m_meList;
  //! Moving edges initialisation parameters
  vpMe *m_me;
  //! Number of good moving-edges that are tracked
  int m_nGoodElement;
  //! Mask used to disable tracking on a part of image
  const vpImage<bool> *m_mask;
  //! Mask used to determine candidate points for initialization in an image
  const vpImage<bool> *m_maskCandidates;
  //! Moving-edges display type
  vpMeSite::vpMeSiteDisplayType m_selectDisplay;
  //! Candidate sites considered to fill the holes or extend the moving-edges list, before their tracking.
  std::vector<vpMeSite> m_candidateSitesQueries;
  //! Candidate sites considered to fill the holes or extend the moving-edges list, after their tracking.
  std::vector<vpMeSite> m_candidateSitesResults;
  //! Range used to track the candidate sites.
  unsigned int m_candidateSitesRange;
  //! Moving-edges sites just after their tracking in vpMeTracker::track().
  std::vector<vpMeSite> m_trackedSites;
  //@}

  /** @name Protected Member Functions Inherited from vpMeTracker */
  //@{
  /*!
   * Clear the candidate sites memorized during the previous call to track().
   * To call at the beginning of the track() function of the inherited classes.
   *
   * \sa trackCandidateSite()
   */
  void resetCandidateSites();

  /*!
   * Track a candidate site that could be added to the moving-edges list, using the current range of the
   * moving-edges parameters, and memorize the site before and after its tracking for display purpose.
   *
   * \param[in] I : Image in which the site is tracked.
   * \param[inout] site : The candidate site to track.
   * \param[in] test_contrast : See vpMeSite::track().
   *
   * \sa getCandidateSitesQueries(), getCandidateSitesResults(), getCandidateSitesRange()
   */
  void trackCandidateSite(const vpImage<unsigned char> &I, vpMeSite &site, bool test_contrast);
  //@}

};

END_VISP_NAMESPACE

#endif
