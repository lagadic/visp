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
 * \file vpRBTrackerDisplay.h
 * \brief Display and interactive initialization of the Render-Based Tracker.
 */

#ifndef VP_RB_TRACKER_DISPLAY_H
#define VP_RB_TRACKER_DISPLAY_H

#include <visp3/core/vpConfig.h>

#if defined(VISP_HAVE_PANDA3D)

#include <string>

#include <visp3/core/vpImage.h>
#include <visp3/core/vpRGBa.h>

BEGIN_VISP_NAMESPACE

class vpRBTracker;
class vpRBFeatureTrackerInput;

/*!
 * \class vpRBTrackerDisplay
 * \ingroup group_rbt_core
 *
 * \brief Display and interactive initialization of the Render-Based Tracker (vpRBTracker).
 *
 * This class gathers static functions that separate the display and the click-based initialization from the
 * tracking done in vpRBTracker. They are always available, even when ViSP is built without the display embedded
 * in the trackers (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that `VISP_BUILD_EMBEDDED_DISPLAY` macro is
 * not defined in vpConfig.h).
 *
 * \code
 * vpRBTracker tracker;
 * ...
 * vpRBTrackerDisplay::initClick(I, tracker, "object.init", true); // Initialization by user clicks
 * while (...) {
 *   vpDisplay::display(I); vpDisplay::display(IRGB); vpDisplay::display(Idepth);
 *   tracker.track(I, IRGB, depth);
 *   vpRBTrackerDisplay::display(I, IRGB, Idepth, tracker);
 *   vpRBTrackerDisplay::displayMask(Imask, tracker);
 *   vpDisplay::flush(I); vpDisplay::flush(IRGB); vpDisplay::flush(Idepth); vpDisplay::flush(Imask);
 * }
 * \endcode
 *
 * The features of each feature tracker (see \ref group_rbt_trackers) are displayed by calling its
 * vpRBFeatureTracker::display() method, so that feature trackers defined by the user keep their own display.
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 *
 * <h2 id="header-details" class="groupheader">Tutorials & Examples</h2>
 *
 * <b>Tutorials</b><br>
 * <span style="margin-left:2em"> If you want to have an in-depth presentation of the Render-Based Tracker (RBT), you
 * may have a look at:</span><br>
 *
 * - \ref tutorial-tracking-rbt
 */
class VISP_EXPORT vpRBTrackerDisplay
{
public:
  /*!
   * Display the tracker information: the object silhouette of the last rendered frame, if enabled with the
   * `displaySilhouette` setting of the configuration file, and the features of each feature tracker whose display
   * is enabled (see vpRBFeatureTracker::setFeaturesShouldBeDisplayed()).
   *
   * Nothing is displayed before the first tracking iteration.
   *
   * \param[in] I : Grayscale display image.
   * \param[in] IRGB : Color display image.
   * \param[in] depth : Depth display image.
   * \param[in] tracker : Render-Based Tracker.
   */
  static void display(const vpImage<unsigned char> &I, const vpImage<vpRGBa> &IRGB, const vpImage<unsigned char> &depth,
                      vpRBTracker &tracker);

  /*!
   * Convert the mask output by the object segmentation method of the tracker to a displayable representation.
   * If no object segmentation method is set (see vpRBTracker::setObjectSegmentationMethod()), this function has no
   * effect.
   *
   * \param[out] Imask : Image into which to write the display representation of the mask.
   * \param[in] tracker : Render-Based Tracker.
   */
  static void displayMask(vpImage<unsigned char> &Imask, const vpRBTracker &tracker);

#if defined(VISP_HAVE_MODULE_GUI)
  /*!
   * Initialize the pose of the tracker by clicking in the image on the pixels that correspond to the 3D points whose
   * coordinates are extracted from a .init file. This function is similar to vpMbTrackerDisplay::initClick().
   *
   * The 3D points (in the object frame) are defined in a .init file which should look like:
   * \verbatim
   * 4 # Number of points
   * 0.0 0.0 0.0 # Point 1 (In object frame coordinates)
   * 0.0 0.0 0.1 # Point 2 (In object frame coordinates)
   * 0.0 0.1 0.1 # Point 3 (In object frame coordinates)
   * 0.1 0.1 0.1 # Point 4 (In object frame coordinates)
   * \endverbatim
   *
   * If a pose was saved by a previous initialization in "path/to/object.0.pos", the object silhouette is first
   * displayed at this pose: a left click validates it, a right click allows to click on the points. The resulting
   * pose is saved in the same file.
   *
   * \param[in] I : Image where the user has to click. A display must be associated to this image.
   * \param[inout] tracker : Render-Based Tracker to initialize.
   * \param[in] initFile : Path to the .init file.
   * \param[in] displayHelp : Whether to display an image to help with initialization. If true and the init file is
   * "path/to/object.init", then the function looks for an image "path/to/object.{ppm, pgm, jpg, jpeg, png}".
   *
   * \exception vpException::ioError : The file specified in \e initFile doesn't exist.
   */
  static void initClick(const vpImage<unsigned char> &I, vpRBTracker &tracker, const std::string &initFile,
                        bool displayHelp = false);

  /*!
   * Initialize the pose of the tracker by clicking in a color image. See the grayscale version for more details.
   *
   * \param[in] I : Image where the user has to click. A display must be associated to this image.
   * \param[inout] tracker : Render-Based Tracker to initialize.
   * \param[in] initFile : Path to the .init file.
   * \param[in] displayHelp : Whether to display an image to help with initialization.
   */
  static void initClick(const vpImage<vpRGBa> &I, vpRBTracker &tracker, const std::string &initFile,
                        bool displayHelp = false);
#endif

  friend class vpRBTracker;

protected:
  static void displaySilhouette(const vpImage<unsigned char> &I, vpRBTracker &tracker,
                                const vpRBFeatureTrackerInput &frame);
  static void displaySilhouette(const vpImage<vpRGBa> &I, vpRBTracker &tracker, const vpRBFeatureTrackerInput &frame);

  template <typename T>
  static void displaySilhouetteImpl(const vpImage<T> &I, vpRBTracker &tracker, const vpRBFeatureTrackerInput &frame);

#if defined(VISP_HAVE_MODULE_GUI)
  template <typename T>
  static void initClickImpl(const vpImage<T> &I, vpRBTracker &tracker, const std::string &initFile, bool displayHelp);
#endif
};

END_VISP_NAMESPACE

#endif
#endif
