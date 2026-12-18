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
 * \file vpMbTrackerDisplay.h
 * \brief Display and interactive initialization of a model-based tracker.
 */

#ifndef VP_MB_TRACKER_DISPLAY_H
#define VP_MB_TRACKER_DISPLAY_H

#include <string>
#include <vector>

#include <visp3/core/vpCameraParameters.h>
#include <visp3/core/vpColor.h>
#include <visp3/core/vpConfig.h>
#include <visp3/core/vpHomogeneousMatrix.h>
#include <visp3/core/vpImage.h>
#include <visp3/core/vpPoint.h>
#include <visp3/core/vpRGBa.h>

BEGIN_VISP_NAMESPACE

class vpMbTracker;

/*!
 * \class vpMbTrackerDisplay
 * \ingroup group_mbt_trackers
 *
 * \brief Display and interactive initialization of a model-based tracker inherited from vpMbTracker.
 *
 * This class gathers static functions that separate the display and the click-based initialization from the
 * tracking done in the model-based trackers. They are always available, even when ViSP is built without the
 * display embedded in the trackers (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that
 * `VISP_BUILD_EMBEDDED_DISPLAY` macro is not defined in vpConfig.h).
 *
 * \code
 * vpMbGenericTracker tracker;
 * ...
 * vpMbTrackerDisplay::initClick(I, tracker, "object.init", true); // Initialization by user clicks
 * while (...) {
 *   vpDisplay::display(I);
 *   tracker.track(I);
 *   tracker.getPose(cMo);
 *   vpMbTrackerDisplay::displayFeatures(I, tracker);
 *   vpMbTrackerDisplay::display(I, tracker, cMo, cam, vpColor::red, 2);
 *   vpDisplay::flush(I);
 * }
 * \endcode
 *
 * When the tracker is a vpMbGenericTracker, vpMbGenericTrackerDisplay offers in addition the display and the
 * initialization of a multi-camera tracker.
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 */
class VISP_EXPORT vpMbTrackerDisplay
{
public:
  /*!
   * Display the 3D model at a given pose. With a vpMbGenericTracker, the model is displayed for the reference
   * camera.
   *
   * \param[in] I : Image used as background. A display must be associated to this image.
   * \param[in] tracker : Model-based tracker.
   * \param[in] cMo : Pose used to project the 3D model into the image.
   * \param[in] cam : Camera parameters.
   * \param[in] col : Color used to draw the model.
   * \param[in] thickness : Thickness of the lines.
   * \param[in] displayFullModel : If true, the full model is displayed, even the non visible faces.
   */
  static void display(const vpImage<unsigned char> &I, vpMbTracker &tracker, const vpHomogeneousMatrix &cMo,
                      const vpCameraParameters &cam, const vpColor &col, unsigned int thickness = 1,
                      bool displayFullModel = false);

  /*!
   * Display the 3D model at a given pose. With a vpMbGenericTracker, the model is displayed for the reference
   * camera.
   *
   * \param[in] I : Image used as background. A display must be associated to this image.
   * \param[in] tracker : Model-based tracker.
   * \param[in] cMo : Pose used to project the 3D model into the image.
   * \param[in] cam : Camera parameters.
   * \param[in] col : Color used to draw the model.
   * \param[in] thickness : Thickness of the lines.
   * \param[in] displayFullModel : If true, the full model is displayed, even the non visible faces.
   */
  static void display(const vpImage<vpRGBa> &I, vpMbTracker &tracker, const vpHomogeneousMatrix &cMo,
                      const vpCameraParameters &cam, const vpColor &col, unsigned int thickness = 1,
                      bool displayFullModel = false);

  /*!
   * Display the features used during the last tracking. With a vpMbGenericTracker, the features of the reference
   * camera are displayed.
   *
   * Depending on the tracker type, the features are:
   * - the moving-edges, with a color that depends on their state: green when the site is used, blue when it is
   *   rejected because of a contrast problem, purple when it is rejected because of a threshold problem, red when
   *   it is rejected by the robust estimator, cyan when it is too near from another site, yellow otherwise;
   * - the KLT points, drawn as a red cross with their id;
   * - the depth normal features, drawn as a blue arrow.
   *
   * \param[in] I : Image used as background. A display must be associated to this image.
   * \param[in] tracker : Model-based tracker.
   * \param[in] thickness : Thickness of the depth normal arrows.
   */
  static void displayFeatures(const vpImage<unsigned char> &I, vpMbTracker &tracker, unsigned int thickness = 1);

  /*!
   * Display the features used during the last tracking. See the grayscale version for the meaning of the colors.
   *
   * \param[in] I : Image used as background. A display must be associated to this image.
   * \param[in] tracker : Model-based tracker.
   * \param[in] thickness : Thickness of the depth normal arrows.
   */
  static void displayFeatures(const vpImage<vpRGBa> &I, vpMbTracker &tracker, unsigned int thickness = 1);

#if defined(VISP_HAVE_MODULE_GUI)
  /*!
   * Initialize the tracker by clicking in the image on the pixels that correspond to the 3D points whose
   * coordinates are extracted from a file. In this file, comments starting with # character are allowed. 3D point
   * coordinates are expressed in meter in the object frame with their X, Y and Z values.
   * The structure of this file is the following:
   * \verbatim
   * # 3D point coordinates
   * 4                 # Number of points in the file (minimum is four)
   * 0.01 0.01 0.01    # \
   * ...               #  | 3D coordinates in the object frame (X, Y, Z)
   * 0.01 -0.01 -0.01  # /
   * \endverbatim
   *
   * If a pose was saved by a previous initialization (see vpMbTracker::setPoseSavingFilename()), the model is first
   * displayed at this pose: a left click validates it, a right click allows to click on the points.
   *
   * \param[in] I : Image where the user has to click. A display must be associated to this image.
   * \param[inout] tracker : Model-based tracker to initialize.
   * \param[in] initFile : File containing the coordinates of at least 4 3D points the user has to click in the
   * image. This file should have .init extension (ie teabox.init).
   * \param[in] displayHelp : Optional display of an image (.ppm, .pgm, .jpg, .jpeg, .png) that should have the
   * same generic name as the init file (ie teabox.ppm or teabox.png). This image may be used to show where to click.
   * This functionality is only available if visp_io module is used.
   * \param[in] od_M_o : Optional transformation matrix to transform 3D points expressed in the original object
   * frame to the desired object frame.
   *
   * \exception vpException::ioError : The file specified in \e initFile doesn't exist.
   */
  static void initClick(const vpImage<unsigned char> &I, vpMbTracker &tracker, const std::string &initFile,
                        bool displayHelp = false, const vpHomogeneousMatrix &od_M_o = vpHomogeneousMatrix());

  /*!
   * Initialize the tracker by clicking in the image. See the grayscale version for more details.
   *
   * \param[in] I_color : Image where the user has to click. A display must be associated to this image.
   * \param[inout] tracker : Model-based tracker to initialize.
   * \param[in] initFile : File containing the coordinates of at least 4 3D points the user has to click in the
   * image.
   * \param[in] displayHelp : Optional display of an image that shows where to click.
   * \param[in] od_M_o : Optional transformation matrix to transform 3D points expressed in the original object
   * frame to the desired object frame.
   */
  static void initClick(const vpImage<vpRGBa> &I_color, vpMbTracker &tracker, const std::string &initFile,
                        bool displayHelp = false, const vpHomogeneousMatrix &od_M_o = vpHomogeneousMatrix());

  /*!
   * Initialize the tracker by clicking in the image on the pixels that correspond to the 3D points whose
   * coordinates are given in \e points3D_list.
   *
   * \param[in] I : Image where the user has to click. A display must be associated to this image.
   * \param[inout] tracker : Model-based tracker to initialize.
   * \param[in] points3D_list : List of at least 4 3D points with coordinates expressed in meters in the object
   * frame.
   * \param[in] displayFile : Path to the image used to display the help. This image may be used to show where to
   * click. This functionality is only available if visp_io module is used.
   */
  static void initClick(const vpImage<unsigned char> &I, vpMbTracker &tracker,
                        const std::vector<vpPoint> &points3D_list, const std::string &displayFile = "");

  /*!
   * Initialize the tracker by clicking in the image on the pixels that correspond to the 3D points whose
   * coordinates are given in \e points3D_list.
   *
   * \param[in] I_color : Image where the user has to click. A display must be associated to this image.
   * \param[inout] tracker : Model-based tracker to initialize.
   * \param[in] points3D_list : List of at least 4 3D points with coordinates expressed in meters in the object
   * frame.
   * \param[in] displayFile : Path to the image used to display the help.
   */
  static void initClick(const vpImage<vpRGBa> &I_color, vpMbTracker &tracker, const std::vector<vpPoint> &points3D_list,
                        const std::string &displayFile = "");
#endif

#ifndef DOXYGEN_SHOULD_SKIP_THIS
protected:
#if defined(VISP_HAVE_MODULE_GUI)
  static void initClick(const vpImage<unsigned char> *const I, const vpImage<vpRGBa> *const I_color,
                        vpMbTracker &tracker, const std::string &initFile, bool displayHelp,
                        const vpHomogeneousMatrix &od_M_o);
  static void initClick(const vpImage<unsigned char> *const I, const vpImage<vpRGBa> *const I_color,
                        vpMbTracker &tracker, const std::vector<vpPoint> &points3D_list,
                        const std::string &displayFile);
#endif
  template <class Type>
  static void displayModel(const vpImage<Type> &I, vpMbTracker &tracker, const vpHomogeneousMatrix &cMo,
                           const vpCameraParameters &cam, const vpColor &col, unsigned int thickness,
                           bool displayFullModel);
  template <class Type>
  static void displayFeaturesImpl(const vpImage<Type> &I, vpMbTracker &tracker, unsigned int thickness);

  friend class vpMbTracker;
#endif // DOXYGEN_SHOULD_SKIP_THIS
};

END_VISP_NAMESPACE

#endif
