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
 * \file vpMbGenericTrackerDisplay.h
 * \brief Display and interactive initialization of a vpMbGenericTracker.
 */

#ifndef VP_MB_GENERIC_TRACKER_DISPLAY_H
#define VP_MB_GENERIC_TRACKER_DISPLAY_H

#include <map>
#include <string>

#include <visp3/core/vpConfig.h>
#include <visp3/mbt/vpMbTrackerDisplay.h>

BEGIN_VISP_NAMESPACE

class vpMbGenericTracker;

/*!
 * \class vpMbGenericTrackerDisplay
 * \ingroup group_mbt_trackers
 *
 * \brief Display and interactive initialization of a vpMbGenericTracker.
 *
 * This class gathers static functions that separate the display and the click-based initialization from the
 * tracking done in vpMbGenericTracker. They are always available, even when ViSP is built without the display
 * embedded in the trackers (CMake option `BUILD_EMBEDDED_DISPLAY=OFF`, meaning that `VISP_BUILD_EMBEDDED_DISPLAY`
 * macro is not defined in vpConfig.h).
 *
 * In addition to the functions inherited from vpMbTrackerDisplay that consider the reference camera, it allows
 * to display and initialize a stereo or a multi-camera tracker.
 *
 * \code
 * vpMbGenericTracker tracker;
 * ...
 * vpMbGenericTrackerDisplay::initClick(I, tracker, "object.init", true); // Initialization by user clicks
 * while (...) {
 *   vpDisplay::display(I);
 *   tracker.track(I);
 *   tracker.getPose(cMo);
 *   vpMbGenericTrackerDisplay::displayFeatures(I, tracker);
 *   vpMbGenericTrackerDisplay::display(I, tracker, cMo, cam, vpColor::red, 2);
 *   vpDisplay::flush(I);
 * }
 * \endcode
 *
 * \warning To effectively display the drawings a call to vpDisplay::flush() is needed.
 */
class VISP_EXPORT vpMbGenericTrackerDisplay : public vpMbTrackerDisplay
{
public:
  using vpMbTrackerDisplay::display;
  using vpMbTrackerDisplay::displayFeatures;
#if defined(VISP_HAVE_MODULE_GUI)
  using vpMbTrackerDisplay::initClick;
#endif

  /*!
   * Display the 3D model of a stereo tracker.
   *
   * \param[in] I1 : Image of the first camera. A display must be associated to this image.
   * \param[in] I2 : Image of the second camera. A display must be associated to this image.
   * \param[in] tracker : Generic model-based tracker with two cameras.
   * \param[in] c1Mo : Pose used to project the 3D model into the first image.
   * \param[in] c2Mo : Pose used to project the 3D model into the second image.
   * \param[in] cam1 : Parameters of the first camera.
   * \param[in] cam2 : Parameters of the second camera.
   * \param[in] color : Color used to draw the model.
   * \param[in] thickness : Thickness of the lines.
   * \param[in] displayFullModel : If true, the full model is displayed, even the non visible faces.
   */
  static void display(const vpImage<unsigned char> &I1, const vpImage<unsigned char> &I2, vpMbGenericTracker &tracker,
                      const vpHomogeneousMatrix &c1Mo, const vpHomogeneousMatrix &c2Mo, const vpCameraParameters &cam1,
                      const vpCameraParameters &cam2, const vpColor &color, unsigned int thickness = 1,
                      bool displayFullModel = false);

  /*!
   * Display the 3D model of a stereo tracker. See the grayscale version for the parameters.
   */
  static void display(const vpImage<vpRGBa> &I1, const vpImage<vpRGBa> &I2, vpMbGenericTracker &tracker,
                      const vpHomogeneousMatrix &c1Mo, const vpHomogeneousMatrix &c2Mo, const vpCameraParameters &cam1,
                      const vpCameraParameters &cam2, const vpColor &color, unsigned int thickness = 1,
                      bool displayFullModel = false);

  /*!
   * Display the 3D model of a multi-camera tracker, only in the given images.
   *
   * \param[in] mapOfImages : Map of images, indexed by camera name.
   * \param[in] tracker : Generic model-based tracker.
   * \param[in] mapOfCameraPoses : Map of camera poses, indexed by camera name.
   * \param[in] mapOfCameraParameters : Map of camera parameters, indexed by camera name.
   * \param[in] col : Color used to draw the model.
   * \param[in] thickness : Thickness of the lines.
   * \param[in] displayFullModel : If true, the full model is displayed, even the non visible faces.
   */
  static void display(const std::map<std::string, const vpImage<unsigned char> *> &mapOfImages,
                      vpMbGenericTracker &tracker, const std::map<std::string, vpHomogeneousMatrix> &mapOfCameraPoses,
                      const std::map<std::string, vpCameraParameters> &mapOfCameraParameters, const vpColor &col,
                      unsigned int thickness = 1, bool displayFullModel = false);

  /*!
   * Display the 3D model of a multi-camera tracker, only in the given images. See the grayscale version for the
   * parameters.
   */
  static void display(const std::map<std::string, const vpImage<vpRGBa> *> &mapOfImages, vpMbGenericTracker &tracker,
                      const std::map<std::string, vpHomogeneousMatrix> &mapOfCameraPoses,
                      const std::map<std::string, vpCameraParameters> &mapOfCameraParameters, const vpColor &col,
                      unsigned int thickness = 1, bool displayFullModel = false);

  /*!
   * Display the features used during the last tracking by each camera, only in the given images.
   * See vpMbTrackerDisplay::displayFeatures() for the meaning of the colors.
   *
   * \param[in] mapOfImages : Map of images, indexed by camera name.
   * \param[in] tracker : Generic model-based tracker.
   * \param[in] thickness : Thickness of the depth normal arrows.
   */
  static void displayFeatures(const std::map<std::string, const vpImage<unsigned char> *> &mapOfImages,
                              vpMbGenericTracker &tracker, unsigned int thickness = 1);

  /*!
   * Display the features used during the last tracking by each camera, only in the given images.
   * See vpMbTrackerDisplay::displayFeatures() for the meaning of the colors.
   *
   * \param[in] mapOfImages : Map of images, indexed by camera name.
   * \param[in] tracker : Generic model-based tracker.
   * \param[in] thickness : Thickness of the depth normal arrows.
   */
  static void displayFeatures(const std::map<std::string, const vpImage<vpRGBa> *> &mapOfImages,
                              vpMbGenericTracker &tracker, unsigned int thickness = 1);

  /*!
   * Display the features used during the last tracking by a stereo configuration.
   * The features of the first camera are displayed in \e I1, those of the second camera in \e I2.
   * See vpMbTrackerDisplay::displayFeatures() for the meaning of the colors.
   *
   * \param[in] I1 : Image of the first camera.
   * \param[in] I2 : Image of the second camera.
   * \param[in] tracker : Generic model-based tracker with two cameras.
   * \param[in] thickness : Thickness of the depth normal arrows.
   */
  static void displayFeatures(const vpImage<unsigned char> &I1, const vpImage<unsigned char> &I2,
                              vpMbGenericTracker &tracker, unsigned int thickness = 1);

  /*!
   * Display the features used during the last tracking by a stereo configuration.
   * The features of the first camera are displayed in \e I1, those of the second camera in \e I2.
   * See vpMbTrackerDisplay::displayFeatures() for the meaning of the colors.
   *
   * \param[in] I1 : Image of the first camera.
   * \param[in] I2 : Image of the second camera.
   * \param[in] tracker : Generic model-based tracker with two cameras.
   * \param[in] thickness : Thickness of the depth normal arrows.
   */
  static void displayFeatures(const vpImage<vpRGBa> &I1, const vpImage<vpRGBa> &I2, vpMbGenericTracker &tracker,
                              unsigned int thickness = 1);

#if defined(VISP_HAVE_MODULE_GUI)
  /*!
   * Initialize a stereo tracker by clicking in each image on the pixels that correspond to the 3D points whose
   * coordinates are extracted from the init files. See vpMbTrackerDisplay::initClick() for the format of the init
   * files.
   *
   * \param[in] I1 : Image of the first camera where the user has to click.
   * \param[in] I2 : Image of the second camera where the user has to click.
   * \param[inout] tracker : Generic model-based tracker with two cameras.
   * \param[in] initFile1 : Init file for the first camera.
   * \param[in] initFile2 : Init file for the second camera.
   * \param[in] displayHelp : Optional display of an image that shows where to click.
   * \param[in] T1 : Optional transformation matrix to transform 3D points in \a initFile1 expressed in the original
   * object frame to the desired object frame.
   * \param[in] T2 : Optional transformation matrix to transform 3D points in \a initFile2 expressed in the original
   * object frame to the desired object frame.
   *
   * \exception vpException::initializationError : If the tracker has not two cameras.
   */
  static void initClick(const vpImage<unsigned char> &I1, const vpImage<unsigned char> &I2, vpMbGenericTracker &tracker,
                        const std::string &initFile1, const std::string &initFile2, bool displayHelp = false,
                        const vpHomogeneousMatrix &T1 = vpHomogeneousMatrix(),
                        const vpHomogeneousMatrix &T2 = vpHomogeneousMatrix());

  /*!
   * Initialize a stereo tracker by clicking in each image. See the grayscale version for the parameters.
   */
  static void initClick(const vpImage<vpRGBa> &I_color1, const vpImage<vpRGBa> &I_color2, vpMbGenericTracker &tracker,
                        const std::string &initFile1, const std::string &initFile2, bool displayHelp = false,
                        const vpHomogeneousMatrix &T1 = vpHomogeneousMatrix(),
                        const vpHomogeneousMatrix &T2 = vpHomogeneousMatrix());

  /*!
   * Initialize a multi-camera tracker by clicking in the images. The cameras that have no init file are
   * initialized from the reference camera pose and the camera transformation matrices that have to be set before
   * (see vpMbGenericTracker::setCameraTransformationMatrix()).
   *
   * \param[in] mapOfImages : Map of images, indexed by camera name. An image is required for each camera.
   * \param[inout] tracker : Generic model-based tracker.
   * \param[in] mapOfInitFiles : Map of init files, indexed by camera name. An init file is required for the
   * reference camera.
   * \param[in] displayHelp : Optional display of an image that shows where to click.
   * \param[in] mapOfT : Optional map of transformation matrices to transform 3D points expressed in the original
   * object frame to the desired object frame.
   */
  static void
  initClick(const std::map<std::string, const vpImage<unsigned char> *> &mapOfImages, vpMbGenericTracker &tracker,
            const std::map<std::string, std::string> &mapOfInitFiles, bool displayHelp = false,
            const std::map<std::string, vpHomogeneousMatrix> &mapOfT = std::map<std::string, vpHomogeneousMatrix>());

  /*!
   * Initialize a multi-camera tracker by clicking in the images. See the grayscale version for the parameters.
   */
  static void
  initClick(const std::map<std::string, const vpImage<vpRGBa> *> &mapOfImages, vpMbGenericTracker &tracker,
            const std::map<std::string, std::string> &mapOfInitFiles, bool displayHelp = false,
            const std::map<std::string, vpHomogeneousMatrix> &mapOfT = std::map<std::string, vpHomogeneousMatrix>());
#endif

#ifndef DOXYGEN_SHOULD_SKIP_THIS
protected:
  template <class Type>
  static void displayStereo(const vpImage<Type> &I1, const vpImage<Type> &I2, vpMbGenericTracker &tracker,
                            const vpHomogeneousMatrix &c1Mo, const vpHomogeneousMatrix &c2Mo,
                            const vpCameraParameters &cam1, const vpCameraParameters &cam2, const vpColor &color,
                            unsigned int thickness, bool displayFullModel);
  template <class Type>
  static void displayMap(const std::map<std::string, const vpImage<Type> *> &mapOfImages, vpMbGenericTracker &tracker,
                         const std::map<std::string, vpHomogeneousMatrix> &mapOfCameraPoses,
                         const std::map<std::string, vpCameraParameters> &mapOfCameraParameters, const vpColor &col,
                         unsigned int thickness, bool displayFullModel);
  template <class Type>
  static void displayFeaturesStereo(const vpImage<Type> &I1, const vpImage<Type> &I2, vpMbGenericTracker &tracker,
                                    unsigned int thickness);
  template <class Type>
  static void displayFeaturesMap(const std::map<std::string, const vpImage<Type> *> &mapOfImages,
                                 vpMbGenericTracker &tracker, unsigned int thickness);
#if defined(VISP_HAVE_MODULE_GUI)
  template <class Type>
  static void initClickStereo(const vpImage<Type> &I1, const vpImage<Type> &I2, vpMbGenericTracker &tracker,
                              const std::string &initFile1, const std::string &initFile2, bool displayHelp,
                              const vpHomogeneousMatrix &T1, const vpHomogeneousMatrix &T2);
  template <class Type>
  static void initClickMap(const std::map<std::string, const vpImage<Type> *> &mapOfImages, vpMbGenericTracker &tracker,
                           const std::map<std::string, std::string> &mapOfInitFiles, bool displayHelp,
                           const std::map<std::string, vpHomogeneousMatrix> &mapOfT);
  static void initFromImage(vpMbTracker &tracker, const vpImage<unsigned char> &I);
  static void initFromImage(vpMbTracker &tracker, const vpImage<vpRGBa> &I_color);
#endif
#endif // DOXYGEN_SHOULD_SKIP_THIS
};

END_VISP_NAMESPACE

#endif
