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
 * \file vpMbGenericTrackerDisplay.cpp
 * \brief Display and interactive initialization of a vpMbGenericTracker.
 */

#include <iostream>

#include <visp3/core/vpImageConvert.h>
#include <visp3/core/vpTrackingException.h>
#include <visp3/mbt/vpMbGenericTracker.h>
#include <visp3/mbt/vpMbGenericTrackerDisplay.h>

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
template <class Type>
void vpMbGenericTrackerDisplay::displayStereo(const vpImage<Type> &I1, const vpImage<Type> &I2,
                                              vpMbGenericTracker &tracker, const vpHomogeneousMatrix &c1Mo,
                                              const vpHomogeneousMatrix &c2Mo, const vpCameraParameters &cam1,
                                              const vpCameraParameters &cam2, const vpColor &color,
                                              unsigned int thickness, bool displayFullModel)
{
  if (tracker.m_mapOfTrackers.size() == 2) {
    std::map<std::string, vpMbGenericTracker::TrackerWrapper *>::const_iterator it = tracker.m_mapOfTrackers.begin();
    vpMbTrackerDisplay::display(I1, *it->second, c1Mo, cam1, color, thickness, displayFullModel);
    ++it;
    vpMbTrackerDisplay::display(I2, *it->second, c2Mo, cam2, color, thickness, displayFullModel);
  } else {
    std::cerr << "The tracker is not set as a stereo configuration! There are " << tracker.m_mapOfTrackers.size()
              << " cameras!" << std::endl;
  }
}

template <class Type>
void vpMbGenericTrackerDisplay::displayMap(const std::map<std::string, const vpImage<Type> *> &mapOfImages,
                                           vpMbGenericTracker &tracker,
                                           const std::map<std::string, vpHomogeneousMatrix> &mapOfCameraPoses,
                                           const std::map<std::string, vpCameraParameters> &mapOfCameraParameters,
                                           const vpColor &col, unsigned int thickness, bool displayFullModel)
{
  // Display only for the given images
  typename std::map<std::string, const vpImage<Type> *>::const_iterator it_img = mapOfImages.begin();
  for (; it_img != mapOfImages.end(); ++it_img) {
    std::map<std::string, vpMbGenericTracker::TrackerWrapper *>::const_iterator it_tracker =
        tracker.m_mapOfTrackers.find(it_img->first);
    std::map<std::string, vpHomogeneousMatrix>::const_iterator it_camPose = mapOfCameraPoses.find(it_img->first);
    std::map<std::string, vpCameraParameters>::const_iterator it_cam = mapOfCameraParameters.find(it_img->first);

    if ((it_tracker != tracker.m_mapOfTrackers.end()) && (it_camPose != mapOfCameraPoses.end()) &&
        (it_cam != mapOfCameraParameters.end())) {
      vpMbTrackerDisplay::display(*it_img->second, *it_tracker->second, it_camPose->second, it_cam->second, col,
                                  thickness, displayFullModel);
    } else {
      std::cerr << "Missing elements for image:" << it_img->first << "!" << std::endl;
    }
  }
}

template <class Type>
void vpMbGenericTrackerDisplay::displayFeaturesMap(const std::map<std::string, const vpImage<Type> *> &mapOfImages,
                                                   vpMbGenericTracker &tracker, unsigned int thickness)
{
  typename std::map<std::string, const vpImage<Type> *>::const_iterator it_img = mapOfImages.begin();
  for (; it_img != mapOfImages.end(); ++it_img) {
    std::map<std::string, vpMbGenericTracker::TrackerWrapper *>::const_iterator it_tracker =
        tracker.m_mapOfTrackers.find(it_img->first);
    if (it_tracker != tracker.m_mapOfTrackers.end()) {
      vpMbTrackerDisplay::displayFeatures(*it_img->second, *it_tracker->second, thickness);
    }
  }
}

template <class Type>
void vpMbGenericTrackerDisplay::displayFeaturesStereo(const vpImage<Type> &I1, const vpImage<Type> &I2,
                                                      vpMbGenericTracker &tracker, unsigned int thickness)
{
  if (tracker.m_mapOfTrackers.size() == 2) {
    std::map<std::string, vpMbGenericTracker::TrackerWrapper *>::const_iterator it = tracker.m_mapOfTrackers.begin();
    vpMbTrackerDisplay::displayFeatures(I1, *it->second, thickness);
    ++it;
    vpMbTrackerDisplay::displayFeatures(I2, *it->second, thickness);
  } else {
    std::cerr << "The tracker is not set as a stereo configuration! There are " << tracker.m_mapOfTrackers.size()
              << " cameras!" << std::endl;
  }
}
#endif // DOXYGEN_SHOULD_SKIP_THIS

void vpMbGenericTrackerDisplay::display(const vpImage<unsigned char> &I1, const vpImage<unsigned char> &I2,
                                        vpMbGenericTracker &tracker, const vpHomogeneousMatrix &c1Mo,
                                        const vpHomogeneousMatrix &c2Mo, const vpCameraParameters &cam1,
                                        const vpCameraParameters &cam2, const vpColor &color, unsigned int thickness,
                                        bool displayFullModel)
{
  displayStereo(I1, I2, tracker, c1Mo, c2Mo, cam1, cam2, color, thickness, displayFullModel);
}

void vpMbGenericTrackerDisplay::display(const vpImage<vpRGBa> &I1, const vpImage<vpRGBa> &I2,
                                        vpMbGenericTracker &tracker, const vpHomogeneousMatrix &c1Mo,
                                        const vpHomogeneousMatrix &c2Mo, const vpCameraParameters &cam1,
                                        const vpCameraParameters &cam2, const vpColor &color, unsigned int thickness,
                                        bool displayFullModel)
{
  displayStereo(I1, I2, tracker, c1Mo, c2Mo, cam1, cam2, color, thickness, displayFullModel);
}

void vpMbGenericTrackerDisplay::display(const std::map<std::string, const vpImage<unsigned char> *> &mapOfImages,
                                        vpMbGenericTracker &tracker,
                                        const std::map<std::string, vpHomogeneousMatrix> &mapOfCameraPoses,
                                        const std::map<std::string, vpCameraParameters> &mapOfCameraParameters,
                                        const vpColor &col, unsigned int thickness, bool displayFullModel)
{
  displayMap(mapOfImages, tracker, mapOfCameraPoses, mapOfCameraParameters, col, thickness, displayFullModel);
}

void vpMbGenericTrackerDisplay::display(const std::map<std::string, const vpImage<vpRGBa> *> &mapOfImages,
                                        vpMbGenericTracker &tracker,
                                        const std::map<std::string, vpHomogeneousMatrix> &mapOfCameraPoses,
                                        const std::map<std::string, vpCameraParameters> &mapOfCameraParameters,
                                        const vpColor &col, unsigned int thickness, bool displayFullModel)
{
  displayMap(mapOfImages, tracker, mapOfCameraPoses, mapOfCameraParameters, col, thickness, displayFullModel);
}

void vpMbGenericTrackerDisplay::displayFeatures(
    const std::map<std::string, const vpImage<unsigned char> *> &mapOfImages, vpMbGenericTracker &tracker,
    unsigned int thickness)
{
  displayFeaturesMap(mapOfImages, tracker, thickness);
}

void vpMbGenericTrackerDisplay::displayFeatures(const std::map<std::string, const vpImage<vpRGBa> *> &mapOfImages,
                                                vpMbGenericTracker &tracker, unsigned int thickness)
{
  displayFeaturesMap(mapOfImages, tracker, thickness);
}

void vpMbGenericTrackerDisplay::displayFeatures(const vpImage<unsigned char> &I1, const vpImage<unsigned char> &I2,
                                                vpMbGenericTracker &tracker, unsigned int thickness)
{
  displayFeaturesStereo(I1, I2, tracker, thickness);
}

void vpMbGenericTrackerDisplay::displayFeatures(const vpImage<vpRGBa> &I1, const vpImage<vpRGBa> &I2,
                                                vpMbGenericTracker &tracker, unsigned int thickness)
{
  displayFeaturesStereo(I1, I2, tracker, thickness);
}

#if defined(VISP_HAVE_MODULE_GUI)
#ifndef DOXYGEN_SHOULD_SKIP_THIS
template <class Type>
void vpMbGenericTrackerDisplay::initClickStereo(const vpImage<Type> &I1, const vpImage<Type> &I2,
                                                vpMbGenericTracker &tracker, const std::string &initFile1,
                                                const std::string &initFile2, bool displayHelp,
                                                const vpHomogeneousMatrix &T1, const vpHomogeneousMatrix &T2)
{
  if (tracker.m_mapOfTrackers.size() == 2) {
    std::map<std::string, vpMbGenericTracker::TrackerWrapper *>::const_iterator it = tracker.m_mapOfTrackers.begin();
    vpMbTrackerDisplay::initClick(I1, *it->second, initFile1, displayHelp, T1);

    ++it;
    vpMbTrackerDisplay::initClick(I2, *it->second, initFile2, displayHelp, T2);

    it = tracker.m_mapOfTrackers.find(tracker.m_referenceCameraName);
    if (it != tracker.m_mapOfTrackers.end()) {
      // Set the reference cMo
      it->second->getPose(tracker.m_cMo);
    }
  } else {
    throw vpException(vpTrackingException::initializationError,
                      "Cannot initClick()! Require two cameras but there are %d cameras!",
                      tracker.m_mapOfTrackers.size());
  }
}

template <class Type>
void vpMbGenericTrackerDisplay::initClickMap(const std::map<std::string, const vpImage<Type> *> &mapOfImages,
                                             vpMbGenericTracker &tracker,
                                             const std::map<std::string, std::string> &mapOfInitFiles, bool displayHelp,
                                             const std::map<std::string, vpHomogeneousMatrix> &mapOfT)
{
  std::map<std::string, vpMbGenericTracker::TrackerWrapper *>::const_iterator it_tracker =
      tracker.m_mapOfTrackers.find(tracker.m_referenceCameraName);
  typename std::map<std::string, const vpImage<Type> *>::const_iterator it_img =
      mapOfImages.find(tracker.m_referenceCameraName);
  std::map<std::string, std::string>::const_iterator it_initFile = mapOfInitFiles.find(tracker.m_referenceCameraName);

  if ((it_tracker != tracker.m_mapOfTrackers.end()) && (it_img != mapOfImages.end()) &&
      (it_initFile != mapOfInitFiles.end())) {
    vpMbTracker &ref_tracker = *it_tracker->second;
    std::map<std::string, vpHomogeneousMatrix>::const_iterator it_T = mapOfT.find(it_tracker->first);
    if (it_T != mapOfT.end()) {
      vpMbTrackerDisplay::initClick(*it_img->second, ref_tracker, it_initFile->second, displayHelp, it_T->second);
    } else {
      vpMbTrackerDisplay::initClick(*it_img->second, ref_tracker, it_initFile->second, displayHelp);
    }
    ref_tracker.getPose(tracker.m_cMo);
  } else {
    throw vpException(vpTrackingException::initializationError, "Cannot initClick for the reference camera!");
  }

  // Vector of missing initFile for cameras
  std::vector<std::string> vectorOfMissingCameraPoses;

  // Set pose for the specified cameras
  for (it_tracker = tracker.m_mapOfTrackers.begin(); it_tracker != tracker.m_mapOfTrackers.end(); ++it_tracker) {
    if (it_tracker->first != tracker.m_referenceCameraName) {
      it_img = mapOfImages.find(it_tracker->first);
      it_initFile = mapOfInitFiles.find(it_tracker->first);

      if ((it_img != mapOfImages.end()) && (it_initFile != mapOfInitFiles.end())) {
        // InitClick for the current camera
        vpMbTrackerDisplay::initClick(*it_img->second, *it_tracker->second, it_initFile->second, displayHelp);
      } else {
        vectorOfMissingCameraPoses.push_back(it_tracker->first);
      }
    }
  }

  // Init for cameras that do not have an initFile
  std::vector<std::string>::const_iterator it = vectorOfMissingCameraPoses.begin();
  for (; it != vectorOfMissingCameraPoses.end(); ++it) {
    it_img = mapOfImages.find(*it);
    std::map<std::string, vpHomogeneousMatrix>::const_iterator it_camTrans =
        tracker.m_mapOfCameraTransformationMatrix.find(*it);

    if ((it_img != mapOfImages.end()) && (it_camTrans != tracker.m_mapOfCameraTransformationMatrix.end())) {
      vpMbTracker &cur_tracker = *tracker.m_mapOfTrackers[*it];
      cur_tracker.m_cMo = it_camTrans->second * tracker.m_cMo;
      initFromImage(cur_tracker, *it_img->second);
    } else {
      throw vpException(vpTrackingException::initializationError,
                        "Missing image or missing camera transformation "
                        "matrix! Cannot set the pose for camera: %s!",
                        it->c_str());
    }
  }
}

void vpMbGenericTrackerDisplay::initFromImage(vpMbTracker &tracker, const vpImage<unsigned char> &I)
{
  tracker.init(I);
}

void vpMbGenericTrackerDisplay::initFromImage(vpMbTracker &tracker, const vpImage<vpRGBa> &I_color)
{
  vpImageConvert::convert(I_color, tracker.m_I);
  tracker.init(tracker.m_I);
}
#endif // DOXYGEN_SHOULD_SKIP_THIS

void vpMbGenericTrackerDisplay::initClick(const vpImage<unsigned char> &I1, const vpImage<unsigned char> &I2,
                                          vpMbGenericTracker &tracker, const std::string &initFile1,
                                          const std::string &initFile2, bool displayHelp, const vpHomogeneousMatrix &T1,
                                          const vpHomogeneousMatrix &T2)
{
  initClickStereo(I1, I2, tracker, initFile1, initFile2, displayHelp, T1, T2);
}

void vpMbGenericTrackerDisplay::initClick(const vpImage<vpRGBa> &I_color1, const vpImage<vpRGBa> &I_color2,
                                          vpMbGenericTracker &tracker, const std::string &initFile1,
                                          const std::string &initFile2, bool displayHelp, const vpHomogeneousMatrix &T1,
                                          const vpHomogeneousMatrix &T2)
{
  initClickStereo(I_color1, I_color2, tracker, initFile1, initFile2, displayHelp, T1, T2);
}

void vpMbGenericTrackerDisplay::initClick(const std::map<std::string, const vpImage<unsigned char> *> &mapOfImages,
                                          vpMbGenericTracker &tracker,
                                          const std::map<std::string, std::string> &mapOfInitFiles, bool displayHelp,
                                          const std::map<std::string, vpHomogeneousMatrix> &mapOfT)
{
  initClickMap(mapOfImages, tracker, mapOfInitFiles, displayHelp, mapOfT);
}

void vpMbGenericTrackerDisplay::initClick(const std::map<std::string, const vpImage<vpRGBa> *> &mapOfImages,
                                          vpMbGenericTracker &tracker,
                                          const std::map<std::string, std::string> &mapOfInitFiles, bool displayHelp,
                                          const std::map<std::string, vpHomogeneousMatrix> &mapOfT)
{
  initClickMap(mapOfImages, tracker, mapOfInitFiles, displayHelp, mapOfT);
}
#endif // VISP_HAVE_MODULE_GUI

END_VISP_NAMESPACE
