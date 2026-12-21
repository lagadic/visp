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
 * \file vpRBTrackerDisplay.cpp
 * \brief Display and interactive initialization of the Render-Based Tracker.
 */

#include <visp3/rbt/vpRBTrackerDisplay.h>

#if defined(VISP_HAVE_PANDA3D)

#include <fstream>
#include <iostream>
#include <sstream>

#include <visp3/core/vpDisplay.h>
#include <visp3/core/vpIoTools.h>
#include <visp3/core/vpPixelMeterConversion.h>
#include <visp3/core/vpPoint.h>
#include <visp3/core/vpPoseVector.h>
#include <visp3/core/vpTime.h>
#include <visp3/rbt/vpObjectMask.h>
#include <visp3/rbt/vpRBFeatureTracker.h>
#include <visp3/rbt/vpRBInitializationHelper.h>
#include <visp3/rbt/vpRBTracker.h>
#include <visp3/vision/vpPose.h>

#if defined(VISP_HAVE_MODULE_IO)
#include <visp3/io/vpImageIo.h>
#endif

#if defined(VISP_HAVE_MODULE_GUI)
#include <visp3/gui/vpDisplayFactory.h>
#endif

BEGIN_VISP_NAMESPACE

void vpRBTrackerDisplay::display(const vpImage<unsigned char> &I, const vpImage<vpRGBa> &IRGB,
                                 const vpImage<unsigned char> &depth, vpRBTracker &tracker)
{
  if (tracker.m_currentFrame.renders.normals.getSize() == 0) {
    return;
  }

  if (tracker.m_displaySilhouette) {
    displaySilhouette(IRGB, tracker, tracker.m_currentFrame);
  }

  for (std::shared_ptr<vpRBFeatureTracker> &featureTracker : tracker.m_trackers) {
    if (featureTracker->featuresShouldBeDisplayed()) {
      featureTracker->display(tracker.m_currentFrame.cam, I, IRGB, depth);
    }
  }
}

void vpRBTrackerDisplay::displayMask(vpImage<unsigned char> &Imask, const vpRBTracker &tracker)
{
  if (tracker.m_mask) {
    tracker.m_mask->display(tracker.m_currentFrame.mask, Imask);
  }
}

void vpRBTrackerDisplay::displaySilhouette(const vpImage<unsigned char> &I, vpRBTracker &tracker,
                                           const vpRBFeatureTrackerInput &frame)
{
  displaySilhouetteImpl(I, tracker, frame);
}

void vpRBTrackerDisplay::displaySilhouette(const vpImage<vpRGBa> &I, vpRBTracker &tracker,
                                           const vpRBFeatureTrackerInput &frame)
{
  displaySilhouetteImpl(I, tracker, frame);
}

template <typename T>
void vpRBTrackerDisplay::displaySilhouetteImpl(const vpImage<T> &I, vpRBTracker &tracker,
                                               const vpRBFeatureTrackerInput &frame)
{
  if (tracker.shouldRenderSilhouette()) {
    const vpImage<unsigned char> &Isilhouette = frame.renders.isSilhouette;
    const vpRect bb = tracker.m_renderer.getBoundingBox();
    for (unsigned int r = std::max(bb.getTop(), 0.); (r < bb.getBottom()) && (r < I.getRows()); ++r) {
      for (unsigned int c = std::max(bb.getLeft(), 0.); (c < bb.getRight()) && (c < I.getCols()); ++c) {
        if (Isilhouette[r][c] != 0) {
          vpDisplay::displayPoint(I, vpImagePoint(r, c), vpColor::green);
        }
      }
    }
  }
}

#if defined(VISP_HAVE_MODULE_GUI)
void vpRBTrackerDisplay::initClick(const vpImage<unsigned char> &I, vpRBTracker &tracker, const std::string &initFile,
                                   bool displayHelp)
{
  initClickImpl(I, tracker, initFile, displayHelp);
}

void vpRBTrackerDisplay::initClick(const vpImage<vpRGBa> &I, vpRBTracker &tracker, const std::string &initFile,
                                   bool displayHelp)
{
  initClickImpl(I, tracker, initFile, displayHelp);
}

template <typename T>
void vpRBTrackerDisplay::initClickImpl(const vpImage<T> &I, vpRBTracker &tracker, const std::string &initFile,
                                       bool displayHelp)
{
  std::cout << "Starting init click!" << std::endl;
  vpRBInitializationHelper helper;
  helper.setCameraParameters(tracker.m_cam);
  const vpCameraParameters &cam = helper.m_cam;

  vpHomogeneousMatrix last_cMo;
  vpPoseVector init_pos;
  vpImagePoint ip;
  vpMouseButton::vpMouseButtonType button = vpMouseButton::button1;

  std::string ext = ".init";
  std::string str_pose = "";
  size_t pos = initFile.rfind(ext);

  // Load the last poses from files
  std::fstream finitpos;
  std::ifstream finit;
  std::stringstream ss;
  if (pos != std::string::npos) {
    str_pose = initFile.substr(0, pos) + ".0.pos";
  } else {
    str_pose = initFile + ".0.pos";
  }

  finitpos.open(str_pose.c_str(), std::ios::in);
  ss << str_pose;

  if (finitpos.fail()) {
    std::cout << "Cannot read " << ss.str() << std::endl << "cMo set to identity" << std::endl;
    last_cMo.eye();
  } else {
    for (unsigned int i = 0; i < 6; i += 1) {
      finitpos >> init_pos[i];
    }

    finitpos.close();
    last_cMo.buildFrom(init_pos);

    std::cout << "Tracker initial pose read from " << ss.str() << ": " << std::endl << last_cMo << std::endl;

    vpDisplay::display(I);
    // Display the projection of the model at the pose read from file, as after a click initialization
    vpRBFeatureTrackerInput frame;
    tracker.updateRender(frame, last_cMo);
    displaySilhouette(I, tracker, frame);
    vpDisplay::displayFrame(I, last_cMo, cam, 0.05, vpColor::none);
    vpDisplay::flush(I);

    std::cout << "No modification : left click " << std::endl;
    std::cout << "Modify initial pose : right click " << std::endl;

    vpDisplay::displayText(I, 15, 10, "left click to validate, right click to modify initial pose", vpColor::red);

    vpDisplay::flush(I);

    while (!vpDisplay::getClick(I, ip, button)) {
      vpTime::sleepMs(10);
    }
  }

  if (!finitpos.fail() && button == vpMouseButton::button1) {
    helper.m_cMo = last_cMo;
  } else {
    vpDisplay *d_help = nullptr;

    vpDisplay::display(I);
    vpDisplay::flush(I);

    vpPose pose;

    pose.clearPoint();

    // Clear string stream that previously contained the path to the "object.0.pos" file.
    ss.str(std::string());

    // file parser
    // number of points
    // X Y Z
    // X Y Z
    ss << initFile;
    if (pos == std::string::npos) {
      ss << ".init";
    }

    std::cout << "Load 3D points from: " << ss.str() << std::endl;
    finit.open(ss.str());
    if (finit.fail()) {
      std::cout << "Cannot read " << ss.str() << std::endl;
      throw vpException(vpException::ioError, "Cannot open render-based tracker init file %s", ss.str().c_str());
    }

#if defined(VISP_HAVE_MODULE_IO)
    // Display window creation and initialisation
    try {
      if (displayHelp) {
        const std::string imgExtVec[] = {".ppm", ".pgm", ".jpg", ".jpeg", ".png"};
        std::string dispF;
        bool foundHelpImg = false;
        if (pos != std::string::npos) {
          for (size_t i = 0; i < 5 && !foundHelpImg; i++) {
            dispF = initFile.substr(0, pos) + imgExtVec[i];
            foundHelpImg = vpIoTools::checkFilename(dispF);
          }
        } else {
          for (size_t i = 0; i < 5 && !foundHelpImg; i++) {
            dispF = initFile + imgExtVec[i];
            foundHelpImg = vpIoTools::checkFilename(dispF);
          }
        }

        if (foundHelpImg) {
          std::cout << "Load image to help initialization: " << dispF << std::endl;

          d_help = vpDisplayFactory::allocateDisplay();

          vpImage<vpRGBa> Iref;
          vpImageIo::read(Iref, dispF);
#if defined(VISP_HAVE_DISPLAY)
          const int winXPos = I.display->getWindowXPosition();
          const int winYPos = I.display->getWindowYPosition();
          unsigned int width = I.getWidth();
          d_help->init(Iref, winXPos + static_cast<int>(width) + 80, winYPos, "Where to initialize...");
          vpDisplay::display(Iref);
          vpDisplay::flush(Iref);
#endif
        }
      }
    } catch (...) {
      if (d_help != nullptr) {
        delete d_help;
        d_help = nullptr;
      }
    }
#else
    (void)(displayHelp);
#endif
    // skip lines starting with # as comment
    helper.removeCommentsAndEmptyLines(finit);

    unsigned int n3d;
    finit >> n3d;
    finit.ignore(256, '\n'); // skip the rest of the line
    std::cout << "Number of 3D points  " << n3d << std::endl;
    if (n3d > 100000) {
      throw vpException(vpException::badValue, "In %s file, the number of 3D points exceed the max allowed",
                        ss.str().c_str());
    }

    std::vector<vpPoint> P(n3d);
    for (unsigned int i = 0; i < n3d; i++) {
      // skip lines starting with # as comment
      helper.removeCommentsAndEmptyLines(finit);

      vpColVector pt_3d(4, 1.0);
      finit >> pt_3d[0];
      finit >> pt_3d[1];
      finit >> pt_3d[2];
      finit.ignore(256, '\n'); // skip the rest of the line

      std::cout << "Point " << i + 1 << " with 3D coordinates: " << pt_3d[0] << " " << pt_3d[1] << " " << pt_3d[2]
                << std::endl;

      P[i].setWorldCoordinates(pt_3d[0], pt_3d[1], pt_3d[2]); // (X,Y,Z)
    }

    finit.close();

    bool isWellInit = false;
    while (!isWellInit) {
      std::vector<vpImagePoint> mem_ip;
      for (unsigned int i = 0; i < n3d; i++) {
        std::ostringstream text;
        text << "Click on point " << i + 1;

        vpDisplay::display(I);
        vpDisplay::displayText(I, 15, 10, text.str(), vpColor::red);
        for (unsigned int k = 0; k < mem_ip.size(); k++) {
          vpDisplay::displayCross(I, mem_ip[k], 10, vpColor::green, 2);
        }
        vpDisplay::flush(I);

        std::cout << "Click on point " << i + 1 << " ";
        double x = 0, y = 0;

        vpDisplay::getClick(I, ip);
        mem_ip.push_back(ip);
        vpDisplay::flush(I);

        vpPixelMeterConversion::convertPoint(cam, ip, x, y);
        P[i].set_x(x);
        P[i].set_y(y);

        std::cout << "with 2D coordinates: " << ip << std::endl;

        pose.addPoint(P[i]); // and added to the pose computation point list
      }
      vpDisplay::flush(I);
      vpDisplay::display(I);

      std::cout << "Before optim: " << cam << std::endl;
      if (!pose.computePose(vpPose::DEMENTHON_LAGRANGE_VIRTUAL_VS, helper.m_cMo)) {
        std::cout << "Pose computation from points failed!" << std::endl;
        for (unsigned int i = 0; i < n3d; ++i) {
          std::cout << "Point " << i << ": " << std::endl;
          std::cout << " 3D: " << pose.getPoints()[i].get_oP().t() << std::endl;
          std::cout << "2D: " << pose.getPoints()[i].get_x() << ", " << pose.getPoints()[i].get_y() << std::endl;
        }
      }

      vpRBFeatureTrackerInput frame;
      tracker.updateRender(frame, helper.m_cMo);
      displaySilhouette(I, tracker, frame);

      vpDisplay::displayText(I, 15, 10, "left click to validate, right click to re initialize object", vpColor::red);

      vpDisplay::flush(I);

      button = vpMouseButton::button1;
      while (!vpDisplay::getClick(I, ip, button)) {
      }

      if (button == vpMouseButton::button1) {
        isWellInit = true;
      } else {
        pose.clearPoint();
        vpDisplay::display(I);
        vpDisplay::flush(I);
      }
    }
    vpDisplay::displayFrame(I, helper.m_cMo, cam, 0.05, vpColor::none);

    // save the pose into file
    helper.savePose(str_pose);

    if (d_help != nullptr) {
      delete d_help;
      d_help = nullptr;
    }
  }

  tracker.setPose(helper.getPose());
}
#endif

END_VISP_NAMESPACE

#endif
