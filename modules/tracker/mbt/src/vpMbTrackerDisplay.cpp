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
 * \file vpMbTrackerDisplay.cpp
 * \brief Display and interactive initialization of a model-based tracker.
 */

#include <fstream>
#include <iostream>
#include <sstream>

#include <visp3/core/vpDisplay.h>
#include <visp3/core/vpImageConvert.h>
#include <visp3/core/vpIoTools.h>
#include <visp3/core/vpPixelMeterConversion.h>
#include <visp3/mbt/vpMbGenericTracker.h>
#include <visp3/mbt/vpMbTracker.h>
#include <visp3/mbt/vpMbTrackerDisplay.h>
#include <visp3/me/vpMeSite.h>
#include <visp3/vision/vpPose.h>
#ifdef VISP_HAVE_MODULE_GUI
#include <visp3/gui/vpDisplayFactory.h>
#endif
#ifdef VISP_HAVE_MODULE_IO
#include <visp3/io/vpImageIo.h>
#endif

BEGIN_VISP_NAMESPACE

#ifndef DOXYGEN_SHOULD_SKIP_THIS
template <class Type>
void vpMbTrackerDisplay::displayModel(const vpImage<Type> &I, vpMbTracker &tracker, const vpHomogeneousMatrix &cMo,
                                      const vpCameraParameters &cam, const vpColor &col, unsigned int thickness,
                                      bool displayFullModel)
{
  std::vector<std::vector<double> > models =
      tracker.getModelForDisplay(I.getWidth(), I.getHeight(), cMo, cam, displayFullModel);
  size_t models_size = models.size();
  for (size_t i = 0; i < models_size; ++i) {
    // The first element is the primitive type
    int type = static_cast<int>(models[i][0]);
    switch (type) {
    case 0: {
      // Line
      vpImagePoint ip1(models[i][1], models[i][2]);
      vpImagePoint ip2(models[i][3], models[i][4]);
      vpDisplay::displayLine(I, ip1, ip2, col, thickness);
      break;
    }
    case 1: {
      // Ellipse
      vpImagePoint center(models[i][1], models[i][2]);
      double n20 = models[i][3];
      double n11 = models[i][4];
      double n02 = models[i][5];
      vpDisplay::displayEllipse(I, center, n20, n11, n02, true, col, thickness);
      break;
    }
    default:
      break;
    }
  }

#ifdef VISP_HAVE_OGRE
  // Display the Ogre view used for the visibility test
  vpMbTracker *ogre_tracker = &tracker;
  vpMbGenericTracker *generic_tracker = dynamic_cast<vpMbGenericTracker *>(&tracker);
  if (generic_tracker != nullptr) {
    // With a generic tracker, consider the tracker of the reference camera
    std::map<std::string, vpMbGenericTracker::TrackerWrapper *>::const_iterator it =
        generic_tracker->m_mapOfTrackers.find(generic_tracker->m_referenceCameraName);
    ogre_tracker = (it != generic_tracker->m_mapOfTrackers.end()) ? it->second : nullptr;
  }
  bool use_ogre = (ogre_tracker != nullptr) && ogre_tracker->useOgre;
  vpMbGenericTracker::TrackerWrapper *wrapper = dynamic_cast<vpMbGenericTracker::TrackerWrapper *>(ogre_tracker);
  if (use_ogre && (wrapper != nullptr)) {
    // Ogre is only used by the edge and KLT trackers
    int edge_klt_type = vpMbGenericTracker::EDGE_TRACKER;
#if defined(VISP_HAVE_MODULE_KLT) && defined(VISP_HAVE_OPENCV) && defined(HAVE_OPENCV_IMGPROC) &&                      \
    defined(HAVE_OPENCV_VIDEO)
    edge_klt_type |= vpMbGenericTracker::KLT_TRACKER;
#endif
    use_ogre = (wrapper->getTrackerType() & edge_klt_type) != 0;
  }
  if (use_ogre) {
    ogre_tracker->faces.displayOgre(cMo);
  }
#endif
}

template <class Type>
void vpMbTrackerDisplay::displayFeaturesImpl(const vpImage<Type> &I, vpMbTracker &tracker, unsigned int thickness)
{
  const unsigned int me_cross_size = 3;
  const unsigned int klt_cross_size = 10;
  const unsigned int arrow_w = 4, arrow_h = 2;
  std::vector<std::vector<double> > features = tracker.getFeaturesForDisplay();
  size_t features_size = features.size();
  for (size_t i = 0; i < features_size; ++i) {
    // The first element is the feature type
    int type = static_cast<int>(features[i][0]);
    switch (type) {
    case 0: {
      // Moving-edge
      vpImagePoint ip(features[i][1], features[i][2]);
      int state = static_cast<int>(features[i][3]);
      vpColor color;
      switch (state) {
      case vpMeSite::NO_SUPPRESSION:
        color = vpColor::green;
        break;
      case vpMeSite::CONTRAST:
        color = vpColor::blue;
        break;
      case vpMeSite::THRESHOLD:
        color = vpColor::purple;
        break;
      case vpMeSite::M_ESTIMATOR:
        color = vpColor::red;
        break;
      case vpMeSite::TOO_NEAR:
        color = vpColor::cyan;
        break;
      default:
        color = vpColor::yellow;
      }
      vpDisplay::displayCross(I, ip, me_cross_size, color, 1);
      break;
    }
    case 1: {
      // KLT point with its id
      vpImagePoint ip1(features[i][1], features[i][2]);
      vpDisplay::displayCross(I, ip1, klt_cross_size, vpColor::red);

      vpImagePoint ip2(features[i][3], features[i][4]);
      std::stringstream ss;
      ss << features[i][5];
      vpDisplay::displayText(I, ip2, ss.str(), vpColor::red);
      break;
    }
    case 2:
    case 3: {
      // Depth normal: 2 for the desired normal, 3 for the current one
      vpImagePoint im_centroid(features[i][1], features[i][2]);
      vpImagePoint im_extremity(features[i][3], features[i][4]);
      const vpColor &color = (type == 2) ? vpColor::blue : vpColor::red;
      vpDisplay::displayArrow(I, im_centroid, im_extremity, color, arrow_w, arrow_h, thickness);
      break;
    }
    default:
      break;
    }
  }
}
#endif // DOXYGEN_SHOULD_SKIP_THIS

void vpMbTrackerDisplay::display(const vpImage<unsigned char> &I, vpMbTracker &tracker, const vpHomogeneousMatrix &cMo,
                                 const vpCameraParameters &cam, const vpColor &col, unsigned int thickness,
                                 bool displayFullModel)
{
  displayModel(I, tracker, cMo, cam, col, thickness, displayFullModel);
}

void vpMbTrackerDisplay::display(const vpImage<vpRGBa> &I, vpMbTracker &tracker, const vpHomogeneousMatrix &cMo,
                                 const vpCameraParameters &cam, const vpColor &col, unsigned int thickness,
                                 bool displayFullModel)
{
  displayModel(I, tracker, cMo, cam, col, thickness, displayFullModel);
}

void vpMbTrackerDisplay::displayFeatures(const vpImage<unsigned char> &I, vpMbTracker &tracker, unsigned int thickness)
{
  displayFeaturesImpl(I, tracker, thickness);
}

void vpMbTrackerDisplay::displayFeatures(const vpImage<vpRGBa> &I, vpMbTracker &tracker, unsigned int thickness)
{
  displayFeaturesImpl(I, tracker, thickness);
}

#if defined(VISP_HAVE_MODULE_GUI)
void vpMbTrackerDisplay::initClick(const vpImage<unsigned char> &I, vpMbTracker &tracker, const std::string &initFile,
                                   bool displayHelp, const vpHomogeneousMatrix &od_M_o)
{
  initClick(&I, nullptr, tracker, initFile, displayHelp, od_M_o);
}

void vpMbTrackerDisplay::initClick(const vpImage<vpRGBa> &I_color, vpMbTracker &tracker, const std::string &initFile,
                                   bool displayHelp, const vpHomogeneousMatrix &od_M_o)
{
  initClick(nullptr, &I_color, tracker, initFile, displayHelp, od_M_o);
}

void vpMbTrackerDisplay::initClick(const vpImage<unsigned char> &I, vpMbTracker &tracker,
                                   const std::vector<vpPoint> &points3D_list, const std::string &displayFile)
{
  initClick(&I, nullptr, tracker, points3D_list, displayFile);
}

void vpMbTrackerDisplay::initClick(const vpImage<vpRGBa> &I_color, vpMbTracker &tracker,
                                   const std::vector<vpPoint> &points3D_list, const std::string &displayFile)
{
  initClick(nullptr, &I_color, tracker, points3D_list, displayFile);
}

#ifndef DOXYGEN_SHOULD_SKIP_THIS
void vpMbTrackerDisplay::initClick(const vpImage<unsigned char> *const I, const vpImage<vpRGBa> *const I_color,
                                   vpMbTracker &tracker, const std::string &initFile, bool displayHelp,
                                   const vpHomogeneousMatrix &od_M_o)
{
  vpHomogeneousMatrix last_cMo;
  vpPoseVector init_pos;
  vpImagePoint ip;
  vpMouseButton::vpMouseButtonType button = vpMouseButton::button1;

  std::string ext = ".init";
  std::string str_pose = "";
  size_t pos = initFile.rfind(ext);

  // Load the last poses from files
  std::fstream finitpos;
  std::stringstream ss;
  if (tracker.poseSavingFilename.empty()) {
    if (pos != std::string::npos)
      str_pose = initFile.substr(0, pos) + ".0.pos";
    else
      str_pose = initFile + ".0.pos";

    finitpos.open(str_pose.c_str(), std::ios::in);
    ss << str_pose;
  } else {
    finitpos.open(tracker.poseSavingFilename.c_str(), std::ios::in);
    ss << tracker.poseSavingFilename;
  }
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

    if (I) {
      vpDisplay::display(*I);
      displayModel(*I, tracker, last_cMo, tracker.m_cam, vpColor::green, 1, true);
      vpDisplay::displayFrame(*I, last_cMo, tracker.m_cam, 0.05, vpColor::green);
      vpDisplay::flush(*I);
    } else {
      vpDisplay::display(*I_color);
      displayModel(*I_color, tracker, last_cMo, tracker.m_cam, vpColor::green, 1, true);
      vpDisplay::displayFrame(*I_color, last_cMo, tracker.m_cam, 0.05, vpColor::green);
      vpDisplay::flush(*I_color);
    }

    std::cout << "No modification : left click " << std::endl;
    std::cout << "Modify initial pose : right click " << std::endl;

    if (I) {
      int display_scaling = static_cast<int>(vpDisplay::getDownScalingFactor(*I));
      vpDisplay::displayText(*I, 15 * display_scaling, 10 * display_scaling,
                             "Left click to validate, right click to modify initial pose", vpColor::red);

      vpDisplay::flush(*I);

      while (!vpDisplay::getClick(*I, ip, button)) {
      }
    } else {
      int display_scaling = static_cast<int>(vpDisplay::getDownScalingFactor(*I_color));
      vpDisplay::displayText(*I_color, 15 * display_scaling, 10 * display_scaling,
                             "Left click to validate, right click to modify initial pose", vpColor::red);

      vpDisplay::flush(*I_color);

      while (!vpDisplay::getClick(*I_color, ip, button)) {
      }
    }
  }

  if (!finitpos.fail() && button == vpMouseButton::button1) {
    tracker.m_cMo = last_cMo;
  } else {
    vpDisplay *d_help = nullptr;

    if (I) {
      vpDisplay::display(*I);
      vpDisplay::flush(*I);
    } else {
      vpDisplay::display(*I_color);
      vpDisplay::flush(*I_color);
    }

    vpPose pose;

    pose.clearPoint();

#ifdef VISP_HAVE_MODULE_IO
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
          const int winXPos = I != nullptr ? I->display->getWindowXPosition() : I_color->display->getWindowXPosition();
          const int winYPos = I != nullptr ? I->display->getWindowYPosition() : I_color->display->getWindowYPosition();
          unsigned int width = I != nullptr ? I->getWidth() : I_color->getWidth();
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
#else  // #ifdef VISP_HAVE_MODULE_IO
    (void)(displayHelp);
#endif // #ifdef VISP_HAVE_MODULE_IO

    // Clear string stream that previously contained the path to the "object.0.pos" file.
    ss.str(std::string());

    // file parser
    // number of points
    // X Y Z
    // X Y Z
    if (pos != std::string::npos) {
      ss << initFile;
    } else {
      ss << initFile;
      ss << ".init";
    }

    std::vector<vpPoint> points_3D;
    std::vector<std::string> vectorOfInitFilename;
    tracker.m_nbInitPoints = 0;
    tracker.loadInitFile(ss.str(), vectorOfInitFilename, true, od_M_o, points_3D);

    bool isWellInit = false;
    while (!isWellInit) {
      std::vector<vpImagePoint> mem_ip;
      for (unsigned int i = 0; i < points_3D.size(); i++) {
        std::ostringstream text;
        text << "Click on point " << i + 1;
        if (I) {
          int display_scaling = static_cast<int>(vpDisplay::getDownScalingFactor(*I));
          vpDisplay::display(*I);
          vpDisplay::displayText(*I, 15 * display_scaling, 10 * display_scaling, text.str(), vpColor::red);
          for (unsigned int k = 0; k < mem_ip.size(); k++) {
            vpDisplay::displayCross(*I, mem_ip[k], 13 * static_cast<unsigned int>(display_scaling), vpColor::green, 1);
          }
          vpDisplay::flush(*I);
        } else {
          int display_scaling = static_cast<int>(vpDisplay::getDownScalingFactor(*I_color));
          vpDisplay::display(*I_color);
          vpDisplay::displayText(*I_color, 15 * display_scaling, 10 * display_scaling, text.str(), vpColor::red);
          for (unsigned int k = 0; k < mem_ip.size(); k++) {
            vpDisplay::displayCross(*I_color, mem_ip[k], 13 * static_cast<unsigned int>(display_scaling),
                                    vpColor::green, 1);
          }
          vpDisplay::flush(*I_color);
        }

        std::cout << "Click on point " << i + 1 << " ";
        double x = 0, y = 0;
        if (I) {
          vpDisplay::getClick(*I, ip);
          mem_ip.push_back(ip);
          vpDisplay::flush(*I);
        } else {
          vpDisplay::getClick(*I_color, ip);
          mem_ip.push_back(ip);
          vpDisplay::flush(*I_color);
        }
        vpPixelMeterConversion::convertPoint(tracker.m_cam, ip, x, y);
        points_3D[i].set_x(x);
        points_3D[i].set_y(y);

        std::cout << "with 2D coordinates: " << ip << std::endl;

        pose.addPoint(points_3D[i]); // and added to the pose computation point list
      }
      if (I) {
        vpDisplay::flush(*I);
        vpDisplay::display(*I);
      } else {
        vpDisplay::flush(*I_color);
        vpDisplay::display(*I_color);
      }

      pose.computePose(vpPose::DEMENTHON_LAGRANGE_VIRTUAL_VS, tracker.m_cMo);

      if (I) {

        displayModel(*I, tracker, tracker.m_cMo, tracker.m_cam, vpColor::green, 1, true);
        int display_scaling = static_cast<int>(vpDisplay::getDownScalingFactor(*I));
        vpDisplay::displayText(*I, 15 * display_scaling, 10 * display_scaling,
                               "Left click to validate, right click to re initialize object", vpColor::red);

        vpDisplay::flush(*I);

        button = vpMouseButton::button1;
        while (!vpDisplay::getClick(*I, ip, button)) {
        }

        if (button == vpMouseButton::button1) {
          isWellInit = true;
        } else {
          pose.clearPoint();
          vpDisplay::display(*I);
          vpDisplay::flush(*I);
        }
      } else {
        displayModel(*I_color, tracker, tracker.m_cMo, tracker.m_cam, vpColor::green, 1, true);
        int display_scaling = static_cast<int>(vpDisplay::getDownScalingFactor(*I_color));
        vpDisplay::displayText(*I_color, 15 * display_scaling, 10 * display_scaling,
                               "Left click to validate, right click to re initialize object", vpColor::red);

        vpDisplay::flush(*I_color);

        button = vpMouseButton::button1;
        while (!vpDisplay::getClick(*I_color, ip, button)) {
        }

        if (button == vpMouseButton::button1) {
          isWellInit = true;
        } else {
          pose.clearPoint();
          vpDisplay::display(*I_color);
          vpDisplay::flush(*I_color);
        }
      }
    }
    if (I)
      vpDisplay::displayFrame(*I, tracker.m_cMo, tracker.m_cam, 0.05, vpColor::red);
    else
      vpDisplay::displayFrame(*I_color, tracker.m_cMo, tracker.m_cam, 0.05, vpColor::red);

    // save the pose into file
    if (tracker.poseSavingFilename.empty())
      tracker.savePose(str_pose);
    else
      tracker.savePose(tracker.poseSavingFilename);

    if (d_help != nullptr) {
      delete d_help;
      d_help = nullptr;
    }
  }

  std::cout << "cMo : " << std::endl << tracker.m_cMo << std::endl;

  if (I)
    tracker.init(*I);
  else {
    vpImageConvert::convert(*I_color, tracker.m_I);
    tracker.init(tracker.m_I);
  }
}

void vpMbTrackerDisplay::initClick(const vpImage<unsigned char> *const I, const vpImage<vpRGBa> *const I_color,
                                   vpMbTracker &tracker, const std::vector<vpPoint> &points3D_list,
                                   const std::string &displayFile)
{
  if (I) {
    vpDisplay::display(*I);
    vpDisplay::flush(*I);
  } else {
    vpDisplay::display(*I_color);
    vpDisplay::flush(*I_color);
  }

  vpDisplay *d_help = nullptr;

  vpPose pose;
  std::vector<vpPoint> P;
  for (unsigned int i = 0; i < points3D_list.size(); i++)
    P.push_back(vpPoint(points3D_list[i].get_oX(), points3D_list[i].get_oY(), points3D_list[i].get_oZ()));

#ifdef VISP_HAVE_MODULE_IO
  vpImage<vpRGBa> Iref;
  // Display window creation and initialisation
  if (vpIoTools::checkFilename(displayFile)) {
    try {
      std::cout << "Load image to help initialization: " << displayFile << std::endl;
#if defined(VISP_HAVE_X11)
      d_help = new vpDisplayX;
#elif defined(VISP_HAVE_GDI)
      d_help = new vpDisplayGDI;
#elif defined VISP_HAVE_OPENCV
      d_help = new vpDisplayOpenCV;
#endif

      vpImageIo::read(Iref, displayFile);
#if defined(VISP_HAVE_X11) || defined(VISP_HAVE_GDI) || defined(VISP_HAVE_OPENCV)
      if (I) {
        d_help->init(Iref, I->display->getWindowXPosition() + static_cast<int>(I->getWidth()) + 80,
                     I->display->getWindowYPosition(), "Where to initialize...");
      } else {
        d_help->init(Iref, I_color->display->getWindowXPosition() + static_cast<int>(I_color->getWidth()) + 80,
                     I_color->display->getWindowYPosition(), "Where to initialize...");
      }
      vpDisplay::display(Iref);
      vpDisplay::flush(Iref);
#endif
    } catch (...) {
      if (d_help != nullptr) {
        delete d_help;
        d_help = nullptr;
      }
    }
  }
#else  // #ifdef VISP_HAVE_MODULE_IO
  (void)(displayFile);
#endif // #ifdef VISP_HAVE_MODULE_IO

  vpImagePoint ip;
  bool isWellInit = false;
  while (!isWellInit) {
    for (unsigned int i = 0; i < points3D_list.size(); i++) {
      std::cout << "Click on point " << i + 1 << std::endl;
      double x = 0, y = 0;
      if (I) {
        vpDisplay::getClick(*I, ip);
        vpDisplay::displayCross(*I, ip, 5, vpColor::green);
        vpDisplay::flush(*I);
      } else {
        vpDisplay::getClick(*I_color, ip);
        vpDisplay::displayCross(*I_color, ip, 5, vpColor::green);
        vpDisplay::flush(*I_color);
      }
      vpPixelMeterConversion::convertPoint(tracker.m_cam, ip, x, y);
      P[i].set_x(x);
      P[i].set_y(y);

      std::cout << "Click on point " << ip << std::endl;

      if (I) {
        vpDisplay::displayPoint(*I, ip, vpColor::green); // display target point
      } else {
        vpDisplay::displayPoint(*I_color, ip, vpColor::green); // display target point
      }
      pose.addPoint(P[i]); // and added to the pose computation point list
    }
    if (I) {
      vpDisplay::flush(*I);
    } else {
      vpDisplay::flush(*I_color);
    }

    pose.computePose(vpPose::DEMENTHON_LAGRANGE_VIRTUAL_VS, tracker.m_cMo);

    if (I) {
      displayModel(*I, tracker, tracker.m_cMo, tracker.m_cam, vpColor::green, 1, true);
      int display_scaling = static_cast<int>(vpDisplay::getDownScalingFactor(*I));
      vpDisplay::displayText(*I, 15 * display_scaling, 10 * display_scaling,
                             "left click to validate, right click to re initialize object", vpColor::red);

      vpDisplay::flush(*I);

      vpMouseButton::vpMouseButtonType button = vpMouseButton::button1;
      while (!vpDisplay::getClick(*I, ip, button)) {
      }

      if (button == vpMouseButton::button1) {
        isWellInit = true;
      } else {
        pose.clearPoint();
        vpDisplay::display(*I);
        vpDisplay::flush(*I);
      }
    } else {
      displayModel(*I_color, tracker, tracker.m_cMo, tracker.m_cam, vpColor::green, 1, true);
      int display_scaling = static_cast<int>(vpDisplay::getDownScalingFactor(*I_color));
      vpDisplay::displayText(*I_color, 15 * display_scaling, 10 * display_scaling,
                             "left click to validate, right click to re initialize object", vpColor::red);

      vpDisplay::flush(*I_color);

      vpMouseButton::vpMouseButtonType button = vpMouseButton::button1;
      while (!vpDisplay::getClick(*I_color, ip, button)) {
      }

      if (button == vpMouseButton::button1) {
        isWellInit = true;
      } else {
        pose.clearPoint();
        vpDisplay::display(*I_color);
        vpDisplay::flush(*I_color);
      }
    }
  }

  if (I) {
    vpDisplay::displayFrame(*I, tracker.m_cMo, tracker.m_cam, 0.05, vpColor::red);
  } else {
    vpDisplay::displayFrame(*I_color, tracker.m_cMo, tracker.m_cam, 0.05, vpColor::red);
  }

  if (d_help != nullptr) {
    delete d_help;
    d_help = nullptr;
  }

  if (I)
    tracker.init(*I);
  else {
    vpImageConvert::convert(*I_color, tracker.m_I);
    tracker.init(tracker.m_I);
  }
}
#endif // DOXYGEN_SHOULD_SKIP_THIS
#endif // VISP_HAVE_MODULE_GUI

END_VISP_NAMESPACE
