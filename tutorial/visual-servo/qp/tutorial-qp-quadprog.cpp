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
 *
 * Description:
 * Simulation of a 2D visual servoing using 4 points as visual feature.
 */

/*!
  \example tutorial-qp-quadprog.cpp

  \brief Simulation of a 2D visual servoing:

  Simulation of a 2D visual servoing:
  - servo on 4 points with cartesian coordinates,
  - eye-in-hand control law,
  - joint velocities are computed,
  - display internal camera view and an external view.

  Interaction matrix is the one computed with the desired features.

*/

#include <visp3/core/vpConfig.h>
#include <visp3/core/vpDebug.h>

#if defined(VISP_HAVE_THREADS) && defined(VISP_HAVE_DISPLAY) \
  && (defined(VISP_HAVE_LAPACK) || defined(VISP_HAVE_EIGEN3) || defined(VISP_HAVE_OPENCV)) \
  && (VISP_CXX_STANDARD >= VISP_CXX_STANDARD_11)


#include <ctime>
#include <stdio.h>
#include <stdlib.h>

#include <visp3/core/vpCameraParameters.h>
#include <visp3/core/vpHomogeneousMatrix.h>
#include <visp3/core/vpImage.h>
#include <visp3/core/vpImagePoint.h>
#include <visp3/core/vpIoTools.h>
#include <visp3/core/vpMath.h>
#include <visp3/core/vpMeterPixelConversion.h>
#include <visp3/core/vpQuadProg.h>
#include <visp3/gui/vpDisplayFactory.h>
#include <visp3/gui/vpPlot.h>
#include <visp3/io/vpParseArgv.h>
#include <visp3/robot/vpSimulatorViper850.h>
#include <visp3/visual_features/vpFeatureBuilder.h>
#include <visp3/visual_features/vpFeaturePoint.h>
#include <visp3/vs/vpServo.h>
#include <visp3/vs/vpServoDisplay.h>

#include <chrono>
#include <iostream>
#include <memory>

// List of allowed command line options
#define GETOPTARGS "cdhu:g:fmlv"

#ifdef ENABLE_VISP_NAMESPACE
using namespace VISP_NAMESPACE_NAME;
#endif

// ---------------------------------------------------------------------------
// Compute the manipulability and its gradient
// ---------------------------------------------------------------------------
class Manipulability
{
public:
  Manipulability(const vpSimulatorViper850 &model)
    : model_(model)
  {}

  double manipulability(const vpColVector &q) const
  {
    vpMatrix J;
    model_.get_eJe(q, J);
    const double det = (J * J.transpose()).det();
    return std::sqrt(std::max(det, 0.0));
  }

  vpMatrix gradient(const vpColVector &q) const
  {
    const double eps = 1e-6;
    const unsigned int nv = static_cast<unsigned int>(model_.getNDof());
    vpMatrix grad(1U, nv);
    for (unsigned int i = 0; i < nv; ++i) {
      vpColVector qp = q, qm = q;
      qp[i] += eps;
      qm[i] -= eps;
      grad[0][i] = (manipulability(qp) - manipulability(qm)) / (2 * eps);
    }
    return grad;
  }

private:
  const vpSimulatorViper850 &model_;
  vpMatrix J_;
};

// ---------------------------------------------------------------------------
// Display the trajectory of the points in the image
// ---------------------------------------------------------------------------
void display_trajectory(const vpImage<unsigned char> &I, const std::vector<vpFeaturePoint> &p,
                        const vpCameraParameters &cam, std::vector<std::vector<vpImagePoint> > &traj)
{
  const unsigned int thickness = 3;
  const double min_dist = 1.; // Minimal distance in pixels between two successive positions kept in the trajectory
  traj.resize(p.size());
  for (size_t i = 0; i < p.size(); ++i) {
    vpImagePoint ip;
    vpMeterPixelConversion::convertPoint(cam, p[i].get_x(), p[i].get_y(), ip);
    if (traj[i].empty() || (vpImagePoint::distance(traj[i].back(), ip) >= min_dist)) {
      traj[i].push_back(ip);
    }
    for (size_t j = 1; j < traj[i].size(); ++j) {
      vpDisplay::displayLine(I, traj[i][j - 1], traj[i][j], vpColor::green, thickness);
    }
  }
}

void usage(const char *name, const char *badparam);
bool getOptions(int argc, const char **argv, bool &click_allowed, bool &display, std::string &urdf_path, bool &use_manipulability, bool &use_fov, bool &use_limits, double &gain, bool &verbose);

/*!

Print the program options.

  \param name : Program name.
  \param badparam : Bad parameter name.

*/
void usage(const char *name, const char *badparam)
{
  fprintf(stdout, "\n\
Tests a control law with the following characteristics:\n\
- eye-in-hand control\n\
- articular velocity are computed\n\
- servo on 4 points,\n\
- internal and external camera view displays.\n\
          \n\
SYNOPSIS\n\
  %s [-u <urdf_path>] [-g gain] [-m] [-f] [-l] [-v] [-c] [-d] [-h]\n",
          name);

  fprintf(stdout, "\n\
OPTIONS:                                               Default\n\
  -u <path_to_urdf>\n\
     Path towards the URDF of the robot.\n\
  \n\
  -g <gain> \n\
     Gain of the control law. \n\
  \n\
  -m \n\
     Turn off the manipulability constraints and cost.\n\
  \n\
  -f \n\
     Turn off the field of view constraints.\n\
  \n\
  -l \n\
     Turn off the joints velocity and position limits constraints.\n\
                  \n\
  -v \n\
     Activate verbose mode.\n\
                  \n\
  -c\n\
     Disable the mouse click. Useful to automate the \n\
     execution of this program without human intervention.\n\
                  \n\
  -d \n\
     Turn off the display.\n\
                  \n\
  -h\n\
     Print the help.\n");

  if (badparam)
    fprintf(stdout, "\nERROR: Bad parameter [%s]\n", badparam);
}
/*!

Set the program options.

  \param argc : Command line number of parameters.
  \param argv : Array of command line parameters.
  \param display : Display activation.
  \param click_allowed : Click activation.
  \param urdf_path : Path towards the URDF of the robot.
  \param use_manipulability : Dectivate manipulability constraints and cost.
  \param use_fov : Dectivate field of view constraints and cost.
  \param use_limits : Dectivate limits constraints and cost.
  \param verbose: Activate verbose mode.
  \return false if the program has to be stopped, true otherwise.

*/
bool getOptions(int argc, const char **argv, bool &click_allowed, bool &display, std::string &urdf_path, bool &use_manipulability, bool &use_fov, bool &use_limits, double &gain, bool &verbose)
{
  const char *optarg_;
  int c;
  while ((c = vpParseArgv::parse(argc, argv, GETOPTARGS, &optarg_)) > 1) {

    switch (c) {
    case 'c':
      click_allowed = false;
      break;
    case 'd':
      display = false;
      break;
    case 'm':
      use_manipulability = false;
      break;
    case 'v':
      verbose = true;
      break;
    case 'l':
      use_limits = false;
      break;
    case 'g':
      gain = std::atof(optarg_);
      break;
    case 'u':
      urdf_path = std::string(optarg_);
      break;
    case 'f':
      use_fov = false;
      break;
    case 'h':
      usage(argv[0], nullptr);
      return false;

    default:
      usage(argv[0], optarg_);
      return false;
    }
  }

  if ((c == 1) || (c == -1)) {
    // error
    usage(argv[0], nullptr);
    std::cerr << "ERROR: " << std::endl;
    std::cerr << "  Bad argument " << optarg_ << std::endl << std::endl;
    return false;
  }

  return true;
}

int main(int argc, const char **argv)
{
#if (VISP_CXX_STANDARD >= VISP_CXX_STANDARD_11)
  std::shared_ptr<vpDisplay> displayInt;
#else
  vpDisplay *displayInt = nullptr;
#endif
  try {
    bool opt_click_allowed = true;
    bool opt_display = true;
    bool opt_use_manipulability = true;
    bool opt_use_fov = true;
    bool opt_use_limits = true;
    bool opt_verbose = false;
    std::string opt_urdf_path = vpIoTools::createFilePath("urdf", "viper850_sim.urdf");
    double opt_gain = 10.;

    // Read the command line options
    if (getOptions(argc, argv, opt_click_allowed, opt_display, opt_urdf_path, opt_use_manipulability, opt_use_fov, opt_use_limits, opt_gain, opt_verbose) == false) {
      return EXIT_FAILURE;
    }

    //! [Preparing visualization]
    // open a display for the visualization
    vpImage<unsigned char> Iint(480, 640, 255);
    vpPlot *plotter = nullptr;

    if (opt_display) {
#if (VISP_CXX_STANDARD >= VISP_CXX_STANDARD_11)
      displayInt = vpDisplayFactory::createDisplay(Iint, 700, 0, "Internal view");
#else
      displayInt = vpDisplayFactory::allocateDisplay(Iint, 700, 0, "Internal view");
#endif
      plotter = new vpPlot((opt_use_manipulability ? 3 : 2), static_cast<int>(250 * 2), 500, static_cast<int>(Iint.getWidth()) + 80, static_cast<int>(Iint.getHeight()) + 80,
                           "Real time curves plotter");
      plotter->setTitle(0, "Visual features error");
      plotter->setTitle(1, "Camera velocities");
      plotter->initGraph(0, 8);
      plotter->initGraph(1, 6);
      plotter->setLegend(0, 0, "error_feat_p1_x");
      plotter->setLegend(0, 1, "error_feat_p1_y");
      plotter->setLegend(0, 2, "error_feat_p2_x");
      plotter->setLegend(0, 3, "error_feat_p2_y");
      plotter->setLegend(0, 4, "error_feat_p3_x");
      plotter->setLegend(0, 5, "error_feat_p3_y");
      plotter->setLegend(0, 6, "error_feat_p4_x");
      plotter->setLegend(0, 7, "error_feat_p4_y");
      plotter->setLegend(1, 0, "qdot_0");
      plotter->setLegend(1, 1, "qdot_1");
      plotter->setLegend(1, 2, "qdot_2");
      plotter->setLegend(1, 3, "qdot_3");
      plotter->setLegend(1, 4, "qdot_4");
      plotter->setLegend(1, 5, "qdot_5");
      if (opt_use_manipulability) {
        plotter->setTitle(2, "Manipulability m = sqrt(det(J J^T))");
        plotter->initGraph(2, 2);
        plotter->setLegend(2, 0, "m");
        plotter->setLegend(2, 1, "m_{thresh}");
      }
    }
    //! [Preparing visualization]

    //! [Displaying program info]
    std::cout << std::endl;
    std::cout << "----------------------------------------------" << std::endl;
    std::cout << " Test program for QP controller using vpQuadProg of ViSP " << std::endl;
    std::cout << " Eye-in-hand task control, articular velocity are computed" << std::endl;
    std::cout << " Simulation " << std::endl;
    std::cout << " task : servo 4 points " << std::endl;
    std::cout << " constraints:" << std::endl;
    if (opt_use_fov) {
      std::cout << "\t- Field of view" << std::endl;
    }
    if (opt_use_manipulability) {
      std::cout << "\t- Singularity avoidance" << std::endl;
    }
    if (opt_use_limits) {
      std::cout << "\t- Joints limits avoidance" << std::endl;
    }
    if ((!opt_use_limits) && (!opt_use_fov) && (!opt_use_manipulability)) {
      std::cout << "\tNONE" << std::endl;
    }
    std::cout << "----------------------------------------------" << std::endl;
    std::cout << std::endl;
    //! [Displaying program info]

    //! [Creating simulation]
    // sets the initial camera location
    vpHomogeneousMatrix cMo(0.15, -0.1, 1., vpMath::rad(10), vpMath::rad(-10), vpMath::rad(50));

    // Pose of the object in the robot reference frame
    vpHomogeneousMatrix wMo(vpTranslationVector(0.40, 0, -0.15), vpRotationMatrix(vpRxyzVector(-M_PI, 0, M_PI / 2.)));

    // Desired pose
    vpHomogeneousMatrix cdMo(vpHomogeneousMatrix(0.0, 0.0, 0.8, vpMath::rad(0), vpMath::rad(0), vpMath::rad(0)));

    // Declaration of the robot
    vpSimulatorViper850 robot(opt_display);

    // Enlarge the default joint limits
    vpColVector joint_min = robot.getJointMin();
    vpColVector joint_max = robot.getJointMax();
    joint_min[0] = -vpMath::rad(180);
    joint_max[0] = vpMath::rad(180);
    joint_max[1] = vpMath::rad(0);
    joint_max[2] = vpMath::rad(270);
    joint_min[4] = -vpMath::rad(180);
    joint_max[4] = vpMath::rad(180);
    robot.setJointLimit(joint_min, joint_max);

    // Initialise the robot and especially the camera
    robot.init(vpViper850::TOOL_PTGREY_FLEA2_CAMERA, vpCameraParameters::perspectiveProjWithoutDistortion);
    robot.setRobotState(vpRobot::STATE_VELOCITY_CONTROL);

    // Initialise the object for the display part
    robot.initScene(vpWireFrameSimulator::PLATE, vpWireFrameSimulator::D_STANDARD);

    // Set the position of the object, then move the robot to reach the initial pose of the camera relative to the object
    robot.set_fMo(wMo);
    if (!robot.initialiseCameraRelativeToObject(cMo)) {
      std::cout << "Cannot reach the initial camera pose" << std::endl;
      return EXIT_FAILURE;
    }

    // Set the desired position (for the display part)
    robot.setDesiredCameraPosition(cdMo);

    // Modify the default external camera position
    robot.setExternalCameraPosition(
      vpHomogeneousMatrix(vpTranslationVector(-0.4, 0.4, 2), vpRotationMatrix(vpRxyzVector(M_PI / 2, 0, 0))));
    //! [Creating simulation]

    //! [Getting generic info]
    // Get the internal robot's camera parameters
    vpCameraParameters cam;
    robot.getCameraParameters(cam, Iint);

    // ---- Robot model --------------------------------------------------------
    const unsigned int nq = static_cast<unsigned int>(robot.getNDof()), nu = static_cast<unsigned int>(robot.getNDof());
    const double dt_ms = 10.; // 100 Hz loop
    const double dt = dt_ms / 1000.;
    //! [Getting generic info]

    // ---- Initializing the display -------------------------
    if (opt_display) {
      // Get the internal view
      vpDisplay::display(Iint);
      robot.getInternalView(Iint);
      vpDisplay::flush(Iint);
    }

    //! [Getting initial state]
    // ---- Initial state ------------------------------------
    vpColVector q0;
    robot.getPosition(vpRobot::ARTICULAR_FRAME, q0);
    vpHomogeneousMatrix e_M_c;
    robot.get_eMc(e_M_c);
    vpHomogeneousMatrix f_M_o = robot.get_fMo();
    //! [Getting initial state]

    //! [Creating task]
    // ---- Preparing the visual servoing ----------------------------------------------------------
    vpServo task; // To compute the error and the interaction matrix

    // define the task
    // - we want an eye-in-hand control law
    // - articular velocity are computed
    task.setServo(vpServo::EYEINHAND_L_cVe_eJe);
    task.setInteractionMatrixType(vpServo::DESIRED);

    // Set the position of the end-effector frame in the camera frame
    vpVelocityTwistMatrix cVe(e_M_c.inverse());
    task.set_cVe(cVe);

    // Set the task gain
    task.setLambda(opt_gain);

    // Set the Jacobian (expressed in the end-effector frame)
    vpMatrix eJe;
    robot.get_eJe(eJe);
    task.set_eJe(eJe);

    // sets the point coordinates in the object frame
    const unsigned int NB_POINTS = 4;
    std::vector<vpPoint> point(NB_POINTS);
    point[0].setWorldCoordinates(-0.1, -0.1, 0);
    point[1].setWorldCoordinates(0.1, -0.1, 0);
    point[2].setWorldCoordinates(0.1, 0.1, 0);
    point[3].setWorldCoordinates(-0.1, 0.1, 0);

    // sets the desired position of the feature point s*
    std::vector<vpFeaturePoint> p(NB_POINTS);
    std::vector<vpFeaturePoint> pd(NB_POINTS);
    std::vector<vpImagePoint> pd_ip(NB_POINTS);

    for (unsigned int i = 0; i < NB_POINTS; ++i) {
      point[i].track(cMo);
      vpFeatureBuilder::create(p[i], point[i]);

      // Projection of the points
      point[i].track(cdMo);
      vpFeatureBuilder::create(pd[i], point[i]);
      vpMeterPixelConversion::convertPoint(cam, pd[i].get_x(), pd[i].get_y(), pd_ip[i]);

      // Adding the feature to the visual servoing
      task.addFeature(p[i], pd[i]);
    }
    //! [Creating task]

    // Display task information
    if (opt_verbose) {
      task.print();
    }

    //! [Preparing the QP problem]
    // ---- Constraints ----
    // q limits:
    vpColVector qmin = robot.getJointMin();
    vpColVector qmax = robot.getJointMax();
    // velocity limits
    vpColVector umax = vpColVector(nq, 0.5);
    // 4. Box Constraints: Physical Joint Velocity Limits
    const double damper_gain = 0.1;
    const double eta = 0.1 * (qmax.getMaxValue() - qmin.getMinValue());
    const double damper_gain_over_eta = damper_gain / eta;
    vpColVector q_dot_min = -1. * umax; // rad/s
    vpColVector q_dot_max = umax; // rad/s

    // generate a QP problem
    Manipulability manip_cpter(robot);
    const double weight_slack_manip = 1e1; // Penalty for breaking the soft manipulability constraint (slack)
    const double cost_manipulability = 5e-6;  // Weight for smooth null-space posture projection
    const double manip_beta = 0.05; // Step sizing for manipulability optimization step
    const double manip_thresh = manip_cpter.manipulability(q0) / 2.;  // Safety threshold floor for manipulability
    const double fov_margin = 20.0; // pixels
    const double weight_slack_fov = 1e3;  // weight for FoV soft constraint

    unsigned int dim = nu; // We want to find q, which is of size n
    unsigned int n_in(0); // For the moment no inequality constraints, but we could add for instance joint limits avoidance
    if (opt_use_manipulability) {
      ++dim; // We also have a slack variable in the state
      n_in += 2; // two inequalities: one for the manipulability and one for the slack variable
    }
    if (opt_use_fov) {
      ++dim; // slack variable for FoV
      n_in += 17; // 4 points * 4 boundaries + 1 for slack >= 0
    }
    if (opt_use_limits) {
      n_in += 2 * nq; // nq min and nq max limits
    }

    // instantiating QP solver
    vpQuadProg qp;
    vpMatrix H(dim, dim);
    vpColVector g(dim);
    vpMatrix C(n_in, dim);
    vpColVector d(n_in);

    // Slack indices
    int s_manip_idx = opt_use_manipulability ? static_cast<int>(nu) : -1;
    int s_fov_idx = opt_use_fov ? (static_cast<int>(nu) + (opt_use_manipulability ? 1 : 0)) : -1;
    //! [Preparing the QP problem]

    // Logging limits
    if (opt_use_fov) {
      std::cout << "FoV limits (pixels):" << std::endl << "\tHorizontal:\n" << "\t\tmin: " << fov_margin << "\n\t\tmax: " << Iint.getCols() - fov_margin << std::endl << "\tVertical:\n" << "\t\tmin: " << fov_margin << "\n\t\tmax: " << Iint.getRows() - fov_margin << std::endl;
    }
    if (opt_use_manipulability) {
      std::cout << "Manipulability limits:" << std::endl << "\tmin: " << manip_thresh << std::endl;
    }
    if (opt_use_limits) {
      std::cout << "Position limits:" << std::endl << "\tmin: " << qmin.transpose() << "\n\tmax: " << qmax.transpose() << std::endl;
      std::cout << "Velocity limits:" << std::endl << "\tmin: " << q_dot_min.transpose() << "\n\tmax: " << q_dot_max.transpose() << std::endl;
    }

    // ---- Wait for a user click before starting the servo ----
    if (opt_display && opt_click_allowed) {
      vpDisplay::display(Iint);
      robot.getInternalView(Iint);
      vpDisplay::displayText(Iint, 20, 20, "Click to start the servo...", vpColor::green);
      vpServoDisplay::display(task, cam, Iint);
      vpDisplay::flush(Iint);
      std::cout << "Click in the internal view window to start the servo..." << std::endl;
      vpDisplay::getClick(Iint);
    }

    // ---- Main loop ----
    unsigned int iter = 0;
    std::vector<std::vector<vpImagePoint> > traj; // Trajectory of the points in the image
    task.computeControlLaw();
    double squared_error = (task.getError()).sumSquare();
    bool clicked = false;
    vpMatrix grad_manip;

    // loop
    vpColVector result(dim);
    const bool use_equality = false;
    double current_manipulability = -1.;
    int converged = 0;
    const double tol = 1e-6;
    const double squared_error_threshold = 1e-8;
    while ((squared_error > squared_error_threshold) && (!clicked)) {
      ++iter;
      double t_start = vpTime::measureTimeMs();
      //! [Updating state]
      vpColVector q, qdot;
      robot.getPosition(vpRobot::ARTICULAR_FRAME, q);

      // Set the Jacobian (expressed in the end-effector frame)
      // since q is modified eJe is modified
      robot.get_eJe(eJe);
      task.set_eJe(eJe);

      // get the robot position
      vpHomogeneousMatrix f_M_c = robot.get_fMc(q);
      // Compute the position of the object frame in the camera frame
      cMo = f_M_c.inverse() * f_M_o;

      // update new point position and corresponding features
      for (unsigned i = 0; i < 4; i++) {
        point[i].track(cMo);
        // retrieve x,y and Z of the vpPoint structure
        vpFeatureBuilder::create(p[i], point[i]);
      }

      // Resetting H and g that will be used by the QP
      H = 0.;
      g = 0.;

      // Resetting C and u that are used for the constraints
      C = 0;
      d = 0;
      //! [Updating state]

      if (opt_display) {
        vpDisplay::display(Iint);
        robot.getInternalView(Iint);
        vpDisplay::displayText(Iint, 20, 20, "Click to quit or wait until convergence.", vpColor::green);
        display_trajectory(Iint, p, cam, traj);
        vpServoDisplay::display(task, cam, Iint);
        vpDisplay::flush(Iint);
        if (opt_display && opt_click_allowed) {
          clicked = vpDisplay::getClick(Iint, false);
        }
      }

      double t_start_qp_visu = vpTime::measureTimeMs();
      //! [Computing IBVS contribution]
      task.computeError();
      task.computeInteractionMatrix();
      vpMatrix Jtask = task.getInteractionMatrix() * cVe * eJe;
      vpMatrix JtaskT = Jtask.transpose();
      vpMatrix JtastT_Jtask = JtaskT * Jtask;
      const double alpha = 1e-4;
      vpMatrix I;
      I.eye(JtastT_Jtask.getRows());
      vpMatrix H_visual = JtastT_Jtask + alpha * I;
      vpColVector e = task.getError();
      H.insert(H_visual, 0, 0);
      vpColVector g_visual = task.lambda.getLastValue() * JtaskT * e;
      g.insert(0, g_visual);
      //! [Computing IBVS contribution]

      //! [Adding slack terms]
      if (opt_use_manipulability) {
        H[static_cast<unsigned int>(s_manip_idx)][static_cast<unsigned int>(s_manip_idx)] = weight_slack_manip;
      }
      if (opt_use_fov) {
        H[static_cast<unsigned int>(s_fov_idx)][static_cast<unsigned int>(s_fov_idx)] = weight_slack_fov;
      }
      //! [Adding slack terms]

      //! [Manipulability cost term]
      double t_start_qp_manip = vpTime::measureTimeMs();
      if (opt_use_manipulability) {
        grad_manip = manip_cpter.gradient(q);
        for (unsigned int i = 0; i < nu; ++i) {
          g[i] -= cost_manipulability * manip_beta * grad_manip[0][i];
        }
      }
      //! [Manipulability cost term]

      //! [Transforming into vpQuadProg formulation]
      vpMatrix Q;
      vpColVector r;
      vpQuadProg::fromCanonicalCost(H, g, Q, r);
      //! [Transforming into vpQuadProg formulation]

      //! [Manipulability constraint]
      unsigned int row = 0;
      if (opt_use_manipulability) {
        // m(q) + dt * grad_m * q_dot + dt * s_manip >= m_thresh
        // <=> -grad_m * q_dot - s_manip <= (m(q) - m_thresh) / dt
        C.insert(-grad_manip, row, 0);
        C[row][s_manip_idx] = -1.;
        current_manipulability = manip_cpter.manipulability(q);
        d[row] = (current_manipulability - manip_thresh) / dt;
        row++;

        C[row][s_manip_idx] = -1.;
        d[row] = 0.;
        row++;
      }
      //! [Manipulability constraint]

      //! [FoV constraint]
      double t_start_qp_fov = vpTime::measureTimeMs();
      if (opt_use_fov) {
        double u_min = fov_margin;
        double u_max = Iint.getCols() - fov_margin;
        double v_min = fov_margin;
        double v_max = Iint.getRows() - fov_margin;

        for (unsigned int i = 0U; i < NB_POINTS; ++i) {
          double cur_x = p[i].get_x();
          double cur_y = p[i].get_y();
          double cur_u, cur_v;
          vpMeterPixelConversion::convertPoint(cam, cur_x, cur_y, cur_u, cur_v);

          // Predict the motion of the point using the interaction matrix at the current position, since the one
          // at the desired position used in the visual task is not accurate when the camera is far from its goal
          const vpMatrix J_fov = p[i].interaction() * cVe * eJe;

          // J_fov is expressed in normalized coordinates (x, y), whereas the limits are in pixels.
          // Since u = u0 + px * x and v = v0 + py * y, the distances to the limits are divided by px and py.
          // Working in normalized coordinates also keeps the QP well scaled for the solver.
          const vpMatrix J_x(J_fov.getRow(0));
          const vpMatrix J_y(J_fov.getRow(1));

          // u_max constraint: J_x*q_dot - s_fov <= (u_max - cur_u) / (px * dt)
          C.insert(J_x, row, 0);
          C[row][s_fov_idx] = -1.;
          d[row] = (u_max - cur_u) / (cam.get_px() * dt);
          row++;

          // u_min constraint: -J_x*q_dot - s_fov <= (cur_u - u_min) / (px * dt)
          C.insert(-J_x, row, 0);
          C[row][s_fov_idx] = -1.;
          d[row] = (cur_u - u_min) / (cam.get_px() * dt);
          row++;

          // v_max constraint: J_y*q_dot - s_fov <= (v_max - cur_v) / (py * dt)
          C.insert(J_y, row, 0);
          C[row][s_fov_idx] = -1.;
          d[row] = (v_max - cur_v) / (cam.get_py() * dt);
          row++;

          // v_min constraint: -J_y*q_dot - s_fov <= (cur_v - v_min) / (py * dt)
          C.insert(-J_y, row, 0);
          C[row][s_fov_idx] = -1.;
          d[row] = (cur_v - v_min) / (cam.get_py() * dt);
          row++;
        }
        // s_fov >= 0  =>  -s_fov <= 0
        C[row][s_fov_idx] = -1.;
        d[row] = 0.;
        row++;
      }
      //! [FoV constraint]

      //! [Limits constraint]
      double t_start_qp_limits = vpTime::measureTimeMs();
      if (opt_use_limits) {
        // Handling simultaneously joint velocity limits and joints position limits
        // using the velocity damper method
        vpColVector qdot_min_damper = damper_gain_over_eta * (qmin - q);
        vpColVector qdot_max_damper = damper_gain_over_eta * (qmax - q);
        for (unsigned int r_idx = 0; r_idx < nq; ++r_idx) {
          // qdot >= max(qdot_min, qdot_min_damper) <=> -qdot <= - max(qdot_min, qdot_min_damper)
          C[row][r_idx] = -1.;
          d[row] = -std::max(q_dot_min[r_idx], qdot_min_damper[r_idx]);
          ++row;

          // qdot <= qdot_max
          C[row][r_idx] = 1.;
          d[row] = std::min(q_dot_max[r_idx], qdot_max_damper[r_idx]);
          ++row;
        }
      }
      //! [Limits constraint]

      //! [Solving QP]
      double t_start_qp_solve = vpTime::measureTimeMs();
      bool success = qp.solveQPi(Q, r, C, d, result, use_equality, tol);
      double t_end_qp_solve = vpTime::measureTimeMs();
      qdot = result.extract(0, nu);
      //! [Solving QP]

      // send the camera velocity to the controller
      if (success) {
        robot.setVelocity(vpRobot::ARTICULAR_FRAME, qdot);
        converged = 1;
      }
      else {
        qp = vpQuadProg(); // Avoid warm-start for next QP if the current one failed
        converged = 0;
      }
      squared_error = e.sumSquare();

      // Monitoring
      if (opt_display) {
        plotter->plot(0, iter, e);
        plotter->plot(1, iter, qdot);
        if (opt_use_manipulability) {
          plotter->plot(2, 0, iter, current_manipulability);
          plotter->plot(2, 1, iter, manip_thresh);
        }
      }
      if (opt_verbose) {
        static bool once_log = true;
        if (once_log) {
          once_log = false;
          std::cout << "Iter;|| s - s* ||(m);converged;dt_total(ms);dt_solving_qp(ms);dt_visual_task(ms);";
          if (opt_use_manipulability) {
            std::cout << "dt_manip(ms);slack_manip;manipulability(q);";
          }
          if (opt_use_fov) {
            std::cout << "dt_fov(ms);slack_fov;";
          }
          if (opt_use_limits) {
            std::cout << "dt_limits(ms);";
          }
          for (unsigned int i = 0; i < nu; ++i) {
            std::cout << "qdot_" << i << ";";
          }
          std::cout << std::endl;
        }
        std::cout << iter << ";" << squared_error << ";" << converged << ";"  << t_end_qp_solve - t_start << ";" << t_end_qp_solve - t_start_qp_solve << ";" << t_start_qp_manip - t_start_qp_visu << ";";
        if (opt_use_manipulability) {
          std::cout << t_start_qp_fov - t_start_qp_manip << ";" << result[static_cast<unsigned int>(s_manip_idx)] << ";" << current_manipulability << ";";
        }
        if (opt_use_fov) {
          std::cout << t_start_qp_limits - t_start_qp_fov << ";" << result[static_cast<unsigned int>(s_fov_idx)] << ";";
        }
        if (opt_use_limits) {
          std::cout << t_start_qp_solve - t_start_qp_limits << ";";
        }

        std::stringstream ss;
        qdot.transpose().csvPrint(ss);
        std::string qdot_as_str = ss.str();
        std::replace(qdot_as_str.begin(), qdot_as_str.end(), ',', ';');
        qdot_as_str.erase(std::remove_if(qdot_as_str.begin(), qdot_as_str.end(), isspace), qdot_as_str.end());
        std::cout << qdot_as_str << ";";
        std::cout << std::endl;
      }

      vpTime::wait(dt_ms);
    }
    vpColVector qdot_null(nq, 0.);
    // Stop the robot
    robot.setVelocity(vpRobot::ARTICULAR_FRAME, qdot_null);

    // Display task information
    if (opt_verbose) {
      task.print();
    }

    std::cout << "Final robot position with respect to the object frame:\n";
    // Get the current pose of the camera
    cMo = robot.get_cMo();
    cMo.print();
    std::cout << "\nFinal error cdMc:\n";
    // Get the current pose of the camera
    vpHomogeneousMatrix cdMc = cdMo * cMo.inverse();
    cdMc.print();
    std::cout << std::endl;
    std::cout << "\nFinal error s - s*: " << std::sqrt(squared_error) << " ( " << task.getError().transpose() << " )" << std::endl;

    if (opt_display && opt_click_allowed) {
      // suppressed for automated test
      std::cout << "Click in the internal view window to end..." << std::endl;
      vpDisplay::getClick(Iint);
    }
#if (VISP_CXX_STANDARD < VISP_CXX_STANDARD_11)
    if (display != nullptr) {
      delete display;
    }
#endif
    return EXIT_SUCCESS;
  }
  catch (const vpException &e) {
    std::cout << "Catch a ViSP exception: " << e << std::endl;
#if (VISP_CXX_STANDARD < VISP_CXX_STANDARD_11)
    if (display != nullptr) {
      delete display;
    }
#endif
    return EXIT_FAILURE;
  }
}
#elif !(defined(VISP_HAVE_DISPLAY))
int main()
{
  std::cout << "You do not have X11, or GDI (Graphical Device Interface) of OpenCV functionalities to display images..."
    << std::endl;
  std::cout << "Tip if you are on a unix-like system:" << std::endl;
  std::cout << "- Install X11, configure again ViSP using cmake and build again this example" << std::endl;
  std::cout << "Tip if you are on a windows-like system:" << std::endl;
  std::cout << "- Install GDI, configure again ViSP using cmake and build again this example" << std::endl;
  return EXIT_SUCCESS;
}
#elif !(defined(VISP_HAVE_LAPACK) || defined(VISP_HAVE_EIGEN3) || defined(VISP_HAVE_OPENCV))
int main()
{
  std::cout << "Cannot run this example: install Lapack, Eigen3 or OpenCV" << std::endl;
  return EXIT_SUCCESS;
}
#else
int main()
{
  std::cout << "You do not have threading capabilities" << std::endl;
  std::cout << "Tip:" << std::endl;
  std::cout << "- Install pthread, configure again ViSP using cmake and build again this example" << std::endl;
  return EXIT_SUCCESS;
}
#endif
