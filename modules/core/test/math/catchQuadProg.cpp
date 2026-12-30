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
 * Test Quadratic Programming solver.
 */

/*!
  \example catchQuadProg.cpp

  Test vpQuadProg on Quadratic Programs whose optimal solution is known.
*/
#include <visp3/core/vpConfig.h>

#if defined(VISP_HAVE_CATCH2) && (VISP_CXX_STANDARD >= VISP_CXX_STANDARD_11) && \
  (defined(VISP_HAVE_LAPACK) || defined(VISP_HAVE_EIGEN3) || defined(VISP_HAVE_OPENCV))

#include <visp3/core/vpQuadProg.h>
#include <visp3/core/vpUniRand.h>

#if defined(VISP_BUILD_CATCH2)
#include <catch_amalgamated.hpp>
#else // Since v3.1.1
#include <catch2/catch_all.hpp>
#endif

#ifdef ENABLE_VISP_NAMESPACE
using namespace VISP_NAMESPACE_NAME;
#endif

namespace
{
const double solution_tol = 1e-4;

vpMatrix randomMatrix(vpUniRand &rng, unsigned int rows, unsigned int cols)
{
  vpMatrix M(rows, cols);
  for (unsigned int i = 0; i < rows; ++i) {
    for (unsigned int j = 0; j < cols; ++j) {
      M[i][j] = rng.uniform(-1., 1.);
    }
  }
  return M;
}

vpColVector randomVector(vpUniRand &rng, unsigned int size, double min, double max)
{
  vpColVector v(size);
  for (unsigned int i = 0; i < size; ++i) {
    v[i] = rng.uniform(min, max);
  }
  return v;
}

// min 0.5 x^T.H.x + g^T.x  s.t. C.x <= d, with x_opt the unique optimal solution
struct vpKnownQP
{
  vpMatrix H, C;
  vpColVector g, d, x_opt;

  /*
    The problem is built from its solution using the KKT conditions:
    - stationarity: H.x_opt + g + C^T.mu = 0
    - active constraints: C_i.x_opt = d_i with mu_i > 0
    - inactive constraints: C_i.x_opt < d_i with mu_i = 0
    Since H is positive definite, x_opt is the unique solution.
  */
  vpKnownQP(vpUniRand &rng, unsigned int n, unsigned int n_ineq, unsigned int n_active)
  {
    const vpMatrix M = randomMatrix(rng, n, n);
    vpMatrix I;
    I.eye(n);
    H = M.t() * M + 0.05 * I;
    C = randomMatrix(rng, n_ineq, n);
    x_opt = randomVector(rng, n, -1., 1.);
    d = C * x_opt;
    vpColVector mu(n_ineq, 0.);
    for (unsigned int i = 0; i < n_ineq; ++i) {
      if (i < n_active) {
        mu[i] = rng.uniform(0.1, 1.);
      }
      else {
        d[i] += rng.uniform(0.05, 1.);
      }
    }
    g = -(H * x_opt + C.t() * mu);
  }

  bool solve(vpQuadProg &qp, vpColVector &x) const
  {
    vpMatrix Q;
    vpColVector r;
    vpQuadProg::fromCanonicalCost(H, g, Q, r);
    return qp.solveQPi(Q, r, C, d, x);
  }
};

double maxAbs(const vpColVector &v) { return v.infinityNorm(); }
} // namespace

TEST_CASE("Inequality constraints, known optimal solution", "[quadprog]")
{
  vpUniRand rng(42);
  const unsigned int nb_problems = 100;
  const unsigned int sizes[] = { 2, 4, 8, 12 };

  for (unsigned int n : sizes) {
    unsigned int nb_failures = 0, nb_wrong = 0;
    for (unsigned int k = 0; k < nb_problems; ++k) {
      const vpKnownQP problem(rng, n, 2 * n, k % n);
      vpQuadProg qp; // No warm start
      vpColVector x;
      if (!problem.solve(qp, x)) {
        ++nb_failures;
      }
      else if (maxAbs(x - problem.x_opt) > solution_tol) {
        ++nb_wrong;
      }
    }
    INFO("Number of variables: " << n);
    CHECK(nb_failures == 0);
    CHECK(nb_wrong == 0);
  }
}

TEST_CASE("Warm start from the previous active set", "[quadprog]")
{
  vpUniRand rng(7);
  const unsigned int n = 6;
  vpQuadProg qp; // Shared by all the problems
  unsigned int nb_failures = 0, nb_wrong = 0;
  for (unsigned int k = 0; k < 100; ++k) {
    // The active constraints change from one problem to the next one
    const vpKnownQP problem(rng, n, 2 * n, k % n);
    vpColVector x;
    if (!problem.solve(qp, x)) {
      ++nb_failures;
    }
    else if (maxAbs(x - problem.x_opt) > solution_tol) {
      ++nb_wrong;
    }
  }
  CHECK(nb_failures == 0);
  CHECK(nb_wrong == 0);
}

TEST_CASE("Unfeasible constraints", "[quadprog]")
{
  // x_0 <= -1 and x_0 >= 1
  vpMatrix Q, C(2, 2, 0.);
  Q.eye(2);
  C[0][0] = 1.;
  C[1][0] = -1.;
  const vpColVector r(2, 1.), d(2, -1.);
  vpColVector x;
  vpQuadProg qp;
  CHECK_FALSE(qp.solveQPi(Q, r, C, d, x));
}

int main(int argc, char *argv[])
{
  Catch::Session session;
  session.applyCommandLine(argc, argv);
  int numFailed = session.run();
  return numFailed;
}
#else
#include <iostream>

int main()
{
  std::cout << "This test requires Catch2 and one of Lapack, Eigen3 or OpenCV" << std::endl;
  return EXIT_SUCCESS;
}
#endif
