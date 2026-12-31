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

TEST_CASE("Unfeasible constraints among many others", "[quadprog]")
{
  vpUniRand rng(11);
  const unsigned int n = 6, n_ineq = 12;
  unsigned int nb_wrong = 0;
  for (unsigned int k = 0; k < 100; ++k) {
    vpKnownQP problem(rng, n, n_ineq, k % n);
    // The last constraint is -(C_0 + C_1).x <= -(d_0 + d_1) - 0.1, not compatible with the first two ones
    for (unsigned int j = 0; j < n; ++j) {
      problem.C[n_ineq - 1][j] = -(problem.C[0][j] + problem.C[1][j]);
    }
    problem.d[n_ineq - 1] = -(problem.d[0] + problem.d[1]) - 0.1;
    vpQuadProg qp;
    vpColVector x;
    if (problem.solve(qp, x)) {
      ++nb_wrong;
    }
  }
  CHECK(nb_wrong == 0);
}

TEST_CASE("Redundant constraints", "[quadprog]")
{
  vpUniRand rng(5);
  const unsigned int n = 6, n_ineq = 12;
  unsigned int nb_failures = 0, nb_wrong = 0;
  for (unsigned int k = 0; k < 100; ++k) {
    vpKnownQP problem(rng, n, n_ineq, 2 + k % (n - 1));
    // Add a scaled copy of the first active constraint, and the sum of the first two ones: the solution is the same
    vpMatrix C(n_ineq + 2, n);
    vpColVector d(n_ineq + 2);
    for (unsigned int i = 0; i < n_ineq; ++i) {
      for (unsigned int j = 0; j < n; ++j) {
        C[i][j] = problem.C[i][j];
      }
      d[i] = problem.d[i];
    }
    for (unsigned int j = 0; j < n; ++j) {
      C[n_ineq][j] = 2. * C[0][j];
      C[n_ineq + 1][j] = C[0][j] + C[1][j];
    }
    d[n_ineq] = 2. * d[0];
    d[n_ineq + 1] = d[0] + d[1];
    problem.C = C;
    problem.d = d;
    vpQuadProg qp;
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

TEST_CASE("Equality and inequality constraints", "[quadprog]")
{
  vpUniRand rng(3);
  const unsigned int n = 8, n_eq = 3;
  unsigned int nb_failures = 0, nb_wrong = 0;
  for (unsigned int k = 0; k < 100; ++k) {
    vpKnownQP problem(rng, n, 2 * n, k % (n - n_eq));
    // Add A.x = b with multipliers of any sign, the solution is the same
    const vpMatrix A = randomMatrix(rng, n_eq, n);
    const vpColVector b = A * problem.x_opt;
    problem.g -= A.t() * randomVector(rng, n_eq, -1., 1.);
    vpMatrix Q;
    vpColVector r, x;
    vpQuadProg::fromCanonicalCost(problem.H, problem.g, Q, r);

    vpQuadProg qp;
    if (!qp.solveQP(Q, r, A, b, problem.C, problem.d, x)) {
      ++nb_failures;
    }
    else if (maxAbs(x - problem.x_opt) > solution_tol) {
      ++nb_wrong;
    }

    vpQuadProg qp_stored;
    if (!qp_stored.setEqualityConstraint(A, b) || !qp_stored.solveQPi(Q, r, problem.C, problem.d, x, true)) {
      ++nb_failures;
    }
    else if (maxAbs(x - problem.x_opt) > solution_tol) {
      ++nb_wrong;
    }
  }
  CHECK(nb_failures == 0);
  CHECK(nb_wrong == 0);
}

TEST_CASE("Cost that is not strictly convex", "[quadprog]")
{
  // min ||Q.x - r||^2 with less rows than columns in Q: the solution may not be unique but the optimal cost is known
  vpUniRand rng(9);
  const unsigned int n = 6, n_cost = 4, n_ineq = 12;
  unsigned int nb_failures = 0, nb_unfeasible = 0, nb_wrong = 0;
  for (unsigned int k = 0; k < 100; ++k) {
    const vpMatrix Q = randomMatrix(rng, n_cost, n);
    const vpColVector x_opt = randomVector(rng, n, -1., 1.);
    vpMatrix C = randomMatrix(rng, n_ineq, n);
    vpColVector d = C * x_opt;
    for (unsigned int i = 1; i < n_ineq; ++i) {
      d[i] += rng.uniform(0.05, 1.);
    }
    // KKT: Q^T.(Q.x_opt - r) + mu * C_0^T = 0 with C_0 = v^T.Q the only active constraint, thus r = Q.x_opt + mu * v
    const vpColVector v = randomVector(rng, n_cost, -1., 1.);
    const vpColVector C0 = Q.t() * v;
    for (unsigned int j = 0; j < n; ++j) {
      C[0][j] = C0[j];
    }
    d[0] = C0.t() * x_opt;
    const vpColVector r = Q * x_opt + 0.5 * v;

    vpQuadProg qp;
    vpColVector x;
    if (!qp.solveQPi(Q, r, C, d, x)) {
      ++nb_failures;
      continue;
    }
    const vpColVector margin = d - C * x;
    if (margin.getMinValue() < -solution_tol) {
      ++nb_unfeasible;
    }
    if (std::fabs((Q * x - r).sumSquare() - (Q * x_opt - r).sumSquare()) > solution_tol) {
      ++nb_wrong;
    }
  }
  CHECK(nb_failures == 0);
  CHECK(nb_unfeasible == 0);
  CHECK(nb_wrong == 0);
}

TEST_CASE("Conversion from the canonical cost", "[quadprog]")
{
  vpUniRand rng(1);
  for (unsigned int n = 1; n < 10; ++n) {
    const vpKnownQP problem(rng, n, n, 0);
    vpMatrix Q;
    vpColVector r;
    vpQuadProg::fromCanonicalCost(problem.H, problem.g, Q, r);
    CHECK((Q.t() * Q - problem.H).infinityNorm() < 1e-9);
    CHECK((Q.t() * r + problem.g).infinityNorm() < 1e-9);
  }

  // Rounding errors in H = J^T.J: not exactly symmetric, should be accepted
  for (unsigned int n = 2; n < 10; ++n) {
    vpKnownQP problem(rng, n, 2 * n, n / 2);
    for (unsigned int i = 0; i < n; ++i) {
      for (unsigned int j = 0; j < i; ++j) {
        problem.H[i][j] += 1e-14;
      }
    }
    vpQuadProg qp;
    vpColVector x;
    bool success = false;
    REQUIRE_NOTHROW(success = problem.solve(qp, x));
    CHECK(success);
    CHECK(maxAbs(x - problem.x_opt) < solution_tol);
  }

  // Really not symmetric
  vpMatrix H_not_sym(2, 2, 0.), Q_not_sym;
  H_not_sym[0][0] = H_not_sym[1][1] = 1.;
  H_not_sym[0][1] = 0.1;
  vpColVector r_not_sym;
  CHECK_THROWS_AS(vpQuadProg::fromCanonicalCost(H_not_sym, vpColVector(2, 1.), Q_not_sym, r_not_sym), vpException);

  // Not positive
  vpMatrix H(2, 2, 0.), Q;
  H[0][0] = 1.;
  H[1][1] = -1.;
  vpColVector r;
  CHECK_THROWS_AS(vpQuadProg::fromCanonicalCost(H, vpColVector(2, 1.), Q, r), vpException);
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
