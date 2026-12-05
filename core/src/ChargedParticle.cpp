// KFCmd library
// See LICENSE file at the top of the source tree.
//
// This product includes software developed by the
// CMD-3 collaboration (https://cmd.inp.nsk.su/).
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
//
// NOTE: the whole header of this file is deliberately written with LINE
// comments. A block comment ("slash-star ... star-slash") that lost its
// terminator during an edit swallows every line up to the next accidental
// star-slash and makes the compiler report a completely unrelated error much
// later in the file (typically "expected unqualified-id before void" at the
// definition of the next function). Line comments cannot produce that failure
// mode, so they are used everywhere below, including the section separators.

/**
 * @file ChargedParticle.cpp
 *
 * @brief Implementation of ChargedParticle methods
 *
 * @ingroup KFCmd
 *
 * @author Sergei Gribanov
 * Contact: ssgribanov@gmail.com
 *
 * =============================================================================
 * PARAMETER LAYOUT OF A CHARGED TRACK (identical throughout the whole file)
 * =============================================================================
 *   0 --- pt            transverse momentum [GeV]
 *   1 --- ctg theta     ("eta" in the formulas) [1]
 *   2 --- phi           azimuthal angle at the point of closest approach [rad]
 *   3 --- rho           impact parameter [cm]
 *   4 --- tz            z coordinate of the point of closest approach [cm]
 *   5 --- ct_out        "c*t" of the OUTPUT vertex (the decay point) [cm]
 *   6 --- ct_in         "c*t" of the INPUT  vertex (fixed to 0 by the ctor)
 *
 * With
 *     E     = sqrt(m^2 + (1+eta^2) * pt^2)
 *     qBc   = q * B * c
 *     w     = qBc / E
 *     r     = pt / qBc
 *     alpha = w * ct - phi
 *     a     = r - rho
 * the four-momentum and the trajectory are
 *     px =  pt * cos(alpha),  py = -pt * sin(alpha),  pz = pt * eta
 *     X  =  x_beam + a*sin(phi) + r*sin(alpha)
 *     Y  =  y_beam - a*cos(phi) + r*cos(alpha)
 *     Z  =  tz + pt*eta*ct / E
 *
 * =============================================================================
 * THE CACHE
 * =============================================================================
 * refreshCache_(x) is called at the beginning of EVERY method below. It does
 * nothing if the seven parameters of this track are unchanged, and recomputes
 * the whole set of basic quantities and of their first and second derivatives
 * otherwise. All the methods then read from the cache instead of evaluating
 * sqrt, sin, cos and divisions over and over again. The formulas themselves are
 * untouched, so the results are bit-for-bit identical to the uncached version.
 *
 * =============================================================================
 * WHY SOME LOCAL VARIABLES ARE ABSENT
 * =============================================================================
 * Before the cache existed, the methods extracted the parameters from x through
 * local variables and used them both to READ from x and to do the ARITHMETIC:
 *
 *     const long   pt_i = getBeginIndex();
 *     const double eta  = x(pt_i + 1);
 *
 * Now:
 *   - every value is read from cache_ instead of from x;
 *   - the block-only D2 accumulators write into a compact 7x7 matrix with LOCAL
 *     indices (P, ETA, PHI, R, T) and therefore need no absolute indices at all;
 *   - a scalar such as eta simply does not appear in the Hessian of px, py or
 *     pz any more: the products that used it are already folded into the cached
 *     d2w_* and d2e_* combinations.
 * Such declarations were removed, which is exactly what "-Wunused-variable"
 * pointed out. Nothing that is actually used has been dropped.
 */

#include "kfcmd/core/ChargedParticle.hpp"

#include <TMath.h>
#include <cmath>

const double kfcmd::core::ChargedParticle::_c = 2.99792458e-3;

kfcmd::core::ChargedParticle::ChargedParticle(const std::string& name, double mass,
                                             double charge)
    : kfbase::core::VertexParticle(name, 7, mass, charge) {
  // The azimuthal angle is periodical; the limits below keep the optimizer away
  // from absurd values but are deliberately wide.
  setPeriod(2, 0, 2 * TMath::Pi());
  setLowerLimit(0, 0);
  setUpperLimit(0, 1.1);
  setLowerLimit(1, -20);
  setUpperLimit(1, 20);
  setLowerLimit(2, -1000 * TMath::Pi());
  setUpperLimit(2, 1000 * TMath::Pi());
  setLowerLimit(3, -30);
  setUpperLimit(3, 30);
  setLowerLimit(4, -20);
  setUpperLimit(4, 20);
  setLowerLimit(5, -100.);
  setUpperLimit(5, 100.);
  setLowerLimit(6, -100.);
  setUpperLimit(6, 100.);
  // ct_in is fixed: the track is parameterised by the point of closest approach
  // and by the flight time to the decay point only.
  fixParameter(6, 0.);
  // The cache is empty; the first call of refreshCache_() fills it.
  cache_.valid = false;
  cache_.pt = 0.;
  cache_.eta = 0.;
  cache_.phi = 0.;
  cache_.rho = 0.;
  cache_.tz = 0.;
  cache_.ct_out = 0.;
  cache_.ct_in = 0.;
  cache_.energy = 0.;
  cache_.w = 0.;
  cache_.r = 0.;
  cache_.qBc = 0.;
  cache_.alpha_out = 0.;
  cache_.alpha_in = 0.;
  cache_.sin_out = 0.;
  cache_.cos_out = 1.;
  cache_.sin_in = 0.;
  cache_.cos_in = 1.;
  cache_.sin_phi = 0.;
  cache_.cos_phi = 1.;
  cache_.de_dpt = 0.;
  cache_.de_deta = 0.;
  cache_.dw_de = 0.;
  cache_.dw_dpt = 0.;
  cache_.dw_deta = 0.;
  cache_.d2w_d2e = 0.;
  cache_.d2e_d2pt = 0.;
  cache_.d2e_dpt_deta = 0.;
  cache_.d2e_d2eta = 0.;
  cache_.d2w_d2pt = 0.;
  cache_.d2w_dpt_deta = 0.;
  cache_.d2w_d2eta = 0.;
}

kfcmd::core::ChargedParticle::~ChargedParticle() {}

// =============================================================================
// Cache maintenance.
//
// All the formulas below are exactly the ones the individual methods used to
// evaluate locally. They are collected here so that each of them is evaluated
// once per distinct parameter set, not once per constraint that needs it.
//
// The comparison of the seven parameters is EXACT: a cache hit means that the
// very same double values are used, therefore reusing the stored results cannot
// change any figure.
// =============================================================================
void kfcmd::core::ChargedParticle::refreshCache_(const Eigen::VectorXd& x) const {
  const long bi = getBeginIndex();
  const double pt = x(bi);
  const double eta = x(bi + 1);
  const double phi = x(bi + 2);
  const double rho = x(bi + 3);
  const double tz = x(bi + 4);
  const double ct_out = x(bi + 5);
  const double ct_in = x(bi + 6);

  // Cache hit: the parameters have not changed since the last call.
  if (cache_.valid &&
      (cache_.pt == pt) && (cache_.eta == eta) && (cache_.phi == phi) &&
      (cache_.rho == rho) && (cache_.tz == tz) &&
      (cache_.ct_out == ct_out) && (cache_.ct_in == ct_in)) {
    return;
  }

  cache_.pt = pt;
  cache_.eta = eta;
  cache_.phi = phi;
  cache_.rho = rho;
  cache_.tz = tz;
  cache_.ct_out = ct_out;
  cache_.ct_in = ct_in;

  const double m = getMass();
  const double m2 = m * m;
  const double eta2 = eta * eta;
  const double pt2 = pt * pt;
  const double c0 = 1. + eta2;

  // Basic quantities.
  cache_.energy = std::sqrt(m2 + c0 * pt2);
  cache_.qBc = getCharge() * getMagneticField() * _c;
  cache_.w = cache_.qBc / cache_.energy;
  cache_.r = pt / cache_.qBc;
  cache_.alpha_out = cache_.w * ct_out - phi;
  cache_.alpha_in = cache_.w * ct_in - phi;

  // Trigonometry: the six values are used by every momentum / vertex method.
  cache_.sin_out = std::sin(cache_.alpha_out);
  cache_.cos_out = std::cos(cache_.alpha_out);
  cache_.sin_in = std::sin(cache_.alpha_in);
  cache_.cos_in = std::cos(cache_.alpha_in);
  cache_.sin_phi = std::sin(phi);
  cache_.cos_phi = std::cos(phi);

  // First derivatives of the energy and of the curvature.
  const double energy = cache_.energy;
  const double de_dpt = pt * c0 / energy;
  const double de_deta = pt2 * eta / energy;
  const double dw_de = -cache_.w / energy;
  cache_.de_dpt = de_dpt;
  cache_.de_deta = de_deta;
  cache_.dw_de = dw_de;
  cache_.dw_dpt = dw_de * de_dpt;
  cache_.dw_deta = dw_de * de_deta;

  // Second derivatives of the energy and of the curvature.
  const double d2w_d2e = 2. * cache_.w / energy / energy;
  const double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  const double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  const double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  cache_.d2w_d2e = d2w_d2e;
  cache_.d2e_d2pt = d2e_d2pt;
  cache_.d2e_dpt_deta = d2e_dpt_deta;
  cache_.d2e_d2eta = d2e_d2eta;
  cache_.d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  cache_.d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  cache_.d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;

  cache_.valid = true;
}

// =============================================================================
// Four-momentum components.
// =============================================================================

double kfcmd::core::ChargedParticle::calcOutputMomentumComponent(const Eigen::VectorXd& x,
                                                                 kfbase::core::MOMENT_COMPONENT component) const {
  refreshCache_(x);
  const double pt = cache_.pt;
  switch (component) {
    case kfbase::core::MOMENT_X:
      return pt * cache_.cos_out;
    case kfbase::core::MOMENT_Y:
      return -pt * cache_.sin_out;
    case kfbase::core::MOMENT_Z:
      return pt * cache_.eta;
    case kfbase::core::MOMENT_E:
      return cache_.energy;
  }
  return 0.;
}

double kfcmd::core::ChargedParticle::calcInputMomentumComponent(const Eigen::VectorXd& x,
                                                                kfbase::core::MOMENT_COMPONENT component) const {
  // Identical to the output version, evaluated at ct_in instead of ct_out; the
  // cache holds both alpha values, so nothing is recomputed.
  refreshCache_(x);
  const double pt = cache_.pt;
  switch (component) {
    case kfbase::core::MOMENT_X:
      return pt * cache_.cos_in;
    case kfbase::core::MOMENT_Y:
      return -pt * cache_.sin_in;
    case kfbase::core::MOMENT_Z:
      return pt * cache_.eta;
    case kfbase::core::MOMENT_E:
      return cache_.energy;
  }
  return 0.;
}

// =============================================================================
// Gradients of the four-momentum components.
//
// Only arithmetic on the cached values: no sqrt, no sin, no cos.
// =============================================================================

Eigen::VectorXd kfcmd::core::ChargedParticle::calcOutputDMomentumComponent(const Eigen::VectorXd& x,
                                                                           kfbase::core::MOMENT_COMPONENT component) const {
  refreshCache_(x);
  const long pt_i = getBeginIndex();
  const long time_i = pt_i + 5;
  Eigen::VectorXd result = Eigen::VectorXd::Zero(x.size());
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_out = cache_.ct_out;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double cosA = cache_.cos_out;
  const double sinA = cache_.sin_out;
  const double px = pt * cosA;
  const double py = -pt * sinA;
  switch (component) {
    case kfbase::core::MOMENT_X:
      result(pt_i + 2) = -py;
      result(pt_i) = cosA + dw_dpt * py * ct_out;
      result(pt_i + 1) = dw_deta * py * ct_out;
      result(time_i) = w * py;
      break;
    case kfbase::core::MOMENT_Y:
      result(pt_i + 2) = px;
      result(pt_i) = -sinA - dw_dpt * px * ct_out;
      result(pt_i + 1) = -dw_deta * px * ct_out;
      result(time_i) = -w * px;
      break;
    case kfbase::core::MOMENT_Z:
      result(pt_i) = eta;
      result(pt_i + 1) = pt;
      break;
    case kfbase::core::MOMENT_E:
      result(pt_i) = cache_.de_dpt;
      result(pt_i + 1) = cache_.de_deta;
      break;
  }
  return result;
}

Eigen::VectorXd kfcmd::core::ChargedParticle::calcInputDMomentumComponent(const Eigen::VectorXd& x,
                                                                          kfbase::core::MOMENT_COMPONENT component) const {
  refreshCache_(x);
  const long pt_i = getBeginIndex();
  const long time_i = pt_i + 6;
  Eigen::VectorXd result = Eigen::VectorXd::Zero(x.size());
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_in = cache_.ct_in;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double cosA = cache_.cos_in;
  const double sinA = cache_.sin_in;
  const double px = pt * cosA;
  const double py = -pt * sinA;
  switch (component) {
    case kfbase::core::MOMENT_X:
      result(pt_i + 2) = -py;
      result(pt_i) = cosA + dw_dpt * py * ct_in;
      result(pt_i + 1) = dw_deta * py * ct_in;
      result(time_i) = w * py;
      break;
    case kfbase::core::MOMENT_Y:
      result(pt_i + 2) = px;
      result(pt_i) = -sinA - dw_dpt * px * ct_in;
      result(pt_i + 1) = -dw_deta * px * ct_in;
      result(time_i) = -w * px;
      break;
    case kfbase::core::MOMENT_Z:
      result(pt_i) = eta;
      result(pt_i + 1) = pt;
      break;
    case kfbase::core::MOMENT_E:
      result(pt_i) = cache_.de_dpt;
      result(pt_i + 1) = cache_.de_deta;
      break;
  }
  return result;
}

// =============================================================================
// Hessians of the four-momentum components.
//
// Purely arithmetic on the cached values. The value of eta is NOT needed here:
// it enters the second derivatives only through the cached d2w_* and d2e_*
// combinations (the products pt*eta, pt^2*eta and so on are already folded into
// them). Only the INDEX eta_i is used, to address the entries of the matrix.
// =============================================================================

Eigen::MatrixXd kfcmd::core::ChargedParticle::calcOutputD2MomentumComponent(const Eigen::VectorXd& x,
                                                                            kfbase::core::MOMENT_COMPONENT component) const {
  refreshCache_(x);
  const long pt_i = getBeginIndex();
  const long eta_i = pt_i + 1;
  const long phi_i = pt_i + 2;
  const long time_i = pt_i + 5;
  Eigen::MatrixXd result = Eigen::MatrixXd::Zero(x.size(), x.size());
  const double pt = cache_.pt;
  const double ct_out = cache_.ct_out;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double d2w_d2pt = cache_.d2w_d2pt;
  const double d2w_dpt_deta = cache_.d2w_dpt_deta;
  const double d2w_d2eta = cache_.d2w_d2eta;
  const double sinA = cache_.sin_out;
  const double cosA = cache_.cos_out;
  const double px = pt * cosA;
  const double py = -pt * sinA;
  // The first derivatives of py and px appear inside the second derivatives,
  // because the latter are differentiated products.
  const double dpy_dpt = -sinA - dw_dpt * px * ct_out;
  const double dpy_deta = -dw_deta * px * ct_out;
  const double dpy_dct = -w * px;
  const double dpx_dpt = cosA + dw_dpt * py * ct_out;
  const double dpx_deta = dw_deta * py * ct_out;
  const double dpx_dct = w * py;
  switch (component) {
    case kfbase::core::MOMENT_X:
      result(phi_i, phi_i) = -px;
      result(phi_i, pt_i) = -dpy_dpt;
      result(pt_i, phi_i) = result(phi_i, pt_i);
      result(phi_i, eta_i) = -dpy_deta;
      result(eta_i, phi_i) = result(phi_i, eta_i);
      result(phi_i, time_i) = -dpy_dct;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(pt_i, pt_i) = -dw_dpt * ct_out * sinA +
        d2w_d2pt * py * ct_out + dw_dpt * dpy_dpt * ct_out;
      result(pt_i, eta_i) = -dw_deta * ct_out * sinA +
        d2w_dpt_deta * py * ct_out + dw_dpt * dpy_deta * ct_out;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, time_i) = -w * sinA + dw_dpt * py + dw_dpt * dpy_dct * ct_out;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = d2w_d2eta * py * ct_out + dw_deta * dpy_deta * ct_out;
      result(eta_i, time_i) = dw_deta * py + dw_deta * dpy_dct * ct_out;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(time_i, time_i) = w * dpy_dct;
      break;
    case kfbase::core::MOMENT_Y:
      result(phi_i, phi_i) = -py;
      result(phi_i, pt_i) = dpx_dpt;
      result(pt_i, phi_i) = result(phi_i, pt_i);
      result(phi_i, eta_i) = dpx_deta;
      result(eta_i, phi_i) = result(phi_i, eta_i);
      result(phi_i, time_i) = dpx_dct;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(pt_i, pt_i) = -dw_dpt * ct_out * cosA -
        d2w_d2pt * px * ct_out - dw_dpt * dpx_dpt * ct_out;
      result(pt_i, eta_i) = -dw_deta * ct_out * cosA -
        d2w_dpt_deta * px * ct_out - dw_dpt * dpx_deta * ct_out;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, time_i) = -w * cosA - dw_dpt * px - dw_dpt * dpx_dct * ct_out;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = -d2w_d2eta * px * ct_out - dw_deta * dpx_deta * ct_out;
      result(eta_i, time_i) = -dw_deta * px - dw_deta * dpx_dct * ct_out;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(time_i, time_i) = -w * dpx_dct;
      break;
    case kfbase::core::MOMENT_Z:
      // pz = pt*eta is bilinear: only the mixed derivative survives.
      result(pt_i, eta_i) = 1;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      break;
    case kfbase::core::MOMENT_E:
      result(pt_i, pt_i) = cache_.d2e_d2pt;
      result(pt_i, eta_i) = cache_.d2e_dpt_deta;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(eta_i, eta_i) = cache_.d2e_d2eta;
      break;
  }
  return result;
}

Eigen::MatrixXd kfcmd::core::ChargedParticle::calcInputD2MomentumComponent(const Eigen::VectorXd& x,
                                                                           kfbase::core::MOMENT_COMPONENT component) const {
  refreshCache_(x);
  const long pt_i = getBeginIndex();
  const long eta_i = pt_i + 1;
  const long phi_i = pt_i + 2;
  const long time_i = pt_i + 6;
  Eigen::MatrixXd result = Eigen::MatrixXd::Zero(x.size(), x.size());
  const double pt = cache_.pt;
  const double ct_in = cache_.ct_in;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double d2w_d2pt = cache_.d2w_d2pt;
  const double d2w_dpt_deta = cache_.d2w_dpt_deta;
  const double d2w_d2eta = cache_.d2w_d2eta;
  const double sinA = cache_.sin_in;
  const double cosA = cache_.cos_in;
  const double px = pt * cosA;
  const double py = -pt * sinA;
  const double dpy_dpt = -sinA - dw_dpt * px * ct_in;
  const double dpy_deta = -dw_deta * px * ct_in;
  const double dpy_dct = -w * px;
  const double dpx_dpt = cosA + dw_dpt * py * ct_in;
  const double dpx_deta = dw_deta * py * ct_in;
  const double dpx_dct = w * py;
  switch (component) {
    case kfbase::core::MOMENT_X:
      result(phi_i, phi_i) = -px;
      result(phi_i, pt_i) = -dpy_dpt;
      result(pt_i, phi_i) = result(phi_i, pt_i);
      result(phi_i, eta_i) = -dpy_deta;
      result(eta_i, phi_i) = result(phi_i, eta_i);
      result(phi_i, time_i) = -dpy_dct;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(pt_i, pt_i) = -dw_dpt * ct_in * sinA +
        d2w_d2pt * py * ct_in + dw_dpt * dpy_dpt * ct_in;
      result(pt_i, eta_i) = -dw_deta * ct_in * sinA +
        d2w_dpt_deta * py * ct_in + dw_dpt * dpy_deta * ct_in;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, time_i) = -w * sinA + dw_dpt * py + dw_dpt * dpy_dct * ct_in;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = d2w_d2eta * py * ct_in + dw_deta * dpy_deta * ct_in;
      result(eta_i, time_i) = dw_deta * py + dw_deta * dpy_dct * ct_in;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(time_i, time_i) = w * dpy_dct;
      break;
    case kfbase::core::MOMENT_Y:
      result(phi_i, phi_i) = -py;
      result(phi_i, pt_i) = dpx_dpt;
      result(pt_i, phi_i) = result(phi_i, pt_i);
      result(phi_i, eta_i) = dpx_deta;
      result(eta_i, phi_i) = result(phi_i, eta_i);
      result(phi_i, time_i) = dpx_dct;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(pt_i, pt_i) = -dw_dpt * ct_in * cosA -
        d2w_d2pt * px * ct_in - dw_dpt * dpx_dpt * ct_in;
      result(pt_i, eta_i) = -dw_deta * ct_in * cosA -
        d2w_dpt_deta * px * ct_in - dw_dpt * dpx_deta * ct_in;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, time_i) = -w * cosA - dw_dpt * px - dw_dpt * dpx_dct * ct_in;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = -d2w_d2eta * px * ct_in - dw_deta * dpx_deta * ct_in;
      result(eta_i, time_i) = -dw_deta * px - dw_deta * dpx_dct * ct_in;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(time_i, time_i) = -w * dpx_dct;
      break;
    case kfbase::core::MOMENT_Z:
      result(pt_i, eta_i) = 1;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      break;
    case kfbase::core::MOMENT_E:
      result(pt_i, pt_i) = cache_.d2e_d2pt;
      result(pt_i, eta_i) = cache_.d2e_dpt_deta;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(eta_i, eta_i) = cache_.d2e_d2eta;
      break;
  }
  return result;
}

// =============================================================================
// Vertex components.
// =============================================================================

double kfcmd::core::ChargedParticle::calcOutputVertexComponent(const Eigen::VectorXd& x,
                                                               kfbase::core::VERTEX_COMPONENT component) const {
  refreshCache_(x);
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double a = cache_.r - cache_.rho;
  switch (component) {
    case kfbase::core::VERTEX_X:
      return _beamX->second + a * cache_.sin_phi + cache_.r * cache_.sin_out;
    case kfbase::core::VERTEX_Y:
      return _beamY->second - a * cache_.cos_phi + cache_.r * cache_.cos_out;
    case kfbase::core::VERTEX_Z:
      return cache_.tz + pt * eta * cache_.ct_out / cache_.energy;
  }
  return 0.;
}

double kfcmd::core::ChargedParticle::calcInputVertexComponent(const Eigen::VectorXd& x,
                                                              kfbase::core::VERTEX_COMPONENT component) const {
  refreshCache_(x);
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double a = cache_.r - cache_.rho;
  switch (component) {
    case kfbase::core::VERTEX_X:
      return _beamX->second + a * cache_.sin_phi + cache_.r * cache_.sin_in;
    case kfbase::core::VERTEX_Y:
      return _beamY->second - a * cache_.cos_phi + cache_.r * cache_.cos_in;
    case kfbase::core::VERTEX_Z:
      return cache_.tz + pt * eta * cache_.ct_in / cache_.energy;
  }
  return 0.;
}

Eigen::VectorXd kfcmd::core::ChargedParticle::calcOutputDVertexComponent(const Eigen::VectorXd& x,
                                                                         kfbase::core::VERTEX_COMPONENT component) const {
  refreshCache_(x);
  const long pt_i = getBeginIndex();
  const long time_i = pt_i + 5;
  Eigen::VectorXd result = Eigen::VectorXd::Zero(x.size());
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_out = cache_.ct_out;
  const double energy = cache_.energy;
  const double qBc = cache_.qBc;
  const double r = cache_.r;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double de_dpt = cache_.de_dpt;
  const double de_deta = cache_.de_deta;
  const double a = r - cache_.rho;
  const double cosA = cache_.cos_out;
  const double sinA = cache_.sin_out;
  const double cosP = cache_.cos_phi;
  const double sinP = cache_.sin_phi;
  const double dz = pt * eta * ct_out / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      result(pt_i) = (sinP + sinA) / qBc + r * dw_dpt * ct_out * cosA;
      result(pt_i + 1) = r * dw_deta * ct_out * cosA;
      result(pt_i + 2) = a * cosP - r * cosA;
      result(pt_i + 3) = -sinP;
      result(time_i) = w * r * cosA;
      break;
    case kfbase::core::VERTEX_Y:
      result(pt_i) = (cosA - cosP) / qBc - r * dw_dpt * ct_out * sinA;
      result(pt_i + 1) = -r * dw_deta * ct_out * sinA;
      result(pt_i + 2) = a * sinP + r * sinA;
      result(pt_i + 3) = cosP;
      result(time_i) = -w * r * sinA;
      break;
    case kfbase::core::VERTEX_Z:
      result(pt_i) = eta * ct_out / energy - dz * de_dpt / energy;
      result(pt_i + 1) = pt * ct_out / energy - dz * de_deta / energy;
      result(pt_i + 4) = 1;
      result(time_i) = pt * eta / energy;
      break;
  }
  return result;
}

Eigen::VectorXd kfcmd::core::ChargedParticle::calcInputDVertexComponent(const Eigen::VectorXd& x,
                                                                        kfbase::core::VERTEX_COMPONENT component) const {
  refreshCache_(x);
  const long pt_i = getBeginIndex();
  const long time_i = pt_i + 6;
  Eigen::VectorXd result = Eigen::VectorXd::Zero(x.size());
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_in = cache_.ct_in;
  const double energy = cache_.energy;
  const double qBc = cache_.qBc;
  const double r = cache_.r;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double de_dpt = cache_.de_dpt;
  const double de_deta = cache_.de_deta;
  const double a = r - cache_.rho;
  const double cosA = cache_.cos_in;
  const double sinA = cache_.sin_in;
  const double cosP = cache_.cos_phi;
  const double sinP = cache_.sin_phi;
  const double dz = pt * eta * ct_in / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      result(pt_i) = (sinP + sinA) / qBc + r * dw_dpt * ct_in * cosA;
      result(pt_i + 1) = r * dw_deta * ct_in * cosA;
      result(pt_i + 2) = a * cosP - r * cosA;
      result(pt_i + 3) = -sinP;
      result(time_i) = w * r * cosA;
      break;
    case kfbase::core::VERTEX_Y:
      result(pt_i) = (cosA - cosP) / qBc - r * dw_dpt * ct_in * sinA;
      result(pt_i + 1) = -r * dw_deta * ct_in * sinA;
      result(pt_i + 2) = a * sinP + r * sinA;
      result(pt_i + 3) = cosP;
      result(time_i) = -w * r * sinA;
      break;
    case kfbase::core::VERTEX_Z:
      result(pt_i) = eta * ct_in / energy - dz * de_dpt / energy;
      result(pt_i + 1) = pt * ct_in / energy - dz * de_deta / energy;
      result(pt_i + 4) = 1;
      result(time_i) = pt * eta / energy;
      break;
  }
  return result;
}

Eigen::MatrixXd kfcmd::core::ChargedParticle::calcOutputD2VertexComponent(const Eigen::VectorXd& x,
                                                                          kfbase::core::VERTEX_COMPONENT component) const {
  refreshCache_(x);
  const long pt_i = getBeginIndex();
  const long eta_i = pt_i + 1;
  const long phi_i = pt_i + 2;
  const long rho_i = pt_i + 3;
  const long time_i = pt_i + 5;
  Eigen::MatrixXd result = Eigen::MatrixXd::Zero(x.size(), x.size());
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_out = cache_.ct_out;
  const double ct2 = ct_out * ct_out;
  const double energy = cache_.energy;
  const double qBc = cache_.qBc;
  const double r = cache_.r;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double d2w_d2pt = cache_.d2w_d2pt;
  const double d2w_dpt_deta = cache_.d2w_dpt_deta;
  const double d2w_d2eta = cache_.d2w_d2eta;
  const double de_dpt = cache_.de_dpt;
  const double de_deta = cache_.de_deta;
  const double d2e_d2pt = cache_.d2e_d2pt;
  const double d2e_dpt_deta = cache_.d2e_dpt_deta;
  const double d2e_d2eta = cache_.d2e_d2eta;
  const double a = r - cache_.rho;
  const double cosA = cache_.cos_out;
  const double sinA = cache_.sin_out;
  const double cosP = cache_.cos_phi;
  const double sinP = cache_.sin_phi;
  const double dz = pt * eta * ct_out / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      result(pt_i, pt_i) = 2. * dw_dpt * ct_out * cosA / qBc +
        r * d2w_d2pt * ct_out * cosA - r * dw_dpt * dw_dpt * ct2 * sinA;
      result(pt_i, eta_i) = dw_deta * ct_out * cosA / qBc +
        r * d2w_dpt_deta * ct_out * cosA - r * dw_dpt * dw_deta * ct2 * sinA;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, phi_i) = (cosP - cosA) / qBc + r * dw_dpt * ct_out * sinA;
      result(phi_i, pt_i) = result(pt_i, phi_i);
      result(pt_i, time_i) = w * cosA / qBc + r * dw_dpt * cosA -
        w * r * dw_dpt * ct_out * sinA;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = r * d2w_d2eta * ct_out * cosA -
        r * dw_deta * dw_deta * ct2 * sinA;
      result(eta_i, phi_i) = r * dw_deta * ct_out * sinA;
      result(phi_i, eta_i) = result(eta_i, phi_i);
      result(eta_i, time_i) = r * dw_deta * cosA -
        w * r * dw_deta * ct_out * sinA;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(phi_i, phi_i) = -a * sinP - r * sinA;
      result(phi_i, rho_i) = -cosP;
      result(rho_i, phi_i) = result(phi_i, rho_i);
      result(phi_i, time_i) = w * r * sinA;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(time_i, time_i) = -w * w * r * sinA;
      break;
    case kfbase::core::VERTEX_Y:
      result(pt_i, pt_i) = -2. * dw_dpt * ct_out * sinA / qBc -
        r * d2w_d2pt * ct_out * sinA - r * dw_dpt * dw_dpt * ct2 * cosA;
      result(pt_i, eta_i) = -dw_deta * ct_out * sinA / qBc -
        r * d2w_dpt_deta * ct_out * sinA - r * dw_dpt * dw_deta * ct2 * cosA;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, phi_i) = (sinP + sinA) / qBc + r * dw_dpt * ct_out * cosA;
      result(phi_i, pt_i) = result(pt_i, phi_i);
      result(pt_i, time_i) = -w * sinA / qBc - r * dw_dpt * sinA -
        r * dw_dpt * w * ct_out * cosA;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = -r * d2w_d2eta * ct_out * sinA -
        r * dw_deta * dw_deta * ct2 * cosA;
      result(eta_i, phi_i) = r * dw_deta * ct_out * cosA;
      result(phi_i, eta_i) = result(eta_i, phi_i);
      result(eta_i, time_i) = -r * dw_deta * sinA -
        w * r * dw_deta * ct_out * cosA;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(phi_i, phi_i) = a * cosP - r * cosA;
      result(phi_i, rho_i) = -sinP;
      result(rho_i, phi_i) = result(phi_i, rho_i);
      result(phi_i, time_i) = w * r * cosA;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(time_i, time_i) = -w * w * r * cosA;
      break;
    case kfbase::core::VERTEX_Z:
      result(pt_i, pt_i) = -2. * eta * ct_out * de_dpt / energy / energy +
        2. * dz * de_dpt * de_dpt / energy / energy - dz * d2e_d2pt / energy;
      result(pt_i, eta_i) = ct_out / energy -
        eta * ct_out * de_deta / energy / energy -
        pt * ct_out * de_dpt / energy / energy +
        2. * dz * de_dpt * de_deta / energy / energy -
        dz * d2e_dpt_deta / energy;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, time_i) = eta / energy - pt * eta * de_dpt / energy / energy;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = -2. * pt * ct_out * de_deta / energy / energy +
        2. * dz * de_deta * de_deta / energy / energy - dz * d2e_d2eta / energy;
      result(eta_i, time_i) = pt / energy - pt * eta * de_deta / energy / energy;
      result(time_i, eta_i) = result(eta_i, time_i);
      break;
  }
  return result;
}

Eigen::MatrixXd kfcmd::core::ChargedParticle::calcInputD2VertexComponent(const Eigen::VectorXd& x,
                                                                         kfbase::core::VERTEX_COMPONENT component) const {
  refreshCache_(x);
  const long pt_i = getBeginIndex();
  const long eta_i = pt_i + 1;
  const long phi_i = pt_i + 2;
  const long rho_i = pt_i + 3;
  const long time_i = pt_i + 6;
  Eigen::MatrixXd result = Eigen::MatrixXd::Zero(x.size(), x.size());
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_in = cache_.ct_in;
  const double ct2 = ct_in * ct_in;
  const double energy = cache_.energy;
  const double qBc = cache_.qBc;
  const double r = cache_.r;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double d2w_d2pt = cache_.d2w_d2pt;
  const double d2w_dpt_deta = cache_.d2w_dpt_deta;
  const double d2w_d2eta = cache_.d2w_d2eta;
  const double de_dpt = cache_.de_dpt;
  const double de_deta = cache_.de_deta;
  const double d2e_d2pt = cache_.d2e_d2pt;
  const double d2e_dpt_deta = cache_.d2e_dpt_deta;
  const double d2e_d2eta = cache_.d2e_d2eta;
  const double a = r - cache_.rho;
  const double cosA = cache_.cos_in;
  const double sinA = cache_.sin_in;
  const double cosP = cache_.cos_phi;
  const double sinP = cache_.sin_phi;
  const double dz = pt * eta * ct_in / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      result(pt_i, pt_i) = 2. * dw_dpt * ct_in * cosA / qBc +
        r * d2w_d2pt * ct_in * cosA - r * dw_dpt * dw_dpt * ct2 * sinA;
      result(pt_i, eta_i) = dw_deta * ct_in * cosA / qBc +
        r * d2w_dpt_deta * ct_in * cosA - r * dw_dpt * dw_deta * ct2 * sinA;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, phi_i) = (cosP - cosA) / qBc + r * dw_dpt * ct_in * sinA;
      result(phi_i, pt_i) = result(pt_i, phi_i);
      result(pt_i, time_i) = w * cosA / qBc + r * dw_dpt * cosA -
        w * r * dw_dpt * ct_in * sinA;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = r * d2w_d2eta * ct_in * cosA -
        r * dw_deta * dw_deta * ct2 * sinA;
      result(eta_i, phi_i) = r * dw_deta * ct_in * sinA;
      result(phi_i, eta_i) = result(eta_i, phi_i);
      result(eta_i, time_i) = r * dw_deta * cosA -
        w * r * dw_deta * ct_in * sinA;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(phi_i, phi_i) = -a * sinP - r * sinA;
      result(phi_i, rho_i) = -cosP;
      result(rho_i, phi_i) = result(phi_i, rho_i);
      result(phi_i, time_i) = w * r * sinA;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(time_i, time_i) = -w * w * r * sinA;
      break;
    case kfbase::core::VERTEX_Y:
      result(pt_i, pt_i) = -2. * dw_dpt * ct_in * sinA / qBc -
        r * d2w_d2pt * ct_in * sinA - r * dw_dpt * dw_dpt * ct2 * cosA;
      result(pt_i, eta_i) = -dw_deta * ct_in * sinA / qBc -
        r * d2w_dpt_deta * ct_in * sinA - r * dw_dpt * dw_deta * ct2 * cosA;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, phi_i) = (sinP + sinA) / qBc + r * dw_dpt * ct_in * cosA;
      result(phi_i, pt_i) = result(pt_i, phi_i);
      result(pt_i, time_i) = -w * sinA / qBc - r * dw_dpt * sinA -
        r * dw_dpt * w * ct_in * cosA;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = -r * d2w_d2eta * ct_in * sinA -
        r * dw_deta * dw_deta * ct2 * cosA;
      result(eta_i, phi_i) = r * dw_deta * ct_in * cosA;
      result(phi_i, eta_i) = result(eta_i, phi_i);
      result(eta_i, time_i) = -r * dw_deta * sinA -
        w * r * dw_deta * ct_in * cosA;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(phi_i, phi_i) = a * cosP - r * cosA;
      result(phi_i, rho_i) = -sinP;
      result(rho_i, phi_i) = result(phi_i, rho_i);
      result(phi_i, time_i) = w * r * cosA;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(time_i, time_i) = -w * w * r * cosA;
      break;
    case kfbase::core::VERTEX_Z:
      result(pt_i, pt_i) = -2. * eta * ct_in * de_dpt / energy / energy +
        2. * dz * de_dpt * de_dpt / energy / energy - dz * d2e_d2pt / energy;
      result(pt_i, eta_i) = ct_in / energy -
        eta * ct_in * de_deta / energy / energy -
        pt * ct_in * de_dpt / energy / energy +
        2. * dz * de_dpt * de_deta / energy / energy -
        dz * d2e_dpt_deta / energy;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, time_i) = eta / energy - pt * eta * de_dpt / energy / energy;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = -2. * pt * ct_in * de_deta / energy / energy +
        2. * dz * de_deta * de_deta / energy / energy - dz * d2e_d2eta / energy;
      result(eta_i, time_i) = pt / energy - pt * eta * de_deta / energy / energy;
      result(time_i, eta_i) = result(eta_i, time_i);
      break;
  }
  return result;
}

// =============================================================================
// Block-only accumulators of the SECOND derivatives (7x7, on the stack).
//
// Local index names used below:
//     P   = 0   pt
//     ETA = 1   ctg(theta)
//     PHI = 2   phi
//     R   = 3   rho
//     T   = 5   ct_out  (OUTPUT methods)  /  6  ct_in  (INPUT methods)
//
// tz (index 4) never receives a second derivative: the trajectory depends on it
// linearly.
//
// Nothing is read from x here - every quantity comes from the cache - and the
// results are written at LOCAL indices of the compact 7x7 block. Therefore the
// ABSOLUTE indices of the block (pt_i, eta_i, phi_i, rho_i, time_i) are not
// needed and are deliberately not declared; only "bi" (the position of the block
// inside the caller's matrix) and "n" (its size) are used, by
// result->block(bi, bi, n, n).
//
// scale = +1 adds the contribution, scale = -1 subtracts it, scale = 0 is a
// no-op. The fallback branch (taken only if the accumulator cannot host the 7x7
// block) calls the full calc* method, so the result is always correct.
// =============================================================================

void kfcmd::core::ChargedParticle::addOutputD2MomentumComponent(
    const Eigen::VectorXd& x, kfbase::core::MOMENT_COMPONENT component,
    double scale, Eigen::MatrixXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  if ((n != 7) || (bi < 0) || (result->rows() < bi + n) ||
      (result->cols() < bi + n)) {
    *result += scale * calcOutputD2MomentumComponent(x, component);
    return;
  }
  refreshCache_(x);
  // Local indices of the compact 7x7 block.
  const long P = 0;
  const long ETA = 1;
  const long PHI = 2;
  const long T = 5;

  Eigen::Matrix<double, 7, 7> blk = Eigen::Matrix<double, 7, 7>::Zero();
  const double pt = cache_.pt;
  const double ct_out = cache_.ct_out;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double d2w_d2pt = cache_.d2w_d2pt;
  const double d2w_dpt_deta = cache_.d2w_dpt_deta;
  const double d2w_d2eta = cache_.d2w_d2eta;
  const double sinA = cache_.sin_out;
  const double cosA = cache_.cos_out;
  const double px = pt * cosA;
  const double py = -pt * sinA;
  const double dpy_dpt = -sinA - dw_dpt * px * ct_out;
  const double dpy_deta = -dw_deta * px * ct_out;
  const double dpy_dct = -w * px;
  const double dpx_dpt = cosA + dw_dpt * py * ct_out;
  const double dpx_deta = dw_deta * py * ct_out;
  const double dpx_dct = w * py;
  switch (component) {
    case kfbase::core::MOMENT_X:
      blk(PHI, PHI) = -px;
      blk(PHI, P) = -dpy_dpt;
      blk(P, PHI) = blk(PHI, P);
      blk(PHI, ETA) = -dpy_deta;
      blk(ETA, PHI) = blk(PHI, ETA);
      blk(PHI, T) = -dpy_dct;
      blk(T, PHI) = blk(PHI, T);
      blk(P, P) = -dw_dpt * ct_out * sinA +
        d2w_d2pt * py * ct_out + dw_dpt * dpy_dpt * ct_out;
      blk(P, ETA) = -dw_deta * ct_out * sinA +
        d2w_dpt_deta * py * ct_out + dw_dpt * dpy_deta * ct_out;
      blk(ETA, P) = blk(P, ETA);
      blk(P, T) = -w * sinA + dw_dpt * py + dw_dpt * dpy_dct * ct_out;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = d2w_d2eta * py * ct_out + dw_deta * dpy_deta * ct_out;
      blk(ETA, T) = dw_deta * py + dw_deta * dpy_dct * ct_out;
      blk(T, ETA) = blk(ETA, T);
      blk(T, T) = w * dpy_dct;
      break;
    case kfbase::core::MOMENT_Y:
      blk(PHI, PHI) = -py;
      blk(PHI, P) = dpx_dpt;
      blk(P, PHI) = blk(PHI, P);
      blk(PHI, ETA) = dpx_deta;
      blk(ETA, PHI) = blk(PHI, ETA);
      blk(PHI, T) = dpx_dct;
      blk(T, PHI) = blk(PHI, T);
      blk(P, P) = -dw_dpt * ct_out * cosA -
        d2w_d2pt * px * ct_out - dw_dpt * dpx_dpt * ct_out;
      blk(P, ETA) = -dw_deta * ct_out * cosA -
        d2w_dpt_deta * px * ct_out - dw_dpt * dpx_deta * ct_out;
      blk(ETA, P) = blk(P, ETA);
      blk(P, T) = -w * cosA - dw_dpt * px - dw_dpt * dpx_dct * ct_out;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = -d2w_d2eta * px * ct_out - dw_deta * dpx_deta * ct_out;
      blk(ETA, T) = -dw_deta * px - dw_deta * dpx_dct * ct_out;
      blk(T, ETA) = blk(ETA, T);
      blk(T, T) = -w * dpx_dct;
      break;
    case kfbase::core::MOMENT_Z:
      blk(P, ETA) = 1.;
      blk(ETA, P) = blk(P, ETA);
      break;
    case kfbase::core::MOMENT_E:
      blk(P, P) = cache_.d2e_d2pt;
      blk(P, ETA) = cache_.d2e_dpt_deta;
      blk(ETA, P) = blk(P, ETA);
      blk(ETA, ETA) = cache_.d2e_d2eta;
      break;
  }
  result->block(bi, bi, n, n) += scale * blk;
}

void kfcmd::core::ChargedParticle::addInputD2MomentumComponent(
    const Eigen::VectorXd& x, kfbase::core::MOMENT_COMPONENT component,
    double scale, Eigen::MatrixXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  if ((n != 7) || (bi < 0) || (result->rows() < bi + n) ||
      (result->cols() < bi + n)) {
    *result += scale * calcInputD2MomentumComponent(x, component);
    return;
  }
  refreshCache_(x);
  // Local indices of the compact 7x7 block.
  const long P = 0;
  const long ETA = 1;
  const long PHI = 2;
  const long T = 6;

  Eigen::Matrix<double, 7, 7> blk = Eigen::Matrix<double, 7, 7>::Zero();
  const double pt = cache_.pt;
  const double ct_in = cache_.ct_in;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double d2w_d2pt = cache_.d2w_d2pt;
  const double d2w_dpt_deta = cache_.d2w_dpt_deta;
  const double d2w_d2eta = cache_.d2w_d2eta;
  const double sinA = cache_.sin_in;
  const double cosA = cache_.cos_in;
  const double px = pt * cosA;
  const double py = -pt * sinA;
  const double dpy_dpt = -sinA - dw_dpt * px * ct_in;
  const double dpy_deta = -dw_deta * px * ct_in;
  const double dpy_dct = -w * px;
  const double dpx_dpt = cosA + dw_dpt * py * ct_in;
  const double dpx_deta = dw_deta * py * ct_in;
  const double dpx_dct = w * py;
  switch (component) {
    case kfbase::core::MOMENT_X:
      blk(PHI, PHI) = -px;
      blk(PHI, P) = -dpy_dpt;
      blk(P, PHI) = blk(PHI, P);
      blk(PHI, ETA) = -dpy_deta;
      blk(ETA, PHI) = blk(PHI, ETA);
      blk(PHI, T) = -dpy_dct;
      blk(T, PHI) = blk(PHI, T);
      blk(P, P) = -dw_dpt * ct_in * sinA +
        d2w_d2pt * py * ct_in + dw_dpt * dpy_dpt * ct_in;
      blk(P, ETA) = -dw_deta * ct_in * sinA +
        d2w_dpt_deta * py * ct_in + dw_dpt * dpy_deta * ct_in;
      blk(ETA, P) = blk(P, ETA);
      blk(P, T) = -w * sinA + dw_dpt * py + dw_dpt * dpy_dct * ct_in;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = d2w_d2eta * py * ct_in + dw_deta * dpy_deta * ct_in;
      blk(ETA, T) = dw_deta * py + dw_deta * dpy_dct * ct_in;
      blk(T, ETA) = blk(ETA, T);
      blk(T, T) = w * dpy_dct;
      break;
    case kfbase::core::MOMENT_Y:
      blk(PHI, PHI) = -py;
      blk(PHI, P) = dpx_dpt;
      blk(P, PHI) = blk(PHI, P);
      blk(PHI, ETA) = dpx_deta;
      blk(ETA, PHI) = blk(PHI, ETA);
      blk(PHI, T) = dpx_dct;
      blk(T, PHI) = blk(PHI, T);
      blk(P, P) = -dw_dpt * ct_in * cosA -
        d2w_d2pt * px * ct_in - dw_dpt * dpx_dpt * ct_in;
      blk(P, ETA) = -dw_deta * ct_in * cosA -
        d2w_dpt_deta * px * ct_in - dw_dpt * dpx_deta * ct_in;
      blk(ETA, P) = blk(P, ETA);
      blk(P, T) = -w * cosA - dw_dpt * px - dw_dpt * dpx_dct * ct_in;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = -d2w_d2eta * px * ct_in - dw_deta * dpx_deta * ct_in;
      blk(ETA, T) = -dw_deta * px - dw_deta * dpx_dct * ct_in;
      blk(T, ETA) = blk(ETA, T);
      blk(T, T) = -w * dpx_dct;
      break;
    case kfbase::core::MOMENT_Z:
      blk(P, ETA) = 1.;
      blk(ETA, P) = blk(P, ETA);
      break;
    case kfbase::core::MOMENT_E:
      blk(P, P) = cache_.d2e_d2pt;
      blk(P, ETA) = cache_.d2e_dpt_deta;
      blk(ETA, P) = blk(P, ETA);
      blk(ETA, ETA) = cache_.d2e_d2eta;
      break;
  }
  result->block(bi, bi, n, n) += scale * blk;
}

void kfcmd::core::ChargedParticle::addOutputD2VertexComponent(
    const Eigen::VectorXd& x, kfbase::core::VERTEX_COMPONENT component,
    double scale, Eigen::MatrixXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  if ((n != 7) || (bi < 0) || (result->rows() < bi + n) ||
      (result->cols() < bi + n)) {
    *result += scale * calcOutputD2VertexComponent(x, component);
    return;
  }
  refreshCache_(x);
  // Local indices of the compact 7x7 block.
  const long P = 0;
  const long ETA = 1;
  const long PHI = 2;
  const long R = 3;
  const long T = 5;

  Eigen::Matrix<double, 7, 7> blk = Eigen::Matrix<double, 7, 7>::Zero();
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_out = cache_.ct_out;
  const double ct2 = ct_out * ct_out;
  const double energy = cache_.energy;
  const double qBc = cache_.qBc;
  const double r = cache_.r;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double d2w_d2pt = cache_.d2w_d2pt;
  const double d2w_dpt_deta = cache_.d2w_dpt_deta;
  const double d2w_d2eta = cache_.d2w_d2eta;
  const double de_dpt = cache_.de_dpt;
  const double de_deta = cache_.de_deta;
  const double d2e_d2pt = cache_.d2e_d2pt;
  const double d2e_dpt_deta = cache_.d2e_dpt_deta;
  const double d2e_d2eta = cache_.d2e_d2eta;
  const double a = r - cache_.rho;
  const double cosA = cache_.cos_out;
  const double sinA = cache_.sin_out;
  const double cosP = cache_.cos_phi;
  const double sinP = cache_.sin_phi;
  const double dz = pt * eta * ct_out / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      blk(P, P) = 2. * dw_dpt * ct_out * cosA / qBc +
        r * d2w_d2pt * ct_out * cosA - r * dw_dpt * dw_dpt * ct2 * sinA;
      blk(P, ETA) = dw_deta * ct_out * cosA / qBc +
        r * d2w_dpt_deta * ct_out * cosA - r * dw_dpt * dw_deta * ct2 * sinA;
      blk(ETA, P) = blk(P, ETA);
      blk(P, PHI) = (cosP - cosA) / qBc + r * dw_dpt * ct_out * sinA;
      blk(PHI, P) = blk(P, PHI);
      blk(P, T) = w * cosA / qBc + r * dw_dpt * cosA -
        w * r * dw_dpt * ct_out * sinA;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = r * d2w_d2eta * ct_out * cosA -
        r * dw_deta * dw_deta * ct2 * sinA;
      blk(ETA, PHI) = r * dw_deta * ct_out * sinA;
      blk(PHI, ETA) = blk(ETA, PHI);
      blk(ETA, T) = r * dw_deta * cosA - w * r * dw_deta * ct_out * sinA;
      blk(T, ETA) = blk(ETA, T);
      blk(PHI, PHI) = -a * sinP - r * sinA;
      blk(PHI, R) = -cosP;
      blk(R, PHI) = blk(PHI, R);
      blk(PHI, T) = w * r * sinA;
      blk(T, PHI) = blk(PHI, T);
      blk(T, T) = -w * w * r * sinA;
      break;
    case kfbase::core::VERTEX_Y:
      blk(P, P) = -2. * dw_dpt * ct_out * sinA / qBc -
        r * d2w_d2pt * ct_out * sinA - r * dw_dpt * dw_dpt * ct2 * cosA;
      blk(P, ETA) = -dw_deta * ct_out * sinA / qBc -
        r * d2w_dpt_deta * ct_out * sinA - r * dw_dpt * dw_deta * ct2 * cosA;
      blk(ETA, P) = blk(P, ETA);
      blk(P, PHI) = (sinP + sinA) / qBc + r * dw_dpt * ct_out * cosA;
      blk(PHI, P) = blk(P, PHI);
      blk(P, T) = -w * sinA / qBc - r * dw_dpt * sinA -
        r * dw_dpt * w * ct_out * cosA;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = -r * d2w_d2eta * ct_out * sinA -
        r * dw_deta * dw_deta * ct2 * cosA;
      blk(ETA, PHI) = r * dw_deta * ct_out * cosA;
      blk(PHI, ETA) = blk(ETA, PHI);
      blk(ETA, T) = -r * dw_deta * sinA - w * r * dw_deta * ct_out * cosA;
      blk(T, ETA) = blk(ETA, T);
      blk(PHI, PHI) = a * cosP - r * cosA;
      blk(PHI, R) = -sinP;
      blk(R, PHI) = blk(PHI, R);
      blk(PHI, T) = w * r * cosA;
      blk(T, PHI) = blk(PHI, T);
      blk(T, T) = -w * w * r * cosA;
      break;
    case kfbase::core::VERTEX_Z:
      blk(P, P) = -2. * eta * ct_out * de_dpt / energy / energy +
        2. * dz * de_dpt * de_dpt / energy / energy - dz * d2e_d2pt / energy;
      blk(P, ETA) = ct_out / energy -
        eta * ct_out * de_deta / energy / energy -
        pt * ct_out * de_dpt / energy / energy +
        2. * dz * de_dpt * de_deta / energy / energy -
        dz * d2e_dpt_deta / energy;
      blk(ETA, P) = blk(P, ETA);
      blk(P, T) = eta / energy - pt * eta * de_dpt / energy / energy;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = -2. * pt * ct_out * de_deta / energy / energy +
        2. * dz * de_deta * de_deta / energy / energy - dz * d2e_d2eta / energy;
      blk(ETA, T) = pt / energy - pt * eta * de_deta / energy / energy;
      blk(T, ETA) = blk(ETA, T);
      break;
  }
  result->block(bi, bi, n, n) += scale * blk;
}

void kfcmd::core::ChargedParticle::addInputD2VertexComponent(
    const Eigen::VectorXd& x, kfbase::core::VERTEX_COMPONENT component,
    double scale, Eigen::MatrixXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  if ((n != 7) || (bi < 0) || (result->rows() < bi + n) ||
      (result->cols() < bi + n)) {
    *result += scale * calcInputD2VertexComponent(x, component);
    return;
  }
  refreshCache_(x);
  // Local indices of the compact 7x7 block.
  const long P = 0;
  const long ETA = 1;
  const long PHI = 2;
  const long R = 3;
  const long T = 6;

  Eigen::Matrix<double, 7, 7> blk = Eigen::Matrix<double, 7, 7>::Zero();
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_in = cache_.ct_in;
  const double ct2 = ct_in * ct_in;
  const double energy = cache_.energy;
  const double qBc = cache_.qBc;
  const double r = cache_.r;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double d2w_d2pt = cache_.d2w_d2pt;
  const double d2w_dpt_deta = cache_.d2w_dpt_deta;
  const double d2w_d2eta = cache_.d2w_d2eta;
  const double de_dpt = cache_.de_dpt;
  const double de_deta = cache_.de_deta;
  const double d2e_d2pt = cache_.d2e_d2pt;
  const double d2e_dpt_deta = cache_.d2e_dpt_deta;
  const double d2e_d2eta = cache_.d2e_d2eta;
  const double a = r - cache_.rho;
  const double cosA = cache_.cos_in;
  const double sinA = cache_.sin_in;
  const double cosP = cache_.cos_phi;
  const double sinP = cache_.sin_phi;
  const double dz = pt * eta * ct_in / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      blk(P, P) = 2. * dw_dpt * ct_in * cosA / qBc +
        r * d2w_d2pt * ct_in * cosA - r * dw_dpt * dw_dpt * ct2 * sinA;
      blk(P, ETA) = dw_deta * ct_in * cosA / qBc +
        r * d2w_dpt_deta * ct_in * cosA - r * dw_dpt * dw_deta * ct2 * sinA;
      blk(ETA, P) = blk(P, ETA);
      blk(P, PHI) = (cosP - cosA) / qBc + r * dw_dpt * ct_in * sinA;
      blk(PHI, P) = blk(P, PHI);
      blk(P, T) = w * cosA / qBc + r * dw_dpt * cosA -
        w * r * dw_dpt * ct_in * sinA;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = r * d2w_d2eta * ct_in * cosA -
        r * dw_deta * dw_deta * ct2 * sinA;
      blk(ETA, PHI) = r * dw_deta * ct_in * sinA;
      blk(PHI, ETA) = blk(ETA, PHI);
      blk(ETA, T) = r * dw_deta * cosA - w * r * dw_deta * ct_in * sinA;
      blk(T, ETA) = blk(ETA, T);
      blk(PHI, PHI) = -a * sinP - r * sinA;
      blk(PHI, R) = -cosP;
      blk(R, PHI) = blk(PHI, R);
      blk(PHI, T) = w * r * sinA;
      blk(T, PHI) = blk(PHI, T);
      blk(T, T) = -w * w * r * sinA;
      break;
    case kfbase::core::VERTEX_Y:
      blk(P, P) = -2. * dw_dpt * ct_in * sinA / qBc -
        r * d2w_d2pt * ct_in * sinA - r * dw_dpt * dw_dpt * ct2 * cosA;
      blk(P, ETA) = -dw_deta * ct_in * sinA / qBc -
        r * d2w_dpt_deta * ct_in * sinA - r * dw_dpt * dw_deta * ct2 * cosA;
      blk(ETA, P) = blk(P, ETA);
      blk(P, PHI) = (sinP + sinA) / qBc + r * dw_dpt * ct_in * cosA;
      blk(PHI, P) = blk(P, PHI);
      blk(P, T) = -w * sinA / qBc - r * dw_dpt * sinA -
        r * dw_dpt * w * ct_in * cosA;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = -r * d2w_d2eta * ct_in * sinA -
        r * dw_deta * dw_deta * ct2 * cosA;
      blk(ETA, PHI) = r * dw_deta * ct_in * cosA;
      blk(PHI, ETA) = blk(ETA, PHI);
      blk(ETA, T) = -r * dw_deta * sinA - w * r * dw_deta * ct_in * cosA;
      blk(T, ETA) = blk(ETA, T);
      blk(PHI, PHI) = a * cosP - r * cosA;
      blk(PHI, R) = -sinP;
      blk(R, PHI) = blk(PHI, R);
      blk(PHI, T) = w * r * cosA;
      blk(T, PHI) = blk(PHI, T);
      blk(T, T) = -w * w * r * cosA;
      break;
    case kfbase::core::VERTEX_Z:
      blk(P, P) = -2. * eta * ct_in * de_dpt / energy / energy +
        2. * dz * de_dpt * de_dpt / energy / energy - dz * d2e_d2pt / energy;
      blk(P, ETA) = ct_in / energy -
        eta * ct_in * de_deta / energy / energy -
        pt * ct_in * de_dpt / energy / energy +
        2. * dz * de_dpt * de_deta / energy / energy -
        dz * d2e_dpt_deta / energy;
      blk(ETA, P) = blk(P, ETA);
      blk(P, T) = eta / energy - pt * eta * de_dpt / energy / energy;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = -2. * pt * ct_in * de_deta / energy / energy +
        2. * dz * de_deta * de_deta / energy / energy - dz * d2e_d2eta / energy;
      blk(ETA, T) = pt / energy - pt * eta * de_deta / energy / energy;
      blk(T, ETA) = blk(ETA, T);
      break;
  }
  result->block(bi, bi, n, n) += scale * blk;
}

// =============================================================================
// Block-only accumulators of the FIRST derivatives (gradients).
//
// Here the entries are written into the caller's FULL buffer, so the absolute
// indices of this track's block ARE needed and are kept (pt_i, time_i and the
// offsets +1, +2, +3, +4). All the values are read from the cache, so these
// methods contain no sqrt, sin or cos either.
// =============================================================================

void kfcmd::core::ChargedParticle::addOutputDMomentumComponent(
    const Eigen::VectorXd& x, kfbase::core::MOMENT_COMPONENT component,
    double scale, Eigen::VectorXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  if ((n != 7) || (bi < 0) || (result->size() < bi + n)) {
    *result += scale * calcOutputDMomentumComponent(x, component);
    return;
  }
  refreshCache_(x);
  const long pt_i = bi;
  const long time_i = bi + 5;
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_out = cache_.ct_out;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double cosA = cache_.cos_out;
  const double sinA = cache_.sin_out;
  const double px = pt * cosA;
  const double py = -pt * sinA;
  switch (component) {
    case kfbase::core::MOMENT_X:
      (*result)(pt_i + 2) += scale * (-py);
      (*result)(pt_i) += scale * (cosA + dw_dpt * py * ct_out);
      (*result)(pt_i + 1) += scale * (dw_deta * py * ct_out);
      (*result)(time_i) += scale * (w * py);
      break;
    case kfbase::core::MOMENT_Y:
      (*result)(pt_i + 2) += scale * px;
      (*result)(pt_i) += scale * (-sinA - dw_dpt * px * ct_out);
      (*result)(pt_i + 1) += scale * (-dw_deta * px * ct_out);
      (*result)(time_i) += scale * (-w * px);
      break;
    case kfbase::core::MOMENT_Z:
      (*result)(pt_i) += scale * eta;
      (*result)(pt_i + 1) += scale * pt;
      break;
    case kfbase::core::MOMENT_E:
      (*result)(pt_i) += scale * cache_.de_dpt;
      (*result)(pt_i + 1) += scale * cache_.de_deta;
      break;
  }
}

void kfcmd::core::ChargedParticle::addInputDMomentumComponent(
    const Eigen::VectorXd& x, kfbase::core::MOMENT_COMPONENT component,
    double scale, Eigen::VectorXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  if ((n != 7) || (bi < 0) || (result->size() < bi + n)) {
    *result += scale * calcInputDMomentumComponent(x, component);
    return;
  }
  refreshCache_(x);
  const long pt_i = bi;
  const long time_i = bi + 6;
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_in = cache_.ct_in;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double cosA = cache_.cos_in;
  const double sinA = cache_.sin_in;
  const double px = pt * cosA;
  const double py = -pt * sinA;
  switch (component) {
    case kfbase::core::MOMENT_X:
      (*result)(pt_i + 2) += scale * (-py);
      (*result)(pt_i) += scale * (cosA + dw_dpt * py * ct_in);
      (*result)(pt_i + 1) += scale * (dw_deta * py * ct_in);
      (*result)(time_i) += scale * (w * py);
      break;
    case kfbase::core::MOMENT_Y:
      (*result)(pt_i + 2) += scale * px;
      (*result)(pt_i) += scale * (-sinA - dw_dpt * px * ct_in);
      (*result)(pt_i + 1) += scale * (-dw_deta * px * ct_in);
      (*result)(time_i) += scale * (-w * px);
      break;
    case kfbase::core::MOMENT_Z:
      (*result)(pt_i) += scale * eta;
      (*result)(pt_i + 1) += scale * pt;
      break;
    case kfbase::core::MOMENT_E:
      (*result)(pt_i) += scale * cache_.de_dpt;
      (*result)(pt_i + 1) += scale * cache_.de_deta;
      break;
  }
}

void kfcmd::core::ChargedParticle::addOutputDVertexComponent(
    const Eigen::VectorXd& x, kfbase::core::VERTEX_COMPONENT component,
    double scale, Eigen::VectorXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  if ((n != 7) || (bi < 0) || (result->size() < bi + n)) {
    *result += scale * calcOutputDVertexComponent(x, component);
    return;
  }
  refreshCache_(x);
  const long pt_i = bi;
  const long time_i = bi + 5;
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_out = cache_.ct_out;
  const double energy = cache_.energy;
  const double qBc = cache_.qBc;
  const double r = cache_.r;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double de_dpt = cache_.de_dpt;
  const double de_deta = cache_.de_deta;
  const double a = r - cache_.rho;
  const double cosA = cache_.cos_out;
  const double sinA = cache_.sin_out;
  const double cosP = cache_.cos_phi;
  const double sinP = cache_.sin_phi;
  const double dz = pt * eta * ct_out / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      (*result)(pt_i) += scale * ((sinP + sinA) / qBc + r * dw_dpt * ct_out * cosA);
      (*result)(pt_i + 1) += scale * (r * dw_deta * ct_out * cosA);
      (*result)(pt_i + 2) += scale * (a * cosP - r * cosA);
      (*result)(pt_i + 3) += scale * (-sinP);
      (*result)(time_i) += scale * (w * r * cosA);
      break;
    case kfbase::core::VERTEX_Y:
      (*result)(pt_i) += scale * ((cosA - cosP) / qBc - r * dw_dpt * ct_out * sinA);
      (*result)(pt_i + 1) += scale * (-r * dw_deta * ct_out * sinA);
      (*result)(pt_i + 2) += scale * (a * sinP + r * sinA);
      (*result)(pt_i + 3) += scale * cosP;
      (*result)(time_i) += scale * (-w * r * sinA);
      break;
    case kfbase::core::VERTEX_Z:
      (*result)(pt_i) += scale * (eta * ct_out / energy - dz * de_dpt / energy);
      (*result)(pt_i + 1) += scale * (pt * ct_out / energy - dz * de_deta / energy);
      (*result)(pt_i + 4) += scale;
      (*result)(time_i) += scale * (pt * eta / energy);
      break;
  }
}

void kfcmd::core::ChargedParticle::addInputDVertexComponent(
    const Eigen::VectorXd& x, kfbase::core::VERTEX_COMPONENT component,
    double scale, Eigen::VectorXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  if ((n != 7) || (bi < 0) || (result->size() < bi + n)) {
    *result += scale * calcInputDVertexComponent(x, component);
    return;
  }
  refreshCache_(x);
  const long pt_i = bi;
  const long time_i = bi + 6;
  const double pt = cache_.pt;
  const double eta = cache_.eta;
  const double ct_in = cache_.ct_in;
  const double energy = cache_.energy;
  const double qBc = cache_.qBc;
  const double r = cache_.r;
  const double w = cache_.w;
  const double dw_dpt = cache_.dw_dpt;
  const double dw_deta = cache_.dw_deta;
  const double de_dpt = cache_.de_dpt;
  const double de_deta = cache_.de_deta;
  const double a = r - cache_.rho;
  const double cosA = cache_.cos_in;
  const double sinA = cache_.sin_in;
  const double cosP = cache_.cos_phi;
  const double sinP = cache_.sin_phi;
  const double dz = pt * eta * ct_in / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      (*result)(pt_i) += scale * ((sinP + sinA) / qBc + r * dw_dpt * ct_in * cosA);
      (*result)(pt_i + 1) += scale * (r * dw_deta * ct_in * cosA);
      (*result)(pt_i + 2) += scale * (a * cosP - r * cosA);
      (*result)(pt_i + 3) += scale * (-sinP);
      (*result)(time_i) += scale * (w * r * cosA);
      break;
    case kfbase::core::VERTEX_Y:
      (*result)(pt_i) += scale * ((cosA - cosP) / qBc - r * dw_dpt * ct_in * sinA);
      (*result)(pt_i + 1) += scale * (-r * dw_deta * ct_in * sinA);
      (*result)(pt_i + 2) += scale * (a * sinP + r * sinA);
      (*result)(pt_i + 3) += scale * cosP;
      (*result)(time_i) += scale * (-w * r * sinA);
      break;
    case kfbase::core::VERTEX_Z:
      (*result)(pt_i) += scale * (eta * ct_in / energy - dz * de_dpt / energy);
      (*result)(pt_i + 1) += scale * (pt * ct_in / energy - dz * de_deta / energy);
      (*result)(pt_i + 4) += scale;
      (*result)(time_i) += scale * (pt * eta / energy);
      break;
  }
}

// =============================================================================
// Accessors of the magnetic field and of the beam position constants.
//
// The particle stores an ITERATOR into the optimizer's unordered map of
// constants, so that a change of the beam position or of the magnetic field is
// seen by all the tracks at once.
//
// setMagneticField() also invalidates the kinematic cache, because the cached
// qBc, w and r depend on B.
//
// These four definitions are MANDATORY: without them libkfcmd_core.so is linked
// with unresolved symbols and every downstream executable fails with
//     undefined reference to `kfcmd::core::ChargedParticle::setBeamX(...)'
// and the three analogues.
// =============================================================================

void kfcmd::core::ChargedParticle::setMagneticField(const std::string& name) {
  const auto it = getConstants()->find(name);
  if (it == getConstants()->end()) {
    // TO DO : exception
  }
  _magnetFieldIterator = it;
  cache_.valid = false;
}

void kfcmd::core::ChargedParticle::setBeamX(const std::string& name) {
  const auto it = getConstants()->find(name);
  if (it == getConstants()->end()) {
    // TO DO : exception
  }
  _beamX = it;
}

void kfcmd::core::ChargedParticle::setBeamY(const std::string& name) {
  const auto it = getConstants()->find(name);
  if (it == getConstants()->end()) {
    // TO DO : exception
  }
  _beamY = it;
}

double kfcmd::core::ChargedParticle::getMagneticField() const {
  return _magnetFieldIterator->second;
}
