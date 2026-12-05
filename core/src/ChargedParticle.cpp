/*
 * KFCmd library
 * See LICENSE file at the top of the source tree.
 *
 * This product includes software developed by the
 * CMD-3 collaboration (https://cmd.inp.nsk.su/).
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 */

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
 */

#include "kfcmd/core/ChargedParticle.hpp"

#include <TMath.h>
#include <cmath>

// -----------------------------------------------------------------------------
// Parameter layout of a charged track (identical throughout the file):
//     0 --- pt
//     1 --- ctg theta   ("eta" in the formulas)
//     2 --- phi
//     3 --- rho
//     4 --- tz
//     5 --- ct_out (the time parameter of the OUTPUT vertex)
//     6 --- ct_in  (the time parameter of the INPUT  vertex)
//
// The azimuthal angle and the unmeasured time parameters enter the equations of
// motion as alpha = w*ct - phi, w = q*B*c/E, E = sqrt(m^2 + (1+eta^2)*pt^2).
//
// IMPORTANT: the four "add*D2*" methods below are block-only implementations of
// the corresponding "calc*D2*" methods. They evaluate the SAME formulas on the
// SAME values; the only difference is that the results are written into a
// compact fixed-size 7x7 matrix (local indices 0..6) instead of a scattered
// 7x7 sub-block of a full N x N matrix. This is the entire content of the
// optimisation - the fit result does not change, only the amount of allocated
// and touched memory.
//
// The file ends with the four accessors of the magnetic field and of the beam
// position constants (setMagneticField, setBeamX, setBeamY, getMagneticField).
// They are declared in the header and MUST be defined here: without them the
// shared library is linked with unresolved symbols and every executable that
// links against libkfcmd_core fails with
//     undefined reference to `kfcmd::core::ChargedParticle::setBeamX(...)'
//     undefined reference to `kfcmd::core::ChargedParticle::setBeamY(...)'
//     undefined reference to `kfcmd::core::ChargedParticle::setMagneticField(...)'
//     undefined reference to `kfcmd::core::ChargedParticle::getMagneticField()'
// -----------------------------------------------------------------------------

const double kfcmd::core::ChargedParticle::_c = 2.99792458e-3;

kfcmd::core::ChargedParticle::ChargedParticle(const std::string& name, double mass,
                                        double charge)
    : kfbase::core::VertexParticle(name, 7, mass, charge) {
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
  fixParameter(6, 0.);
}

kfcmd::core::ChargedParticle::~ChargedParticle() {}

double kfcmd::core::ChargedParticle::calcOutputMomentumComponent(const Eigen::VectorXd& x,
                                                                 kfbase::core::MOMENT_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  const long pt_i = getBeginIndex();
  double result = 0;
  double ct_out = x(pt_i + 5);
  double pt = x(pt_i);
  double eta = x(pt_i + 1);
  double m = getMass();
  double energy = std::sqrt(m * m + (1 + eta * eta) * pt * pt);
  double qBc = getCharge() * getMagneticField() * _c;
  double w = qBc / energy;
  double alpha = w * ct_out - x(pt_i + 2);
  switch (component) {
    case kfbase::core::MOMENT_X:
      result = pt * std::cos(alpha);
      break;
    case kfbase::core::MOMENT_Y:
      result = -pt * std::sin(alpha);
      break;
    case kfbase::core::MOMENT_Z:
      result = pt * eta;
      break;
    case kfbase::core::MOMENT_E:
      result = energy;
      break;
  }
  return result;
}

double kfcmd::core::ChargedParticle::calcInputMomentumComponent(const Eigen::VectorXd& x,
                                                                kfbase::core::MOMENT_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  const long pt_i = getBeginIndex();
  double result = 0;
  double ct_in = x(pt_i + 6);
  double pt = x(pt_i);
  double eta = x(pt_i + 1);
  double m = getMass();
  double energy = std::sqrt(m * m + (1 + eta * eta) * pt * pt);
  double qBc = getCharge() * getMagneticField() * _c;
  double w = qBc / energy;
  double alpha = w * ct_in - x(pt_i + 2);
  switch (component) {
  case kfbase::core::MOMENT_X:
    result = pt * std::cos(alpha);
    break;
  case kfbase::core::MOMENT_Y:
    result = -pt * std::sin(alpha);
    break;
  case kfbase::core::MOMENT_Z:
    result = pt * eta;
    break;
  case kfbase::core::MOMENT_E:
    result = energy;
    break;
  }
  return result;
}

Eigen::VectorXd kfcmd::core::ChargedParticle::calcOutputDMomentumComponent(const Eigen::VectorXd& x,
                                                                           kfbase::core::MOMENT_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  const long pt_i = getBeginIndex();
  const long time_i = pt_i + 5;
  Eigen::VectorXd result = Eigen::VectorXd::Zero(x.size());
  double ct_out = x(time_i);
  double m = getMass();
  double m2 = m * m;
  double eta = x(pt_i + 1);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double energy = std::sqrt(m2 + (1 + eta2) * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double w = qBc / energy;
  double dw_de = -w / energy;
  double de_dpt = pt * (1 + eta2) / energy;
  double de_deta = pt2 * eta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double alpha = w * ct_out - x(pt_i + 2);
  double sinA = std::sin(alpha);
  double cosA = std::cos(alpha);
  double px = pt * cosA;
  double py = -pt * sinA;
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
      result(pt_i) = de_dpt;
      result(pt_i + 1) = de_deta;
      break;
  }
  return result;
}

Eigen::VectorXd kfcmd::core::ChargedParticle::calcInputDMomentumComponent(const Eigen::VectorXd& x,
                                                                          kfbase::core::MOMENT_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  const long pt_i = getBeginIndex();
  const long time_i = pt_i + 6;
  Eigen::VectorXd result = Eigen::VectorXd::Zero(x.size());
  double ct_in = x(time_i);
  double m = getMass();
  double m2 = m * m;
  double eta = x(pt_i + 1);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double energy = std::sqrt(m2 + (1 + eta2) * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double w = qBc / energy;
  double dw_de = -w / energy;
  double de_dpt = pt * (1 + eta2) / energy;
  double de_deta = pt2 * eta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double alpha = w * ct_in - x(pt_i + 2);
  double sinA = std::sin(alpha);
  double cosA = std::cos(alpha);
  double px = pt * cosA;
  double py = -pt * sinA;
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
      result(pt_i) = de_dpt;
      result(pt_i + 1) = de_deta;
      break;
  }
  return result;
}

Eigen::MatrixXd kfcmd::core::ChargedParticle::calcOutputD2MomentumComponent(const Eigen::VectorXd& x,
                                                                            kfbase::core::MOMENT_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  const long pt_i = getBeginIndex();
  const long eta_i = pt_i + 1;
  const long phi_i = pt_i + 2;
  const long time_i = pt_i + 5;
  Eigen::MatrixXd result = Eigen::MatrixXd::Zero(x.size(), x.size());
  double ct_out = x(time_i);
  double m = getMass();
  double m2 = m * m;
  double eta = x(eta_i);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m2 + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double w = qBc / energy;
  double dw_de = -w / energy;
  double d2w_d2e = 2. * w / energy / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  double d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  double d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;
  double alpha = w * ct_out - x(phi_i);
  double sinA = std::sin(alpha);
  double cosA = std::cos(alpha);
  double px = pt * cosA;
  double py = -pt * sinA;
  double dpy_dpt = -sinA - dw_dpt * px * ct_out;
  double dpy_deta = -dw_deta * px * ct_out;
  double dpy_dct = -w * px;
  double dpx_dpt = cosA + dw_dpt * py * ct_out;
  double dpx_deta = dw_deta * py * ct_out;
  double dpx_dct = w * py;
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
      result(pt_i, eta_i) = 1;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      break;
    case kfbase::core::MOMENT_E:
      result(pt_i, pt_i) = d2e_d2pt;
      result(pt_i, eta_i) = d2e_dpt_deta;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(eta_i, eta_i) = d2e_d2eta;
      break;
  }
  return result;
}

Eigen::MatrixXd kfcmd::core::ChargedParticle::calcInputD2MomentumComponent(const Eigen::VectorXd& x,
                                                                           kfbase::core::MOMENT_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  const long pt_i = getBeginIndex();
  const long eta_i = pt_i + 1;
  const long phi_i = pt_i + 2;
  const long time_i = pt_i + 6;
  Eigen::MatrixXd result = Eigen::MatrixXd::Zero(x.size(), x.size());
  double ct_in = x(time_i);
  double m = getMass();
  double m2 = m * m;
  double eta = x(eta_i);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m2 + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double w = qBc / energy;
  double dw_de = -w / energy;
  double d2w_d2e = 2. * w / energy / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  double d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  double d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;
  double alpha = w * ct_in - x(phi_i);
  double sinA = std::sin(alpha);
  double cosA = std::cos(alpha);
  double px = pt * cosA;
  double py = -pt * sinA;
  double dpy_dpt = -sinA - dw_dpt * px * ct_in;
  double dpy_deta = -dw_deta * px * ct_in;
  double dpy_dct = -w * px;
  double dpx_dpt = cosA + dw_dpt * py * ct_in;
  double dpx_deta = dw_deta * py * ct_in;
  double dpx_dct = w * py;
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
      result(pt_i, pt_i) = d2e_d2pt;
      result(pt_i, eta_i) = d2e_dpt_deta;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(eta_i, eta_i) = d2e_d2eta;
      break;
  }
  return result;
}

double kfcmd::core::ChargedParticle::calcOutputVertexComponent(const Eigen::VectorXd& x,
                                                               kfbase::core::VERTEX_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  long pt_i = getBeginIndex();
  double result = 0;
  double ct_out = x(pt_i + 5);
  double m = getMass();
  double eta = x(pt_i + 1);
  double pt = x(pt_i);
  double energy = std::sqrt(m * m + (1 + eta * eta) * pt * pt);
  double qBc = getCharge() * getMagneticField() * _c;
  double r = pt / qBc;
  double w = qBc / energy;
  double phi = x(pt_i + 2);
  double alpha = w * ct_out - phi;
  double a = r - x(pt_i + 3);
  switch (component) {
    case kfbase::core::VERTEX_X:
      result = _beamX->second + a * std::sin(phi) + r * std::sin(alpha);
      break;
    case kfbase::core::VERTEX_Y:
      result = _beamY->second - a * std::cos(phi) + r * std::cos(alpha);
      break;
    case kfbase::core::VERTEX_Z:
      result = x(pt_i + 4) + pt * eta * ct_out / energy;
      break;
  }
  return result;
}

double kfcmd::core::ChargedParticle::calcInputVertexComponent(const Eigen::VectorXd& x,
                                                              kfbase::core::VERTEX_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  long pt_i = getBeginIndex();
  double result = 0;
  double ct_in = x(pt_i + 6);
  double m = getMass();
  double eta = x(pt_i + 1);
  double pt = x(pt_i);
  double energy = std::sqrt(m * m + (1 + eta * eta) * pt * pt);
  double qBc = getCharge() * getMagneticField() * _c;
  double r = pt / qBc;
  double w = qBc / energy;
  double phi = x(pt_i + 2);
  double alpha = w * ct_in - phi;
  double a = r - x(pt_i + 3);
  switch (component) {
    case kfbase::core::VERTEX_X:
      result = _beamX->second + a * std::sin(phi) + r * std::sin(alpha);
      break;
    case kfbase::core::VERTEX_Y:
      result = _beamY->second - a * std::cos(phi) + r * std::cos(alpha);
      break;
    case kfbase::core::VERTEX_Z:
      result = x(pt_i + 4) + pt * eta * ct_in / energy;
      break;
  }
  return result;
}

Eigen::VectorXd kfcmd::core::ChargedParticle::calcOutputDVertexComponent(const Eigen::VectorXd& x,
                                                                         kfbase::core::VERTEX_COMPONENT component) const {
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  long pt_i = getBeginIndex();
  const long time_i = pt_i + 5;
  Eigen::VectorXd result = Eigen::VectorXd::Zero(x.size());
  double ct_out = x(time_i);
  double m = getMass();
  double eta = x(pt_i + 1);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m * m + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double r = pt / qBc;
  double w = qBc / energy;
  double phi = x(pt_i + 2);
  double alpha = w * ct_out - phi;
  double a = r - x(pt_i + 3);
  double dw_de = -w / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double cosA = std::cos(alpha);
  double sinA = std::sin(alpha);
  double cosP = std::cos(phi);
  double sinP = std::sin(phi);
  double dz = pt * eta * ct_out / energy;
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
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  long pt_i = getBeginIndex();
  const long time_i = pt_i + 6;
  Eigen::VectorXd result = Eigen::VectorXd::Zero(x.size());
  double ct_in = x(time_i);
  double m = getMass();
  double eta = x(pt_i + 1);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m * m + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double r = pt / qBc;
  double w = qBc / energy;
  double phi = x(pt_i + 2);
  double alpha = w * ct_in - phi;
  double a = r - x(pt_i + 3);
  double dw_de = -w / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double cosA = std::cos(alpha);
  double sinA = std::sin(alpha);
  double cosP = std::cos(phi);
  double sinP = std::sin(phi);
  double dz = pt * eta * ct_in / energy;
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
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  long pt_i = getBeginIndex();
  const long eta_i = pt_i + 1;
  const long phi_i = pt_i + 2;
  const long rho_i = pt_i + 3;
  const long time_i = pt_i + 5;
  Eigen::MatrixXd result = Eigen::MatrixXd::Zero(x.size(), x.size());
  double ct_out = x(time_i);
  double ct2 = ct_out * ct_out;
  double m = getMass();
  double eta = x(pt_i + 1);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m * m + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double r = pt / qBc;
  double w = qBc / energy;
  double phi = x(pt_i + 2);
  double alpha = w * ct_out - phi;
  double a = r - x(pt_i + 3);
  double dw_de = -w / energy;
  double d2w_d2e = 2. * w / energy / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  double d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  double d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;
  double cosA = std::cos(alpha);
  double sinA = std::sin(alpha);
  double cosP = std::cos(phi);
  double sinP = std::sin(phi);
  double dz = pt * eta * ct_out / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      result(pt_i, pt_i) = 2. * dw_dpt * ct_out * cosA / qBc + r * d2w_d2pt * ct_out * cosA -
        r * dw_dpt * dw_dpt * ct2 * sinA;
      result(pt_i, eta_i) = dw_deta * ct_out * cosA / qBc +
        r * d2w_dpt_deta * ct_out * cosA - r * dw_dpt * dw_deta * ct2 * sinA;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, phi_i) = (cosP - cosA) / qBc + r * dw_dpt * ct_out * sinA;
      result(phi_i, pt_i) = result(pt_i, phi_i);
      result(pt_i, time_i) = w * cosA / qBc + r * dw_dpt * cosA -
        w * r * dw_dpt * ct_out * sinA;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = r * d2w_d2eta * ct_out * cosA - r * dw_deta * dw_deta * ct2 * sinA;
      result(eta_i, phi_i) = r * dw_deta * ct_out * sinA;
      result(phi_i, eta_i) = result(eta_i, phi_i);
      result(eta_i, time_i) = r * dw_deta * cosA - w * r * dw_deta * ct_out * sinA;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(phi_i, phi_i) = -a * sinP - r * sinA;
      result(phi_i, rho_i) = -cosP;
      result(rho_i, phi_i) = result(phi_i, rho_i);
      result(phi_i, time_i) = w * r * sinA;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(time_i, time_i) = -w * w * r * sinA;
      break;
    case kfbase::core::VERTEX_Y:
      result(pt_i, pt_i) = -2. * dw_dpt * ct_out * sinA / qBc - r * d2w_d2pt * ct_out * sinA -
        r * dw_dpt * dw_dpt * ct2 * cosA;
      result(pt_i, eta_i) = -dw_deta * ct_out * sinA / qBc - r * d2w_dpt_deta * ct_out * sinA -
        r * dw_dpt * dw_deta * ct2 * cosA;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, phi_i) = (sinP + sinA) / qBc + r * dw_dpt * ct_out * cosA;
      result(phi_i, pt_i) = result(pt_i, phi_i);
      result(pt_i, time_i) = -w * sinA / qBc - r * dw_dpt * sinA - r * dw_dpt * w * ct_out * cosA;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = -r * d2w_d2eta * ct_out * sinA - r * dw_deta * dw_deta * ct2 * cosA;
      result(eta_i, phi_i) = r * dw_deta * ct_out * cosA;
      result(phi_i, eta_i) = result(eta_i, phi_i);
      result(eta_i, time_i) = -r * dw_deta * sinA - w * r * dw_deta * ct_out * cosA;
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
      result(pt_i, eta_i) = ct_out / energy - eta * ct_out * de_deta / energy / energy -
        pt * ct_out * de_dpt / energy / energy + 2. * dz * de_dpt * de_deta / energy / energy -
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
  // 0 --- pt
  // 1 --- ctg theta
  // 2 --- phi
  // 3 --- rho
  // 4 --- tz
  // 5 --- ct_out
  // 6 --- ct_in
  long pt_i = getBeginIndex();
  const long eta_i = pt_i + 1;
  const long phi_i = pt_i + 2;
  const long rho_i = pt_i + 3;
  const long time_i = pt_i + 6;
  Eigen::MatrixXd result = Eigen::MatrixXd::Zero(x.size(), x.size());
  double ct_in = x(time_i);
  double ct2 = ct_in * ct_in;
  double m = getMass();
  double eta = x(pt_i + 1);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m * m + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double r = pt / qBc;
  double w = qBc / energy;
  double phi = x(pt_i + 2);
  double alpha = w * ct_in - phi;
  double a = r - x(pt_i + 3);
  double dw_de = -w / energy;
  double d2w_d2e = 2. * w / energy / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  double d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  double d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;
  double cosA = std::cos(alpha);
  double sinA = std::sin(alpha);
  double cosP = std::cos(phi);
  double sinP = std::sin(phi);
  double dz = pt * eta * ct_in / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      result(pt_i, pt_i) = 2. * dw_dpt * ct_in * cosA / qBc + r * d2w_d2pt * ct_in * cosA -
        r * dw_dpt * dw_dpt * ct2 * sinA;
      result(pt_i, eta_i) = dw_deta * ct_in * cosA / qBc +
        r * d2w_dpt_deta * ct_in * cosA - r * dw_dpt * dw_deta * ct2 * sinA;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, phi_i) = (cosP - cosA) / qBc + r * dw_dpt * ct_in * sinA;
      result(phi_i, pt_i) = result(pt_i, phi_i);
      result(pt_i, time_i) = w * cosA / qBc + r * dw_dpt * cosA -
        w * r * dw_dpt * ct_in * sinA;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = r * d2w_d2eta * ct_in * cosA - r * dw_deta * dw_deta * ct2 * sinA;
      result(eta_i, phi_i) = r * dw_deta * ct_in * sinA;
      result(phi_i, eta_i) = result(eta_i, phi_i);
      result(eta_i, time_i) = r * dw_deta * cosA - w * r * dw_deta * ct_in * sinA;
      result(time_i, eta_i) = result(eta_i, time_i);
      result(phi_i, phi_i) = -a * sinP - r * sinA;
      result(phi_i, rho_i) = -cosP;
      result(rho_i, phi_i) = result(phi_i, rho_i);
      result(phi_i, time_i) = w * r * sinA;
      result(time_i, phi_i) = result(phi_i, time_i);
      result(time_i, time_i) = -w * w * r * sinA;
      break;
    case kfbase::core::VERTEX_Y:
      result(pt_i, pt_i) = -2. * dw_dpt * ct_in * sinA / qBc - r * d2w_d2pt * ct_in * sinA -
        r * dw_dpt * dw_dpt * ct2 * cosA;
      result(pt_i, eta_i) = -dw_deta * ct_in * sinA / qBc - r * d2w_dpt_deta * ct_in * sinA -
        r * dw_dpt * dw_deta * ct2 * cosA;
      result(eta_i, pt_i) = result(pt_i, eta_i);
      result(pt_i, phi_i) = (sinP + sinA) / qBc + r * dw_dpt * ct_in * cosA;
      result(phi_i, pt_i) = result(pt_i, phi_i);
      result(pt_i, time_i) = -w * sinA / qBc - r * dw_dpt * sinA - r * dw_dpt * w * ct_in * cosA;
      result(time_i, pt_i) = result(pt_i, time_i);
      result(eta_i, eta_i) = -r * d2w_d2eta * ct_in * sinA - r * dw_deta * dw_deta * ct2 * cosA;
      result(eta_i, phi_i) = r * dw_deta * ct_in * cosA;
      result(phi_i, eta_i) = result(eta_i, phi_i);
      result(eta_i, time_i) = -r * dw_deta * sinA - w * r * dw_deta * ct_in * cosA;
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
      result(pt_i, eta_i) = ct_in / energy - eta * ct_in * de_deta / energy / energy -
        pt * ct_in * de_dpt / energy / energy + 2. * dz * de_dpt * de_deta / energy / energy -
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
// Block-only accumulators.
//
// Each of the four methods below reproduces the corresponding calc*D2* method
// verbatim; the only difference is the destination: the results are written
// into a compact FIXED-SIZE 7x7 matrix (on the stack, no heap allocation) with
// the LOCAL indices
//     P   = 0   (pt)
//     ETA = 1   (ctg theta)
//     PHI = 2   (phi)
//     R   = 3   (rho)
//     T   = 5   (ct_out) for the OUTPUT methods / 6 (ct_in) for the INPUT ones,
// instead of a 7x7 sub-block of a full N x N matrix. The reads from x keep
// using the ABSOLUTE indices bi..bi+6, because x is always the full vector.
//
// This preserves the mathematics bit-for-bit and removes, per call, a 20.8 kB
// heap allocation and 20.8 kB of read+write traffic (for the four-pion
// hypothesis, N = 51). Note that tz (index 4) never receives a second
// derivative for the trajectory parameterisation (it enters linearly), so no
// local constant is defined for it.
// =============================================================================

void kfcmd::core::ChargedParticle::addOutputD2MomentumComponent(
    const Eigen::VectorXd& x, kfbase::core::MOMENT_COMPONENT component,
    double scale, Eigen::MatrixXd* result) const {
  if (!result) return;
  if (0. == scale) return;
  const long bi = getBeginIndex();
  const long n = getN();
  // Defensive check: the block-only path requires the accumulator to be large
  // enough to host the whole block. If not (a misconfigured caller), fall back
  // to the generic full-matrix path, which is always correct.
  if ((n != 7) || (bi < 0) || (result->rows() < bi + n) ||
      (result->cols() < bi + n)) {
    *result += scale * calcOutputD2MomentumComponent(x, component);
    return;
  }

  const long P = 0, ETA = 1, PHI = 2, T = 5;
  const long pt_i = bi;
  const long eta_i = bi + 1;
  const long phi_i = bi + 2;
  const long time_i = bi + 5;

  Eigen::Matrix<double, 7, 7> blk = Eigen::Matrix<double, 7, 7>::Zero();
  double ct_out = x(time_i);
  double m = getMass();
  double m2 = m * m;
  double eta = x(eta_i);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m2 + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double w = qBc / energy;
  double dw_de = -w / energy;
  double d2w_d2e = 2. * w / energy / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  double d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  double d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;
  double alpha = w * ct_out - x(phi_i);
  double sinA = std::sin(alpha);
  double cosA = std::cos(alpha);
  double px = pt * cosA;
  double py = -pt * sinA;
  double dpy_dpt = -sinA - dw_dpt * px * ct_out;
  double dpy_deta = -dw_deta * px * ct_out;
  double dpy_dct = -w * px;
  double dpx_dpt = cosA + dw_dpt * py * ct_out;
  double dpx_deta = dw_deta * py * ct_out;
  double dpx_dct = w * py;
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
      blk(P, P) = d2e_d2pt;
      blk(P, ETA) = d2e_dpt_deta;
      blk(ETA, P) = blk(P, ETA);
      blk(ETA, ETA) = d2e_d2eta;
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

  const long P = 0, ETA = 1, PHI = 2, T = 6;
  const long pt_i = bi;
  const long eta_i = bi + 1;
  const long phi_i = bi + 2;
  const long time_i = bi + 6;

  Eigen::Matrix<double, 7, 7> blk = Eigen::Matrix<double, 7, 7>::Zero();
  double ct_in = x(time_i);
  double m = getMass();
  double m2 = m * m;
  double eta = x(eta_i);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m2 + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double w = qBc / energy;
  double dw_de = -w / energy;
  double d2w_d2e = 2. * w / energy / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  double d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  double d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;
  double alpha = w * ct_in - x(phi_i);
  double sinA = std::sin(alpha);
  double cosA = std::cos(alpha);
  double px = pt * cosA;
  double py = -pt * sinA;
  double dpy_dpt = -sinA - dw_dpt * px * ct_in;
  double dpy_deta = -dw_deta * px * ct_in;
  double dpy_dct = -w * px;
  double dpx_dpt = cosA + dw_dpt * py * ct_in;
  double dpx_deta = dw_deta * py * ct_in;
  double dpx_dct = w * py;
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
      blk(P, P) = d2e_d2pt;
      blk(P, ETA) = d2e_dpt_deta;
      blk(ETA, P) = blk(P, ETA);
      blk(ETA, ETA) = d2e_d2eta;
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

  const long P = 0, ETA = 1, PHI = 2, R = 3, T = 5;
  const long pt_i = bi;
  const long eta_i = bi + 1;
  const long phi_i = bi + 2;
  const long rho_i = bi + 3;
  const long time_i = bi + 5;

  Eigen::Matrix<double, 7, 7> blk = Eigen::Matrix<double, 7, 7>::Zero();
  double ct_out = x(time_i);
  double ct2 = ct_out * ct_out;
  double m = getMass();
  double eta = x(eta_i);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m * m + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double r = pt / qBc;
  double w = qBc / energy;
  double phi = x(phi_i);
  double alpha = w * ct_out - phi;
  double a = r - x(rho_i);
  double dw_de = -w / energy;
  double d2w_d2e = 2. * w / energy / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  double d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  double d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;
  double cosA = std::cos(alpha);
  double sinA = std::sin(alpha);
  double cosP = std::cos(phi);
  double sinP = std::sin(phi);
  double dz = pt * eta * ct_out / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      blk(P, P) = 2. * dw_dpt * ct_out * cosA / qBc + r * d2w_d2pt * ct_out * cosA -
        r * dw_dpt * dw_dpt * ct2 * sinA;
      blk(P, ETA) = dw_deta * ct_out * cosA / qBc +
        r * d2w_dpt_deta * ct_out * cosA - r * dw_dpt * dw_deta * ct2 * sinA;
      blk(ETA, P) = blk(P, ETA);
      blk(P, PHI) = (cosP - cosA) / qBc + r * dw_dpt * ct_out * sinA;
      blk(PHI, P) = blk(P, PHI);
      blk(P, T) = w * cosA / qBc + r * dw_dpt * cosA -
        w * r * dw_dpt * ct_out * sinA;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = r * d2w_d2eta * ct_out * cosA - r * dw_deta * dw_deta * ct2 * sinA;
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
      blk(P, P) = -2. * dw_dpt * ct_out * sinA / qBc - r * d2w_d2pt * ct_out * sinA -
        r * dw_dpt * dw_dpt * ct2 * cosA;
      blk(P, ETA) = -dw_deta * ct_out * sinA / qBc - r * d2w_dpt_deta * ct_out * sinA -
        r * dw_dpt * dw_deta * ct2 * cosA;
      blk(ETA, P) = blk(P, ETA);
      blk(P, PHI) = (sinP + sinA) / qBc + r * dw_dpt * ct_out * cosA;
      blk(PHI, P) = blk(P, PHI);
      blk(P, T) = -w * sinA / qBc - r * dw_dpt * sinA - r * dw_dpt * w * ct_out * cosA;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = -r * d2w_d2eta * ct_out * sinA - r * dw_deta * dw_deta * ct2 * cosA;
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
      blk(P, ETA) = ct_out / energy - eta * ct_out * de_deta / energy / energy -
        pt * ct_out * de_dpt / energy / energy + 2. * dz * de_dpt * de_deta / energy / energy -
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

  const long P = 0, ETA = 1, PHI = 2, R = 3, T = 6;
  const long pt_i = bi;
  const long eta_i = bi + 1;
  const long phi_i = bi + 2;
  const long rho_i = bi + 3;
  const long time_i = bi + 6;

  Eigen::Matrix<double, 7, 7> blk = Eigen::Matrix<double, 7, 7>::Zero();
  double ct_in = x(time_i);
  double ct2 = ct_in * ct_in;
  double m = getMass();
  double eta = x(eta_i);
  double eta2 = eta * eta;
  double pt = x(pt_i);
  double pt2 = pt * pt;
  double c0 = 1 + eta2;
  double energy = std::sqrt(m * m + c0 * pt2);
  double qBc = getCharge() * getMagneticField() * _c;
  double r = pt / qBc;
  double w = qBc / energy;
  double phi = x(phi_i);
  double alpha = w * ct_in - phi;
  double a = r - x(rho_i);
  double dw_de = -w / energy;
  double d2w_d2e = 2. * w / energy / energy;
  double de_dpt = pt * c0 / energy;
  double de_deta = pt2 * eta / energy;
  double d2e_d2pt = c0 / energy - de_dpt * de_dpt / energy;
  double d2e_dpt_deta = 2. * eta * pt / energy - de_dpt * de_deta / energy;
  double d2e_d2eta = pt2 / energy - de_deta * de_deta / energy;
  double dw_dpt = dw_de * de_dpt;
  double dw_deta = dw_de * de_deta;
  double d2w_d2pt = d2w_d2e * de_dpt * de_dpt + dw_de * d2e_d2pt;
  double d2w_dpt_deta = d2w_d2e * de_dpt * de_deta + dw_de * d2e_dpt_deta;
  double d2w_d2eta = d2w_d2e * de_deta * de_deta + dw_de * d2e_d2eta;
  double cosA = std::cos(alpha);
  double sinA = std::sin(alpha);
  double cosP = std::cos(phi);
  double sinP = std::sin(phi);
  double dz = pt * eta * ct_in / energy;
  switch (component) {
    case kfbase::core::VERTEX_X:
      blk(P, P) = 2. * dw_dpt * ct_in * cosA / qBc + r * d2w_d2pt * ct_in * cosA -
        r * dw_dpt * dw_dpt * ct2 * sinA;
      blk(P, ETA) = dw_deta * ct_in * cosA / qBc +
        r * d2w_dpt_deta * ct_in * cosA - r * dw_dpt * dw_deta * ct2 * sinA;
      blk(ETA, P) = blk(P, ETA);
      blk(P, PHI) = (cosP - cosA) / qBc + r * dw_dpt * ct_in * sinA;
      blk(PHI, P) = blk(P, PHI);
      blk(P, T) = w * cosA / qBc + r * dw_dpt * cosA -
        w * r * dw_dpt * ct_in * sinA;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = r * d2w_d2eta * ct_in * cosA - r * dw_deta * dw_deta * ct2 * sinA;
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
      blk(P, P) = -2. * dw_dpt * ct_in * sinA / qBc - r * d2w_d2pt * ct_in * sinA -
        r * dw_dpt * dw_dpt * ct2 * cosA;
      blk(P, ETA) = -dw_deta * ct_in * sinA / qBc - r * d2w_dpt_deta * ct_in * sinA -
        r * dw_dpt * dw_deta * ct2 * cosA;
      blk(ETA, P) = blk(P, ETA);
      blk(P, PHI) = (sinP + sinA) / qBc + r * dw_dpt * ct_in * cosA;
      blk(PHI, P) = blk(P, PHI);
      blk(P, T) = -w * sinA / qBc - r * dw_dpt * sinA - r * dw_dpt * w * ct_in * cosA;
      blk(T, P) = blk(P, T);
      blk(ETA, ETA) = -r * d2w_d2eta * ct_in * sinA - r * dw_deta * dw_deta * ct2 * cosA;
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
      blk(P, ETA) = ct_in / energy - eta * ct_in * de_deta / energy / energy -
        pt * ct_in * de_dpt / energy / energy + 2. * dz * de_dpt * de_deta / energy / energy -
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
// Accessors of the magnetic field and of the beam position constants.
//
// The particle does not store the numerical value of the magnetic field or of
// the beam position: it stores an ITERATOR to the corresponding entry of the
// optimizer's unordered map of constants (see Function::getConstants()). The
// iterators are obtained once, at the moment the particle is registered in a
// hypothesis (kfbase::core::Hypothesis::addChargedParticle() calls
// setMagneticField/setBeamX/setBeamY), and are dereferenced on every evaluation
// of the trajectory. This keeps the constants shared and changeable per event
// (setBeamXY() updates them for each event without touching the particles).
//
// The four definitions below ARE REQUIRED: the declarations in the header are
// not enough, because these functions are actually called from other
// translation units (kfcmd::core::Hypothesis::addChargedParticle and every
// evaluation of the trajectory / four-momentum). Without them the shared
// library is linked with unresolved symbols and every downstream executable
// fails with "undefined reference to ...".
// =============================================================================

void kfcmd::core::ChargedParticle::setMagneticField(const std::string& name) {
  const auto it = getConstants()->find(name);
  if (it == getConstants()->end()) {
    // TO DO : exception
  }
  _magnetFieldIterator = it;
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
  // Dereferenced on every call of the trajectory formulas; the iterator points
  // into the optimizer's constants map, which is filled before the first
  // optimization and is not modified afterwards (setBeamXY changes the VALUE
  // behind an existing key, which does not invalidate the iterator).
  return _magnetFieldIterator->second;
}
