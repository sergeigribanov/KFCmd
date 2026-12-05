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
 * @file ChargedParticle.hpp
 *
 * @brief ChargedParticle class definition
 *
 * @ingroup KFCmd
 *
 * @author Sergei Gribanov
 * Contact: ssgribanov@gmail.com
 *
 * =============================================================================
 * CACHE OF THE KINEMATIC QUANTITIES
 * =============================================================================
 * Every four-momentum component, every trajectory component and every one of
 * their derivatives depends ONLY on the seven parameters of this track and on
 * the magnetic field, which is fixed for a given hypothesis. While an
 * optimization is running, however, one and the same track is evaluated many
 * times AT THE SAME POINT: it takes part in seven constraints (four momentum /
 * energy ones and three vertex ones), and both the residual and the gradient of
 * each of them ask for the components again. As a result the same
 *
 *     energy = sqrt(m^2 + (1+eta^2) pt^2)
 *     w      = qBc / energy
 *     alpha  = w * ct - phi
 *     sin(alpha), cos(alpha), sin(phi), cos(phi)
 *
 * are recomputed up to fourteen times per callback invocation. Each such
 * recomputation costs one square root and two or four calls of the libm
 * sin/cos, i.e. about 250 ns, and it is the dominant cost of a general purpose
 * solver such as SLSQP.
 *
 * The cache below stores the last computed set of quantities together with the
 * seven parameter values it was computed from. A cache hit is decided by seven
 * double comparisons (about 20 ns), which is an order of magnitude cheaper than
 * a single sin/cos pair. All the intermediate derivatives that appear in the
 * gradients and in the Hessians are cached as well, so those methods become
 * purely arithmetic.
 *
 * The mathematics does not change in any way: the same formulas are evaluated
 * with the same std:: functions, only once instead of ten times. The result is
 * bit-for-bit identical to the one produced without the cache.
 *
 * Invalidation:
 *   - a change of any of the seven parameters (checked by exact comparison);
 *   - a call of setMagneticField(), which changes B and therefore qBc, w and r.
 * A change of the beam position (setBeamXY) does NOT invalidate the cache: the
 * beam enters only the trajectory expression itself, not any cached quantity.
 * =============================================================================
 */

#ifndef __KFCMD_CHARGEDPARTICLE_HPP__
#define __KFCMD_CHARGEDPARTICLE_HPP__
#include <kfbase/core/VertexParticle.hpp>

namespace kfcmd {
  namespace core {
    /**
     * Implementation of a facility that describes charged particle
     * properties in the case of the CMD-3 detector ussage.
     */
    class ChargedParticle : public kfbase::core::VertexParticle {
    public:
      //! A constructor
      /*!
       * @param name (particle name)
       *
       * @param mass (particle mass)
       *
       * @param charge (particle charge)
       */
      ChargedParticle(const std::string&, double, double);
      //! A destructor
      virtual ~ChargedParticle();
      //! A magnet field setter
      /*!
       * This method tells to particle name of the optimizer constant that
       * represent a magnetic field. It also invalidates the kinematic cache,
       * because the curvature w = qBc/E and the radius r = pt/qBc depend on it.
       *
       * @param name (name of a constant)
       */
      void setMagneticField(const std::string&);
      void setBeamX(const std::string&);
      void setBeamY(const std::string&);
      virtual double calcOutputMomentumComponent(const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT) const override final;
      virtual double calcInputMomentumComponent(const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT) const override final;
      virtual Eigen::VectorXd calcOutputDMomentumComponent(const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT) const override final;
      virtual Eigen::VectorXd calcInputDMomentumComponent(const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT) const override final;
      virtual Eigen::MatrixXd calcOutputD2MomentumComponent(const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT) const override final;
      virtual Eigen::MatrixXd calcInputD2MomentumComponent(const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT) const override final;
      virtual double calcOutputVertexComponent(const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT) const override final;
      virtual double calcInputVertexComponent(const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT) const override final;
      virtual Eigen::VectorXd calcOutputDVertexComponent(const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT) const override final;
      virtual Eigen::VectorXd calcInputDVertexComponent(const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT) const override final;
      virtual Eigen::MatrixXd calcOutputD2VertexComponent(const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT) const override final;
      virtual Eigen::MatrixXd calcInputD2VertexComponent(const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT) const override final;

      // PERF: block-only second derivatives (see the .cpp for the details).
      virtual void addOutputD2MomentumComponent(
          const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT,
          double, Eigen::MatrixXd*) const override final;
      virtual void addInputD2MomentumComponent(
          const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT,
          double, Eigen::MatrixXd*) const override final;
      virtual void addOutputD2VertexComponent(
          const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT,
          double, Eigen::MatrixXd*) const override final;
      virtual void addInputD2VertexComponent(
          const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT,
          double, Eigen::MatrixXd*) const override final;

      // PERF: block-only gradients (see the .cpp for the details).
      virtual void addOutputDMomentumComponent(
          const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT,
          double, Eigen::VectorXd*) const override final;
      virtual void addInputDMomentumComponent(
          const Eigen::VectorXd&, kfbase::core::MOMENT_COMPONENT,
          double, Eigen::VectorXd*) const override final;
      virtual void addOutputDVertexComponent(
          const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT,
          double, Eigen::VectorXd*) const override final;
      virtual void addInputDVertexComponent(
          const Eigen::VectorXd&, kfbase::core::VERTEX_COMPONENT,
          double, Eigen::VectorXd*) const override final;
    protected:
      //! A magnetic field getter
      double getMagneticField() const;

      // -----------------------------------------------------------------------
      // The cache itself.
      //
      // "valid" is checked BEFORE any of the other fields is read: a cache Miss
      // triggers refreshCache_(), which fills every field.
      // -----------------------------------------------------------------------
      struct KinematicCache {
        // --- the key: the seven parameters the cached values depend on -------
        double pt;
        double eta;
        double phi;
        double rho;
        double tz;
        double ct_out;
        double ct_in;
        // --- the basic quantities --------------------------------------------
        double energy;     // sqrt(m^2 + (1+eta^2) pt^2)
        double w;          // qBc / energy
        double r;          // pt / qBc
        double qBc;        // q * B * c
        double alpha_out;  // w * ct_out - phi
        double alpha_in;   // w * ct_in  - phi
        double sin_out;    // sin(alpha_out)
        double cos_out;    // cos(alpha_out)
        double sin_in;     // sin(alpha_in)
        double cos_in;     // cos(alpha_in)
        double sin_phi;    // sin(phi)
        double cos_phi;    // cos(phi)
        // --- the derivatives of the energy and of the curvature -------------
        double de_dpt;          // d(E)/d(pt)
        double de_deta;         // d(E)/d(eta)
        double dw_de;           // d(w)/d(E)
        double dw_dpt;          // d(w)/d(pt)
        double dw_deta;         // d(w)/d(eta)
        double d2w_d2e;         // d^2(w)/d(E)^2
        double d2e_d2pt;        // d^2(E)/d(pt)^2
        double d2e_dpt_deta;    // d^2(E)/d(pt)d(eta)
        double d2e_d2eta;       // d^2(E)/d(eta)^2
        double d2w_d2pt;        // d^2(w)/d(pt)^2
        double d2w_dpt_deta;    // d^2(w)/d(pt)d(eta)
        double d2w_d2eta;       // d^2(w)/d(eta)^2
        // --- validity flag ---------------------------------------------------
        bool valid;
      };
      // "mutable" because the calc* methods are const but must be able to fill
      // the cache.
      mutable KinematicCache cache_;

      //! Fill the cache for the point x (or confirm that it is already valid)
      /*!
       * A cache hit is decided by comparing the seven parameters of this track
       * with the ones the cache was built from; when they are equal, the method
       * returns immediately. Otherwise it recomputes everything ONCE.
       *
       * @param x (full parameter vector)
       */
      void refreshCache_(const Eigen::VectorXd& x) const;

    private:
      //! A constant that proportional to the light velocity
      static const double _c;
      //! An iterator that points to a magnet field constant
      std::unordered_map<std::string, double>::const_iterator _magnetFieldIterator;
      std::unordered_map<std::string, double>::const_iterator _beamX;
      std::unordered_map<std::string, double>::const_iterator _beamY;
    };
  } // namespace core
} // namespace kfcmd

#endif
