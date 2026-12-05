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
 */

#ifndef __KFCMD_CHARGEDPARTICLE_HPP__
#define __KFCMD_CHARGEDPARTICLE_HPP__
#include <kfbase/core/VertexParticle.hpp>

namespace kfcmd {
  namespace core {
    class ChargedParticle : public kfbase::core::VertexParticle {
    public:
      ChargedParticle(const std::string&, double, double);
      virtual ~ChargedParticle();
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

      // PERF: block-only second derivatives (added in the previous round)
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

      // -----------------------------------------------------------------------
      // PERF: block-only GRADIENTS.
      //
      // The four-momentum and the vertex position of a charged track depend on
      // the seven parameters of that very track only, so each gradient has at
      // most five non-zero entries inside the 7-element block of the track.
      // The overrides below write those entries directly into the caller's
      // buffer: 5 multiplications and 5 additions instead of a heap allocation
      // of a full-length vector plus a memset plus a full-length addition.
      //
      // This is the operation that dominates a gradient-based external solver
      // (SLSQP asks for the Jacobian of the constraints at every trial point of
      // its line search), so the change is what makes the NLopt path
      // competitive in speed.
      // -----------------------------------------------------------------------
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
      double getMagneticField() const;
    private:
      static const double _c;
      std::unordered_map<std::string, double>::const_iterator _magnetFieldIterator;
      std::unordered_map<std::string, double>::const_iterator _beamX;
      std::unordered_map<std::string, double>::const_iterator _beamY;
    };
  } // namespace core
} // namespace kfcmd

#endif
