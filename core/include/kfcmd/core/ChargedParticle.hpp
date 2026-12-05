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
       * This method tells to particle name of the optimizer constant that represent
       * a magnetic field.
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

      // -----------------------------------------------------------------------
      // PERF: block-only accumulation of the second derivatives.
      //
      // The four-momentum and the vertex position of a charged track depend on
      // the SEVEN parameters of that very track only, so every second
      // derivative is entirely contained in the 7x7 diagonal block of the
      // track. The four overrides below write directly into that block of the
      // caller's N x N accumulator instead of building the full N x N matrix:
      // 392 bytes of the block versus 20.8 kB of the full matrix for the
      // four-pion hypothesis (N = 51), i.e. 53 times less memory traffic, and
      // no separate temporary heap allocation (a fixed 7x7 matrix lives on the
      // stack).
      //
      // The mathematical content is identical to the corresponding
      // calc{Output,Input}D2{Momentum,Vertex}Component(): the same formulas are
      // evaluated, only the indices at which the results are written differ
      // (local indices 0..6 of the block instead of the absolute indices
      // getBeginIndex()..getBeginIndex()+6 of the full vector).
      // -----------------------------------------------------------------------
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
    protected:
      //! A magnetic field getter
      double getMagneticField() const;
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
