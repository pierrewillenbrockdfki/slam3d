#ifndef SLAM_G2O_SOLVER_HPP
#define SLAM_G2O_SOLVER_HPP

#include "Solver.hpp"
#include <g2o/core/sparse_optimizer.h>

namespace slam3d
{	
	/**
	 * @class G2oSolver
	 * @brief A solver for graph otimization that uses the g2o-backend.
	 * @details See: https://github.com/RainerKuemmerle/g2o for documentation
	 * on the backend.
	 */
	class G2oSolver : public Solver
	{
	public:
		EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

		G2oSolver(Logger* logger);
		~G2oSolver();
		
		void addNode(unsigned id, const Transform& pose);
		void addConstraint(unsigned source, unsigned target, const Transform& tf, const Covariance& cov);
		void addGravityConstraint(unsigned vertex_id, const Eigen::Quaterniond& orientation, const Eigen::Matrix2d& cov);
		void setFixed(unsigned id);
		bool compute(unsigned iterations);
		void clear();
		void saveGraph(std::string filename);
		/**
		 * Modifies the epsilon parameter of the dynamic covariance scaling robust kernel.
		 */
		void setDCSEpsilon(double epsilon);

		/**
		 * Sets the expected uncerteinty of the missalignment bias in radians.
		 * Setting zeros will deactiave the bias estimation.
		 */
		void setImuInBodyBiasUncertainty(const Eigen::Vector3d& missalignment_std);
		bool getImuInBodyBias(Eigen::Quaterniond& missalignment);

		IdPoseVector getCorrections();
		
	protected:
		g2o::SparseOptimizer mOptimizer;
		g2o::HyperGraph::VertexSet mNewVertices;
		g2o::HyperGraph::EdgeSet mNewEdges;
		g2o::RobustKernel* mRobustKernel;
		
		IdPoseVector mCorrections;
		bool mInitialized;
		Eigen::Vector3d mIMUInBodyBiasStd;
	};
}

#endif
