#ifndef SLAM3D_EDGE_GRAVITY_PRIOR_WITH_BIAS_HPP_
#define SLAM3D_EDGE_GRAVITY_PRIOR_WITH_BIAS_HPP_

#include <g2o/types/slam3d/vertex_se3.h>
#include <g2o/core/base_binary_edge.h>
#include "VertexSO3.hpp"

namespace slam3d
{
/**
 * \brief prior for an pitch roll element
 *
 * Provides a prior for a 3d orientation vertex. Again the measurement is represented by an
 * Vector3D vector.
 */
class EdgeGravityPriorWithBias : public g2o::BaseBinaryEdge<2, g2o::Vector3D, g2o::VertexSE3, VertexSO3>
{
public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW
	EdgeGravityPriorWithBias();
	virtual bool read(std::istream& is);
	virtual bool write(std::ostream& os) const;

	// return the error estimate as a 3-vector
	void computeError();

	// TODO implement analytical derivation
	// virtual void linearizeOplus();

	virtual void setMeasurement(const g2o::Vector3D& m){
		_measurement = m;
	}

	virtual bool setMeasurementData(const double* d){
		Eigen::Map<const g2o::Vector3D> v(d);
		_measurement = v;
		return true;
	}

	virtual bool getMeasurementData(double* d) const{
		Eigen::Map<g2o::Vector3D> v(d);
		v = _measurement;
		return true;
	}

	virtual int measurementDimension() const {return 3;}

	virtual bool setMeasurementFromState();

	virtual double initialEstimatePossible(const g2o::OptimizableGraph::VertexSet& /*from*/,
				g2o::OptimizableGraph::Vertex* /*to*/) {
		return 0.;
	}
};

}
#endif
