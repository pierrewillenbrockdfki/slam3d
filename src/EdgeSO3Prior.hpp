#ifndef SLAM3D_EDGE_SO3_PRIOR_HPP_
#define SLAM3D_EDGE_SO3_PRIOR_HPP_

#include "VertexSO3.hpp"
#include <g2o/core/base_unary_edge.h>
#include "g2o/types/slam3d/isometry3d_mappings.h"

namespace slam3d
{
/**
 * \brief prior for an SO3 element
 *
 * Provides a prior for an element of SO3. The measurement is represented by a
 * quaternion.
 */
class EdgeSO3Prior : public g2o::BaseUnaryEdge<3, Eigen::Quaterniond, VertexSO3>
{
public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW
	EdgeSO3Prior();
	virtual bool read(std::istream& is);
	virtual bool write(std::ostream& os) const;

	// return the error estimate as a 3-vector
	void computeError();

	// TODO implement analytical derivation
	// virtual void linearizeOplus();

	virtual void setMeasurement(const Eigen::Quaterniond& m){
		_measurement = m;
	}

	virtual bool setMeasurementData(const double* d){
		Eigen::Map<const g2o::Vector3D> v(d);
		_measurement = Eigen::Quaterniond(g2o::internal::fromCompactQuaternion(v));
		return true;
	}

	virtual bool getMeasurementData(double* d) const{
		Eigen::Map<g2o::Vector3D> v(d);
		v = g2o::internal::toCompactQuaternion(_measurement.toRotationMatrix());
		return true;
	}

	virtual int measurementDimension() const {return 3;}

	virtual bool setMeasurementFromState();
};

}
#endif
