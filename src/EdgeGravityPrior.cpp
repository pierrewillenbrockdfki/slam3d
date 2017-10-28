#include "EdgeGravityPrior.hpp"

namespace slam3d
{

// point to camera projection, monocular
EdgeGravityPrior::EdgeGravityPrior() : g2o::BaseUnaryEdge<1, g2o::Vector3D, g2o::VertexSE3>()
{
	setMeasurement(g2o::Vector3D::UnitZ());
	information().setIdentity();
}

bool EdgeGravityPrior::read(std::istream& is)
{
	// measured keypoint
	g2o::Vector3D meas;
	for (int i=0; i<3; i++)
		is >> meas[i];
	setMeasurement(meas);
	if (is.bad()) {
		return false;
	}
	is >> information()(0,0);
	if (is.bad()) {
		//  we overwrite the information matrix
		information().setIdentity();
	}
	return true;
}

bool EdgeGravityPrior::write(std::ostream& os) const
{
	for (int i=0; i<3; i++)
		os  << _measurement[i] << " ";
	os << information()(0,0);
	return os.good();
}

void EdgeGravityPrior::computeError()
{
	g2o::VertexSE3 *v = static_cast<g2o::VertexSE3*>(_vertices[0]);
	Eigen::Quaterniond q = Eigen::Quaterniond(v->estimate().rotation());
	_error << acos((q.inverse() * Eigen::Vector3d::UnitZ()).dot(_measurement));
}

bool EdgeGravityPrior::setMeasurementFromState()
{
	g2o::VertexSE3 *v = static_cast<g2o::VertexSE3*>(_vertices[0]);
	Eigen::Quaterniond q = Eigen::Quaterniond(v->estimate().rotation());
	setMeasurement(q.inverse() * Eigen::Vector3d::UnitZ());
	return true;
}

}