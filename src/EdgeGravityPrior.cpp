#include "EdgeGravityPrior.hpp"
#include <mtk/types/S2.hpp>

namespace slam3d
{

// point to camera projection, monocular
EdgeGravityPrior::EdgeGravityPrior() : g2o::BaseUnaryEdge<2, g2o::Vector3D, g2o::VertexSE3>()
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
    for (int i=0; i<3; i++)
        for (int j=0; i<3; i++)
            is >> information()(j,i);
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
    for (int i=0; i<3; i++)
        for (int j=0; i<3; i++)
            os << information()(j,i);
	return os.good();
}

void EdgeGravityPrior::computeError()
{
	g2o::VertexSE3 *v = static_cast<g2o::VertexSE3*>(_vertices[0]);
	Eigen::Quaterniond q = Eigen::Quaterniond(v->estimate().rotation());
	MTK::S2<double> measurement(_measurement);
	MTK::S2<double> state(q.inverse() * Eigen::Vector3d::UnitZ());
	MTK::vectview<double, 2> error(_error.data());
	state.boxminus(error, measurement);
}

bool EdgeGravityPrior::setMeasurementFromState()
{
	g2o::VertexSE3 *v = static_cast<g2o::VertexSE3*>(_vertices[0]);
	Eigen::Quaterniond q = Eigen::Quaterniond(v->estimate().rotation());
	setMeasurement(q.inverse() * Eigen::Vector3d::UnitZ());
	return true;
}

}