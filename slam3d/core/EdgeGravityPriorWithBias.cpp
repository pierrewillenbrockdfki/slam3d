#include "EdgeGravityPriorWithBias.hpp"
#include <mtk/types/S2.hpp>

namespace slam3d
{

// point to camera projection, monocular
EdgeGravityPriorWithBias::EdgeGravityPriorWithBias() : g2o::BaseBinaryEdge<2, g2o::Vector3D, g2o::VertexSE3, VertexSO3>()
{
	setMeasurement(g2o::Vector3D::UnitZ());
	information().setIdentity();
}

bool EdgeGravityPriorWithBias::read(std::istream& is)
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

bool EdgeGravityPriorWithBias::write(std::ostream& os) const
{
	for (int i=0; i<3; i++)
		os  << _measurement[i] << " ";
    for (int i=0; i<3; i++)
        for (int j=0; i<3; i++)
            os << information()(j,i);
	return os.good();
}

void EdgeGravityPriorWithBias::computeError()
{
	g2o::VertexSE3 *v = static_cast<g2o::VertexSE3*>(_vertices[0]);
	VertexSO3 *imu2body_missalignment = static_cast<VertexSO3*>(_vertices[1]);
	Eigen::Quaterniond q = Eigen::Quaterniond(v->estimate().rotation());
	Eigen::Quaterniond q_bias = imu2body_missalignment->estimate();
	MTK::S2<double> measurement(_measurement);
	MTK::S2<double> state(q_bias.inverse() * (q.inverse() * Eigen::Vector3d::UnitZ()));
	MTK::vectview<double, 2> error(_error.data());
	state.boxminus(error, measurement);
}

bool EdgeGravityPriorWithBias::setMeasurementFromState()
{
	g2o::VertexSE3 *v = static_cast<g2o::VertexSE3*>(_vertices[0]);
	VertexSO3 *imu2body_missalignment = static_cast<VertexSO3*>(_vertices[1]);
	Eigen::Quaterniond q = Eigen::Quaterniond(v->estimate().rotation());
	Eigen::Quaterniond q_bias = imu2body_missalignment->estimate();
	setMeasurement(q_bias.inverse() * (q.inverse() * Eigen::Vector3d::UnitZ()));
	return true;
}

}