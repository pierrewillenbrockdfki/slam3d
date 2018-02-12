#include "edge_direction_prior_with_bias.h"
#include <mtk/types/S2.hpp>

namespace g2o
{

// point to camera projection, monocular
EdgeDirectionPriorWithBias::EdgeDirectionPriorWithBias(const Vector3& m, const Vector3& r)
    : BaseBinaryEdge<2, Vector3, VertexSE3, VertexSO3>()
{
    _measurement = m / m.norm();
    _reference = r / r.norm();
    information().setIdentity();
}

bool EdgeDirectionPriorWithBias::read(std::istream& is)
{
    return false;
}

bool EdgeDirectionPriorWithBias::write(std::ostream& os) const
{
    return false;
}

void EdgeDirectionPriorWithBias::computeError()
{
    VertexSE3 *v = static_cast<VertexSE3*>(_vertices[0]);
    VertexSO3 *imu2body_missalignment = static_cast<VertexSO3*>(_vertices[1]);
    Eigen::Quaterniond state = Eigen::Quaterniond(v->estimate().rotation());
    Eigen::Quaterniond state_bias = imu2body_missalignment->estimate();
    MTK::S2<double> measurement(_measurement);
    MTK::S2<double> expect(state_bias.inverse() * (state.inverse() * _reference));
    MTK::vectview<double, 2> error(_error.data());
    expect.boxminus(error, measurement);
}

}
