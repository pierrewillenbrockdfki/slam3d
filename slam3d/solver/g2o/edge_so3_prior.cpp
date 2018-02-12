#include "edge_so3_prior.h"

using namespace g2o;

EdgeSO3Prior::EdgeSO3Prior() : BaseUnaryEdge<3, Eigen::Quaterniond, VertexSO3>()
{
}

bool EdgeSO3Prior::read(std::istream& is)
{
    return false;
}

bool EdgeSO3Prior::write(std::ostream& os) const
{
    return false;
}

void EdgeSO3Prior::computeError()
{
    const VertexSO3* v1 = static_cast<const VertexSO3*>(_vertices[0]);
    _error = internal::toCompactQuaternion((v1->estimate().inverse() * _measurement).toRotationMatrix());
}

