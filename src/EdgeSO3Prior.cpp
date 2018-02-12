#include "EdgeSO3Prior.hpp"

using namespace slam3d;

EdgeSO3Prior::EdgeSO3Prior() : g2o::BaseUnaryEdge<3, Eigen::Quaterniond, VertexSO3>()
{
}

bool EdgeSO3Prior::read(std::istream& is)
{
    g2o::Vector3D est;
    for (int i=0; i<3; i++)
        is >> est[i];
    setMeasurementData(est.data());
    for (int i=0; i<3; i++)
        for (int j=0; i<3; i++)
            is >> information()(j,i);
    return true;
}

bool EdgeSO3Prior::write(std::ostream& os) const
{
    g2o::Vector3D coeffs;
    getMeasurementData(coeffs.data());
    for (int i=0; i<3; i++)
        os << coeffs[i] << " ";
    for (int i=0; i<3; i++)
        for (int j=0; i<3; i++)
            os << information()(j,i);
    return os.good();
}

void EdgeSO3Prior::computeError()
{
    const VertexSO3* v1 = static_cast<const VertexSO3*>(_vertices[0]);
    _error = g2o::internal::toCompactQuaternion((v1->estimate().inverse() * _measurement).toRotationMatrix());
}

bool EdgeSO3Prior::setMeasurementFromState()
{
    const VertexSO3* v1 = static_cast<const VertexSO3*>(_vertices[0]);
    _measurement = v1->estimate();
    return true;
}