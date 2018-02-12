#include "VertexSO3.hpp"

using namespace slam3d;

VertexSO3::VertexSO3() :
	BaseVertex<3, Eigen::Quaterniond>(), _numOplusCalls(0)
{
	setToOriginImpl();
	updateCache();
}

bool VertexSO3::read(std::istream& is)
{
	g2o::Vector4D est;
	for (int i=0; i<4; i++)
		is >> est[i];
	setEstimateDataImpl(est.data());
	return true;
}

bool VertexSO3::write(std::ostream& os) const
{
	g2o::Vector4D coeffs;
	getEstimateData(coeffs.data());
	for (int i=0; i<4; i++)
		os << coeffs[i] << " ";
	return os.good();
}