#ifndef slam3d_VERTEX_SO3_
#define slam3d_VERTEX_SO3_

#include "g2o/config.h"
#include "g2o/core/base_vertex.h"
#include "g2o/types/slam3d/isometry3d_mappings.h"

namespace slam3d {

/**
 * \brief 3D rotation Vertex, represented as an quaternion
 *
 * The parameterization for the increments constructed is a 3d vector
 * (qx,qy,qz) (note that we leave out the w part of the quaternion)
 */
class G2O_TYPES_SLAM3D_API VertexSO3 : public g2o::BaseVertex<3, Eigen::Quaterniond>
{
public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

	static const int orthogonalizeAfter = 1000; //< orthogonalize the rotation matrix after N updates

	VertexSO3();

	virtual void setToOriginImpl() {
		_estimate = Eigen::Quaterniond::Identity();
	}

	virtual bool read(std::istream& is);
	virtual bool write(std::ostream& os) const;

	virtual bool setEstimateDataImpl(const double* est){
		Eigen::Map<const g2o::Vector4D> v(est);
		_estimate = Eigen::Quaterniond(v[3], v[0], v[1], v[2]);
		return true;
	}

	virtual bool getEstimateData(double* est) const{
		Eigen::Map<g2o::Vector4D> v(est);
		v[0] = _estimate.x(); v[1] = _estimate.y(); v[2] = _estimate.z(); v[3] = _estimate.w();
		return true;
	}

	virtual int estimateDimension() const {
		return 4;
	}

	virtual bool setMinimalEstimateDataImpl(const double* est){
		Eigen::Map<const g2o::Vector3D> v(est);
		_estimate = Eigen::Quaterniond(g2o::internal::fromCompactQuaternion(v));
		return true;
	}

	virtual bool getMinimalEstimateData(double* est) const{
		Eigen::Map<g2o::Vector3D> v(est);
		v = g2o::internal::toCompactQuaternion(_estimate.toRotationMatrix());
		return true;
	}

	virtual int minimalEstimateDimension() const {
		return 3;
	}

	/**
	* update the position of this vertex. The update is in the form
	* (qx,qy,qz) whereas (qx,qy,qz) corresponds to the respective elements.
	* The missing element qw of the quaternion is recovred by
	* || (qw,qx,qy,qz) || == 1 => qw = sqrt(1 - || (qx,qy,qz) ||
	*/
	virtual void oplusImpl(const double* update)
	{
		Eigen::Map<const g2o::Vector3D> v(update);
		Eigen::Quaterniond increment(g2o::internal::fromCompactQuaternion(v));
		_estimate = _estimate * increment;
		if (++_numOplusCalls > orthogonalizeAfter) {
			_numOplusCalls = 0;
			_estimate.normalize();
		}
	}

	protected:
		int _numOplusCalls;     ///< store how often opluse was called to trigger orthogonaliation of the rotation matrix
};
} // end namespace

#endif
