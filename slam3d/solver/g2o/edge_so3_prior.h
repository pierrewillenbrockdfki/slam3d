#ifndef G2O_EDGE_SO3_PRIOR_H_
#define G2O_EDGE_SO3_PRIOR_H_

#include "vertex_so3.h"
#include <g2o/core/base_unary_edge.h>
#include "g2o/types/slam3d/isometry3d_mappings.h"

namespace g2o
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

	virtual int measurementDimension() const {return 3;}
};

}
#endif
