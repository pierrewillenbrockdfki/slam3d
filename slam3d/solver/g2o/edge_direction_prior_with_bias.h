#ifndef G2O_EDGE_DIRECTION_PRIOR_WITH_BIAS_H_
#define G2O_EDGE_DIRECTION_PRIOR_WITH_BIAS_H_

#include <g2o/types/slam3d/vertex_se3.h>
#include <g2o/core/base_binary_edge.h>
#include "vertex_so3.h"

namespace g2o
{
/**
 * \brief prior for an pitch roll element
 *
 * Provides a prior for a 3d orientation vertex. Again the measurement is represented by an
 * Vector3 vector.
 */
class G2O_TYPES_SLAM3D_API EdgeDirectionPriorWithBias : public BaseBinaryEdge<2, Vector3, VertexSE3, VertexSO3>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    EdgeDirectionPriorWithBias(const Vector3& measurement, const Vector3& ref);
    virtual bool read(std::istream& is);
    virtual bool write(std::ostream& os) const;

    // return the error estimate as a 3-vector
    void computeError();

    // TODO implement analytical derivation
    // virtual void linearizeOplus();

    virtual int measurementDimension() const {return 3;}

    virtual double initialEstimatePossible(const OptimizableGraph::VertexSet& /*from*/,
                                           OptimizableGraph::Vertex* /*to*/) {
        return 0.;
    }

protected:
    Vector3 _reference;
};

}
#endif
