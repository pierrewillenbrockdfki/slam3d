#ifndef __SLAM3D_TRANSFORM_WITH_COVARIANCE_HPP__
#define __SLAM3D_TRANSFORM_WITH_COVARIANCE_HPP__

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace slam3d {

    /**
     * Class which represents a 3D Transformation with associated uncertainty information.
     *
     * The uncertainty is represented as a 6x6 matrix, which is the covariance
     * matrix of the [r t] representation of the error. Here r is the rotation orientation
     * part expressed as a scaled axis of orientation, and t the translational
     * component.
     *
     * The uncertainty information is optional. The hasValidCovariance() method can
     * be used to see if uncertainty information is associated with the class.
     */
    class TransformWithCovariance
    {

    public:
        template <unsigned N> using Covariance = Eigen::Matrix<double,N,N>;

    public:
        /** The transformation is represented 6D vector [translation orientation]
        * Here orientation is the rotational part expressed as a quaternion
        * orientation, and t the translational component.
        */
        Eigen::Vector3d translation;

        Eigen::Quaterniond orientation;

        /** The uncertainty is represented as a 6x6 matrix, which is the covariance
         * matrix of the [translation orientation] representation of the error.
         */
        Covariance<6> cov;

    public:
        TransformWithCovariance()
            : translation(Eigen::Vector3d::Zero()) , orientation(Eigen::Quaterniond::Identity())
        {
            this->invalidateCovariance();
        }

        explicit TransformWithCovariance( const Eigen::Isometry3d& trans)
        {
            this->setTransform(trans);
            this->invalidateCovariance();
        }

        TransformWithCovariance( const Eigen::Isometry3d& trans, const Covariance<6>& cov )
        {
            this->setTransform(trans);
            this->cov = cov;
        }

        TransformWithCovariance(const Eigen::Vector3d& translation, const Eigen::Quaterniond& orientation)
            : translation(translation), orientation(orientation)
        {
            this->invalidateCovariance();
        }

        TransformWithCovariance(const Eigen::Vector3d& translation, const Eigen::Quaterniond& orientation, const Covariance<6>& cov )
            : translation(translation), orientation(orientation), cov(cov)
        {

        }

        static TransformWithCovariance Identity()
        {
            return TransformWithCovariance();
        }


        /** Default std::cout function
        */
        friend std::ostream & operator<<(std::ostream &out, const TransformWithCovariance& trans);

        /** performs a composition of this transform with the transform given.
         * The result is another transform with result = this * trans
         */
        TransformWithCovariance composition( const TransformWithCovariance& trans ) const;

        /** performs an inverse composition of two transformations.
         * The result is such that result * trans = this. Note that this is different from
         * calling result = this * inv(trans), in the way the uncertainties are handled.
         */
        TransformWithCovariance compositionInv( const TransformWithCovariance& trans ) const;

        /** Same as compositionInv, just that the result is such that trans * result = this.
         * Note that this is different from calling result = inv(trans) * this,
         * in the way the uncertainties are handled.
         */
        TransformWithCovariance preCompositionInv( const TransformWithCovariance& trans ) const;

        /** alias for the composition of two transforms
         */
        TransformWithCovariance operator*( const TransformWithCovariance& trans ) const;

        /** performs a composition of this transform with a given point with covariance.
         */
        std::pair<Eigen::Vector3d, Eigen::Matrix3d>
        composePointWithCovariance( const Eigen::Vector3d& point, const Eigen::Matrix3d& cov ) const;

        TransformWithCovariance inverse() const;

        const Covariance<6>& getCovariance() const
        {
            return this->cov;
        }

        void setCovariance( const Covariance<6>& cov )
        {
            this->cov = cov;
        }

        const Eigen::Matrix3d getTranslationCov() const
        {
            return this->cov.topLeftCorner<3,3>();
        }

        void setTranslationCov(const Eigen::Matrix3d& cov)
        {
            this->cov.topLeftCorner<3,3>() = cov;
        }

        const Eigen::Matrix3d getOrientationCov() const
        {
            return this->cov.bottomRightCorner<3,3>();
        }

        void setOrientationCov(const Eigen::Matrix3d& cov)
        {
            this->cov.bottomRightCorner<3,3>() = cov;
        }

        const Eigen::Isometry3d getTransform() const
        {
            Eigen::Isometry3d trans (this->orientation);
            trans.translation() = this->translation;
            return trans;
        }

        void setTransform( const Eigen::Isometry3d& trans )
        {
            this->translation = trans.translation();
            this->orientation = Eigen::Quaterniond(trans.rotation());
        }

        const Eigen::Quaterniond &getOrientation() const
        {
            return this->orientation;
        }

        void setOrientation(const Eigen::Quaterniond & q)
        {
            this->orientation = q;
        }

        bool hasValidTransform() const
        {
            return !translation.hasNaN() && !orientation.coeffs().hasNaN();
        }

        void invalidateTransform()
        {
            translation = Eigen::Vector3d::Ones() * std::numeric_limits<double>::quiet_NaN();
            orientation.coeffs() = Eigen::Vector4d::Ones() * std::numeric_limits<double>::quiet_NaN();
        }

        /** @warning This method is computationally expensive. Use with care! */
        bool hasValidCovariance() const
        {
            return !cov.hasNaN();
        }

        void invalidateCovariance()
        {
            cov = Covariance<6>::Ones() * std::numeric_limits<double>::quiet_NaN();
        }

	bool isValid()
	{
		return true;
	}
    protected:
        // The uncertainty transformations are implemented according to:
        // Pennec X, Thirion JP. A framework for uncertainty and validation of 3-D
        // registration methods based on points and frames. International Journal of
        // Computer Vion. 1997;25(3):203–229. Available at:
        // http://www.springerlink.com/index/JJ25N2Q23T402682.pdf.

        static Eigen::Quaterniond r_to_q( const Eigen::Vector3d& r );

        static Eigen::Vector3d q_to_r( const Eigen::Quaterniond& q );

        static inline double sign( double v );

        static Eigen::Matrix<double,3,3> skew_symmetric( const Eigen::Vector3d& r );

        static Eigen::Matrix<double,4,3> dq_by_dr( const Eigen::Quaterniond& q );

        static Eigen::Matrix<double,3,4> dr_by_dq( const Eigen::Quaterniond& q );

        static Eigen::Matrix<double,4,4> dq2q1_by_dq1( const Eigen::Quaterniond& q2 );

        static Eigen::Matrix<double,4,4> dq2q1_by_dq2( const Eigen::Quaterniond& q1 );

        static Eigen::Matrix<double,3,3> dr2r1_by_r1( const Eigen::Quaterniond& q, const Eigen::Quaterniond& q1, const Eigen::Quaterniond& q2 );

        static Eigen::Matrix<double,3,3> dr2r1_by_r2( const Eigen::Quaterniond& q, const Eigen::Quaterniond& q1, const Eigen::Quaterniond& q2 );

        static Eigen::Matrix<double,3,3> drx_by_dr( const Eigen::Quaterniond& q, const Eigen::Vector3d& x );
    };

    /** Default std::cout function
     */
    std::ostream & operator<<(std::ostream &out, const TransformWithCovariance& trans);
} // namespaces

#endif
