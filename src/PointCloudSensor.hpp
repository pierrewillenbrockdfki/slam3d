#ifndef SLAM_POINTCLOUDSENSOR_HPP
#define SLAM_POINTCLOUDSENSOR_HPP

#include "Types.hpp"
#include "GICPConfiguration.hpp"
#include "Sensor.hpp"
#include "GraphMapper.hpp"

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/transforms.h>

namespace slam3d
{
#if USE_PCL_WITH_VIEWPOINT
	typedef pcl::PointWithViewpoint PointType;
#else
	typedef pcl::PointXYZ PointType;
#endif
	typedef pcl::PointCloud<PointType> PointCloud;
	
	/**
	 * @class PointCloudMeasurement
	 * @brief Specific Measurement of the PointCloudSensor. 
	 */
	class PointCloudMeasurement : public Measurement
	{
	public:
		typedef boost::shared_ptr<PointCloudMeasurement> Ptr;
	public:
		EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
		/**
		 * @brief Constructor from point cloud and sensor name.
		 * @param cloud shared pointer to the PointCloud
		 * @param r name of the robot that accquired this measurement
		 * @param s name of the sensor managing this measurement
		 * @param id unique identifier of this measurement
		 */
		PointCloudMeasurement(const PointCloud::Ptr &cloud,
		                      const std::string& r, const std::string& s,
		                      const Transform& tr, const boost::uuids::uuid id = boost::uuids::nil_uuid(),
							  float radius = 0.) : Measurement(id)
		{
			mRobotName = r;
			mSensorName = s;
			mSensorPose = tr;
			mInverseSensorPose = tr.inverse();
			coverage_radius = radius;

			// PCL header should contain microseconds
			mStamp.tv_sec  = cloud->header.stamp / 1000000;
			mStamp.tv_usec = cloud->header.stamp % 1000000;

			// save cloud in body frame
			mPointCloud.reset(new PointCloud);
			pcl::transformPointCloud(*cloud, *mPointCloud, mSensorPose.matrix());
			mPointCloud->sensor_origin_.head<3>() = mSensorPose.translation().cast<float>();
			mPointCloud->sensor_orientation_ = mSensorPose.rotation().cast<float>();
		}

		/**
		 * @brief Gets the point cloud contained within this measurement.
		 * @return Constant shared pointer to the point cloud
		 */
		const PointCloud::Ptr getPointCloud() const {return mPointCloud;}

		virtual float estimatedDistance(TransformWithCovariance& transform) const
		{
			double euclidean_distance = transform.translation.norm();
			double mahalanobis_distance = sqrt(transform.translation.transpose() * transform.cov.block(0,0,3,3).inverse() * transform.translation);
			return std::min(euclidean_distance, mahalanobis_distance) - coverage_radius;
		}
		
	protected:
		PointCloud::Ptr mPointCloud;
		float coverage_radius;
	};

	class AlignedPointCloud : public PointCloudMeasurement
	{
	public:
		EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

		AlignedPointCloud(const PointCloud::Ptr &cloud,
						const std::string& r, const std::string& s,
						const Transform& tr, const Eigen::AlignedBox3d& bounding_box, const boost::uuids::uuid id = boost::uuids::nil_uuid())
							: PointCloudMeasurement(cloud, r, s, tr, id, 0.), bounding_box(bounding_box) {}

		virtual float estimatedDistance(TransformWithCovariance& transform) const
		{
			return bounding_box.exteriorDistance(transform.translation);
		}
	protected:
		Eigen::AlignedBox3d bounding_box;
	};

	/**
	 * @class PointCloudSensor
	 * @brief Plugin for the mapper that manages point cloud measurements.
	 */
	class PointCloudSensor : public Sensor
	{
	public:
		EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

		/**
		 * @brief Constructor
		 * @param n unique name of this sensor (used to identify measurements)
		 * @param l pointer to a Logger to write messages
		 */
		PointCloudSensor(const std::string& n, Logger* l, const Transform& p);
		
		/**
		 * @brief Destructor
		 */
		~PointCloudSensor();
		
		/**
		 * @brief Estimates the 6DoF transformation between source and target point cloud
		 * @details It applies the Generalized Iterative Closest Point algorithm. (GICP)
		 * @param source
		 * @param target
		 */
		TransformWithCovariance calculateTransform(Measurement::Ptr source, Measurement::Ptr target, const Transform& targetInSource, bool coarse = false) const;
				
		/**
		 * @brief Create a virtual measurement by accumulating pointclouds from given vertices.
		 * @param vertices list of vertices that should contain a PointCloudMeasurement
		 * @param pose origin of the accumulated pointcloud
		 * @throw BadMeasurementType
		 */		
		Measurement::Ptr createCombinedMeasurement(const VertexObjectList& vertices, const Transform& pose) const;
		
		/**
		 * @brief Sets configuration for fine GICP algorithm.
		 * @param c New configuration paramerters
		 */
		void setFineConfiguaration(GICPConfiguration c) { mFineConfiguration = c; }
		
		/**
		 * @brief Sets configuration for coarse GICP algorithm.
		 * @param c New configuration paramerters
		 */
		void setCoarseConfiguaration(GICPConfiguration c) { mCoarseConfiguration = c; }
		
		/**
		 * @brief Reduces the size of the source cloud by sampling with the given resolution.
		 * @param source
		 * @param resolution 
		 */
		PointCloud::Ptr downsample(PointCloud::ConstPtr source, double resolution) const;
		
		/**
		 * @brief Transform source cloud by given transformation.
		 * @param source
		 * @param tf
		 */
		PointCloud::Ptr transform(PointCloud::ConstPtr source, const Transform& tf) const;
		
		/**
		 * @brief Removes outliers from given pointcloud.
		 * @details A point is considered an outlier if it has less then min_neighbors within radius.
		 * @param source
		 * @param radius
		 * @param min_neighbors
		 */
		PointCloud::Ptr removeOutliers(PointCloud::ConstPtr source, double radius, unsigned min_neighbors) const;
		
		/**
		 * @brief Creates a single point cloud that contains all measurements in vertices.
		 * @details The individual point clouds are transformed by their current pose in the graph,
		 * no additional alignement or optimization is performed during this.
		 * @param vertices
		 * @return accumulated pointcloud
		 * @throw BadMeasurementType
		 */
		PointCloud::Ptr getAccumulatedCloud(const VertexObjectList& vertices) const;
		
	protected:
		GICPConfiguration mFineConfiguration;
		GICPConfiguration mCoarseConfiguration;
	};
}

#endif