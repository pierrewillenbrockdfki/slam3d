// slam3d - Frontend for graph-based SLAM
// Copyright (C) 2017 S. Kasperski
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
// LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "PointCloudSensor.hpp"
#include "GraphMapper.hpp"

#include <pcl/registration/gicp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/octree/octree_pointcloud_voxelcentroid.h>
#include <pcl/octree/octree_impl.h>
#include <boost/format.hpp>

using namespace slam3d;

typedef pcl::GeneralizedIterativeClosestPoint<PointType, PointType> GICP;

PointCloudSensor::PointCloudSensor(const std::string& n, Logger* l, const Transform& p)
 : Sensor(n, l, p)
{
	
}

PointCloudSensor::~PointCloudSensor()
{

}

PointCloud::Ptr PointCloudSensor::downsample(PointCloud::ConstPtr in, double leaf_size) const
{
	PointCloud::Ptr out(new PointCloud);
	pcl::octree::OctreePointCloudVoxelCentroid<PointType> ocTree(leaf_size);
	ocTree.setInputCloud(in);
	ocTree.addPointsFromInputCloud();
	ocTree.getVoxelCentroids(out->points);
	out->width = out->points.size();
	out->height = 1;
	out->is_dense = true;
	out->sensor_orientation_ = in->sensor_orientation_;
	out->sensor_origin_ = in->sensor_origin_;
	out->header = in->header;
	return out;
}

PointCloud::Ptr PointCloudSensor::removeOutliers(PointCloud::ConstPtr in, double radius, unsigned min_neighbors) const
{
	PointCloud::Ptr out(new PointCloud);
	pcl::RadiusOutlierRemoval<PointType> out_removal;
	out_removal.setInputCloud(in);
	out_removal.setRadiusSearch(radius);
	out_removal.setMinNeighborsInRadius(min_neighbors);
	out_removal.filter(*out);
	return out;
}

TransformWithCovariance PointCloudSensor::calculateTransform(Measurement::Ptr source, Measurement::Ptr target, Transform targetInSource, bool coarse) const
{
	// Cast to this sensors measurement type
	PointCloudMeasurement::Ptr sourceCloud = boost::dynamic_pointer_cast<PointCloudMeasurement>(source);
	PointCloudMeasurement::Ptr targetCloud = boost::dynamic_pointer_cast<PointCloudMeasurement>(target);
	if(!sourceCloud || !targetCloud)
	{
		mLogger->message(ERROR, "Measurement given to calculateTransform() is not a PointCloud!");
		throw BadMeasurementType();
	}
	
	// Set GICP configuration
	GICPConfiguration config;
	if(coarse)
	{
		config = mCoarseConfiguration;
	}else
	{
		config = mFineConfiguration;
	}

	// this allows to skip the coarse step
	if(config.max_correspondence_distance <= 0.)
		return TransformWithCovariance(targetInSource);
	
	// Downsample the scans
	PointCloud::Ptr filtered_source = sourceCloud->getPointCloud();
	PointCloud::Ptr filtered_target = targetCloud->getPointCloud();
	if(config.point_cloud_density > 0.)
	{
		filtered_source = downsample(sourceCloud->getPointCloud(), config.point_cloud_density);
		filtered_target = downsample(targetCloud->getPointCloud(), config.point_cloud_density);
	}
	
	// Make sure that there are enough points left (ICP will crash if not)
	if(filtered_target->size() < config.correspondence_randomness || filtered_source->size() < config.correspondence_randomness)
		throw NoMatch("ICP has too few points");
	
	// Configure Generalized-ICP
	GICP icp;
	icp.setMaxCorrespondenceDistance(config.max_correspondence_distance);
	icp.setMaximumIterations(config.maximum_iterations);
	icp.setTransformationEpsilon(config.transformation_epsilon);
	icp.setEuclideanFitnessEpsilon(config.euclidean_fitness_epsilon);
	icp.setCorrespondenceRandomness(config.correspondence_randomness);
	icp.setMaximumOptimizerIterations(config.maximum_optimizer_iterations);
	icp.setRotationEpsilon(config.rotation_epsilon);

	// Since we want as a result the pose of the target PC in the source PC we need to align the target with respect to the source.
	// In the world of PCL ICP the InputTarget is the model PC and the InputSource is the measurement PC that will
	// be aligned with respect to the model.
	icp.setInputSource(filtered_target);
	PointCloud result;
	
	#if PCL_VERSION_COMPARE(<, 1, 8, 1)
		// We cannot use the "guess" parameter from align() due to a bug in PCL.
		// Instead we have to shift the source cloud to the target frame before
		// calling align on it. NOTE This issue has been fixed since PCL 1.8.1.
		PointCloud::Ptr shifted_source(new PointCloud);
		pcl::transformPointCloud(*filtered_source, *shifted_source, targetInSource.inverse().matrix());

		icp.setInputTarget(shifted_source);
		icp.align(result);
	#else
		icp.setInputTarget(filtered_source);
		icp.align(result, targetInSource.matrix().cast<float>());
	#endif

	// Check if ICP was successful (kind of...)
	if(!icp.hasConverged() || icp.getFitnessScore(config.max_correspondence_distance) > config.max_fitness_score)
	{
		throw NoMatch((boost::format("ICP failed with Fitness-Score %1% > %2%") % icp.getFitnessScore() % config.max_fitness_score).str());
	}
	
	// Get estimated transform
	Transform icp_result =  Transform(icp.getFinalTransformation().cast<double>());
	#if PCL_VERSION_COMPARE(<, 1, 8, 1)
		icp_result = targetInSource * icp_result;
	#endif
	// Assume the uncertainty of every successful ICP result to be equal for now
	Covariance cov;
	cov << Eigen::Matrix3d(Eigen::Map<Eigen::Vector3d>(config.translation_std).cwiseAbs2().asDiagonal()), Eigen::Matrix3d::Zero(),
			Eigen::Matrix3d::Zero(), Eigen::Matrix3d(Eigen::Map<Eigen::Vector3d>(config.rotation_std).cwiseAbs2().asDiagonal());
	TransformWithCovariance twc(icp_result, cov);
	return twc;
}

PointCloud::Ptr PointCloudSensor::transform(PointCloud::ConstPtr source, const Transform tf) const
{
	PointCloud::Ptr transformedCloud(new PointCloud);
	pcl::transformPointCloud(*source, *transformedCloud, tf.matrix());
	return transformedCloud;
}

PointCloud::Ptr PointCloudSensor::getAccumulatedCloud(const VertexObjectList& vertices) const
{
	PointCloud::Ptr accu(new PointCloud);
	for(VertexObjectList::const_reverse_iterator it = vertices.rbegin(); it != vertices.rend(); it++)
	{
		PointCloudMeasurement::Ptr pcl = boost::dynamic_pointer_cast<PointCloudMeasurement>(it->measurement);
		if(!pcl)
		{
			mLogger->message(ERROR, "Measurement in getAccumulatedCloud() is not a point cloud!");
			throw BadMeasurementType();
		}
		
		PointCloud::Ptr tempCloud = transform(pcl->getPointCloud(), it->corrected_pose.getTransform());
		*accu += *tempCloud;
	}
	return accu;
}

Measurement::Ptr PointCloudSensor::createCombinedMeasurement(const VertexObjectList& vertices, Transform pose) const
{
	PointCloud::Ptr cloud = getAccumulatedCloud(vertices);
	PointCloud::Ptr shifted(new PointCloud);
	pcl::transformPointCloud(*cloud, *shifted, pose.inverse().matrix());
	Measurement::Ptr m(new PointCloudMeasurement(shifted, "AccumulatedPointcloud", this->getName(), Transform::Identity()));
	return m;
}
