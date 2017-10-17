#define BOOST_TEST_MODULE "PclSensorTest"

#include <slam3d/sensor/pcl/PointCloudSensor.hpp>
#include <slam3d/core/FileLogger.hpp>

#include <iostream>
#include <fstream>
#include <boost/test/unit_test.hpp>
#include <boost/format.hpp>
#include <pcl/common/transforms.h>

using namespace slam3d;

class TestMeasurement : public slam3d::Measurement
{
public:
	TestMeasurement(const std::string& r, const std::string& s, const slam3d::Transform& p)
		: Measurement(r, s, p) {}
	const char* getTypeName() const { return "TestMeasurement"; }
};

PointCloud::Ptr loadFromFile(const std::string& filename)
{
	PointCloud::Ptr cloud(new PointCloud);


	// allocate 4 MB buffer (only ~130*4*4 KB are needed) and read in the file
	int32_t num = 1000000;
	float* data = new float[num];	
	
	// load point cloud
	FILE *stream = fopen(filename.c_str(),"rb");
	assert(stream);
	int32_t points = fread(data,sizeof(float),num,stream)/4;
	fclose(stream);
	
	 // pointers to coordiantes
	float *px = data+0;
	float *py = data+1;
	float *pz = data+2;
	float *pr = data+3;
	
	for(int32_t i = 0; i < points; i++)
	{
		PointType point;
		point.x = *px;
		point.y = *py;
		point.z = *pz;
//		point.intensity = *pr;
		cloud->push_back(point);
		px+=4; py+=4; pz+=4; pr+=4;
	}
	
	return cloud;
}

BOOST_AUTO_TEST_CASE(icp)
{
	Clock clock;
	FileLogger logger(clock, "pcl_sensor.log");
	logger.setLogLevel(DEBUG);
	
	Transform sensor_pose = Transform::Identity();
	PointCloudSensor pclSensor("TestPclSensor", &logger);
	
	RegistrationParameters conf;
	conf.max_correspondence_distance = 2.0;
	conf.maximum_iterations = 200;
	pclSensor.setRegistrationParameters(conf, false);
	
	// How to access these files properly?
	PointCloud::Ptr cloud1 = loadFromFile("../test/cloud1.bin");
	PointCloud::Ptr cloud2 = loadFromFile("../test/cloud2.bin");
	PointCloud::Ptr cloud3 = loadFromFile("../test/cloud3.bin");
	PointCloud::Ptr cloud4 = loadFromFile("../test/cloud4.bin");
	
	PointCloudMeasurement::Ptr m1(new PointCloudMeasurement(cloud1, "r1", "pcl_sensor", sensor_pose));
	PointCloudMeasurement::Ptr m2(new PointCloudMeasurement(cloud2, "r1", "pcl_sensor", sensor_pose));
	PointCloudMeasurement::Ptr m3(new PointCloudMeasurement(cloud3, "r1", "pcl_sensor", sensor_pose));
	PointCloudMeasurement::Ptr m4(new PointCloudMeasurement(cloud4, "r1", "pcl_sensor", sensor_pose));

	Transform pose1 = Transform::Identity();
	
	TransformWithCovariance guess(Transform(Eigen::Translation<double, 3>(0.5,0,0)), Covariance<6>::Identity());
	Measurement::Ptr m(new TestMeasurement("Robot", "Sensor", slam3d::Transform::Identity()));
	BOOST_CHECK_THROW(pclSensor.createConstraint(m1, m, "l", guess, false), BadMeasurementType);
	
	SE3Constraint::Ptr se3_1 = boost::static_pointer_cast<SE3Constraint>(pclSensor.createConstraint(m1, m2, "l", guess, false));
	Transform pose2 = se3_1->getRelativePose().getTransform() * pose1;

//	logger.message(DEBUG, (boost::format("Estimated translation:\n %1%") % twc.transform.translation()).str());
//	logger.message(DEBUG, (boost::format("Estimated rotation:\n %1%") % twc.transform.rotation()).str());

	SE3Constraint::Ptr se3_2 = boost::static_pointer_cast<SE3Constraint>(pclSensor.createConstraint(m2, m3, "l", guess, false));
	Transform pose3 = se3_2->getRelativePose().getTransform() * pose2;
	
	SE3Constraint::Ptr se3_3 = boost::static_pointer_cast<SE3Constraint>(pclSensor.createConstraint(m3, m4, "l", guess, false));
	Transform pose4 = se3_3->getRelativePose().getTransform() * pose3;
	
	logger.message(INFO, (boost::format("Pose1:\n %1%") % pose1.translation()).str());
	logger.message(INFO, (boost::format("Pose2:\n %1%") % pose2.translation()).str());
	logger.message(INFO, (boost::format("Pose3:\n %1%") % pose3.translation()).str());
	logger.message(INFO, (boost::format("Pose4:\n %1%") % pose4.translation()).str());

	// Now calculate difference between pose 2 and 4
	logger.message(INFO, "Estimating 1 -> 3");
	guess = TransformWithCovariance(pose3 * pose1.inverse(), Covariance<6>::Identity());
	pclSensor.createConstraint(m1, m3, "l", guess, false);
	
	logger.message(INFO, "Estimating 2 -> 3");
	guess = TransformWithCovariance(pose3 * pose2.inverse(), Covariance<6>::Identity());
	pclSensor.createConstraint(m2, m3, "l", guess, false);
	
	logger.message(INFO, "Estimating 1 -> 4");
	guess = TransformWithCovariance(pose4 * pose1.inverse(), Covariance<6>::Identity());
	pclSensor.createConstraint(m1, m4, "l", guess, false);
	
	logger.message(INFO, "Estimating 2 -> 4");
	guess = TransformWithCovariance(pose4 * pose2.inverse(), Covariance<6>::Identity());
	pclSensor.createConstraint(m2, m4, "l", guess, false);


	// Test translation
	Transform tx(Eigen::Translation<double, 3>(1,0,0));
	Transform tx_inv(Eigen::Translation<double, 3>(-1,0,0));
	PointCloud::Ptr translated_cloud1(new PointCloud);
	pcl::transformPointCloud(*cloud1, *translated_cloud1, tx_inv.matrix());

	logger.message(INFO, "Test translation without estimation");
	PointCloudMeasurement::Ptr m1_tx(new PointCloudMeasurement(translated_cloud1, "r1", "pcl_sensor", sensor_pose));
	pclSensor.createConstraint(m1, m1_tx, "l", TransformWithCovariance::Identity(), false);
	
	logger.message(INFO, "Test translation with estimation");
	pclSensor.createConstraint(m1, m1_tx, "l", TransformWithCovariance(tx, Covariance<6>::Identity()), false);

	// test rotation
	Transform rx(Eigen::AngleAxisd(0.1, Eigen::Vector3d(1, 0, 0)));
	Transform rx_inv(Eigen::AngleAxisd(0.1, Eigen::Vector3d(-1, 0, 0)));
	PointCloud::Ptr rotated_cloud1(new PointCloud);
	pcl::transformPointCloud(*cloud1, *rotated_cloud1, rx_inv.matrix());
	
	logger.message(INFO, "Test rotarion without estimation");
	PointCloudMeasurement::Ptr m1_rx(new PointCloudMeasurement(rotated_cloud1, "r1", "pcl_sensor", sensor_pose));
	pclSensor.createConstraint(m1, m1_rx, "l", TransformWithCovariance::Identity(), false);
	
	logger.message(INFO, "Test rotation with estimation");
	pclSensor.createConstraint(m1, m1_rx, "l", TransformWithCovariance(rx, Covariance<6>::Identity()), false);
}
