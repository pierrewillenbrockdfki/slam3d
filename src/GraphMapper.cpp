#include "GraphMapper.hpp"

#include <boost/format.hpp>

using namespace slam3d;

// Re-orthogonalize the rotation-matrix
// http://stackoverflow.com/questions/23080791/eigen-re-orthogonalization-of-rotation-matrix
Transform GraphMapper::orthogonalize(const Transform& t)
{
    Eigen::Quaternion<ScalarType> q(t.linear());
    q.normalize();
    Transform res(t);
    res.linear() = q.toRotationMatrix();
    return res;
}

TransformWithCovariance GraphMapper::orthogonalize(const TransformWithCovariance& t)
{
	TransformWithCovariance t2 = t;
	t2.orientation.normalize();
	return t2;
}

GraphMapper::GraphMapper(Logger* log)
{
	mOdometry = NULL;
	mSolver = NULL;
	mLogger = log;
	
	mNeighborRadius = 1.0;
	mMinTranslation = 0.5;
	mMinRotation = 0.1;
	mAddOdometryEdges = false;
	mUseOdometryHeading = false;
	mCurrentPose = TransformWithCovariance::Identity();
	mOptimized = false;
	mAddOdometryRollPitchPrior = true;
}

GraphMapper::~GraphMapper()
{
}

void GraphMapper::setSolver(Solver* solver)
{
	mSolver = solver;
	mSolver->addNode(0, Transform::Identity());
	mSolver->setFixed(0);
}

void GraphMapper::setOdometry(Odometry* odom, bool add_edges)
{
	mOdometry = odom;
	mAddOdometryEdges = add_edges;
}

void GraphMapper::registerSensor(Sensor* s)
{
	std::pair<SensorList::iterator, bool> result;
	result = mSensors.insert(SensorList::value_type(s->getName(), s));
	if(!result.second)
	{
		mLogger->message(ERROR, (boost::format("Sensor with name %1% already exists!") % s->getName()).str());
		return;
	}
}

TransformWithCovariance GraphMapper::getCurrentPose()
{
	return mCurrentPose;
}

void GraphMapper::setCurrentPose(const TransformWithCovariance& pose)
{
	mCurrentPose = pose;
}

void GraphMapper::writeGraphToFile(const std::string &name)
{
	mLogger->message(ERROR, "Graph writing not implemented!");
}

bool GraphMapper::checkMinDistance(const Transform &t)
{
	ScalarType rot = Eigen::AngleAxis<ScalarType>(t.rotation()).angle();
	ScalarType trans = t.translation().norm();
	mLogger->message(DEBUG, (boost::format("Translation: %1% / Rotation: %2%") % trans % rot).str());
	if(trans < mMinTranslation && std::abs(rot) < mMinRotation)
		return false;
	else
		return true;
}

bool GraphMapper::hasSensorForMeasurement(Measurement::Ptr measurement)
{
	return mSensors.find(measurement->getSensorName()) != mSensors.end();
}

bool GraphMapper::getSensorForMeasurement(Measurement::Ptr measurement, Sensor*& sensor)
{
	SensorList::iterator it = mSensors.find(measurement->getSensorName());
	if(it != mSensors.end())
	{
		sensor = it->second;
		return true;
	}
	return false;
}

bool GraphMapper::optimized()
{
	if(mOptimized)
	{
		mOptimized = false;
		return true;
	}else
	{
		return false;
	}
}
