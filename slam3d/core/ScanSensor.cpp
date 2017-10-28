// slam3d - Frontend for graph-based SLAM
// Copyright (C) 2019 S. Kasperski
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

#include "ScanSensor.hpp"
#include "Mapper.hpp"

#include <boost/format.hpp>
#include <boost/thread.hpp>

using namespace slam3d;

ScanSensor::ScanSensor(const std::string& n, Logger* l)
 : Sensor(n,l), mPatchSolver(NULL)
{
	mNeighborRadius = 1.0;
	mMaxNeighorLinks = 1;
	mMinLoopLength = 10;
	mLinkPrevious = true;
	mLastTransform = TransformWithCovariance::Identity();
	mLinkSensors.insert(n);
	mOdometry = NULL;
	mAddOdometryEdges = false;
	mUseOdometryHeading = false;
}

ScanSensor::~ScanSensor()
{
}

bool ScanSensor::addMeasurement(const Measurement::Ptr& m)
{
	if(mLastVertex == 0)
	{
		mLastVertex = mMapper->addMeasurement(m);
		return true;
	}

	Measurement::Ptr source = mMapper->getGraph()->getMeasurement(mLastVertex);
	try
	{
		Constraint::Ptr c = createConstraint(source, m, "seq", mLastTransform, false);
		SE3Constraint::Ptr se3 = boost::dynamic_pointer_cast<SE3Constraint>(c);
		if(!se3 || checkMinDistance((mLastTransform = se3->getRelativePose()).getTransform()))
		{
			IdType newVertex = mMapper->addMeasurement(m);
			if(se3)
			{
				mMapper->getGraph()->setCorrectedPose(newVertex, getCurrentPose());
				mLastTransform = TransformWithCovariance::Identity();
			}
			mMapper->getGraph()->addConstraint(mLastVertex, newVertex, c);
			mLastVertex = newVertex;
			return true;
		}
	}catch(std::exception &e)
	{
		mLogger->message(WARNING, (boost::format("Could not add Measurement: %1%") % e.what()).str());
	}
	return false;
}

bool ScanSensor::checkMeasurementDistance(const Transform& odom)
{
	if(mLastVertex == 0)
	{
		return true;
	}
	if(checkMinDistance(mLastOdometry.inverse() * odom))
	{
		return true;
	}
	return false;
}

bool ScanSensor::addMeasurement(const Measurement::Ptr& m, const Transform& odom)
{
	if(mLastVertex == 0)
	{
		TransformWithCovariance currentPose = TransformWithCovariance::Identity();
		// Add real vertex and link it to root
		Covariance<6> root_cov = 0.00001 * Covariance<6>::Identity();
		if(mUseOdometryHeading)
		{
			currentPose.orientation = Eigen::Quaterniond(odom.linear());
			Covariance<6> odom_cov = mOdometry->calculateCovariance(odom);
			root_cov.block(3,3,2,2) = odom_cov.block(3,3,2,2);
		}
		mLastVertex = mMapper->addMeasurement(m);
		mMapper->getGraph()->setCorrectedPose(mLastVertex, currentPose);
		mLastOdometry = odom;
		mLogger->message(INFO, "Added first node to the graph.");
		if(mMapper->getGraph()->getVerticesFromSensor(mName).size() == 1)
		{
			SE3Constraint::Ptr se3(new SE3Constraint("none", "root-link", TransformWithCovariance(currentPose.getTransform(), root_cov)));
			mMapper->getGraph()->addConstraint(0, mLastVertex, se3);
		}
		return true;
	}
	
	mLastTransform = TransformWithCovariance(Transform(mLastOdometry.inverse() * odom), Covariance<6>::Identity());

	// Now we have a node, that is not the first and has not been added yet
	IdType newVertex = 0;
	if(mAddOdometryEdges)
	{
		// Add the vertex to the pose graph
		newVertex = mMapper->addMeasurement(m);
		mMapper->getGraph()->setCorrectedPose(newVertex, getCurrentPose());

		// Add an edge representing the odometry information
		Covariance<6> odom_cov = mOdometry->calculateCovariance(mLastTransform.getTransform());
		SE3Constraint::Ptr se3(new SE3Constraint("Odometry", "odom", TransformWithCovariance(mLastTransform.getTransform(), odom_cov)));
		mMapper->getGraph()->addConstraint(mLastVertex, newVertex, se3);
	}

	// Add measurement if sufficient movement is reported by the odometry
	if(!newVertex)
	{
		if(!checkMinDistance(mLastTransform.getTransform()))
			return false;
		newVertex = mMapper->addMeasurement(m);
	}

	// add roll pitch prior
	if(mOdometry && mAddOdometryRollPitchPrior)
	{
		Covariance<6> odom_cov = mOdometry->calculateCovariance(odom);
		ConstraintGravity::Ptr gc(new ConstraintGravity("Gravity", "gravity", Eigen::Quaterniond(odom.rotation()), pow(0.5 * (sqrt(odom_cov(3,3)) + sqrt(odom_cov(4,4))), 2.0)));
		mMapper->getGraph()->addEdgePrioir(newVertex, gc);
	}

	Measurement::Ptr source = mMapper->getGraph()->getMeasurement(mLastVertex);
	if(mLinkPrevious)
	{
		try
		{
			Constraint::Ptr c = createConstraint(source, m, "seq", mLastTransform, false);
			mMapper->getGraph()->addConstraint(mLastVertex, newVertex, c);

			// Calculate the new pose relative from last pose
			SE3Constraint::Ptr se3 = boost::dynamic_pointer_cast<SE3Constraint>(c);
			if(se3)
			{
				mLastTransform = se3->getRelativePose();
			}
			mMapper->getGraph()->setCorrectedPose(newVertex, getCurrentPose());
		}catch(std::exception &e)
		{
			mLogger->message(WARNING, (boost::format("Could not link Measurement to previous: %1%") % e.what()).str());
		}
	}
	mLastOdometry = odom;
	mLastVertex = newVertex;
	mLastTransform = TransformWithCovariance::Identity();
	return true;
}

void ScanSensor::link(IdType source_id, IdType target_id, const std::string& label)
{
	// We have no guess, so we use the current relative pose from the graph
	TransformWithCovariance guess = mMapper->getGraph()->getTransform(source_id, target_id);
	link(source_id, target_id, label, guess);
}

void ScanSensor::link(IdType source_id, IdType target_id, const std::string& label, const TransformWithCovariance& guess)
{
	// Add a placeholder before starting the computation
	mMapper->getGraph()->addTentativeConstraint(source_id, target_id, mName, label);
	
	// Build local patches around source and target
	Measurement::Ptr source_m = buildPatch(source_id);
	Measurement::Ptr target_m = buildPatch(target_id);

	// Create the relative pose constraint
	try
	{
		Constraint::Ptr se3 = createConstraint(source_m, target_m, label, guess, true);
		mMapper->getGraph()->removeConstraint(source_id, target_id, mName);
		mMapper->getGraph()->addConstraint(source_id, target_id, se3);
	}catch(NoMatch &e)
	{
		mLogger->message(WARNING, (boost::format("Failed to link vertex %1% and %2%, because %3%.") % source_id % target_id % e.what()).str());

		// delete tentative constraint
		mMapper->getGraph()->removeConstraint(source_id, target_id, mName);
		return;
	}
	
}

void ScanSensor::linkToNeighbors(IdType vertex)
{
	if(mMaxNeighorLinks == 0)
		return;

	mMapper->getGraph()->buildNeighborIndex(mLinkSensors);
	VertexObject obj = mMapper->getGraph()->getVertex(vertex);
	VertexObjectList neighbors = mMapper->getGraph()->getNearbyVertices(obj.correctedPose.getTransform(), mNeighborRadius);
	
	int count = 0;
	for(auto i = neighbors.rbegin(); i != neighbors.rend() && count < mMaxNeighorLinks; i++)
	{
		IdType index = i->index;
		if(index == vertex) continue;
		try
		{
			mMapper->getGraph()->getEdge(vertex, index, mName);
			continue;
		}
		catch(InvalidEdge &e){}
		catch(InvalidVertex &e)
		{
			mLogger->message(ERROR, e.what());
			return;
		}

		float dist = mMapper->getGraph()->calculateGraphDistance(index, vertex);
		mLogger->message(DEBUG, (boost::format("Distance(%2%,%3%) in Graph is: %1%") % dist % index % vertex).str());
		if(dist <= mPatchBuildingRange * 2 || dist < mMinLoopLength)
			continue;
		count++;
		link(index, vertex, "icp");
	}
}

void ScanSensor::linkLastToNeighbors(bool mt)
{
	if(mMaxNeighorLinks < 1)
		return;

	if(mt)
		boost::thread linkThread(&ScanSensor::linkToNeighbors, this, mLastVertex);
	else
		linkToNeighbors(mLastVertex);
}

Measurement::Ptr ScanSensor::buildPatch(IdType source)
{
	if(mPatchBuildingRange == 0)
	{
		return mMapper->getGraph()->getMeasurement(source);
	}

	VertexObjectList v_objects = mMapper->getGraph()->getVerticesInRange(source, mPatchBuildingRange);
	mLogger->message(DEBUG, (boost::format("Building pointcloud patch from %1% nodes.") % v_objects.size()).str());
	
	if(mPatchSolver)
	{
		std::lock_guard<std::mutex> guard(mPatchSolverMutex);
		mPatchSolver->clear();
		for(VertexObjectList::iterator v = v_objects.begin(); v < v_objects.end(); v++)
		{
			mPatchSolver->addVertex(v->index, v->correctedPose.getTransform());
		}
		
		EdgeObjectList e_objects = mMapper->getGraph()->getEdges(v_objects);
		for(EdgeObjectList::iterator e = e_objects.begin(); e < e_objects.end(); e++)
		{
			if(e->constraint->getType() != SE3)
				continue;
			try
			{
				mPatchSolver->addEdge(e->source, e->target, e->constraint);
			}catch(Solver::BadEdge &be)
			{
				mLogger->message(ERROR, be.what());
			}
		}
		
		mPatchSolver->setFixed(source);
		mPatchSolver->compute();
		IdPoseVector res = mPatchSolver->getCorrections();
		for(IdPoseVector::iterator it = res.begin(); it < res.end(); it++)
		{
			bool ok = false;
			for(VertexObjectList::iterator v = v_objects.begin(); v < v_objects.end(); v++)
			{
				if(v->index == it->first)
				{
					v->correctedPose = it->second;
					ok = true;
					break;
				}
			}
			if(!ok)
			{
				mLogger->message(ERROR, (boost::format("Could not apply patch-solver result for vertex %1%!") % it->first).str());
			}
		}
	}
	return createCombinedMeasurement(v_objects, mMapper->getGraph()->getVertex(source).correctedPose.getTransform());
}

void ScanSensor::setNeighborRadius(float r, unsigned l)
{
	mLogger->message(INFO, (boost::format("neighbor_radius:        %1%") % r).str());
	mLogger->message(INFO, (boost::format("max_neighbor_links:     %1%") % l).str());
	mNeighborRadius = r;
	mMaxNeighorLinks = l;
}

void ScanSensor::setMinLoopLength(unsigned l)
{
	mLogger->message(INFO, (boost::format("min_loop_length:        %1%") % l).str());
	mMinLoopLength = l;
}

void ScanSensor::setLinkPrevious(bool l)
{
	mLogger->message(INFO, (boost::format("link_previous:          %1%") % l).str());
	mLinkPrevious = l;
}

void ScanSensor::setPatchBuildingRange(unsigned r)
{
	mLogger->message(INFO, (boost::format("patch_building_range:   %1%") % r).str());
	mPatchBuildingRange = r;
}

TransformWithCovariance ScanSensor::getCurrentPose() const
{
	if(mLastVertex)
		return mMapper->getGraph()->getVertex(mLastVertex).correctedPose * mLastTransform;
	else
		return mMapper->getCurrentPose();
}

void ScanSensor::setOdometry(Odometry* odom, bool add_edges)
{
	mOdometry = odom;
	mAddOdometryEdges = add_edges;
}
