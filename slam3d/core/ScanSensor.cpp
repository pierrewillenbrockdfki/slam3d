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
		mLastVertex = mMapper->addMeasurement(m);
		mLastOdometry = odom;
		return true;
	}
	
	// Add measurement if sufficient movement is reported by the odometry
	mLastTransform = TransformWithCovariance(Transform(mLastOdometry.inverse() * odom), Covariance<6>::Identity());
	if(checkMinDistance(mLastTransform.getTransform()))
	{
		IdType newVertex = mMapper->addMeasurement(m);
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

		collectEdgeCandidates(newVertex);

		mLastOdometry = odom;
		mLastVertex = newVertex;
		mLastTransform = TransformWithCovariance::Identity();
		return true;
	}
	return false;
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

static float computeDistance(Measurement::Ptr source, const TransformWithCovariance& source_pose,
                      Measurement::Ptr target, const TransformWithCovariance& target_pose)
{
	TransformWithCovariance target_in_source = target_pose.preCompositionInv(source_pose);
	TransformWithCovariance source_in_target = source_pose.preCompositionInv(target_pose);
	return std::min(source->estimatedDistance(target_in_source), target->estimatedDistance(source_in_target));
}

void ScanSensor::collectEdgeCandidates(IdType vertex)
{
	VertexObject v = mMapper->getGraph()->getVertex(vertex);
	std::multiset<LinkCandidate> new_candidates;

	VertexObjectList vertices = mMapper->getGraph()->getVerticesFromSensor(mName);
	int numOfVertices = vertices.size();

	for(VertexObjectList::iterator vertex_it = vertices.begin(); vertex_it < vertices.end(); ++vertex_it)
	{
		try
		{
			mMapper->getGraph()->getEdge(vertex, vertex_it->index, mName);
			continue;
		}catch(InvalidEdge &e){}
		catch(InvalidVertex &e)
		{
			mLogger->message(ERROR, e.what());
			return;
		}

		float graph_dist = mMapper->getGraph()->calculateGraphDistance(vertex, vertex_it->index);
		mLogger->message(DEBUG, (boost::format("Distance(%2%,%3%) in Graph is: %1%") % graph_dist % vertex % vertex_it->index).str());
		if(graph_dist <= mPatchBuildingRange * 2 || graph_dist < mMinLoopLength)
			continue;

		float distance = std::abs(computeDistance(mMapper->getGraph()->getMeasurement(v.measurementUuid), v.correctedPose,
			mMapper->getGraph()->getMeasurement(vertex_it->measurementUuid),
			vertex_it->correctedPose));
		if(distance > mNeighborRadius)
			continue;

		LinkCandidate candidate;
		candidate.source = vertex;
		candidate.target = vertex_it->index;
		if(distance != 0.)
		{
			TransformWithCovariance delta = v.correctedPose.preCompositionInv(vertex_it->correctedPose);
			float mahalanobis_distance = sqrt(delta.translation.transpose() * delta.cov.block(0,0,3,3).inverse() * delta.translation);
			candidate.priority = 1. / std::min(distance, mahalanobis_distance);
		}
		else
			candidate.priority = std::numeric_limits<double>::max();
		new_candidates.insert(candidate);
	}

	// add only the best candidates to the list
	unsigned num_new_candidates = 0;
	for(std::multiset<LinkCandidate>::iterator candidate = new_candidates.begin(); candidate != new_candidates.end(); candidate++, num_new_candidates++)
	{
		if(num_new_candidates >= mMaxNeighorLinks)
			break;

		candidates.insert(*candidate);
	}
}

unsigned ScanSensor::linkCandidates(unsigned int num)
{
	unsigned linked = 0;
	unsigned link_attempts = 0;
	std::vector<std::pair<LinkCandidate, Constraint::Ptr>> itemsWithResult;
	std::multiset<LinkCandidate>::iterator candidate = candidates.begin();
	while(link_attempts < num && candidate != candidates.end())
	{
		itemsWithResult.push_back(std::make_pair(*candidate, Constraint::Ptr()));
		// Add a placeholder before starting the computation
		mMapper->getGraph()->addTentativeConstraint(candidate->source, candidate->target, mName, "loop");
		candidate = candidates.erase(candidate);
		link_attempts++;
	}

	#pragma omp parallel for
	for(size_t i = 0; i < itemsWithResult.size(); i++)
	{
		std::pair<LinkCandidate, Constraint::Ptr> &res(itemsWithResult[i]);
		try
		{
			/* unrolled link() */
			mLogger->message(INFO, (boost::format("Process candidate with priority %1%.") % res.first.priority).str());

			// We have no guess, so we use the current relative pose from the graph
			TransformWithCovariance guess = mMapper->getGraph()->getTransform(res.first.source, res.first.target);

			// Build local patches around source and target
			Measurement::Ptr source_m = buildPatch(res.first.source);
			Measurement::Ptr target_m = buildPatch(res.first.target);

			// Create the relative pose constraint
			res.second = createConstraint(source_m, target_m, "loop", guess, true);

			#pragma omp critical(linkUpdate)
			{
				linked++;
			}
		}
		catch(NoMatch &e)
		{
			mLogger->message(WARNING, (boost::format("Failed to link vertex %1% and %2%, because %3%.") % res.first.source % res.first.target % e.what()).str());
		}
	}

	for(std::pair<LinkCandidate, Constraint::Ptr> &res : itemsWithResult)
	{
		if(res.second)
		{
			mMapper->getGraph()->removeConstraint(res.first.source, res.first.target, mName);
			mMapper->getGraph()->addConstraint(res.first.source, res.first.target, res.second);
		}
	}
	mLogger->message(INFO, (boost::format("%1% link candidates in queue.") % candidates.size()).str());
	return linked;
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
