// workaround for:
//https://svn.boost.org/trac/boost/ticket/10382
#define BOOST_NO_CXX11_DEFAULTED_FUNCTIONS


#include "BoostMapper.hpp"
#include "Solver.hpp"

#include <boost/format.hpp>
#include <boost/graph/visitors.hpp>
#include <boost/graph/breadth_first_search.hpp>
#include <boost/graph/dijkstra_shortest_paths.hpp>
#include <boost/property_map/property_map.hpp>
#include <boost/graph/graphviz.hpp>

#include <fstream>

using namespace slam3d;

BoostMapper::BoostMapper(Logger* log)
 : GraphMapper(log)
{
	// Add root node to the graph
	Measurement::Ptr origin(new MapOrigin());
	IdType id = mIndexer.getNext();
	Vertex root = boost::add_vertex(mPoseGraph);
	mPoseGraph[root].index = id;
	mPoseGraph[root].label = "root";
	mPoseGraph[root].corrected_pose = TransformWithCovariance::Identity();
	mPoseGraph[root].measurement = origin;

	// Add it to the indexes, so we can find it by its id and uuid
	mIndexMap.insert(IndexMap::value_type(id, root));
	mVertexIndex.insert(UuidMap::value_type(origin->getUniqueId(), root));

	mLastVertex = 0;
	mPatchSolver = NULL;
}

BoostMapper::~BoostMapper()
{
}

TransformWithCovariance BoostMapper::getCurrentPose()
{
	if(mLastVertex)
	{
		return mPoseGraph[mLastVertex].corrected_pose * mCurrentPose;
	}
	return mCurrentPose;
}

VertexList BoostMapper::getVerticesFromSensor(const std::string& sensor)
{
	VertexList vertexList;
	VertexRange vertices = boost::vertices(mPoseGraph);
	for(VertexIterator it = vertices.first; it != vertices.second; ++it)
	{
		if(mPoseGraph[*it].measurement->getSensorName() == sensor)
		{
			vertexList.push_back(*it);
		}
	}
	return vertexList;
}

EdgeList BoostMapper::getEdgesFromSensor(const std::string& sensor)
{
	EdgeList edgeList;
	EdgeRange edges = boost::edges(mPoseGraph);
	for(EdgeIterator it = edges.first; it != edges.second; ++it)
	{
		edgeList.push_back(*it);
	}
	return edgeList;
}

EdgeObjectList BoostMapper::getEdgeObjectsFromSensor(const std::string& sensor) const
{
	EdgeObjectList objectList;
	EdgeRange edges = boost::edges(mPoseGraph);
	for(EdgeIterator it = edges.first; it != edges.second; ++it)
	{
		objectList.push_back(mPoseGraph[*it]);
	}
	return objectList;
}

void BoostMapper::buildNeighborIndex(const std::string& sensor)
{
	VertexList vertices = getVerticesFromSensor(sensor);
	int numOfVertices = vertices.size();
	flann::Matrix<float> points(new float[numOfVertices * 3], numOfVertices, 3);

	IdType row = 0;
	mNeighborMap.clear();
	for(VertexList::iterator it = vertices.begin(); it < vertices.end(); ++it)
	{
		Eigen::Vector3d t = mPoseGraph[*it].corrected_pose.translation;
		points[row][0] = t[0];
		points[row][1] = t[1];
		points[row][2] = t[2];
		mNeighborMap.insert(IndexMap::value_type(row, *it));
		row++;
	}
	
	mNeighborIndex.buildIndex(points);
}

VertexList BoostMapper::getNearbyVertices(const Transform &tf, float radius)
{
	// Fill in the query point
	flann::Matrix<float> query(new float[3], 1, 3);
	Transform::ConstTranslationPart t = tf.translation();
	query[0][0] = t[0];
	query[0][1] = t[1];
	query[0][2] = t[2];
	mLogger->message(DEBUG, (boost::format("Doing NN search from (%1%, %2%, %3%) with radius %4%.")%t[0]%t[1]%t[2]%radius).str());
	
	// Find points nearby
	std::vector< std::vector<int> > neighbors;
	std::vector< std::vector<NeighborIndex::DistanceType> > distances;
	int found = mNeighborIndex.radiusSearch(query, neighbors, distances, radius*radius, mSearchParams);
	
	// Write the result
	VertexList result;
	std::vector<int>::iterator it = neighbors[0].begin();
	std::vector<NeighborIndex::DistanceType>::iterator d = distances[0].begin();
	for(; it < neighbors[0].end(); ++it, ++d)
	{
		Vertex n = mNeighborMap[*it];
		result.push_back(n);
		mLogger->message(DEBUG, (boost::format(" - vertex %1% nearby (d = %2%)") % mPoseGraph[n].index % *d).str());
	}
	
	mLogger->message(DEBUG, (boost::format("Neighbor search found %1% vertices nearby.") % found).str());
	return result;
}

bool BoostMapper::optimize(unsigned iterations)
{
	if(!mSolver)
	{
		mLogger->message(ERROR, "A solver must be set before optimize() is called!");
		return false;
	}

	// Optimize
	if(!mSolver->compute(iterations))
	{
		return false;
	}
	mOptimized = true;

	// Retrieve results
	IdPoseVector res = mSolver->getCorrections();
	for(IdPoseVector::iterator it = res.begin(); it < res.end(); it++)
	{
		unsigned int id = it->first;
		TransformWithCovariance tf = it->second;
		try
		{
			Vertex v = mIndexMap.at(id);
			mPoseGraph[v].corrected_pose = orthogonalize(tf);
		}catch(std::out_of_range &e)
		{
			mLogger->message(ERROR, (boost::format("Vertex with id %1% does not exist!") % id).str());
		}
	}
	return true;
}

bool BoostMapper::addReading(Measurement::Ptr m, bool force)
{
	// Get the sensor responsible for this measurement
	Sensor* sensor = NULL;
	if(!getSensorForMeasurement(m, sensor))
	{
		mLogger->message(ERROR, (boost::format("Sensor '%1%' has not been registered!") % m->getSensorName()).str());
		return false;
	}
	mLogger->message(DEBUG, (boost::format("Add reading from own Sensor '%1%'.") % m->getSensorName()).str());

	// Get the odometric pose for this measurement
	Transform odometry = Transform::Identity();
	if(mOdometry)
	{
		try
		{
			odometry = mOdometry->getOdometricPose(m->getTimestamp());
		}catch(OdometryException &e)
		{
			mLogger->message(ERROR, "Could not get Odometry data!");
			return false;
		}
	}

	// If this is the first vertex, add it and return
	if(!mLastVertex)
	{
		// Add real vertex and link it to root
		Vertex root = mIndexMap.at(0);
		Covariance root_cov = 0.00001 * Covariance::Identity();
		if(mUseOdometryHeading)
		{
			mCurrentPose.orientation = Eigen::Quaterniond(odometry.linear());
			Covariance odom_cov = mOdometry->calculateCovariance(odometry);
			root_cov.block(3,3,2,2) = odom_cov.block(3,3,2,2);
		}
		mLastVertex = addVertex(m, mCurrentPose);
		mLastOdometricPose = odometry;
		mLogger->message(INFO, "Added first node to the graph.");
		if(getVertexObjectsFromSensor(sensor->getName()).size() == 1)
		{
			addEdge(root, mLastVertex, mCurrentPose.getTransform(), root_cov, "none", "root-link");
		}
		mCurrentPose = TransformWithCovariance::Identity();
		return true;
	}

	// Now we have a node, that is not the first and has not been added yet
	Vertex newVertex = 0;
	Transform odom_dist;
	
	if(mOdometry)
	{
		odom_dist = orthogonalize(mLastOdometricPose.inverse() * odometry);
		mCurrentPose = TransformWithCovariance(odom_dist);
		if(!force && !checkMinDistance(odom_dist))
			return false;
	}
	
	if(mOdometry && mAddOdometryEdges)
	{
		// Add the vertex to the pose graph
		newVertex = addVertex(m, orthogonalize(mPoseGraph[mLastVertex].corrected_pose * mCurrentPose));

		// Add an edge representing the odometry information
		Covariance odom_cov = mOdometry->calculateCovariance(odom_dist);
		addEdge(mLastVertex, newVertex, odom_dist, odom_cov, "Odometry", "odom");
	}
	
	// Add edge to previous measurement
	try
	{
		Measurement::Ptr target_m = mPoseGraph[mLastVertex].measurement;
		if(mPatchBuildingRange > 0)
		{
			target_m = buildPatch(mLastVertex, sensor);
		}
		TransformWithCovariance twc = sensor->calculateTransform(target_m, m, mCurrentPose.getTransform());
		mCurrentPose = twc;
		
		if(newVertex)
		{
			mPoseGraph[newVertex].corrected_pose = orthogonalize(mPoseGraph[mLastVertex].corrected_pose * twc);
		}else
		{
			if(!force && !checkMinDistance(twc.getTransform()))
				return false;
			newVertex = addVertex(m, orthogonalize(mPoseGraph[mLastVertex].corrected_pose * twc));
		}
		addEdge(mLastVertex, newVertex, twc.getTransform(), twc.getCovariance(), sensor->getName(), "seq");
	}catch(NoMatch &e)
	{
		if(newVertex)
		{
			mLogger->message(WARNING, (boost::format("Failed to match new vertex %1% to previous, because %2%.")
				% mPoseGraph[newVertex].index % e.what()).str());
		}else
		{
			mLogger->message(WARNING, (boost::format("Measurement could not be matched because %1%, and no odometry was availabe!")
				% e.what()).str());
			return false;
		}
	}

	// add roll pitch prior
	if(mOdometry && newVertex && mAddOdometryRollPitchPrior)
	{
		Covariance odom_cov = mOdometry->calculateCovariance(odometry);
		addEdgePrioir(newVertex, Eigen::Quaterniond(odometry.rotation()), odom_cov.block(3,3,2,2), "Gravity", "gravity");
	}

	collectEdgeCandidates(newVertex);

	// Overall last vertex
	mLastVertex = newVertex;
	mLastOdometricPose = odometry;
	mCurrentPose = TransformWithCovariance::Identity();
	return true;
}

Vertex BoostMapper::addVertex(Measurement::Ptr m, const TransformWithCovariance &corrected)
{
	// Create the new VertexObject and add it to the PoseGraph
	IdType id = mIndexer.getNext();
	boost::format v_name("%1%:%2%(%3%)");
	v_name % m->getRobotName() % m->getSensorName() % id;
	Vertex newVertex = boost::add_vertex(mPoseGraph);
	mPoseGraph[newVertex].index = id;
	mPoseGraph[newVertex].label = v_name.str();
	mPoseGraph[newVertex].corrected_pose = corrected;
	mPoseGraph[newVertex].measurement = m;

	// Add it to the indexes, so we can find it by its id and uuid
	mIndexMap.insert(IndexMap::value_type(id, newVertex));
	mVertexIndex.insert(UuidMap::value_type(m->getUniqueId(), newVertex));
	
	// Add it to the SLAM-Backend for incremental optimization
	if(mSolver)
	{
		mSolver->addNode(id, corrected.getTransform());
	}
	
	mLogger->message(INFO, (boost::format("Created vertex %1% (from %2%:%3%).") % id % m->getRobotName() % m->getSensorName()).str());
	return newVertex;
}

void BoostMapper::addEdge(Vertex source, Vertex target,
	const Transform &t, const Covariance &c, const std::string& sensor, const std::string& label)
{
	Edge forward_edge, inverse_edge;
	bool inserted_forward, inserted_inverse;
	boost::tie(forward_edge, inserted_forward) = boost::add_edge(source, target, mPoseGraph);
	boost::tie(inverse_edge, inserted_inverse) = boost::add_edge(target, source, mPoseGraph);
	
	unsigned source_id = mPoseGraph[source].index;
	unsigned target_id = mPoseGraph[target].index;

	mPoseGraph[forward_edge].transform = t;
	mPoseGraph[forward_edge].covariance = c;
	mPoseGraph[forward_edge].sensor = sensor;
	mPoseGraph[forward_edge].label = label;
	mPoseGraph[forward_edge].source = source_id;
	mPoseGraph[forward_edge].target = target_id;
	
	mPoseGraph[inverse_edge].transform = t.inverse();
	mPoseGraph[inverse_edge].covariance = c;
	mPoseGraph[inverse_edge].sensor = sensor;
	mPoseGraph[inverse_edge].label = label;
	mPoseGraph[inverse_edge].source = target_id;
	mPoseGraph[inverse_edge].target = source_id;
	
	if(mSolver)
	{
		mSolver->addConstraint(source_id, target_id, t, c);
	}
	mLogger->message(INFO, (boost::format("Created '%4%' edge from node %1% to node %2% (from %3%).") % source_id % target_id % sensor % label).str());
}

void BoostMapper::addEdgePrioir(Vertex vertex, const Eigen::Quaterniond& orientation, const Eigen::Matrix2d& cov, const std::string& sensor, const std::string& label)
{
	Edge unary_edge;
	bool inserted;
	boost::tie(unary_edge, inserted) = boost::add_edge(vertex, vertex, mPoseGraph);

	unsigned id = mPoseGraph[vertex].index;
	mPoseGraph[unary_edge].transform = Transform(orientation);
	mPoseGraph[unary_edge].covariance = Covariance::Identity();
	mPoseGraph[unary_edge].covariance.block(3,3,2,2) = cov;
	mPoseGraph[unary_edge].sensor = sensor;
	mPoseGraph[unary_edge].label = label;
	mPoseGraph[unary_edge].source = id;
	mPoseGraph[unary_edge].target = id;

	if(mSolver)
	{
		mSolver->addGravityConstraint(id, orientation, cov);
	}
	mLogger->message(INFO, (boost::format("Created '%3%' prior edge for node %1% (from %2%).") % id % sensor % label).str());
}

TransformWithCovariance BoostMapper::link(Vertex source, Vertex target, const Sensor* sensor)
{
	const auto &sourceEdge(mPoseGraph[source]);
	const auto &targetEdge(mPoseGraph[target]);
    
	if(targetEdge.measurement->getSensorName() != sensor->getName())
	{
		throw InvalidEdge(sourceEdge.index, targetEdge.index);
	}
	
	// Create virtual measurement for source node
	TransformWithCovariance sourcePose = sourceEdge.corrected_pose;
	TransformWithCovariance targetPose = targetEdge.corrected_pose;
	
	Measurement::Ptr source_m = sourceEdge.measurement;
	Measurement::Ptr target_m = targetEdge.measurement;
	
	if(mPatchBuildingRange > 0)
	{
		source_m = buildPatch(source, sensor);
		target_m = buildPatch(target, sensor);
	}
	
	// Estimate the transform from source to target
	TransformWithCovariance guess = targetPose.preCompositionInv(sourcePose);
	TransformWithCovariance twc_coarse = sensor->calculateTransform(source_m, target_m, guess.getTransform(), true);
	TransformWithCovariance twc = sensor->calculateTransform(source_m, target_m, twc_coarse.getTransform());

	// Create new edge and return the transform
// 	addEdge(source, target, twc.getTransform(), twc.getCovariance(), sensor->getName(), "loop");
	return twc;
}

Measurement::Ptr BoostMapper::buildPatch(Vertex source, Sensor* sensor)
{
	VertexList vertices = getVerticesInRange(source, mPatchBuildingRange);
	
	VertexObjectList v_objects;
	for(VertexList::iterator it = vertices.begin(); it != vertices.end(); ++it)
	{
		v_objects.push_back(mPoseGraph[*it]);
	}
	
	if(mPatchSolver)
	{
		mPatchSolver->clear();
		for(VertexObjectList::iterator v = v_objects.begin(); v < v_objects.end(); v++)
		{
			mPatchSolver->addNode(v->index, v->corrected_pose);
		}
		
		EdgeObjectList e_objects = getEdgeObjects(v_objects);
		for(EdgeObjectList::iterator e = e_objects.begin(); e < e_objects.end(); e++)
		{
			mPatchSolver->addConstraint(e->source, e->target, e->transform, e->covariance);
		}
		
		mPatchSolver->setFixed(mPoseGraph[source].index);
		mPatchSolver->compute();
		IdPoseVector res = mPatchSolver->getCorrections();
		for(IdPoseVector::iterator it = res.begin(); it < res.end(); it++)
		{
			bool ok = false;
			for(VertexObjectList::iterator v = v_objects.begin(); v < v_objects.end(); v++)
			{
				if(v->index == it->first)
				{
					v->corrected_pose = it->second;
					ok = true;
					break;
				}
			}
			if(!ok)
			{
				mLogger->message(ERROR, "Could not apply patch-solver result, this is a bug!");
			}
		}
	}
	return sensor->createCombinedMeasurement(v_objects, mPoseGraph[source].corrected_pose.getTransform());
}

void BoostMapper::addExternalReading(Measurement::Ptr m, boost::uuids::uuid s, const Transform& tf, const Covariance& cov, const std::string& sensor)
{
	if(mVertexIndex.find(m->getUniqueId()) != mVertexIndex.end())
	{
		throw DuplicateMeasurement();
	}
	
	Vertex source = mVertexIndex.at(s);
	TransformWithCovariance pose = mPoseGraph[source].corrected_pose * TransformWithCovariance(tf, cov);
	Vertex target = addVertex(m, pose);
	addEdge(source, target, tf, cov, sensor, "ext");
	collectEdgeCandidates(target);
}

void BoostMapper::addExternalConstraint(boost::uuids::uuid s, boost::uuids::uuid t, const Transform& tf, const Covariance& cov, const std::string& sensor)
{
	Vertex source = mVertexIndex.at(s);
	Vertex target = mVertexIndex.at(t);
	try
	{
		IdType s_id = mPoseGraph[source].index;
		IdType t_id = mPoseGraph[target].index;
		getEdge(s_id, t_id, sensor);
		throw DuplicateEdge(s_id, t_id, sensor);
	}catch(InvalidEdge &ie)
	{
		addEdge(source, target, tf, cov, sensor, "ext");
	}
}

VertexObjectList BoostMapper::getVertexObjectsFromSensor(const std::string& sensor) const
{
	VertexObjectList objectList;
	VertexRange vertices = boost::vertices(mPoseGraph);
	for(VertexIterator it = vertices.first; it != vertices.second; ++it)
	{
		if(mPoseGraph[*it].measurement->getSensorName() == sensor)
		{
			objectList.push_back(mPoseGraph[*it]);
		}
	}
	return objectList;
}

const VertexObject& BoostMapper::getVertex(IdType id) const
{
	return mPoseGraph[mIndexMap.at(id)];
}

const VertexObject& BoostMapper::getVertex(boost::uuids::uuid id) const
{
	return mPoseGraph[mVertexIndex.at(id)];
}

const EdgeObject& BoostMapper::getEdge(IdType source, IdType target, const std::string& sensor) const
{
	OutEdgeIterator it, it_end;
	boost::tie(it, it_end) = boost::out_edges(mIndexMap.at(source), mPoseGraph);
	while(it != it_end)
	{
		const VertexObject& tObject = mPoseGraph[boost::target(*it, mPoseGraph)];
		if(tObject.index == target && mPoseGraph[*it].sensor == sensor)
		{
			return mPoseGraph[*it];
		}
		++it;
	}
	throw InvalidEdge(source, target);
}

EdgeObjectList BoostMapper::getOutEdges(IdType source) const
{
	OutEdgeIterator it, it_end;
	boost::tie(it, it_end) = boost::out_edges(mIndexMap.at(source), mPoseGraph);
	EdgeObjectList edges;
	while(it != it_end)
	{
		edges.push_back(mPoseGraph[*it]);
		++it;
	}
	return edges;
}

EdgeObjectList BoostMapper::getEdgeObjects(const VertexObjectList& vertices)
{
	std::set<int> v_ids;
	for(VertexObjectList::const_iterator v = vertices.begin(); v != vertices.end(); v++)
	{
		v_ids.insert(v->index);
	}
	EdgeObjectList objectList;
	EdgeRange edges = boost::edges(mPoseGraph);
	for(EdgeIterator it = edges.first; it != edges.second; ++it)
	{
		EdgeObject ed = mPoseGraph[*it];
		if(v_ids.find(ed.source) != v_ids.end() && v_ids.find(ed.target) != v_ids.end())
			objectList.push_back(ed);
	}
	return objectList;
}

void BoostMapper::writeGraphToFile(const std::string& name)
{
	std::string file = name + ".dot";
	mLogger->message(INFO, (boost::format("Writing graph to file '%1%'.") % file).str());
	std::ofstream ofs;
	ofs.open(file.c_str());
	boost::write_graphviz(
			ofs,
			mPoseGraph,
			boost::make_label_writer(boost::get(&VertexObject::label, mPoseGraph)),
			boost::make_label_writer(boost::get(&EdgeObject::label, mPoseGraph)),
			boost::default_writer(),
			boost::get(&VertexObject::index, mPoseGraph));
	ofs.close();
}

void BoostMapper::collectEdgeCandidates(Vertex vertex)
{
	VertexObject v = mPoseGraph[vertex];

	OutEdgeIterator out_it, out_end;
	boost::tie(out_it, out_end) = boost::out_edges(vertex, mPoseGraph);
	std::set<Vertex> linked_vertices;
	linked_vertices.insert(vertex);
	for(;out_it != out_end; ++out_it)
	{
		if(mPoseGraph[*out_it].label == "seq" || mPoseGraph[*out_it].label == "loop")
			linked_vertices.insert(boost::target(*out_it, mPoseGraph));
	}

	std::multiset<LinkCandidate> new_candidates;
	for(SensorList::iterator sensor_it = mSensors.begin(); sensor_it != mSensors.end(); ++sensor_it)
	{
		VertexList vertices = getVerticesFromSensor(sensor_it->first);
		int numOfVertices = vertices.size();

		for(VertexList::iterator vertex_it = vertices.begin(); vertex_it < vertices.end(); ++vertex_it)
		{
			if(linked_vertices.find(*vertex_it) != linked_vertices.end())
				continue;

			float distance = std::abs(sensor_it->second->computeDistance(v.measurement, v.corrected_pose,
																		mPoseGraph[*vertex_it].measurement,
																		mPoseGraph[*vertex_it].corrected_pose));
			if(distance <= mNeighborRadius)
			{
				LinkCandidate candidate;
				candidate.sensor = sensor_it->second;
				candidate.source = vertex;
				candidate.target = *vertex_it;
				if(distance != 0.)
				{
					TransformWithCovariance delta = v.corrected_pose.preCompositionInv(mPoseGraph[*vertex_it].corrected_pose);
					float mahalanobis_distance = sqrt(delta.translation.transpose() * delta.cov.block(0,0,3,3).inverse() * delta.translation);
					candidate.priority = 1. / std::min(distance, mahalanobis_distance);
				}
				else
					candidate.priority = std::numeric_limits<double>::max();
				new_candidates.insert(candidate);
			}
		}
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

unsigned BoostMapper::linkCandidates(unsigned int num)
{
	unsigned linked = 0;
	unsigned link_attempts = 0;
	std::vector<std::pair<LinkCandidate, TransformWithCovariance>> itemsWithResult;
	std::multiset<LinkCandidate>::iterator candidate = candidates.begin();
	while(link_attempts < num && candidate != candidates.end())
	{
		itemsWithResult.push_back(std::make_pair(*candidate, TransformWithCovariance()));
		candidate = candidates.erase(candidate);
		link_attempts++;
	}
        
	#pragma omp parallel for
	for(size_t i = 0; i < itemsWithResult.size(); i++)
	{
		std::pair<LinkCandidate, TransformWithCovariance> &res(itemsWithResult[i]);
		try
		{
			mLogger->message(INFO, (boost::format("Process candidate with priority %1%.") % res.first.priority).str());
			res.second = link(res.first.source, res.first.target, res.first.sensor);
			#pragma omp critical(linkUpdate)
			{
				linked++;
			}
		}
		catch(NoMatch &e)
		{
			mLogger->message(WARNING, (boost::format("Failed to match vertex %1% and %2%, because %3%.") % res.first.source % res.first.target % e.what()).str());
			res.second.invalidateTransform();
		}
	}
	
	for(std::pair<LinkCandidate, TransformWithCovariance> &res : itemsWithResult)
	{
		if(res.second.hasValidTransform())
		{
			addEdge(res.first.source, res.first.target, res.second.getTransform(), res.second.getCovariance(), res.first.sensor->getName(), "loop");
		}
	}
	mLogger->message(INFO, (boost::format("%1% link candidates in queue.") % candidates.size()).str());
	return linked;
}

// ================================================================
// BFS search for vertices with a maximum distance to a source node
// ================================================================

struct EdgeFilter
{
	EdgeFilter() {}
	EdgeFilter(AdjacencyGraph* g, std::string n) : graph(g), name(n) {}
	bool operator()(const Edge& e) const
	{
		return (*graph)[e].sensor == name;
	}
	
	AdjacencyGraph* graph;
	std::string name;
};

typedef boost::filtered_graph<AdjacencyGraph, EdgeFilter> FilteredGraph;
typedef std::map<FilteredGraph::vertex_descriptor, boost::default_color_type> ColorMap;
typedef std::map<FilteredGraph::vertex_descriptor, unsigned> DepthMap;

/**
 * @class MaxDepthVisitor
 * @brief BFS-Visitor to find nearby nodes in the graph.
 */
class MaxDepthVisitor : public boost::default_bfs_visitor
{
public:
	MaxDepthVisitor(DepthMap& map, unsigned d) : depth_map(map), max_depth(d) {}

	void tree_edge(FilteredGraph::edge_descriptor e, const FilteredGraph& g)
	{
		FilteredGraph::vertex_descriptor u = source(e, g);
		FilteredGraph::vertex_descriptor v = target(e, g);
		if(depth_map[u] >= max_depth)
			throw 0;
		depth_map[v] = depth_map[u] + 1;
	}
private:
	DepthMap& depth_map;
	unsigned max_depth;
};

VertexList BoostMapper::getVerticesInRange(Vertex source, unsigned range)
{
	// Create required data structures
	DepthMap depth_map;
	depth_map[source] = 0;
	ColorMap c_map;
	MaxDepthVisitor vis(depth_map, range);
	
	// Do BFS on filtered graph
	std::string sensor = mPoseGraph[source].measurement->getSensorName();
	FilteredGraph fg(mPoseGraph, EdgeFilter(&mPoseGraph, sensor));
	try
	{
		boost::breadth_first_search(fg, source, boost::visitor(vis).color_map(boost::associative_property_map<ColorMap>(c_map)));
	}catch(int e)
	{
	}

	// Write the result
	VertexList vertices;
	for(DepthMap::iterator it = depth_map.begin(); it != depth_map.end(); ++it)
	{
		vertices.push_back(it->first);
	}
	return vertices;
}

float BoostMapper::calculateGraphDistance(Vertex source, Vertex target)
{
	int num = boost::num_vertices(mPoseGraph);
	std::vector<Vertex> parent(num);
	std::vector<float> distance(num);
	std::map<Edge, float> weight;
	EdgeRange edges = boost::edges(mPoseGraph);
	for(EdgeIterator it = edges.first; it != edges.second; ++it)
	{
		if(mPoseGraph[*it].sensor == "none")
			weight[*it] = 100.0;
		else
			weight[*it] = 1.0;
	}
	
	boost::dijkstra_shortest_paths(mPoseGraph, source,
		boost::distance_map(boost::make_iterator_property_map(distance.begin(), boost::get(boost::vertex_index, mPoseGraph)))
		.predecessor_map(boost::make_iterator_property_map(parent.begin(), boost::get(boost::vertex_index, mPoseGraph)))
		.weight_map(boost::make_assoc_property_map(weight)) );

	int target_id = boost::get(boost::vertex_index, mPoseGraph)[target];
	return distance[target_id];
}
