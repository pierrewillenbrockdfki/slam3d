#ifndef SLAM3D_BOOSTMAPPER_HPP
#define SLAM3D_BOOSTMAPPER_HPP

#include "GraphMapper.hpp"

#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/graphviz.hpp>

namespace slam3d
{
	// Definitions of boost-graph related types
	typedef boost::listS VRep;
	typedef boost::vecS ERep;
	typedef boost::directedS GType;
	typedef boost::adjacency_list<VRep, ERep, GType, VertexObject, EdgeObject> AdjacencyGraph;
	
	typedef boost::graph_traits<AdjacencyGraph>::vertex_descriptor Vertex;
	typedef boost::graph_traits<AdjacencyGraph>::vertex_iterator VertexIterator;
	typedef std::pair<VertexIterator, VertexIterator> VertexRange;
	
	typedef boost::graph_traits<AdjacencyGraph>::edge_descriptor Edge;
	typedef boost::graph_traits<AdjacencyGraph>::edge_iterator EdgeIterator;
	typedef boost::graph_traits<AdjacencyGraph>::out_edge_iterator OutEdgeIterator;
	typedef boost::graph_traits<AdjacencyGraph>::in_edge_iterator InEdgeIterator;
	typedef std::pair<EdgeIterator, EdgeIterator> EdgeRange;
	
	typedef boost::graph_traits<AdjacencyGraph>::adjacency_iterator AdjacencyIterator;
	typedef std::pair<AdjacencyIterator, AdjacencyIterator> AdjacencyRange;
	
	// List types
	typedef std::vector<Vertex> VertexList;
	typedef std::vector<Edge> EdgeList;

	// Index types
	typedef std::map<IdType, Vertex> IndexMap;
	typedef std::map<boost::uuids::uuid, Vertex> UuidMap;
	
	/**
	 * @class BoostMapper
	 * @brief Implementation of GraphMapper using BoostGraphLibrary.
	 */
	class BoostMapper : public GraphMapper
	{
		struct LinkCandidate
		{
			Sensor* sensor;
			Vertex source;
			Vertex target;
			float priority;

			bool operator<(const LinkCandidate& other) const
			{
				return priority > other.priority;
			}
		};

	public:
		BoostMapper(Logger* log);
		~BoostMapper();

		/**
		 * @brief Add a new measurement to the graph.
		 * @details The sensor specified in the measurement has to be registered
		 * with the mapper before. If the change in robot pose since the last
		 * added scan is smaller then min-translation or min-rotation, the
		 * measurement will not be added. Use GraphMapper::setMinPoseDistance to
		 * adjust this distance.
		 * @param m pointer to a new measurement
		 * @param force add measurement regardless of change in robot pose
		 * @return true if the measurement was added
		 */
		bool addReading(Measurement::Ptr m, bool force = false);

		/**
		 * @brief Add a new measurement from another robot.
		 * @details The new measurement is added to the graph and directly
		 * linked to the measurement with the given uuid. This enforces that
		 * the graph stays connected even when external measurement cannot be
		 * linked to local ones.
		 * @param measurement pointer to a new measurement
		 * @param source_uuid uuid of another measurement
		 * @param tf transform between measurement and source
		 * @param cov covariance of that transform
		 * @param sensor name of sensor that created the constraint (not the measurement!)
		 * @throw DuplicateMeasurement
		 */
		void addExternalReading(Measurement::Ptr measurement,
		                        boost::uuids::uuid source_uuid,
		                        const Transform& tf,
		                        const Covariance& cov,
		                        const std::string& sensor);

		/**
		 * @brief Add a constraint from another robot between two measurements.
		 * @param source uuid of a measurement
		 * @param target uuid of a measurement
		 * @param relative_pose transform from source to target
		 * @param covariance covarinave of that transform
		 * @param sensor name of sensor that created the constraint
		 * @throw DuplicateEdge
		 */		
		void addExternalConstraint(boost::uuids::uuid source,
		                           boost::uuids::uuid target,
		                           const Transform& relative_pose,
		                           const Covariance& covariance,
		                           const std::string& sensor);
										   
		/**
		 * @brief Get the last vertex, that was locally added to the graph.
		 * @details This will not return external vertices from other robots.
		 * @return last added vertex
		 */
		const VertexObject& getLastVertex() const { return mPoseGraph[mLastVertex]; }
		
		/**
		 * @brief Start the backend optimization process.
		 * @details Requires that a Solver has been set with setSolver.
		 * @return true if optimization was successful
		 */
		bool optimize(unsigned iterations = 100);
		
		/**
		 * @brief Gets a vertex object by its given id.
		 * @param id
		 * @throw std::out_of_range
		 */
		const VertexObject& getVertex(IdType id) const;

		/**
		 * @brief Gets a vertex object by its given uuid.
		 * @param id
		 * @throw std::out_of_range
		 */
		const VertexObject& getVertex(boost::uuids::uuid id) const;

		/**
		 * @brief Gets the edge from given sensor between source and target.
		 * @param source
		 * @param target
		 * @param sensor
		 * @throw std::out_of_range if source or target don't exist
		 * @throw InvalidEdge
		 */
		const EdgeObject& getEdge(IdType source, IdType target, const std::string& sensor) const;

		/**
		 * @brief Get all outgoing edges from given source.
		 * @param source
		 * @throw std::out_of_range
		 */
		EdgeObjectList getOutEdges(IdType source) const;
		
		/**
		 * @brief Gets a list of all vertices from given sensor.
		 * @param sensor
		 */
		VertexObjectList getVertexObjectsFromSensor(const std::string& sensor) const;

		/**
		 * @brief Gets a list of all edges from given sensor.
		 * @param sensor
		 */
		EdgeObjectList getEdgeObjectsFromSensor(const std::string& sensor) const;
		
		/**
		 * @brief Get all connecting edges between given vertices.
		 * @param vertices
		 */
		EdgeObjectList getEdgeObjects(const VertexObjectList& vertices);
		
		/**
		 * @brief Get the current pose of the robot within the generated map.
		 * @details The pose is updated at least whenever a new node is added.
		 * Depending on the available information, it might be updated
		 * more often. (e.g. when odometry is available)
		 * @return current robot pose in map coordinates
		 */
		TransformWithCovariance getCurrentPose();
		
		/**
		 * @brief Write the current graph to a file (currently dot).
		 * @details For larger graphs, this can take a very long time.
		 * @param name filename without type ending
		 */
		void writeGraphToFile(const std::string &name);
		
		unsigned linkCandidates(unsigned num = 1);

	private:

		void collectEdgeCandidates(Vertex new_vertex);
	
		/**
		 * @brief Adds a new vertex to the graph.
		 * @param m measurement to be attached to the vertex
		 * @param corrected initial pose of the vertex in map coordinates
		 * @return descriptor of the new vertex
		 */
		Vertex addVertex(Measurement::Ptr m,
		                 const TransformWithCovariance &corrected);

		/**
		 * @brief Adds a new edge to the graph.
		 * @param source descriptor of source vertex
		 * @param target descriptor of target vertex
		 * @param t transformation from source to target
		 * @param c covariance of transformation
		 * @param sensor name of the sensor that created this edge
		 * @param label description to be added to this edge
		 * @return 
		 */
		void addEdge(Vertex source,
		             Vertex target,
		             const Transform &t,
		             const Covariance &c,
		             const std::string &sensor,
		             const std::string &label);

		/**
		 * @brief Adds a new edge prior stabilizing the orientation based
		 *  on the gravity vector.
		 */
		void addEdgePrioir(Vertex vertex,
						const Eigen::Quaterniond& orientation,
						const Eigen::Matrix2d& cov,
						const std::string &sensor,
						const std::string &label);

		/**
		 * @brief Establish a link between source and target using sensor.
		 * @param source
		 * @param target
		 * @param sensor
		 * @return estimated transform between the vertices
		 * @throw everything Sensor::calculateTransform can throw
		 */
		TransformWithCovariance link(Vertex source, Vertex target, const Sensor* sensor);
		
		/**
		 * @brief Gets a list with all vertices from a given sensor.
		 * @param sensor name of the sensor which vertices are requested
		 * @return list of all vertices from given sensor
		 */
		VertexList getVerticesFromSensor(const std::string& sensor);

		/**
		 * @brief Get a list with all edges from a given sensor.
		 * @param sensor name of the sensor which edges are requested
		 * @return list of all edges from given sensor
		 */
		EdgeList getEdgesFromSensor(const std::string& sensor);
		
		/**
		 * @brief Serch for nodes by using breadth-first-search
		 * @param source start search from this node
		 * @param range maximum number of steps to search from source
		 */
		VertexList getVerticesInRange(Vertex source, unsigned range);
		
		/**
		 * @brief Calculates the distance between two vertices in the graph.
		 * @param source
		 * @param target
		 */
		float calculateGraphDistance(Vertex source, Vertex target);
		
		/**
		 * @brief Builds a local patch surrounding the given source vertex.
		 * @param source
		 * @param sensor
		 */
		Measurement::Ptr buildPatch(Vertex source, Sensor* sensor);

	private:
		// The boost graph object
		AdjacencyGraph mPoseGraph;
		Indexer mIndexer;
		
		// Index to map a vertex' id to its descriptor
		IndexMap mIndexMap;

		// Index to find Vertices by their unique id
		UuidMap mVertexIndex;
		
		// Some special vertices
		Vertex mLastVertex;

		std::multiset<LinkCandidate> candidates;
	};
}

#endif
