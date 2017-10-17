#define BOOST_TEST_MODULE "SolverTest"

#include <slam3d/solver/g2o/G2oSolver.hpp>
#include <slam3d/core/FileLogger.hpp>

#include <iostream>
#include <boost/test/unit_test.hpp>


BOOST_AUTO_TEST_CASE(optimization)
{
	slam3d::Clock clock;
	slam3d::FileLogger logger(clock, "solver.log");
	slam3d::Solver* solver = new slam3d::G2oSolver(&logger);
	
	slam3d::Transform pose(Eigen::Translation<double, 3>(0,0,0));

	slam3d::TransformWithCovariance twc_1_2(slam3d::Transform(Eigen::Translation<double, 3>(1,0,0)), slam3d::Covariance<6>::Identity());
	slam3d::SE3Constraint::Ptr cse3_1_2(new slam3d::SE3Constraint("test", "test", twc_1_2));
	slam3d::TransformWithCovariance twc_2_3(slam3d::Transform(Eigen::Translation<double, 3>(0,1,0)), slam3d::Covariance<6>::Identity());
	slam3d::SE3Constraint::Ptr cse3_2_3(new slam3d::SE3Constraint("test", "test", twc_2_3));
	slam3d::TransformWithCovariance twc_3_1(slam3d::Transform(Eigen::Translation<double, 3>(-0.8, -0.7, 0.1)), slam3d::Covariance<6>::Identity());
	slam3d::SE3Constraint::Ptr cse3_3_1(new slam3d::SE3Constraint("test", "test", twc_3_1));
	slam3d::Covariance<6> cov = slam3d::Covariance<6>::Identity();
	
	solver->addVertex(1, pose);
	solver->addVertex(2, pose);
	solver->addVertex(3, pose);
	BOOST_CHECK_THROW(solver->addVertex(3, pose), slam3d::Solver::DuplicateVertex);

	solver->addEdgeSE3(1,2,cse3_1_2);
	solver->addEdgeSE3(2,3,cse3_2_3);
	solver->addEdgeSE3(3,1,cse3_3_1);
	BOOST_CHECK_THROW(solver->addEdgeSE3(1,4,cse3_1_2), slam3d::Solver::BadEdge);
	BOOST_CHECK_THROW(solver->setFixed(4), slam3d::Solver::UnknownVertex);

	solver->saveGraph("graph_original.g2o");
	solver->setFixed(1);

	BOOST_CHECK(solver->compute());
	slam3d::IdPoseVector corr = solver->getCorrections();
	BOOST_CHECK_EQUAL(corr.size(), 3);

	solver->addVertex(4, pose);
	slam3d::TransformWithCovariance twc_3_4(slam3d::Transform(Eigen::Translation<double, 3>(0, 1, 0)), slam3d::Covariance<6>::Identity());
	slam3d::SE3Constraint::Ptr cse3_3_4(new slam3d::SE3Constraint("test", "test", twc_3_4));
	solver->addEdgeSE3(3,4,cse3_3_4);

	BOOST_CHECK(solver->compute());
	corr = solver->getCorrections();
	BOOST_CHECK_EQUAL(corr.size(), 4);

	solver->saveGraph("graph_optimized.g2o");
}
