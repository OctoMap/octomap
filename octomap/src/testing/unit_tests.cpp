#include <stdio.h>
#include <string>
#ifdef _WIN32
  #include <Windows.h>  // to define Sleep()
#else
  #include <unistd.h>   // POSIX sleep()
#endif


#include <octomap/octomap.h>
#include <octomap/OcTreeStamped.h>
#include <octomap/math/Utils.h>
#include "testing.h"
 
using namespace std;
using namespace octomap;
using namespace octomath;

template <class Tree>
void checkMetricBounds(Tree& tree, const point3d& minimum, const point3d& maximum) {
  double actual_min[3], actual_max[3], actual_size[3];
  tree.getMetricMin(actual_min[0], actual_min[1], actual_min[2]);
  tree.getMetricMax(actual_max[0], actual_max[1], actual_max[2]);
  tree.getMetricSize(actual_size[0], actual_size[1], actual_size[2]);
  for (unsigned int axis = 0; axis < 3; ++axis) {
    EXPECT_FLOAT_EQ(actual_min[axis], minimum(axis));
    EXPECT_FLOAT_EQ(actual_max[axis], maximum(axis));
    EXPECT_FLOAT_EQ(actual_size[axis], maximum(axis) - minimum(axis));
  }
}

int main(int argc, char** argv) {

  if (argc != 2){
    std::cerr << "Error: you need to specify a test as argument" << std::endl;
    return 1; // exit 1 means failure
  }
  std::string test_name (argv[1]);


  // ------------------------------------------------------------
  if (test_name == "MathVector") {
    // test constructors
    Vector3* twos = new Vector3();        
    Vector3* ones = new Vector3(1,1,1);    
    for (int i=0;i<3;i++) {
      (*twos)(i) = 2;
    }  
    // test basic operations
    Vector3 subtraction = *twos - *ones;
    Vector3 addition = *twos + *ones;
    Vector3 multiplication = *twos * 2.;
  
    for (int i=0;i<3;i++) {
      EXPECT_FLOAT_EQ (subtraction(i), 1.);
      EXPECT_FLOAT_EQ (addition(i), 3.);
      EXPECT_FLOAT_EQ (multiplication(i), 4.);
    }

    // copy constructor
    Vector3 rotation =  *ones;

    // rotation
    rotation.rotate_IP (M_PI, 1., 0.1);
    EXPECT_FLOAT_EQ (rotation.x(), 1.2750367);
    EXPECT_FLOAT_EQ (rotation.y(), (-1.1329513));
    EXPECT_FLOAT_EQ (rotation.z(), 0.30116868);
    
    
    Vector3 ones2 = *ones;
    
    // test comparison
    EXPECT_TRUE(*ones < *twos);
    EXPECT_FALSE(*twos < *ones);
    EXPECT_FALSE(*ones < ones2);
    EXPECT_FALSE(ones2 < *ones);
  
  // ------------------------------------------------------------
  } else if (test_name == "MathPose") {
    // constructors  
    Pose6D a (1.0f, 0.1f, 0.1f, 0.0f, 0.1f, (float) M_PI/4. );
    Pose6D b;

    Vector3 trans(1.0f, 0.1f, 0.1f);
    Quaternion rot(0.0f, 0.1f, (float) M_PI/4.);
    Pose6D c(trans, rot);

    // comparator
    EXPECT_TRUE ( a == c);
    // toEuler
    EXPECT_FLOAT_EQ (c.yaw() , M_PI/4.);

    // transform
    Vector3 t = c.transform (trans);
    EXPECT_FLOAT_EQ (t.x() , 1.6399229);
    EXPECT_FLOAT_EQ (t.y() , 0.8813442);
    EXPECT_FLOAT_EQ (t.z() , 0.099667005);

    // inverse transform
    Pose6D c_inv = c.inv();
    Vector3 t2 = c_inv.transform (t);
    EXPECT_FLOAT_EQ (t2.x() , trans.x());
    EXPECT_FLOAT_EQ (t2.y() , trans.y());
    EXPECT_FLOAT_EQ (t2.z() , trans.z());

  // ------------------------------------------------------------
  } else if (test_name == "InsertRay") {
    double p = 0.5;
    EXPECT_FLOAT_EQ(p, probability(logodds(p)));
    p = 0.1;
    EXPECT_FLOAT_EQ(p, probability(logodds(p)));
    p = 0.99;
    EXPECT_FLOAT_EQ(p, probability(logodds(p)));

    float l = 0;
    EXPECT_FLOAT_EQ(l, logodds(probability(l)));
    l = -4;
    EXPECT_FLOAT_EQ(l, logodds(probability(l)));
    l = 2;
    EXPECT_FLOAT_EQ(l, logodds(probability(l)));


    OcTree tree (0.05);
    tree.setProbHit(0.7);
    tree.setProbMiss(0.4);

    point3d origin (0.01f, 0.01f, 0.02f);
    point3d point_on_surface (2.01f,0.01f,0.01f);
  
    for (int i=0; i<360; i++) {    
      for (int j=0; j<360; j++) {
        EXPECT_TRUE (tree.insertRay(origin, origin+point_on_surface));
        point_on_surface.rotate_IP (0,0,DEG2RAD(1.));
      }
      point_on_surface.rotate_IP (0,DEG2RAD(1.),0);
    }
    EXPECT_TRUE (tree.writeBinary("sphere_rays.bt"));
    EXPECT_EQ ((int) tree.size(), 50615);
  
  // ------------------------------------------------------------
  // ray casting is now in "test_raycasting.cpp"

  // ------------------------------------------------------------
  } else if (test_name == "ComputeRayKeys") {
    OcTree tree (0.05);
    KeyRay ray;
    // squared length underflows in float: the ray must stop at the neighbouring cell
    point3d origin (0.0f, 0.0f, 0.0f);
    point3d end (-8.8e-44f, 3.8e-37f, 0.0f);
    EXPECT_TRUE (tree.computeRayKeys(origin, end, ray));
    EXPECT_EQ ((int) ray.size(), 1);
    EXPECT_TRUE (*ray.begin() == tree.coordToKey(origin));
    // more cells than KeyRay holds: fail instead of writing past its end
    EXPECT_FALSE (tree.computeRayKeys(point3d(-1600, -1600, -1600), point3d(1600, 1600, 1600), ray));
    EXPECT_TRUE (ray.size() < ray.sizeMax());
    // an ordinary ray is unchanged
    EXPECT_TRUE (tree.computeRayKeys(point3d(0.01f, 0.01f, 0.01f), point3d(1.01f, 0.01f, 0.01f), ray));
    EXPECT_EQ ((int) ray.size(), 20);

  // ------------------------------------------------------------
  // insert scan test
  // insert graph node test
  // write graph test
  } else if (test_name == "InsertScan") {
    Pointcloud* measurement = new Pointcloud();
  
    point3d origin (0.01f, 0.01f, 0.02f);
    point3d point_on_surface (2.01f, 0.01f, 0.01f);
  
    for (int i=0; i<360; i++) {
      for (int j=0; j<360; j++) {
        point3d p = origin+point_on_surface;
        measurement->push_back(p);
        point_on_surface.rotate_IP (0,0,DEG2RAD(1.));
      }
      point_on_surface.rotate_IP (0,DEG2RAD(1.),0);
    }
  
    OcTree tree (0.05);
    tree.insertPointCloud(*measurement, origin);
    EXPECT_EQ (tree.size(), 53959);

    ScanGraph* graph = new ScanGraph();
    Pose6D node_pose (origin.x(), origin.y(), origin.z(),0.0f,0.0f,0.0f);
    graph->addNode(measurement, node_pose);
    EXPECT_TRUE (graph->writeBinary("test.graph"));
    delete graph;
  // ------------------------------------------------------------
  // graph read file test
  } else if (test_name == "ReadGraph") {
    // not really meaningful, see better test in "test_scans.cpp"
    ScanGraph graph;
    EXPECT_TRUE (graph.readBinary("test.graph"));
  // ------------------------------------------------------------

  } else if (test_name == "OcTreeStructure") {
    // test essential tree structure and node deletions - partial overlap with pruning & expand unit tests
    OcTree tree (0.2);
    size_t expectedNumNodes = 0;
    size_t expectedNumLeafs = 0;
    EXPECT_EQ (tree.getTreeDepth(), 16);
    EXPECT_EQ (tree.size(), expectedNumNodes);
    EXPECT_EQ (tree.getNumLeafNodes(), expectedNumLeafs);

    // checks if the tree structure is constant w.r.t. prune/expand operations
    auto checkPruneExpandConstant = [&](OcTree& t, size_t expectedNumNodes_p, size_t expectedNumLeafs_p, bool toMaxLikelihood=true){
      EXPECT_EQ (t.calcNumNodes(), t.size()); // check for size inconsistencies
      EXPECT_EQ (t.size(), expectedNumNodes_p); 
      EXPECT_EQ (t.getNumLeafNodes(), expectedNumLeafs_p);
      
      t.prune();
      EXPECT_EQ (t.size(), expectedNumNodes_p); 
      EXPECT_EQ (t.getNumLeafNodes(), expectedNumLeafs_p);
      EXPECT_EQ (t.calcNumNodes(), t.size());

      if (toMaxLikelihood) {
        t.toMaxLikelihood();
      }
      
      EXPECT_EQ (t.size(), expectedNumNodes_p); 
      EXPECT_EQ (t.getNumLeafNodes(), expectedNumLeafs_p);
      t.prune();
      EXPECT_EQ (t.calcNumNodes(), t.size());
      EXPECT_EQ (t.size(), expectedNumNodes_p); 
      EXPECT_EQ (t.getNumLeafNodes(), expectedNumLeafs_p);
      EXPECT_EQ (t.calcNumNodes(), t.size());

      t.expand();
      EXPECT_EQ (t.calcNumNodes(), t.size());
      EXPECT_EQ (t.size(), expectedNumNodes_p); 
      EXPECT_EQ (t.getNumLeafNodes(), expectedNumLeafs_p);
      EXPECT_EQ (t.calcNumNodes(), t.size());
    };

    checkPruneExpandConstant(tree, expectedNumNodes, expectedNumLeafs); 

    

    point3d pt1(0.1f, 0.1f, 0.1f);
    OcTreeKey key1;
    EXPECT_TRUE(tree.search(pt1) == NULL);
    EXPECT_TRUE(tree.coordToKeyChecked(pt1, key1));
    OcTreeNode* node1 = tree.updateNode(key1, true);
    EXPECT_TRUE(node1);
    EXPECT_EQ(node1, tree.search(pt1));
    expectedNumNodes += 17; // inserting first node creates 17 nodes in total (root + 16 levels)
    expectedNumLeafs += 1; // one new leaf node
    EXPECT_EQ (tree.size(), expectedNumNodes); 
    EXPECT_EQ (tree.getNumLeafNodes(), expectedNumLeafs);
    // second update of same coordinate should not change size
    OcTreeNode* node1new = tree.updateNode(key1, true);
    EXPECT_EQ(node1, node1new);
    EXPECT_EQ (tree.size(), expectedNumNodes); 
    EXPECT_EQ (tree.getNumLeafNodes(), expectedNumLeafs);

    checkPruneExpandConstant(tree, expectedNumNodes, expectedNumLeafs);

    // second point in octree coordinate next to first (common parent), expected result: one more leaf, 18 nodes total
    expectedNumNodes += 1;
    expectedNumLeafs += 1;
    point3d pt2(0.3f, 0.3f, 0.3f);
    EXPECT_TRUE(tree.search(pt2) == NULL);
    OcTreeKey key2;
    EXPECT_TRUE(tree.coordToKeyChecked(pt2, key2));
    OcTreeNode* node2 = tree.updateNode(key2, true);
    EXPECT_TRUE(node2);
    EXPECT_EQ(node2, tree.search(pt2));
    EXPECT_EQ (tree.size(), expectedNumNodes);
    EXPECT_EQ (tree.getNumLeafNodes(), expectedNumLeafs);

    // third point in different octant right after root, expected result: 16 more nodes, 1 more leaf
    expectedNumNodes += 16;
    expectedNumLeafs += 1;
    point3d pt3(-0.1f, -0.1f, -0.1f);
    OcTreeKey key3;
    EXPECT_TRUE(tree.search(pt3) == NULL);
    EXPECT_TRUE(tree.coordToKeyChecked(pt3, key3));
    OcTreeNode* node3 = tree.updateNode(key3, false);
    EXPECT_TRUE(node3);
    //tree.write("octree_structure_test.ot"); // DEBUGGING

    EXPECT_EQ(node3, tree.search(pt3));
    EXPECT_EQ (tree.size(), expectedNumNodes); 
    EXPECT_EQ (tree.getNumLeafNodes(), expectedNumLeafs);

    checkPruneExpandConstant(tree, expectedNumNodes, expectedNumLeafs);

    OcTree treeCopy = tree; // tree copy after inserting 3 nodes
    EXPECT_TRUE(treeCopy == tree);
    const size_t expectedNumLeafsCopy(expectedNumLeafs);
    const size_t expectedNumNodesCopy(expectedNumNodes);
    checkPruneExpandConstant(treeCopy, expectedNumNodesCopy, expectedNumLeafsCopy);


    // delete last added node, expect 1 fewer leaf, 16 fewer nodes
    expectedNumNodes -= 16;
    expectedNumLeafs -= 1;
    EXPECT_TRUE(tree.search(key3) != NULL);
    tree.deleteNode(key3);
    EXPECT_TRUE(tree.search(pt3) == NULL);
    EXPECT_EQ (tree.size(), expectedNumNodes); 
    EXPECT_EQ (tree.getNumLeafNodes(), expectedNumLeafs); 

    checkPruneExpandConstant(tree, expectedNumNodes, expectedNumLeafs);

    EXPECT_EQ (treeCopy.size(), expectedNumNodesCopy); 
    EXPECT_EQ (treeCopy.getNumLeafNodes(), expectedNumLeafsCopy); 

    //delete all remaining nodes
    for (OcTree::leaf_iterator it = tree.begin_leafs(), end = tree.end_leafs(); it != end; ++it) {
       EXPECT_TRUE(tree.deleteNodeChecked(it.getKey(),it.getDepth()));
    }
    
    // test deleting again (non-existing) node
    EXPECT_FALSE(tree.deleteNodeChecked(key1));
    
    expectedNumNodes = 0;
    expectedNumLeafs = 0;
    EXPECT_EQ (tree.size(), expectedNumNodes); 
    EXPECT_EQ (tree.getNumLeafNodes(), expectedNumLeafs);

    EXPECT_FALSE(treeCopy == tree);
    treeCopy.clear();
    EXPECT_TRUE(treeCopy == tree);  
    checkPruneExpandConstant(treeCopy, expectedNumNodes, expectedNumLeafs);

        

    // ------------------------------------------------------------
  } else if (test_name == "OcTreeSwapContent" || test_name == "OcTreeSwapContentEmpty") {
    OcTree first(0.25), second(0.25);
    first.updateNode(point3d(1.125f, 2.125f, 3.125f), true);
    first.updateNode(point3d(2.125f, 4.125f, 6.125f), true);
    const point3d first_min(1.0f, 2.0f, 3.0f);
    const point3d first_max(2.25f, 4.25f, 6.25f);
    point3d second_min(0.0f, 0.0f, 0.0f), second_max(0.0f, 0.0f, 0.0f);
    if (test_name == "OcTreeSwapContent") {
      second.updateNode(point3d(-8.875f, -6.875f, -4.875f), true);
      second.updateNode(point3d(-6.875f, -4.875f, -2.875f), false);
      second_min = point3d(-9.0f, -7.0f, -5.0f);
      second_max = point3d(-6.75f, -4.75f, -2.75f);
    }
    const OcTree original_first(first), original_second(second);
    checkMetricBounds(first, first_min, first_max);
    checkMetricBounds(second, second_min, second_max);

    first.swapContent(second);
    EXPECT_TRUE(first == original_second);
    EXPECT_TRUE(second == original_first);
    checkMetricBounds(static_cast<const OcTree&>(first), second_min, second_max);
    checkMetricBounds(static_cast<const OcTree&>(second), first_min, first_max);
    checkMetricBounds(first, second_min, second_max);
    checkMetricBounds(second, first_min, first_max);

    second.swapContent(first);
    checkMetricBounds(static_cast<const OcTree&>(first), first_min, first_max);
    checkMetricBounds(static_cast<const OcTree&>(second), second_min, second_max);
    checkMetricBounds(first, first_min, first_max);
    checkMetricBounds(second, second_min, second_max);
    first.swapContent(first);
    EXPECT_TRUE(first == original_first);
    checkMetricBounds(first, first_min, first_max);
  } else if (test_name == "StampedTree") {
    OcTreeStamped stamped_tree (0.05);
    // fill tree
    for (int x=-20; x<20; x++) 
      for (int y=-20; y<20; y++) 
        for (int z=-20; z<20; z++) {
          point3d p ((float) x*0.05f+0.01f, (float) y*0.05f+0.01f, (float) z*0.05f+0.01f);
          stamped_tree.updateNode(p, true); // integrate 'occupied' measurement 
        }
    // test if update times set
    point3d query (0.1f, 0.1f, 0.1f);
    OcTreeNodeStamped* result = stamped_tree.search (query);
    EXPECT_TRUE (result);
    unsigned int tree_time = stamped_tree.getLastUpdateTime();
    unsigned int node_time = result->getTimestamp();
    std::cout << "After 1st update (cube): Tree time " <<tree_time << "; node(0.1, 0.1, 0.1) time " << result->getTimestamp() << std::endl;
    EXPECT_TRUE (tree_time > 0);
    #ifdef _WIN32
      Sleep(1000);
    #else
      sleep(1);
    #endif
    stamped_tree.integrateMissNoTime(result);  // reduce occupancy, no time update
    std::cout << "After 2nd update (single miss): Tree time " <<tree_time << "; node(0.1, 0.1, 0.1) time " << node_time << std::endl;
    EXPECT_EQ  (node_time, result->getTimestamp()); // node time updated?
    point3d query2 = point3d  (0.1f, 0.1f, 0.3f);
    stamped_tree.updateNode(query2, true); // integrate 'occupied' measurement
    OcTreeNodeStamped* result2 = stamped_tree.search (query2);
    EXPECT_TRUE (result2);
    result = stamped_tree.search (query);
    EXPECT_TRUE (result);
    std::cout << "After 3rd update (single hit at (0.1, 0.1, 0.3): Tree time " << stamped_tree.getLastUpdateTime() << "; node(0.1, 0.1, 0.1) time " << result->getTimestamp()
        << "; node(0.1, 0.1, 0.3) time " << result2->getTimestamp() << std::endl;
    EXPECT_TRUE (result->getTimestamp() < result2->getTimestamp()); // result2 has been updated
    EXPECT_EQ(result2->getTimestamp(), stamped_tree.getLastUpdateTime());
  // ------------------------------------------------------------
  } else if (test_name == "OcTreeKey") {
    OcTree tree (0.05);  
    point3d p(0.0,0.0,0.0);
    OcTreeKey key;
    EXPECT_TRUE(tree.coordToKeyChecked(p, key));
    point3d p_inv = tree.keyToCoord(key);
    EXPECT_FLOAT_EQ (0.025, p_inv.x());
    EXPECT_FLOAT_EQ (0.025, p_inv.y());
    EXPECT_FLOAT_EQ (0.025, p_inv.z());

  } else if (test_name == "UnknownLeafCenters") {
    OcTree tree(0.1);
    point3d_list centers;

    // single-cell box on an empty tree: that cell is unknown
    tree.getUnknownLeafCenters(centers, point3d(0.05f, 0.05f, 0.05f),
                               point3d(0.05f, 0.05f, 0.05f));
    EXPECT_EQ(centers.size(), 1u);
    EXPECT_FLOAT_EQ(centers.front().x(), 0.05f);
    EXPECT_FLOAT_EQ(centers.front().y(), 0.05f);
    EXPECT_FLOAT_EQ(centers.front().z(), 0.05f);
    centers.clear();

    // flat 2x1x1 box
    tree.getUnknownLeafCenters(centers, point3d(0.05f, 0.05f, 0.05f),
                               point3d(0.15f, 0.05f, 0.05f));
    EXPECT_EQ(centers.size(), 2u);
    centers.clear();

    // 2x2x2 box: all eight centers, including the pmin corner
    tree.getUnknownLeafCenters(centers, point3d(0.05f, 0.05f, 0.05f),
                               point3d(0.15f, 0.15f, 0.15f));
    EXPECT_EQ(centers.size(), 8u);
    centers.clear();

    // a known cell is excluded, the other seven remain
    tree.updateNode(point3d(0.05f, 0.05f, 0.05f), true);
    tree.getUnknownLeafCenters(centers, point3d(0.05f, 0.05f, 0.05f),
                               point3d(0.15f, 0.15f, 0.15f));
    EXPECT_EQ(centers.size(), 7u);
    for (point3d_list::const_iterator it = centers.begin();
         it != centers.end(); ++it) {
      EXPECT_FALSE(it->x() == 0.05f && it->y() == 0.05f && it->z() == 0.05f);
    }
    centers.clear();

    // inverted box returns nothing
    tree.getUnknownLeafCenters(centers, point3d(0.15f, 0.15f, 0.15f),
                               point3d(0.05f, 0.05f, 0.05f));
    EXPECT_EQ(centers.size(), 0u);
  // ------------------------------------------------------------
  } else {
    std::cerr << "Invalid test name specified: " << test_name << std::endl;
    return 1;

  }

  std::cerr << "Test successful.\n";
  return 0;
}
