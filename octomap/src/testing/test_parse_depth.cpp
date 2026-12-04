#include <sstream>
#include <string>

#include <octomap/AbstractOcTree.h>
#include <octomap/OcTree.h>
#include "testing.h"

using namespace std;
using namespace octomap;

// Regression test: both readers take the tree depth from the data section and
// must reject data deeper than tree_depth instead of recursing without a limit
// (stack exhaustion).  The files are built in memory, nothing is read from disk.

// each .bt level: 0x03 marks child 0 as "has children", 0x00 adds nothing
static string deepBinaryTree(unsigned int levels) {
  string data = "# Octomap OcTree binary file\n#\nid OcTree\nsize " +
                to_string(levels + 1) + "\nres 0.1\ndata\n";
  for (unsigned int i = 0; i < levels; ++i)
    data += string("\x03\x00", 2);
  return data + string("\x00\x00", 2);
}

// each .ot level: 4 bytes float value, then child mask 0x01 (child 0)
static string deepTextTree(unsigned int levels) {
  string data = "# Octomap OcTree file\n#\nid OcTree\nsize " +
                to_string(levels + 1) + "\nres 0.1\ndata\n";
  for (unsigned int i = 0; i < levels; ++i)
    data += string("\x00\x00\x00\x00\x01", 5);
  return data + string("\x00\x00\x00\x00\x00", 5);
}

int main() {
  // deeper than any real tree (tree_depth is 16)
  OcTree dummyTree(0.42);
  const unsigned int levels = dummyTree.getTreeDepth()+1;  
  
  std::cerr << "Testing deeply nested .bt data...\n";
  {
    OcTree tree(0.1);
    istringstream in(deepBinaryTree(levels));
    EXPECT_FALSE(tree.readBinary(in));
    EXPECT_EQ(tree.size(), 0);
  }
  {
    OcTree tree(0.1);
    const unsigned int correctLevels = tree.getTreeDepth(); // default depth is 16
    istringstream in(deepBinaryTree(correctLevels));
    EXPECT_TRUE(tree.readBinary(in));
  }

  std::cerr << "Testing deeply nested .ot data...\n";
  {
    istringstream in(deepTextTree(levels));
    EXPECT_TRUE(AbstractOcTree::read(in) == NULL);
  }

  std::cerr << "Testing a valid tree...\n";
  {
    OcTree tree(0.1);  // updateNode() descends to depth tree_depth
    tree.updateNode(point3d(0.1, 0.2, 0.3), true);
    stringstream buffer;
    EXPECT_TRUE(tree.write(buffer));
    AbstractOcTree* readTree = AbstractOcTree::read(buffer);
    EXPECT_TRUE(readTree);
    EXPECT_EQ(tree.size(), readTree->size());
    delete readTree;
  }

  std::cerr << "Test successful.\n";
  return 0;
}
