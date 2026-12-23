// Registering a different class under an already used tree type ID must
// not replace the original factory entry, see #99. Otherwise reading a
// file silently creates a tree of the wrong class.
#include <octomap/AbstractOcTree.h>
#include <octomap/OcTree.h>

#include <string>
#include <typeinfo>

#include "testing.h"

using namespace octomap;

// A different class claiming the already registered "OcTree" ID.
class ImpostorTree : public OcTree {
public:
  explicit ImpostorTree(double res) : OcTree(res) {}
  ImpostorTree* create() const { return new ImpostorTree(resolution); }
  std::string getTreeType() const { return "OcTree"; }
  static void registerSelf() { registerTreeType(new ImpostorTree(0.1)); }
};

// A class with its own ID, registered twice like a static initializer
// running in more than one shared library would.
class UniqueTree : public OcTree {
public:
  explicit UniqueTree(double res) : OcTree(res) {}
  UniqueTree* create() const { return new UniqueTree(resolution); }
  std::string getTreeType() const { return "UniqueTree"; }
  static void registerSelf() { registerTreeType(new UniqueTree(0.1)); }
};

int main() {
  ImpostorTree::registerSelf();
  AbstractOcTree* tree = AbstractOcTree::createTree("OcTree", 0.1);
  EXPECT_TRUE(tree != NULL);
  EXPECT_TRUE(typeid(*tree) == typeid(OcTree));
  delete tree;

  UniqueTree::registerSelf();
  UniqueTree::registerSelf();
  tree = AbstractOcTree::createTree("UniqueTree", 0.1);
  EXPECT_TRUE(tree != NULL);
  EXPECT_TRUE(typeid(*tree) == typeid(UniqueTree));
  delete tree;

  return 0;
}
