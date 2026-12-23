// Pointcloud::readPCD must read x, y, z from their own columns when the
// file has other fields, e.g. the intensity of a lidar scan.
#include <octomap/Pointcloud.h>

#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "testing.h"

using namespace octomap;

std::string makePCD(const std::string& fields, const std::string& counts,
                    const std::string& data) {
  return "# .PCD v0.7 - Point Cloud Data file format\n"
         "VERSION 0.7\n"
         "FIELDS " + fields + "\n"
         "COUNT " + counts + "\n"
         "WIDTH 2\n"
         "HEIGHT 1\n"
         "VIEWPOINT 0 0 0 1 0 0 0\n"
         "POINTS 2\n"
         "DATA ascii\n" + data;
}

// All files hold the points (1 2 3) and (4 5 6).
void checkPoints(const std::string& pcd) {
  std::stringstream s(pcd);
  Pointcloud cloud;
  cloud.readPCD(s);
  EXPECT_EQ(cloud.size(), 2);
  EXPECT_EQ(cloud[0], point3d(1, 2, 3));
  EXPECT_EQ(cloud[1], point3d(4, 5, 6));
}

bool readThrows(const std::string& pcd) {
  std::stringstream s(pcd);
  Pointcloud cloud;
  try {
    cloud.readPCD(s);
  } catch (const std::runtime_error&) {
    return true;
  }
  return false;
}

int main() {
  checkPoints(makePCD("x y z", "1 1 1", "1 2 3\n4 5 6\n"));
  checkPoints(makePCD("x y z intensity", "1 1 1 1", "1 2 3 50\n4 5 6 nan\n"));
  checkPoints(makePCD("intensity z y x", "1 1 1 1", "50 3 2 1\n60 6 5 4"));
  checkPoints(makePCD("x y normal z", "1 1 3 1",
                      "1 2 0 0 1 3\n4 5 0 0 1 6\n"));

  // no COUNT values: one value per field; a repeated field: use the first
  checkPoints(makePCD("x y z intensity", "", "1 2 3 50\n4 5 6 60\n"));
  checkPoints(makePCD("x y z x", "1 1 1 1", "1 2 3 7\n4 5 6 8\n"));

  EXPECT_TRUE(readThrows(makePCD("x y intensity", "1 1 1", "1 2 50\n4 5 60\n")));
  EXPECT_TRUE(readThrows(makePCD("x x y", "1 1 1", "1 1 2\n4 4 5\n")));
  EXPECT_TRUE(readThrows(makePCD("x y z intensity", "1 1 1 0",
                                 "1 2 3 50\n4 5 6 60\n")));

  return 0;
}
