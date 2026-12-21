// kate: replace-tabs off; indent-width 4; indent-mode normal
// vim: ts=4:sw=4:noexpandtab
/*

Copyright (c) 2010--2012,
François Pomerleau and Stephane Magnenat, ASL, ETHZ, Switzerland
You can contact the authors at <f dot pomerleau at gmail dot com> and
<stephane at magnenat dot net>

All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of the <organization> nor the
      names of its contributors may be used to endorse or promote products
      derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL ETH-ASL BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

*/

#include "../../utest.h"

#include <filesystem>

using namespace std;
using namespace PointMatcherSupport;

//---------------------------
// Test ICP with all existing filters.

// Algorithm:
// 1. Iterate over all yaml files in
//    pointmatcher/examples/data/icp_data, each file tests ICP
//    with one or more filters.
// 2. Run ICP with the given yaml file. The filters in the yaml
//    file are applied along the way.
// 3. Write the obtained ICP transform to disk, to the same directory,
//    with file extension .cur_trans (for easy future comparisons).
// 4. Load the reference (known as correct) ICP transform from disk,
//    from the same directory, with file extension .ref_trans.
// 5. See if the current and reference transforms are equal.

// To update an existing test or add a new test, simply add/modify
// the desired yaml file, run the tests (they may fail this time), then
// copy the (just written) desired current transform file on top of the
// corresponding reference transform file. Run the tests again. This
// time they will succeed.
//---------------------------

// Find the median coefficient of a matrix
double computeMedianCoefficient(PM::Matrix& matrix) {
  Eigen::Map<PM::Vector> vector(matrix.data(), matrix.size());
  std::sort(vector.data(), vector.data() + vector.size()); // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
  return vector[vector.size() / 2];
}

//NOLINTBEGIN(readability-function-cognitive-complexity)
TEST(icpTest, icpTest) {
  DP ref = DP::load(dataPath + "cloud.00000.vtk");
  DP data = DP::load(dataPath + "cloud.00001.vtk");

  namespace fs = std::filesystem;
  fs::path config_dir(dataPath + "icp_data");
  EXPECT_TRUE(fs::exists(config_dir) && fs::is_directory(config_dir));

  fs::directory_iterator end_iter;
  for (fs::directory_iterator directory(config_dir); directory != end_iter; ++directory) {
    if (!fs::is_regular_file(directory->status())) {
      continue;
    }

    std::cout << "Testing file " << directory->path().string() << "\n";

    // Load config file, and form ICP object
    PM::ICP icp;
    std::string config_file = directory->path().string();
    if (directory->path().extension().string() != ".yaml") {
      continue;
    }
    std::ifstream ifs(config_file.c_str());
    EXPECT_NO_THROW(icp.loadFromYaml(ifs)) << "This error was caused by the test file:" << "\n"
                                           << "   " << config_file;

    // Compute current ICP transform
    const PM::TransformationParameters identityTransform{ PM::Matrix::Identity(4, 4) };
    PM::TransformationParameters curT = icp.registerPoints(data, ref, identityTransform);

    // Write current transform to disk (to easily compare it
    // with reference transform offline)
    fs::path cur_file = directory->path();
    cur_file.replace_extension(".cur_trans");
    std::ofstream otfs(cur_file.c_str());
    otfs.precision(16); // NOLINT(cppcoreguidelines-avoid-magic-numbers, readability-magic-numbers)
    otfs << curT;
    otfs.close();

    // Load reference transform
    fs::path ref_file = directory->path();
    ref_file.replace_extension(".ref_trans");
    PM::TransformationParameters refT = 0 * curT;
    std::ifstream itfs(ref_file.c_str());
    EXPECT_TRUE(itfs.good()) << "Could not find " << ref_file << ". If this is the first time this test is run, "
                             << "create it as a copy of " << cur_file;

    for (int row = 0; row < refT.cols(); row++) {
      for (int col = 0; col < refT.cols(); col++) {
        itfs >> refT(row, col);
      }
    }

    // We need to compare the stored icp transform vs the computed one.
    // Since the icp solution is not unique, they may differ a lot.
    // Yet, the point of icp is
    // curT*data = ref, and refT*data = ref
    // so no matter what, the difference curT*data - refT*data
    // must be small, which is what we will test for.

    // Find the median absolute difference between curT*data and refT*data
    PM::Matrix AbsDiff = (curT * data.features - refT * data.features).array().abs();
    double median_diff = computeMedianCoefficient(AbsDiff);

    // Find the median absolute value of curT*data
    PM::Matrix Data = (curT * data.features).array().abs();
    double median_data = computeMedianCoefficient(Data);

    // Find the relative error
    double rel_err = median_diff / median_data;

    // A relative error of 3% is probably acceptable.
    // FIXME(ynava) Original value of 3% was replaced by 5% due to randomly failing unit test.
    EXPECT_LT(rel_err, 0.05) << "This error was caused by the test file:" << "\n"
                             << "   " << config_file; // NOLINT(cppcoreguidelines-avoid-magic-numbers, readability-magic-numbers)
  }
}
//NOLINTEND(readability-function-cognitive-complexity)

//NOLINTBEGIN(readability-function-cognitive-complexity)
TEST(icpTest, icpSingular) {
  // Here we test point-to-plane ICP where the point clouds underdetermine transformation
  // This situation requires special treatment in the algorithm.

  // Create a 2D grid of points in the XY plane, centered at the origin.
  const Eigen::Index gridWidth{ 10 }; // Number of points along X axis
  const Eigen::Index gridHeight{ 10 }; // Number of points along Y axis
  PM::Matrix gridPoints(4, gridWidth * gridHeight); // Homogeneous coordinates (x, y, z, 1)
  const NumericType spacing = 0.1; // Distance between points
  const NumericType offsetX = -(gridWidth * spacing / 2); // Center grid in X
  const NumericType offsetY = -(gridHeight * spacing / 2); // Center grid in Y

  // Fill the grid with points
  for (Eigen::Index ix = 0; ix < gridWidth; ix++) {
    for (Eigen::Index iy = 0; iy < gridHeight; iy++) {
      // Calculate the index for the column
      const Eigen::Index colIdx{ ix * gridHeight + iy };
      const NumericType xCoordinate = spacing * static_cast<float>(ix) + offsetX;
      const NumericType yCoordinate = spacing * static_cast<float>(iy) + offsetY;
      // Set the point: (x, y, z=0, homogeneous=1)
      gridPoints.col(colIdx) << xCoordinate, yCoordinate, 0, 1;
    }
  }

  DP pts0;
  pts0.features = gridPoints;
  DP pts1;
  gridPoints.row(2).setOnes();
  pts1.features = gridPoints; // pts1 is pts0 shifted by one in z-direction

  PM::ICP icp;
  std::string config_file = dataPath + "default-identity.yaml";
  EXPECT_TRUE(std::filesystem::exists(config_file));

  std::ifstream ifs(config_file.c_str());
  EXPECT_NO_THROW(icp.loadFromYaml(ifs)) << "This error was caused by the test file:" << "\n"
                                         << "   " << config_file;

  // Compute ICP transform
  const PM::TransformationParameters identityTransform{ PM::Matrix::Identity(4, 4) };
  PM::TransformationParameters curT = icp.registerPoints(pts0, pts1, identityTransform);

  PM::Matrix expectedT = PM::Matrix::Identity(4, 4);
  expectedT(2, 3) = 1;
  EXPECT_TRUE(expectedT.isApprox(curT)) << "Expecting pure translation in z-direction of unit distance." << "\n";
}
//NOLINTEND(readability-function-cognitive-complexity)

TEST(icpTest, icpIdentity) {
  // Here we test point-to-plane ICP where we expect the output transform to be
  // the identity. This situation requires special treatment in the algorithm.
  const NumericType epsilon = 0.0001;

  DP pts0 = DP::load(dataPath + "cloud.00000.vtk");
  DP pts1 = DP::load(dataPath + "cloud.00000.vtk");

  PM::ICP icp;
  std::string config_file = dataPath + "default-identity.yaml";
  EXPECT_TRUE(std::filesystem::exists(config_file));

  std::ifstream ifs(config_file.c_str());
  EXPECT_NO_THROW(icp.loadFromYaml(ifs)) << "This error was caused by the test file:" << "\n"
                                         << "   " << config_file;

  // Compute current ICP transform
  const PM::TransformationParameters identityTransform{ PM::Matrix::Identity(4, 4) };
  PM::TransformationParameters curT = icp.registerPoints(pts0, pts1, identityTransform);

  EXPECT_TRUE(curT.isApprox(PM::Matrix::Identity(4, 4), epsilon)) << "Expecting identity transform." << "\n";
}

// Utility classes
class GenericTest : public IcpHelper {

public:
  // Will be called for every tests
  void SetUp() override {
    icp.setDefault();
  }
};

//---------------------------
// Generic tests
//---------------------------

TEST_F(GenericTest, ICP_default) {
  validate3dTransformation();
}