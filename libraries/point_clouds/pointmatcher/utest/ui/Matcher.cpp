#include "../utest.h"

using namespace std;
using namespace PointMatcherSupport;

//---------------------------
// Matcher modules
//---------------------------

// Utility classes
class MatcherTest : public IcpHelper {

public:
  std::shared_ptr<PM::Matcher> testedMatcher;

  // Will be called for every tests
  void SetUp() override

  {
    icp.setDefault();
    // Uncomment for consol outputs
    //setLogger(PM::get().LoggerRegistrar.create("FileLogger"));
  }

  void addFilter(const string& name, const PM::Parameters& params) {
    testedMatcher = PM::get().MatcherRegistrar.create(name, params);
    icp.matcher = testedMatcher;
  }
};

TEST_F(MatcherTest, MirrorMatcher) {
  // Generate test data.
  const PM::StaticCoordVector translation{ PM::StaticCoordVector::Zero() };
  const PM::Quaternion orientation{ PM::Quaternion::Identity() };
  const PM::DataPoints::Index numberOfPoints{ 10000 };
  const PM::ScalarType radius{ 10 };
  const PM::DataPoints pointCloud{ PM::PointCloudGenerator::generateUniformlySampledSphere(
    radius, numberOfPoints, translation, orientation) };

  // Init matcher.
  auto matcher = PM::get().MatcherRegistrar.create("MirrorMatcher", PM::Parameters());
  matcher->init(pointCloud);

  // Find matches.
  const auto matches(matcher->findClosests(pointCloud));

  // Validate matches.
  bool areMatchesPerfect{ true };
  for (PM::DataPoints::Index i = 0; i < numberOfPoints; ++i) {
    if ((matches.dists(0, i) != 0) || (matches.ids(0, i) != i)) {
      areMatchesPerfect = false;
      break;
    }
  }
  ASSERT_TRUE(areMatchesPerfect);
}

TEST_F(MatcherTest, KDTreeMatcher) {
  // NOLINTBEGIN
  vector<unsigned> numberOfNeighbors = { 1, 2, 3 };
  vector<double> epsilons = { 0.0, 0.2 };
  vector<double> maxDistances = { 1.0, 0.5 };
  // NOLINTEND

  for (const unsigned int kNeighbors : numberOfNeighbors) {
    for (const double epsilon : epsilons) {
      for (const double maxDistance : maxDistances) {
        params = PM::Parameters();
        params["knn"] = toParam(kNeighbors); // remove end parenthesis for bug
        params["epsilon"] = toParam(epsilon);
        params["maxDist"] = toParam(maxDistance);
        addFilter("KDTreeMatcher", params);
        validate3dTransformation();
      }
    }
  }
}