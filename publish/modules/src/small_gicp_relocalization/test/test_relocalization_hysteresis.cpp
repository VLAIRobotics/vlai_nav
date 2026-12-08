#include <gtest/gtest.h>

#include <small_gicp_relocalization/relocalization_hysteresis.hpp>

TEST(RelocalizationHysteresis, KeepsLocalizedForTransientFailures)
{
  EXPECT_TRUE(small_gicp_relocalization::localizedFailureKeepsValidity(1, 3, 0.9, 1.0));
  EXPECT_TRUE(small_gicp_relocalization::localizedFailureKeepsValidity(2, 3, 1.0, 1.0));
}

TEST(RelocalizationHysteresis, LosesAfterFailureCountOrTimeout)
{
  EXPECT_FALSE(small_gicp_relocalization::localizedFailureKeepsValidity(3, 3, 0.1, 1.0));
  EXPECT_FALSE(small_gicp_relocalization::localizedFailureKeepsValidity(1, 3, 1.01, 1.0));
}

TEST(RelocalizationHysteresis, ImprovingInitialCandidateGetsABoundedVerificationWindow)
{
  using small_gicp_relocalization::initialSeedMayBeReplaced;
  EXPECT_FALSE(initialSeedMayBeReplaced(1.5,2.0,false,0));
  EXPECT_TRUE(initialSeedMayBeReplaced(2.1,2.0,false,0));
  EXPECT_FALSE(initialSeedMayBeReplaced(2.1,2.0,true,0.2));
  EXPECT_TRUE(initialSeedMayBeReplaced(3.0,2.0,true,1.1));
  EXPECT_TRUE(initialSeedMayBeReplaced(6.0,2.0,true,0.1));
}

TEST(RelocalizationHysteresis, TenFailureAndEightSecondWindow)
{
  using small_gicp_relocalization::localizedFailureKeepsValidity;
  EXPECT_TRUE(localizedFailureKeepsValidity(9,10,7.9,8.0));
  EXPECT_FALSE(localizedFailureKeepsValidity(10,10,5.0,8.0));
  EXPECT_FALSE(localizedFailureKeepsValidity(2,10,8.1,8.0));
}
