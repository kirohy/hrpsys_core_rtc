#include "../Posture.h"
#include <gtest/gtest.h>
#include <limits>

class StateHolderPostureTest : public testing::Test {
  protected:
    RTC::TimedDoubleSeq posture{}, q{};
    RTC::TimedPoint3D pos{}, zmp{};
    RTC::TimedOrientation3D rpy{};

    void SetUp() override {
        q.data.length(2);
        q.data[0] = q.data[1] = 0;
        posture.data.length(11);
        for (unsigned i = 0; i < 11; ++i) posture.data[i] = i + 1;
    }

    bool apply(bool busy = false) { return state_holder::applyPosture(posture, 2, busy, q, pos, rpy, zmp); }
};

TEST_F(StateHolderPostureTest, UpdatesAllFieldsTogether) {
    ASSERT_TRUE(apply());
    EXPECT_EQ(1, q.data[0]);
    EXPECT_EQ(2, q.data[1]);
    EXPECT_EQ(3, pos.data.x);
    EXPECT_EQ(4, pos.data.y);
    EXPECT_EQ(5, pos.data.z);
    EXPECT_EQ(6, rpy.data.r);
    EXPECT_EQ(7, rpy.data.p);
    EXPECT_EQ(8, rpy.data.y);
    EXPECT_EQ(9, zmp.data.x);
    EXPECT_EQ(10, zmp.data.y);
    EXPECT_EQ(11, zmp.data.z);
}

TEST_F(StateHolderPostureTest, RejectsConflictAndInvalidDataWithoutPartialUpdates) {
    EXPECT_FALSE(apply(true));
    posture.data[10] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(apply());
    posture.data[10] = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(apply());
    posture.data[10] = 11;
    posture.data.length(12);
    EXPECT_FALSE(apply());
    posture.data.length(10);
    EXPECT_FALSE(apply());
    EXPECT_EQ(0, q.data[0]);
    EXPECT_EQ(0, pos.data.x);
    EXPECT_EQ(0, rpy.data.r);
    EXPECT_EQ(0, zmp.data.x);
}

TEST_F(StateHolderPostureTest, RequiresInitializedModelSizedReference) {
    q.data.length(0);
    EXPECT_FALSE(apply());
    q.data.length(3);
    EXPECT_FALSE(apply());
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
