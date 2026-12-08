#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>

#include <fast_lio/scan_health.hpp>
#include <fast_lio/recovery_gate.hpp>

using fast_lio::LidarScan;
using fast_lio::LidarScanQueue;
using fast_lio::ScanHealthMonitor;
using fast_lio::ScanOutcome;

namespace
{

/*** Stand-in for PointCloudXYZI::Ptr: the queue only moves the handle around, so a
     shared_ptr<int> is enough to tell one scan from another. ***/
using CloudPtr = std::shared_ptr<int>;
using Queue = LidarScanQueue<CloudPtr>;

LidarScan<CloudPtr> makeScan(int id, double timestamp)
{
    LidarScan<CloudPtr> scan;
    scan.cloud = std::make_shared<int>(id);
    scan.timestamp = timestamp;
    scan.received_at = std::chrono::steady_clock::now();
    return scan;
}

}  // namespace

/*** One bad frame that trips several gates must still count as a single fault,
     otherwise a single dropout latches a hard fault on its own. ***/
TEST(ScanHealthMonitor, SeveralReasonsInOneFrameCountOnce)
{
    ScanHealthMonitor monitor(5);
    const auto decision = monitor.evaluate(
        fast_lio::SCAN_FAULT_LIDAR_GAP | fast_lio::SCAN_FAULT_IMU_GAP |
        fast_lio::SCAN_FAULT_MEASUREMENT_GATE | fast_lio::SCAN_FAULT_EMPTY_SCAN);

    EXPECT_EQ(decision.outcome, ScanOutcome::REJECTED);
    EXPECT_EQ(decision.consecutive_faults, 1);
    EXPECT_FALSE(decision.hard_fault);
    EXPECT_EQ(monitor.consecutive_faults(), 1);
    EXPECT_FALSE(monitor.hard_fault());
}

TEST(ScanHealthMonitor, OnlyTheFifthConsecutiveBadFrameLatches)
{
    ScanHealthMonitor monitor(5);
    for (int frame = 1; frame <= 4; ++frame)
    {
        const auto decision = monitor.evaluate(fast_lio::SCAN_FAULT_MEASUREMENT_GATE);
        EXPECT_EQ(decision.outcome, ScanOutcome::REJECTED) << "frame " << frame;
        EXPECT_EQ(decision.consecutive_faults, frame);
        EXPECT_FALSE(decision.hard_fault) << "latched early on frame " << frame;
    }

    const auto fifth = monitor.evaluate(fast_lio::SCAN_FAULT_MEASUREMENT_GATE);
    EXPECT_EQ(fifth.outcome, ScanOutcome::REJECTED);
    EXPECT_EQ(fifth.consecutive_faults, 5);
    EXPECT_TRUE(fifth.hard_fault);
    EXPECT_TRUE(monitor.hard_fault());
}

TEST(ScanHealthMonitor, GoodFrameClearsTheConsecutiveCounter)
{
    ScanHealthMonitor monitor(5);
    monitor.evaluate(fast_lio::SCAN_FAULT_LIDAR_GAP);
    monitor.evaluate(fast_lio::SCAN_FAULT_LIDAR_GAP);
    ASSERT_EQ(monitor.consecutive_faults(), 2);

    const auto good = monitor.evaluate(fast_lio::SCAN_FAULT_NONE);
    EXPECT_EQ(good.outcome, ScanOutcome::ACCEPTED);
    EXPECT_TRUE(good.healthy());
    EXPECT_TRUE(good.may_update_map());
    EXPECT_EQ(monitor.consecutive_faults(), 0);

    /*** The count restarts from one, so four more bad frames are needed again. ***/
    for (int frame = 1; frame <= 4; ++frame)
    {
        EXPECT_FALSE(monitor.evaluate(fast_lio::SCAN_FAULT_LIDAR_GAP).hard_fault)
            << "frame " << frame;
    }
    EXPECT_TRUE(monitor.evaluate(fast_lio::SCAN_FAULT_LIDAR_GAP).hard_fault);
}

/*** A rejected frame is the degraded path: report unhealthy and keep the scan out of
     the map, while the caller still publishes the propagated odometry. ***/
TEST(ScanHealthMonitor, QueueDropAloneKeepsTheCurrentCompleteScanAccepted)
{
    ScanHealthMonitor monitor(5);
    const auto decision = monitor.evaluate(fast_lio::SCAN_FAULT_LIDAR_QUEUE_DROP);

    EXPECT_EQ(decision.reasons, fast_lio::SCAN_FAULT_LIDAR_QUEUE_DROP);
    EXPECT_EQ(decision.outcome, ScanOutcome::ACCEPTED);
    EXPECT_TRUE(decision.healthy());
    EXPECT_TRUE(decision.may_update_map());
    EXPECT_FALSE(decision.hard_fault);
    EXPECT_EQ(decision.consecutive_faults, 0);
}

TEST(ScanHealthMonitor, MeasuredLidarGapAboveHalfSecondStillRejects)
{
    constexpr double threshold = 0.50;
    EXPECT_FALSE(fast_lio::lidar_gap_exceeds_threshold(threshold, threshold));
    EXPECT_TRUE(fast_lio::lidar_gap_exceeds_threshold(
        std::nextafter(threshold, 1.0), threshold));

    ScanHealthMonitor monitor(5);
    const auto decision = monitor.evaluate(
        fast_lio::SCAN_FAULT_LIDAR_GAP | fast_lio::SCAN_FAULT_LIDAR_QUEUE_DROP);
    EXPECT_EQ(decision.outcome, ScanOutcome::REJECTED);
    EXPECT_FALSE(decision.may_update_map());
}

TEST(ScanHealthMonitor, RejectedFrameIsUnhealthyAndMayNotUpdateTheMap)
{
    ScanHealthMonitor monitor(5);
    const auto rejected = monitor.evaluate(fast_lio::SCAN_FAULT_EMPTY_SCAN);
    EXPECT_FALSE(rejected.healthy());
    EXPECT_FALSE(rejected.may_update_map());

    const auto accepted = monitor.evaluate(fast_lio::SCAN_FAULT_NONE);
    EXPECT_TRUE(accepted.healthy());
    EXPECT_TRUE(accepted.may_update_map());
}

TEST(ScanHealthMonitor, TimeRegressionAndNonFiniteStateAreFatal)
{
    ScanHealthMonitor regression(5);
    const auto fatal = regression.evaluate(fast_lio::SCAN_FAULT_TIME_REGRESSION);
    EXPECT_EQ(fatal.outcome, ScanOutcome::FATAL);
    EXPECT_TRUE(fatal.hard_fault);
    EXPECT_FALSE(fatal.may_update_map());
    /*** Fatal on the first frame: it is never counted away. ***/
    EXPECT_EQ(fatal.consecutive_faults, 1);

    ScanHealthMonitor non_finite(5);
    EXPECT_EQ(
        non_finite.evaluate(
            fast_lio::SCAN_FAULT_MEASUREMENT_GATE | fast_lio::SCAN_FAULT_NON_FINITE_STATE)
            .outcome,
        ScanOutcome::FATAL);
}

TEST(ScanHealthMonitor, ResetClearsTheLatch)
{
    ScanHealthMonitor monitor(2);
    monitor.evaluate(fast_lio::SCAN_FAULT_LIDAR_GAP);
    monitor.evaluate(fast_lio::SCAN_FAULT_LIDAR_GAP);
    ASSERT_TRUE(monitor.hard_fault());

    monitor.reset();
    EXPECT_FALSE(monitor.hard_fault());
    EXPECT_EQ(monitor.consecutive_faults(), 0);
}

TEST(ScanFaultReasonText, ListsEveryRaisedReason)
{
    EXPECT_EQ(fast_lio::scan_fault_reason_text(fast_lio::SCAN_FAULT_NONE), "none");
    EXPECT_EQ(
        fast_lio::scan_fault_reason_text(
            fast_lio::SCAN_FAULT_LIDAR_GAP | fast_lio::SCAN_FAULT_IMU_GAP),
        "lidar gap, imu gap");
    EXPECT_EQ(
        fast_lio::scan_fault_reason_text(fast_lio::SCAN_FAULT_LIDAR_QUEUE_DROP),
        "lidar queue drop");
}

/*** The core of P1-1: the scan handed to the filter lives in the pending slot, so an
     overflowing callback can only drop scans nobody has claimed. ***/
TEST(LidarScanQueue, PendingScanSurvivesOverflow)
{
    Queue queue(3);
    queue.push(makeScan(1, 100.0));
    ASSERT_TRUE(queue.claim());
    ASSERT_TRUE(queue.has_pending());

    const auto claimed_at = queue.pending().received_at;
    EXPECT_EQ(*queue.pending().cloud, 1);

    /*** Overflow the queue several times over while scan 1 waits for IMU. ***/
    std::size_t dropped = 0;
    for (int id = 2; id <= 9; ++id)
    {
        dropped += queue.push(makeScan(id, 100.0 + id));
    }
    EXPECT_GT(dropped, 0u);

    EXPECT_TRUE(queue.has_pending());
    EXPECT_EQ(*queue.pending().cloud, 1);
    EXPECT_DOUBLE_EQ(queue.pending().timestamp, 100.0);
    /*** The pending scan keeps its own arrival time; it must not inherit a newer
         scan's, or the backlog measurement reports the wrong frame. ***/
    EXPECT_EQ(queue.pending().received_at, claimed_at);
    EXPECT_LE(queue.size(), queue.capacity());
}

TEST(LidarScanQueue, PushReportsDroppedScansOnlyWhenOverCapacity)
{
    Queue queue(2);
    EXPECT_EQ(queue.push(makeScan(1, 1.0)), 0u);
    EXPECT_EQ(queue.push(makeScan(2, 2.0)), 0u);
    EXPECT_EQ(queue.push(makeScan(3, 3.0)), 1u);
    EXPECT_EQ(queue.size(), 2u);

    /*** The oldest unclaimed scan is the one that goes. ***/
    ASSERT_TRUE(queue.claim());
    EXPECT_EQ(*queue.pending().cloud, 2);
}

TEST(LidarScanQueue, ClaimIsSingleSlotAndReleaseFreesIt)
{
    Queue queue(3);
    EXPECT_FALSE(queue.claim()) << "nothing to claim from an empty queue";

    queue.push(makeScan(1, 1.0));
    queue.push(makeScan(2, 2.0));
    ASSERT_TRUE(queue.claim());
    EXPECT_FALSE(queue.claim()) << "a second claim must not overwrite the pending scan";
    EXPECT_EQ(queue.size(), 1u);

    queue.release_pending();
    EXPECT_FALSE(queue.has_pending());
    ASSERT_TRUE(queue.claim());
    EXPECT_EQ(*queue.pending().cloud, 2);
}

/*** Timestamp regression clears everything, including the claimed scan: it belongs to
     the old time axis. ***/
TEST(LidarScanQueue, ClearDropsPendingAndQueuedScans)
{
    Queue queue(3);
    queue.push(makeScan(1, 1.0));
    queue.push(makeScan(2, 2.0));
    ASSERT_TRUE(queue.claim());

    queue.clear();
    EXPECT_FALSE(queue.has_pending());
    EXPECT_TRUE(queue.empty());
    EXPECT_FALSE(queue.claim());
}

TEST(LidarScanQueue, CapacityIsAtLeastOne)
{
    Queue queue(0);
    EXPECT_EQ(queue.capacity(), 1u);
    EXPECT_EQ(queue.push(makeScan(1, 1.0)), 0u);
    EXPECT_EQ(queue.push(makeScan(2, 2.0)), 1u);
    ASSERT_TRUE(queue.claim());
    EXPECT_EQ(*queue.pending().cloud, 2);
}


TEST(RecoveryGate, RequiresFiveGoodFramesAndHalfSecond)
{
    using Clock = fast_lio::RecoveryGate::Clock;
    fast_lio::RecoveryGate gate;
    const auto start = Clock::time_point{};
    gate.start();
    for (int frame = 0; frame < 5; ++frame) {
        const auto result = gate.observe(true, 0.05, 0.02, start + std::chrono::milliseconds(100 * frame));
        EXPECT_EQ(result, fast_lio::RecoveryGate::Result::WAITING);
    }
    EXPECT_EQ(gate.observe(true, 0.05, 0.02, start + std::chrono::milliseconds(500)),
        fast_lio::RecoveryGate::Result::READY);
    EXPECT_FALSE(gate.active());
}

TEST(RecoveryGate, InvalidFrameRestartsConsecutiveStabilityWindow)
{
    using Clock = fast_lio::RecoveryGate::Clock;
    fast_lio::RecoveryGate gate;
    const auto start = Clock::time_point{};
    gate.start();
    gate.observe(true, 0.01, 0.01, start);
    gate.observe(true, 0.01, 0.01, start + std::chrono::milliseconds(100));
    EXPECT_EQ(gate.observe(false, 0.0, 0.0, start + std::chrono::milliseconds(200)),
        fast_lio::RecoveryGate::Result::WAITING);
    EXPECT_EQ(gate.consecutive_frames(), 0u);
    EXPECT_EQ(gate.observe(true, 0.01, 0.01, start + std::chrono::milliseconds(300)),
        fast_lio::RecoveryGate::Result::WAITING);
}

TEST(RecoveryGate, PoseOutsideTrustedWindowRequiresRelocalization)
{
    fast_lio::RecoveryGate gate;
    gate.start();
    EXPECT_EQ(gate.observe(true, 0.11, 0.0),
        fast_lio::RecoveryGate::Result::RELOCALIZATION_REQUIRED);
    EXPECT_EQ(gate.observe(true, 0.0, 0.0),
        fast_lio::RecoveryGate::Result::RELOCALIZATION_REQUIRED);
}

TEST(RecoveryMotion, NormalShortTurnDoesNotBecomeAnOdometryJump)
{
    const Eigen::Vector3d velocity(0.2,0,0), gyro(0,0,0.3);
    const Eigen::Vector3d displacement(0.1,0,0);
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(0.15,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const auto errors = fast_lio::recoveryPoseErrors(displacement,rotation,velocity,gyro,0.5);
    EXPECT_NEAR(errors.translation,0,1e-9);
    EXPECT_NEAR(errors.rotation,0,1e-9);
    const auto wrong_turn = fast_lio::recoveryPoseErrors(displacement,
      Eigen::AngleAxisd(-0.15,Eigen::Vector3d::UnitZ()).toRotationMatrix(),velocity,gyro,0.5);
    EXPECT_GT(wrong_turn.rotation,0.05);
    const auto jump = fast_lio::recoveryPoseErrors(Eigen::Vector3d(0.5,0,0),rotation,velocity,gyro,0.5);
    EXPECT_GT(jump.translation,0.1);
    const auto long_gap = fast_lio::recoveryPoseErrors(Eigen::Vector3d(0.6,0,0),rotation,velocity,gyro,3.0);
    EXPECT_GT(long_gap.translation,0.1);
}
