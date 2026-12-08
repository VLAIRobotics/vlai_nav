#include <gtest/gtest.h>
#include "comm/pub_handler.h"

namespace livox_ros {
struct PubHandlerTestAccess {
  static void elapsed(PubHandler & handler, int milliseconds) {
    handler.last_pub_time_ = PubHandler::TimePoint::clock::now() -
      std::chrono::milliseconds(milliseconds);
  }
  static void packet(PubHandler & handler, uint64_t timestamp, uint32_t count = 96) {
    auto & lidar = handler.lidar_process_handlers_[1];
    if (!lidar) lidar = std::make_unique<LidarPubHandler>();
    RawPacket packet{};
    packet.lidar_type = kLivoxLidarType;
    packet.extrinsic_enable = true;
    packet.data_type = kLivoxLidarCartesianCoordinateHighData;
    packet.line_num = 4;
    packet.time_stamp = timestamp;
    packet.point_num = count;
    packet.point_interval = 10000;
    packet.source_age_valid = true;
    packet.raw_data.resize(sizeof(LivoxLidarCartesianHighRawPoint) * count);
    lidar->PointCloudProcess(packet);
  }
  static void tick(PubHandler & handler) {handler.CheckTimer(1);}
};

TEST(PublishTiming, StalledWorkerDoesNotPublishPartialOrCatchUpScans) {
  PubHandler handler;
  int frames = 0;
  handler.SetPointCloudsCallback([&](PointFrame * frame, void *) {
    ASSERT_EQ(frame->lidar_num, 1);
    EXPECT_GE(frame->lidar_point[0].points_num, 96U);
    ++frames;
  }, nullptr);
  PubHandlerTestAccess::elapsed(handler, 500);
  PubHandlerTestAccess::packet(handler, 1000000000);
  PubHandlerTestAccess::tick(handler);
  EXPECT_EQ(frames, 0);
  PubHandlerTestAccess::packet(handler, 1100000000);
  PubHandlerTestAccess::tick(handler);
  EXPECT_EQ(frames, 1);
  PubHandlerTestAccess::packet(handler, 1200000000);
  PubHandlerTestAccess::tick(handler);
  EXPECT_EQ(frames, 1);
  PubHandlerTestAccess::elapsed(handler, 100);
  PubHandlerTestAccess::tick(handler);
  EXPECT_EQ(frames, 1);
  PubHandlerTestAccess::packet(handler, 1300000000);
  PubHandlerTestAccess::tick(handler);
  EXPECT_EQ(frames, 2);
}

TEST(PublishTiming, ExitWakesAnIdleWorkerAndCanBeRepeated) {
  PubHandler handler;
  handler.SetPointCloudConfig(10.0);
  const auto start = std::chrono::steady_clock::now();
  handler.Uninit();
  handler.Uninit();
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
}
}  // namespace livox_ros
