#ifndef __RGBD_SLAM_NODE_HPP__
#define __RGBD_SLAM_NODE_HPP__

#include <iostream>
#include <algorithm>
#include <fstream>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

#include "message_filters/subscriber.h"
#include "message_filters/synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"

#include <cv_bridge/cv_bridge.hpp>

#include "System.h"
#include "Frame.h"
#include "Map.h"
#include "Tracking.h"

#include "utility.hpp"

class RgbdSlamNode : public rclcpp::Node
{
public:
    RgbdSlamNode(ORB_SLAM3::System* pSLAM, const std::string &strIsCompressed);

    ~RgbdSlamNode();

private:
    using ImageMsg = sensor_msgs::msg::Image;
    using CompressedImageMsg = sensor_msgs::msg::CompressedImage;

    typedef message_filters::sync_policies::ApproximateTime<ImageMsg, ImageMsg> approximate_sync_policy;
    typedef message_filters::sync_policies::ApproximateTime<CompressedImageMsg, CompressedImageMsg> approximate_sync_policy_compressed;

    void GrabRGBD(const ImageMsg::SharedPtr msgRGB, const ImageMsg::SharedPtr msgD);
    void GrabRGBDCompressed(const CompressedImageMsg::SharedPtr msgRGB, const CompressedImageMsg::SharedPtr msgD);

    ORB_SLAM3::System* m_SLAM;

    cv_bridge::CvImageConstPtr cv_ptrRGB;
    cv_bridge::CvImageConstPtr cv_ptrD;

    std::shared_ptr<message_filters::Subscriber<ImageMsg> > rgb_sub;
    std::shared_ptr<message_filters::Subscriber<ImageMsg> > depth_sub;

    std::shared_ptr<message_filters::Subscriber<CompressedImageMsg> > rgb_sub_compressed;
    std::shared_ptr<message_filters::Subscriber<CompressedImageMsg> > depth_sub_compressed;

    std::shared_ptr<message_filters::Synchronizer<approximate_sync_policy> > syncApproximate;
    std::shared_ptr<message_filters::Synchronizer<approximate_sync_policy_compressed> > syncApproximateCompressed;
};

#endif
