#ifndef __STEREO_SLAM_NODE_HPP__
#define __STEREO_SLAM_NODE_HPP__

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

class StereoSlamNode : public rclcpp::Node
{
public:
    StereoSlamNode(ORB_SLAM3::System* pSLAM, const string &strSettingsFile, const string &strDoRectify, const string &strIsCompressed);

    ~StereoSlamNode();

private:
    using ImageMsg = sensor_msgs::msg::Image;
    using CompressedImageMsg = sensor_msgs::msg::CompressedImage;

    typedef message_filters::sync_policies::ApproximateTime<ImageMsg, ImageMsg> approximate_sync_policy;
    typedef message_filters::sync_policies::ApproximateTime<CompressedImageMsg, CompressedImageMsg> approximate_sync_policy_compressed;

    void GrabStereo(const ImageMsg::SharedPtr msgLeft, const ImageMsg::SharedPtr msgRight);
    void GrabStereoCompressed(const CompressedImageMsg::SharedPtr msgLeft, const CompressedImageMsg::SharedPtr msgRight);

    void ProcessStereo(const cv::Mat &imLeft, const cv::Mat &imRight, const double &t);

    ORB_SLAM3::System* m_SLAM;

    int doRectify_;
    int doEqual_;
    int isCompressed_;
    cv::Mat M1l,M2l,M1r,M2r;

    cv_bridge::CvImageConstPtr cv_ptrLeft;
    cv_bridge::CvImageConstPtr cv_ptrRight;

    std::shared_ptr<message_filters::Subscriber<ImageMsg> > left_sub;
    std::shared_ptr<message_filters::Subscriber<ImageMsg> > right_sub;

    std::shared_ptr<message_filters::Subscriber<CompressedImageMsg> > left_sub_compressed;
    std::shared_ptr<message_filters::Subscriber<CompressedImageMsg> > right_sub_compressed;

    std::shared_ptr<message_filters::Synchronizer<approximate_sync_policy> > syncApproximate;
    std::shared_ptr<message_filters::Synchronizer<approximate_sync_policy_compressed> > syncApproximateCompressed;

    //bool bClahe_;
    //cv::Ptr<cv::CLAHE> clahe_ = cv::createCLAHE(3.0, cv::Size(8, 8));
};

#endif
