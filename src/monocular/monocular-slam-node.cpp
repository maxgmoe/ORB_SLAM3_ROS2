#include "monocular-slam-node.hpp"

#include<opencv2/core/core.hpp>

using std::placeholders::_1;

MonocularSlamNode::MonocularSlamNode(ORB_SLAM3::System* pSLAM, const std::string &strIsCompressed)
:   Node("ORB_SLAM3_ROS2")
{
    m_SLAM = pSLAM;

    const bool isCompressed_ = std::stoi(strIsCompressed);
    
    // std::cout << "slam changed" << std::endl;

    if(isCompressed_) {
        m_image_subscriber_compressed = this->create_subscription<CompressedImageMsg>(
            "camera/compressed",
            10,
            std::bind(&MonocularSlamNode::GrabImageCompressed, this, std::placeholders::_1));
    } else {
        m_image_subscriber = this->create_subscription<ImageMsg>(
            "camera",
            10,
            std::bind(&MonocularSlamNode::GrabImage, this, std::placeholders::_1));
    }

    std::cout << "slam changed" << std::endl;
}

MonocularSlamNode::~MonocularSlamNode()
{
    // Stop all threads
    m_SLAM->Shutdown();

    // Save camera trajectory
    m_SLAM->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
}

void MonocularSlamNode::GrabImage(const ImageMsg::SharedPtr msg)
{
    // Copy the ros image message to cv::Mat.
    try
    {
        m_cvImPtr = cv_bridge::toCvCopy(msg);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    std::cout<<"one frame has been sent"<<std::endl;
    m_SLAM->TrackMonocular(m_cvImPtr->image, Utility::StampToSec(msg->header.stamp));
}

void MonocularSlamNode::GrabImageCompressed(const CompressedImageMsg::SharedPtr msg)
{
    // Copy the ros image message to cv::Mat.
    try
    {
        m_cvImPtr = cv_bridge::toCvCopy(msg, "bgr8");
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    std::cout<<"one frame has been sent"<<std::endl;
    m_SLAM->TrackMonocular(m_cvImPtr->image, Utility::StampToSec(msg->header.stamp));
}