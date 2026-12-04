#include "stereo-inertial-node.hpp"

#include <opencv2/core/core.hpp>

using std::placeholders::_1;

StereoInertialNode::StereoInertialNode(ORB_SLAM3::System *SLAM, const string &strSettingsFile, const string &strDoRectify, const string &strIsCompressed) :
    Node("ORB_SLAM3_ROS2"),
    SLAM_(SLAM)
{
    //stringstream ss_rec(strDoRectify);
    //ss_rec >> boolalpha >> doRectify_;

    //stringstream ss_eq(strDoEqual);
    //ss_eq >> boolalpha >> doEqual_;

    doRectify_ = std::stoi(strDoRectify);
    //doEqual_ = std::stoi(strDoEqual);
    const bool isCompressed = std::stoi(strIsCompressed);

    //bClahe_ = doEqual_;
    std::cout << "Rectify: " << doRectify_ << std::endl;
    //std::cout << "Equal: " << doEqual_ << std::endl;

    if (doRectify_)
    {
        // Load settings related to stereo calibration
        cv::FileStorage fsSettings(strSettingsFile, cv::FileStorage::READ);
        if (!fsSettings.isOpened())
        {
            cerr << "ERROR: Wrong path to settings" << endl;
            assert(0);
        }

        cv::Mat K_l, K_r, P_l, P_r, R_l, R_r, D_l, D_r;
        fsSettings["LEFT.K"] >> K_l;
        fsSettings["RIGHT.K"] >> K_r;

        fsSettings["LEFT.P"] >> P_l;
        fsSettings["RIGHT.P"] >> P_r;

        fsSettings["LEFT.R"] >> R_l;
        fsSettings["RIGHT.R"] >> R_r;

        fsSettings["LEFT.D"] >> D_l;
        fsSettings["RIGHT.D"] >> D_r;

        int rows_l = fsSettings["LEFT.height"];
        int cols_l = fsSettings["LEFT.width"];
        int rows_r = fsSettings["RIGHT.height"];
        int cols_r = fsSettings["RIGHT.width"];

        if (K_l.empty() || K_r.empty() || P_l.empty() || P_r.empty() || R_l.empty() || R_r.empty() || D_l.empty() || D_r.empty() ||
            rows_l == 0 || rows_r == 0 || cols_l == 0 || cols_r == 0)
        {
            cerr << "ERROR: Calibration parameters to rectify stereo are missing!" << endl;
            assert(0);
        }

        cv::initUndistortRectifyMap(K_l, D_l, R_l, P_l.rowRange(0, 3).colRange(0, 3), cv::Size(cols_l, rows_l), CV_32F, M1l_, M2l_);
        cv::initUndistortRectifyMap(K_r, D_r, R_r, P_r.rowRange(0, 3).colRange(0, 3), cv::Size(cols_r, rows_r), CV_32F, M1r_, M2r_);
    }

    if(isCompressed)
    {
        subImgLeftCompressed_ = this->create_subscription<CompressedImageMsg>("/camera_left/image_color/compressed", 100, std::bind(&StereoInertialNode::GrabImageLeftCompressed, this, _1));
        subImgRightCompressed_ = this->create_subscription<CompressedImageMsg>("/camera_right/image_color/compressed", 100, std::bind(&StereoInertialNode::GrabImageRightCompressed, this, _1));
    }
    else
    {
        subImgLeft_ = this->create_subscription<ImageMsg>("/camera_left/image_color", 100, std::bind(&StereoInertialNode::GrabImageLeft, this, _1));
        subImgRight_ = this->create_subscription<ImageMsg>("/camera_right/image_color", 100, std::bind(&StereoInertialNode::GrabImageRight, this, _1));
    }

    subImu_ = this->create_subscription<ImuMsg>("/imu/data", 1000, std::bind(&StereoInertialNode::GrabImu, this, _1));

    syncThread_ = new std::thread(&StereoInertialNode::SyncWithImu, this);
}

StereoInertialNode::~StereoInertialNode()
{
    // Delete sync thread
    syncThread_->join();
    delete syncThread_;

    // Stop all threads
    SLAM_->Shutdown();

    SLAM_->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
    SLAM_->SaveTrajectoryTUM("CameraTrajectory.txt");
    SLAM_->SaveMapPoints("MapPoints.txt");

    SLAM_->OutputValidationParams(nLeftCounter_, nRightCounter_);
    SLAM_->OutputEvaluationParams();
}

void StereoInertialNode::GrabImu(const ImuMsg::SharedPtr msg)
{
    bufMutex_.lock();
    imuBuf_.push(msg);
    bufMutex_.unlock();
}

void StereoInertialNode::GrabImageLeft(const ImageMsg::SharedPtr msgLeft)
{
    bufMutexLeft_.lock();

    imgLeftBuf_.push(msgLeft);
    nLeftCounter_++;

    if (imgLeftBuf_.size() > 5)
        imgLeftBuf_.pop();

    bufMutexLeft_.unlock();
}

void StereoInertialNode::GrabImageRight(const ImageMsg::SharedPtr msgRight)
{
    bufMutexRight_.lock();

    imgRightBuf_.push(msgRight);
    nRightCounter_++;

    if (imgRightBuf_.size() > 5)
        imgRightBuf_.pop();

    bufMutexRight_.unlock();
}

void StereoInertialNode::GrabImageLeftCompressed(const CompressedImageMsg::SharedPtr msgLeft)
{
    try
    {
        // decode (jpeg/png) -> bgr8 Image, header (stamp) is preserved
        GrabImageLeft(cv_bridge::toCvCopy(*msgLeft, "bgr8")->toImageMsg());
    }
    catch (cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "decode failed (%s), %s", msgLeft->format.c_str(), e.what());
    }
}

void StereoInertialNode::GrabImageRightCompressed(const CompressedImageMsg::SharedPtr msgRight)
{
    try
    {
        GrabImageRight(cv_bridge::toCvCopy(*msgRight, "bgr8")->toImageMsg());
    }
    catch (cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "decode failed (%s), %s", msgRight->format.c_str(), e.what());
    }
}

cv::Mat StereoInertialNode::GetImage(const ImageMsg::SharedPtr msg)
{
    // Copy the ros image message to cv::Mat with bgr encoding
    // this enables the custom channel weighting before converting to grayscale -> Tracking.cc
    // cv_bridge handles the ROS bayer_rggb8 (BayerBG in OpenCV) conversion to mono8, bgr8 or rgb8
    // mono8 provides only one grayscale channel, others 3 channel
    cv_bridge::CvImageConstPtr cv_ptr;

    try
    {
        cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    }

    if (cv_ptr->image.type() == CV_8UC1 || cv_ptr->image.type() == CV_8UC3)
    {
        return cv_ptr->image.clone();
    }
    else
    {
        std::cerr << "Error image type" << std::endl;
        return cv_ptr->image.clone();
    }
}

void StereoInertialNode::SyncWithImu()
{
    const double maxTimeDiff = 0.01;

    while (rclcpp::ok())
    {

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        
        cv::Mat imLeft, imRight;
        double tImLeft = 0, tImRight = 0;
        if (!imgLeftBuf_.empty() && !imgRightBuf_.empty() && !imuBuf_.empty())
        {
            tImLeft = Utility::StampToSec(imgLeftBuf_.front()->header.stamp);
            tImRight = Utility::StampToSec(imgRightBuf_.front()->header.stamp);

            bufMutexRight_.lock();
            while ((tImLeft - tImRight) > maxTimeDiff && imgRightBuf_.size() > 1)
            {
                imgRightBuf_.pop();
                tImRight = Utility::StampToSec(imgRightBuf_.front()->header.stamp);
            }
            bufMutexRight_.unlock();

            bufMutexLeft_.lock();
            while ((tImRight - tImLeft) > maxTimeDiff && imgLeftBuf_.size() > 1)
            {
                imgLeftBuf_.pop();
                tImLeft = Utility::StampToSec(imgLeftBuf_.front()->header.stamp);
            }
            bufMutexLeft_.unlock();

            if ((tImLeft - tImRight) > maxTimeDiff || (tImRight - tImLeft) > maxTimeDiff)
            {
                std::cout << "big time difference: " << (tImLeft - tImRight) * 1000.0 << " ms" << std::endl;
                continue;
            }
            if (tImLeft > Utility::StampToSec(imuBuf_.back()->header.stamp))
                continue;

            bufMutexLeft_.lock();
            imLeft = GetImage(imgLeftBuf_.front());
            imgLeftBuf_.pop();
            bufMutexLeft_.unlock();

            bufMutexRight_.lock();
            imRight = GetImage(imgRightBuf_.front());
            imgRightBuf_.pop();
            bufMutexRight_.unlock();

            if (imLeft.empty() || imRight.empty())
                continue;

            vector<ORB_SLAM3::IMU::Point> vImuMeas;
            bufMutex_.lock();
            if (!imuBuf_.empty())
            {
                // Load imu measurements from buffer
                vImuMeas.clear();
                while (!imuBuf_.empty() && Utility::StampToSec(imuBuf_.front()->header.stamp) <= tImLeft)
                {
                    double t = Utility::StampToSec(imuBuf_.front()->header.stamp);
                    cv::Point3f acc(imuBuf_.front()->linear_acceleration.x, imuBuf_.front()->linear_acceleration.y, imuBuf_.front()->linear_acceleration.z);
                    cv::Point3f gyr(imuBuf_.front()->angular_velocity.x, imuBuf_.front()->angular_velocity.y, imuBuf_.front()->angular_velocity.z);
                    vImuMeas.push_back(ORB_SLAM3::IMU::Point(acc, gyr, t));
                    imuBuf_.pop();
                }
            }
            bufMutex_.unlock();

            // set equalization parameter to true to perform CLAHE (old)
            // if (bClahe_)
            // {
            //     clahe_->apply(imLeft, imLeft);
            //     clahe_->apply(imRight, imRight);
            // }

            if (doRectify_)
            {
                cv::remap(imLeft, imLeft, M1l_, M2l_, cv::INTER_LINEAR);
                cv::remap(imRight, imRight, M1r_, M2r_, cv::INTER_LINEAR);
            }

            SLAM_->TrackStereo(imLeft, imRight, tImLeft, vImuMeas);

            // states definition from enum in Tracking.h
            static const char* states[] = {"NO_IMAGES_YET", "NOT_INITIALIZED", "OK", "RECENTLY_LOST", "LOST", "OK_KLT"};
            int state = SLAM_->GetTrackingState();
            const char* name = (state >= 0 && state <= 5) ? states[state] : "SYSTEM_NOT_READY";

            RCLCPP_INFO(this->get_logger(), "frame %.3f processed, state: %s",
                        tImLeft, name);
        }
    }
}
