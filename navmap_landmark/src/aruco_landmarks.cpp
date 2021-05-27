/*****************************
 Copyright 2011 Rafael Muñoz Salinas. All rights reserved.

 Redistribution and use in source and binary forms, with or without modification, are
 permitted provided that the following conditions are met:

 1. Redistributions of source code must retain the above copyright notice, this list of
 conditions and the following disclaimer.

 2. Redistributions in binary form must reproduce the above copyright notice, this list
 of conditions and the following disclaimer in the documentation and/or other materials
 provided with the distribution.

 THIS SOFTWARE IS PROVIDED BY Rafael Muñoz Salinas ''AS IS'' AND ANY EXPRESS OR IMPLIED
 WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
 FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL Rafael Muñoz Salinas OR
 CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
 ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

 The views and conclusions contained in the software and documentation are those of the
 authors and should not be interpreted as representing official policies, either expressed
 or implied, of Rafael Muñoz Salinas.
 ********************************/
// MODIFIED VERSION OF SIMPLE_SINGLE.CPP FROM ARUCO_ROS 
// DEVELOPED BY APL
/**
 * @file aruco_detect.cpp
 * @author Adam Polevoy
 * @date June 2012
 * @version 0.1
 * @brief ROS version of the example named "simple" in the ArUco software package (modified by APL).
 */

#include <iostream>
#include <aruco/aruco.h>
#include <aruco/cvdrawingutils.h>

#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <aruco_ros/aruco_ros_utils.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/PoseArray.h>

#include <dynamic_reconfigure/server.h>
#include <aruco_ros/ArucoThresholdConfig.h>

#include <rtabmap_ros/RGBDSemanticDetection.h>
#include <rtabmap_ros/Landmark.h>
#include <rtabmap_ros/Landmarks.h>
#include <rtabmap_ros/LandmarksInsert.h>

class ArucoLandmarks
{
private:

  cv::Mat inImage;  // Input image
  cv::Mat outImage; // Output image

  aruco::CameraParameters camParam; // Camera parameters
  aruco::MarkerDetector mDetector;  // Marker detector

  tf::TransformListener _tfListener;  // TF listener
  tf::StampedTransform rightToLeft;   // TF transform

  bool useRectifiedImages;  // Use rectified images
  bool cam_info_received;   // Camera info received

  std::vector<aruco::Marker> markers; // Detected markers

  ros::Subscriber cam_info_sub; // Camera Info

  image_transport::Publisher image_pub;     // Publishes image with markers 
  image_transport::Publisher out_image_pub; // Publishes image with mask
  image_transport::Publisher debug_pub;     // Publishes debug image
  // image_transport::ImageTransport it;       // Image transporter
  image_transport::Subscriber image_sub;    // Image subscriber

  ros::Publisher pose_pub;  // Positions of markers
  ros::Publisher marker_pub;    // rviz visualization markers
  ros::Publisher pixel_pub;     // Pixel location of markers

  std::string marker_frame;     // Marker frame
  std::string camera_frame;     // Camera frame
  std::string reference_frame;  // Reference frame

  double marker_size;           // Marker size
  std::vector<int> marker_ids;  // Marks IDs
  double display_scale;

  ros::NodeHandle nh; // Node handle

  dynamic_reconfigure::Server<aruco_ros::ArucoThresholdConfig> dyn_rec_server;

public:
  ArucoLandmarks() :
      cam_info_received(false), nh("~")//, it(nh)
  {

    image_transport::ImageTransport it(nh);

    // Deprecated parameter
    if (nh.hasParam("corner_refinement"))
      ROS_WARN(
          "Corner refinement options have been removed in ArUco 3.0.0, corner_refinement ROS parameter is deprecated");

    // Marker detector
    aruco::MarkerDetector::Params params = mDetector.getParameters();
    std::string thresh_method;
    switch (params._thresMethod)
    {
      case aruco::MarkerDetector::ThresMethod::THRES_ADAPTIVE:
        thresh_method = "THRESH_ADAPTIVE";
        break;
      case aruco::MarkerDetector::ThresMethod::THRES_AUTO_FIXED:
        thresh_method = "THRESH_AUTO_FIXED";
        break;
      default:
        thresh_method = "UNKNOWN";
        break;
    }

    // Print parameters of ArUco marker detector:
    ROS_INFO_STREAM("Threshold method: " << thresh_method);

    // Marker size
    float min_marker_size; // percentage of image area
    nh.param<float>("min_marker_size", min_marker_size, 0.02);
    nh.param<double>("marker_size", marker_size, 0.05);
    nh.param<double>("display_scale", display_scale, 1.0);

    // Marker IDs
    std::string marker_ids_string;
    nh.param<std::string>("marker_id", marker_ids_string, "300");
    std::stringstream iss( marker_ids_string );
    int number;
    while ( iss >> number )
        marker_ids.push_back( number );

    // Detector mode
    std::string detection_mode;
    nh.param<std::string>("detection_mode", detection_mode, "DM_FAST");
    if (detection_mode == "DM_FAST")
      mDetector.setDetectionMode(aruco::DM_FAST, min_marker_size);
    else if (detection_mode == "DM_VIDEO_FAST")
      mDetector.setDetectionMode(aruco::DM_VIDEO_FAST, min_marker_size);
    else
      // Aruco version 2 mode
      mDetector.setDetectionMode(aruco::DM_NORMAL, min_marker_size);

    ROS_INFO_STREAM("Marker size min: " << min_marker_size << "% of image area");
    ROS_INFO_STREAM("Detection mode: " << detection_mode);

    // Subscribers
    image_sub = it.subscribe("/image", 1, &ArucoLandmarks::image_callback, this);
    cam_info_sub = nh.subscribe("/camera_info", 1, &ArucoLandmarks::cam_info_callback, this);

    // Publishers
    image_pub = it.advertise("result", 1);
    out_image_pub = it.advertise("out_img", 1);
    debug_pub = it.advertise("debug", 1);
    pose_pub = nh.advertise<geometry_msgs::PoseArray>("pose", 100);
    marker_pub = nh.advertise<visualization_msgs::MarkerArray>("marker", 10);
    pixel_pub = nh.advertise<geometry_msgs::PointStamped>("pixel", 10);

    // Parameters
    nh.param<std::string>("reference_frame", reference_frame, "");
    nh.param<std::string>("camera_frame", camera_frame, "");
    nh.param<std::string>("marker_frame", marker_frame, "");
    nh.param<bool>("image_is_rectified", useRectifiedImages, true);

    ROS_ASSERT(camera_frame != "" && marker_frame != "");

    if (reference_frame.empty())
      reference_frame = camera_frame;

    ROS_INFO("ArUco node started with marker size of %f m and marker id to track: %s", marker_size, marker_ids);
    ROS_INFO("ArUco node will publish pose to TF with %s as parent and %s as child.", reference_frame.c_str(),
             marker_frame.c_str());

    dyn_rec_server.setCallback(boost::bind(&ArucoLandmarks::reconf_callback, this, _1, _2));
  }

  bool getTransform(const std::string& refFrame, const std::string& childFrame, tf::StampedTransform& transform)
  {
    std::string errMsg;

    if (!_tfListener.waitForTransform(refFrame, childFrame, ros::Time(0), ros::Duration(0.5), ros::Duration(0.01),
                                      &errMsg))
    {
      ROS_ERROR_STREAM("Unable to get pose from TF: " << errMsg);
      return false;
    }
    else
    {
      try
      {
        _tfListener.lookupTransform(refFrame, childFrame, ros::Time(0), // get latest available
                                    transform);
      }
      catch (const tf::TransformException& e)
      {
        ROS_ERROR_STREAM("Error in lookupTransform of " << childFrame << " in " << refFrame);
        return false;
      }

    }
    return true;
  }

  void image_callback(const sensor_msgs::ImageConstPtr& msg)
  {
    // if ((image_pub.getNumSubscribers() == 0) && 
    //     (out_image_pub.getNumSubscribers() == 0) && 
    //     (debug_pub.getNumSubscribers() == 0) &&
    //     (pose_pub.getNumSubscribers() == 0) && 
    //     (marker_pub.getNumSubscribers() == 0) &&
    //     (pixel_pub.getNumSubscribers() == 0))
    // {
    //   ROS_DEBUG("No subscribers, not looking for ArUco markers");
    //   return;
    // }

    // Return if no camera info available
    if (!cam_info_received)
      return;

    // Marker detection
    ros::Time curr_stamp = msg->header.stamp;
    cv_bridge::CvImagePtr cv_ptr;
    try
    {

      // Get image
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8);
      inImage = cv_ptr->image;

      // Create output image
      outImage = cv::Mat::zeros(inImage.size(), inImage.type());

      // detection results will go into "markers"
      markers.clear();
      // ok, let's detect
      mDetector.detect(inImage, markers, camParam, marker_size, false);

      // Messages
      geometry_msgs::PoseArray poseArrayMsg;
      geometry_msgs::PoseArray pixelArrayMsg;
      visualization_msgs::MarkerArray visMarkerArray;
      
      // Set headers
      poseArrayMsg.header.frame_id = reference_frame;
      poseArrayMsg.header.stamp = curr_stamp;
      pixelArrayMsg.header = poseArrayMsg.header;
      
      // for each marker, draw info and its boundaries in the image
      for (std::size_t i = 0; i < markers.size(); ++i)
      {

        // only publishing the selected marker
        if (std::find(marker_ids.begin(), marker_ids.end(), markers[i].id) == marker_ids.end())
          return;

        // get transform
        tf::Transform transform = aruco_ros::arucoMarker2Tf(markers[i]);
        tf::StampedTransform cameraToReference;
        cameraToReference.setIdentity();
        if (reference_frame != camera_frame)
          getTransform(reference_frame, camera_frame, cameraToReference);
        transform = static_cast<tf::Transform>(cameraToReference) * 
                    static_cast<tf::Transform>(rightToLeft) * transform;

        // Append pose to pose array
        tf::StampedTransform stampedTransform(transform, curr_stamp, reference_frame, marker_frame);
        geometry_msgs::Pose pose;
        tf::poseTFToMsg(transform, pose);
        poseArrayMsg.poses.push_back(pose);

        // Append pixel to pixel message
        geometry_msgs::Pose pixel;
        pixel.position.x = markers[i].getCenter().x;
        pixel.position.y = markers[i].getCenter().y;
        pixelArrayMsg.poses.push_back(pixel);  

        // publish rviz marker representing the ArUco marker patch
        visualization_msgs::Marker visMarker;
        visMarker.header = pixelArrayMsg.header;
        visMarker.id = markers[i].id;
        visMarker.type = visualization_msgs::Marker::CUBE;
        visMarker.action = visualization_msgs::Marker::ADD;
        visMarker.pose = pose;
        visMarker.scale.x = marker_size;
        visMarker.scale.y = marker_size;
        visMarker.scale.z = 0.001;
        visMarker.color.r = 1.0;
        visMarker.color.g = 0;
        visMarker.color.b = 0;
        visMarker.color.a = 1.0;
        visMarker.lifetime = ros::Duration(3.0);
        visMarkerArray.markers.push_back(visMarker);

        // draw detected markers
        markers[i].draw(inImage, cv::Scalar(0, 0, 255), 2);
        int lineType = cv::LINE_8;
        cv::Point marker_points[1][4];
        
        double area = 0.5 * abs(markers[i][0].x*markers[i][1].y + markers[i][1].x*markers[i][2].y + 
                                markers[i][2].x*markers[i][3].y + markers[i][3].x*markers[i][0].y - 
                                markers[i][1].x*markers[i][0].y - markers[i][2].x*markers[i][1].y - 
                                markers[i][3].x*markers[i][2].y - markers[i][0].x*markers[i][3].y);
        int length = int(sqrt(area) * display_scale);
        int center_x = int(0.25 *(markers[i][0].x + markers[i][1].x + markers[i][2].x + markers[i][3].x));
        int center_y = int(0.25 *(markers[i][0].y + markers[i][1].y + markers[i][2].y + markers[i][3].y));

        marker_points[0][0] = cv::Point(center_x-length/2, center_y-length/2);
        marker_points[0][1] = cv::Point(center_x+length/2, center_y-length/2);
        marker_points[0][2] = cv::Point(center_x+length/2, center_y+length/2);
        marker_points[0][3] = cv::Point(center_x-length/2, center_y+length/2);
        const cv::Point* ppt[1] = { marker_points[0] };
        int npt[] = { 4 };
        cv::fillPoly(outImage, ppt, npt, 1, cv::Scalar(255, 255, 255), lineType);

        // marker_points[0][0] = markers[i][0];
        // marker_points[0][1] = markers[i][1];
        // marker_points[0][2] = markers[i][2];
        // marker_points[0][3] = markers[i][3];
        // const cv::Point* ppt[1] = { marker_points[0] };
        // int npt[] = { 4 };
        // cv::fillPoly(outImage, ppt, npt, 1, cv::Scalar(255, 255, 255), lineType);

      }

      // Publish messages
      pose_pub.publish(poseArrayMsg);
      pixel_pub.publish(pixelArrayMsg); 
      marker_pub.publish(visMarkerArray);

      // draw a 3d cube in each marker if there is 3d info
      if (camParam.isValid() && marker_size != -1)
      {
        for (std::size_t i = 0; i < markers.size(); ++i)
        {
          aruco::CvDrawingUtils::draw3dAxis(inImage, markers[i], camParam);
        }
      }

      if (image_pub.getNumSubscribers() > 0)
      {
        // show input with augmented information
        cv_bridge::CvImage out_msg;
        out_msg.header.stamp = curr_stamp;
        out_msg.encoding = sensor_msgs::image_encodings::RGB8;
        out_msg.image = inImage;
        image_pub.publish(out_msg.toImageMsg());
      }

      if (out_image_pub.getNumSubscribers() > 0)
      {
        // show mask image
        cv_bridge::CvImage out_msg;
        out_msg.header.stamp = curr_stamp;
        out_msg.encoding = sensor_msgs::image_encodings::RGB8;
        out_msg.image = outImage;
        out_image_pub.publish(out_msg.toImageMsg());
      }

      if (debug_pub.getNumSubscribers() > 0)
      {
        // show also the internal image resulting from the threshold operation
        cv_bridge::CvImage debug_msg;
        debug_msg.header.stamp = curr_stamp;
        debug_msg.encoding = sensor_msgs::image_encodings::MONO8;
        debug_msg.image = mDetector.getThresholdedImage();
        debug_pub.publish(debug_msg.toImageMsg());
      }
    }
    catch (cv_bridge::Exception& e)
    {
      ROS_ERROR("cv_bridge exception: %s", e.what());
      return;
    }
  }

  // wait for one camerainfo, then shut down that subscriber
  void cam_info_callback(const sensor_msgs::CameraInfo &msg)
  {
    camParam = aruco_ros::rosCameraInfo2ArucoCamParams(msg, useRectifiedImages);

    // handle cartesian offset between stereo pairs
    // see the sensor_msgs/CameraInfo documentation for details
    rightToLeft.setIdentity();
    rightToLeft.setOrigin(tf::Vector3(-msg.P[3] / msg.P[0], -msg.P[7] / msg.P[5], 0.0));

    cam_info_received = true;
    cam_info_sub.shutdown();
  }

  void reconf_callback(aruco_ros::ArucoThresholdConfig &config, uint32_t level)
  {
    mDetector.setDetectionMode(aruco::DetectionMode(config.detection_mode), config.min_image_size);
    if (config.normalizeImage)
    {
      ROS_WARN("normalizeImageIllumination is unimplemented!");
    }
  }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "aruco_detect");

  ArucoLandmarks node;

  ros::spin();
}
