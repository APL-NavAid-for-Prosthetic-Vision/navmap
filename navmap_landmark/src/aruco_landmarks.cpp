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
 * @file aruco_landmarks.cpp
 * @author Adam Polevoy
 * @date June 2021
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

#include <rtabmap_ros/SemanticOccupancyGrid.h>
#include <rtabmap_ros/RGBDSemanticDetection.h>
#include <rtabmap_ros/Landmark.h>
#include <rtabmap_ros/Landmarks.h>
#include <rtabmap_ros/LandmarksInsert.h>
#include <navmap_landmark/LandmarkExport.h>
#include <navmap_landmark/LandmarksList.h>

class ArucoLandmarks
{
private:

  cv::Mat inImage;  // Input image

  aruco::CameraParameters camParam; // Camera parameters
  aruco::MarkerDetector mDetector;  // Marker detector

  tf::TransformListener _tfListener;  // TF listener
  tf::StampedTransform rightToLeft;   // TF transform

  bool useRectifiedImages;  // Use rectified images
  bool cam_info_received;   // Camera info received

  std::vector<aruco::Marker> markers; // Detected markers

  ros::Subscriber cam_info_sub; // Camera Info
  ros::Subscriber image_sub;  // Image subscriber

  ros::ServiceClient insert_landmark_client;
  ros::ServiceServer landmark_export_server;
  ros::ServiceServer landmarks_list_server;

  std::string marker_frame;     // Marker frame
  std::string camera_frame;     // Camera frame
  std::string reference_frame;  // Reference frame

  double marker_size;           // Marker size
  std::vector<int> marker_ids;  // Marks IDs

  ros::NodeHandle nh; // Node handle

  dynamic_reconfigure::Server<aruco_ros::ArucoThresholdConfig> dyn_rec_server;

  std::map<int, rtabmap_ros::Landmark> landmark_buffer;

public:
  ArucoLandmarks() :
      cam_info_received(false), nh("~")//, it(nh)
  {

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
    image_sub = nh.subscribe("/rtabmap/semantic_occupancy_grid", 1, &ArucoLandmarks::semanticOccupancyGridCallback, this);
    cam_info_sub = nh.subscribe("/camera_info", 1, &ArucoLandmarks::cam_info_callback, this);

    // Clients
    insert_landmark_client = nh.serviceClient<rtabmap_ros::LandmarksInsert>("/rtabmap/landmarks_insert");

    // Servers
    landmark_export_server = nh.advertiseService("/navmap_landmark/landmark_export", &ArucoLandmarks::LandmarkExportCallback, this);
    landmarks_list_server = nh.advertiseService("/navmap_landmark/landmarks_list", &ArucoLandmarks::landmarksListCallback, this);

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


  void semanticOccupancyGridCallback(const rtabmap_ros::SemanticOccupancyGridConstPtr& msg)
  {

    // Extract image
    sensor_msgs::Image img = msg->rgbImage;

    // Return if no camera info available
    if (!cam_info_received)
      return;

    // Marker detection
    ros::Time curr_stamp = img.header.stamp;
    cv_bridge::CvImagePtr cv_ptr;
    try
    {

      // Get image
      cv_ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::TYPE_8UC3);
      inImage = cv_ptr->image;

      // detection results will go into "markers"
      markers.clear();

      // ok, let's detect
      mDetector.detect(inImage, markers, camParam, marker_size, false);
      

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
        tf::StampedTransform referenceToWorld;
        transform = static_cast<tf::Transform>(cameraToReference) * 
                    static_cast<tf::Transform>(rightToLeft) * transform;
        geometry_msgs::Transform transform_msg;
        tf::transformTFToMsg(transform, transform_msg); 	

        // add landmark to buffer
        rtabmap_ros::Landmark landmark;
        landmark.landmarkId = markers[i].id;
        landmark.description = "aruco" + std::to_string(markers[i].id);
        landmark.timeStamp = msg->rgbImage.header.stamp.toSec();
        landmark.signatureId = msg->signatureId;
        landmark.transform = transform_msg;
        boost::array<double, 6*6> covariance = {0.0};
        for (int i = 0; i < 6; i++)
          covariance.at(i*(6+1)) = 0.01;
        landmark.covariance = covariance;
        landmark_buffer[markers[i].id] = landmark;
      }

      return;
    }
    catch (cv_bridge::Exception& e)
    {
      ROS_ERROR("cv_bridge exception: %s", e.what());
      return;
    }
  }


  bool LandmarkExportCallback(navmap_landmark::LandmarkExport::Request  &req,
                              navmap_landmark::LandmarkExport::Response &res)
  {
    if (landmark_buffer.find(req.landmarkId) == landmark_buffer.end())
    {
      res.success = false;
    }
    else
    {
      std::vector<rtabmap_ros::Landmark> landmarks;
      landmarks.push_back(landmark_buffer[req.landmarkId]);
      rtabmap_ros::LandmarksInsert srv;
      srv.request.landmarks = landmarks;
      if (!insert_landmark_client.call(srv))
        ROS_ERROR("Failed to call service LandmarksInsert");
      res.success = true;
    }
    return true;
  }


  bool landmarksListCallback(navmap_landmark::LandmarksList::Request  &req,
                             navmap_landmark::LandmarksList::Response &res)
  {
    std::vector<int> landmark_ids;
    for(std::map<int,rtabmap_ros::Landmark>::iterator it = landmark_buffer.begin(); it != landmark_buffer.end(); ++it)
      landmark_ids.push_back(it->first);
    res.landmarkIds = landmark_ids;
    return true;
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
  ros::init(argc, argv, "aruco_landmarks");

  ArucoLandmarks node;

  ros::spin();
}
