#include <iostream>

#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>

#include <rtabmap_ros/SemanticOccupancyGrid.h>
#include <rtabmap_ros/RGBDSemanticDetection.h>
#include <rtabmap_ros/Landmark.h>
#include <rtabmap_ros/Landmarks.h>
#include <rtabmap_ros/LandmarksInsert.h>
#include <navmap_landmark/LandmarkExport.h>
#include <navmap_landmark/LandmarksList.h>

class NavmapLandmarks
{
protected:

  ros::Subscriber image_sub;  // Image subscriber

  ros::ServiceClient insert_landmark_client;
  ros::ServiceServer landmark_export_server;
  ros::ServiceServer landmarks_list_server;

  ros::NodeHandle nh; // Node handle

  std::map<int, rtabmap_ros::Landmark> landmark_buffer;

public:

  NavmapLandmarks();

  virtual ~NavmapLandmarks() {};

  virtual void semanticOccupancyGridCallback(const rtabmap_ros::SemanticOccupancyGridConstPtr& msg) {};

  bool LandmarkExportCallback(navmap_landmark::LandmarkExport::Request  &req,
                              navmap_landmark::LandmarkExport::Response &res);

  bool landmarksListCallback(navmap_landmark::LandmarksList::Request  &req,
                             navmap_landmark::LandmarksList::Response &res);

};