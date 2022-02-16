#include <aruco/aruco.h>
#include <aruco/cvdrawingutils.h>
#include <aruco_ros/aruco_ros_utils.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/PoseArray.h>

#include <dynamic_reconfigure/server.h>
#include <aruco_ros/ArucoThresholdConfig.h>

#include <navmap_landmark/navmap_landmarks.h>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>

class ArucoLandmarks : public NavmapLandmarks
{
protected:

  cv::Mat inImage;  // Input image

  ros::Subscriber cam_info_sub; // Camera Info
  bool cam_info_received;   // Camera info received
  aruco::CameraParameters camParam; // Camera parameters
  aruco::MarkerDetector mDetector;  // Marker detector

  tf::TransformListener _tfListener;  // TF listener
  tf::StampedTransform rightToLeft;   // TF transform

  bool useRectifiedImages;  // Use rectified images

  std::vector<aruco::Marker> markers; // Detected markers

  std::string marker_frame;     // Marker frame
  std::string camera_frame;     // Camera frame
  std::string reference_frame;  // Reference frame

  double marker_size;           // Marker size
  std::vector<int> marker_ids;  // Marks IDs

  dynamic_reconfigure::Server<aruco_ros::ArucoThresholdConfig> dyn_rec_server;


public:
  ArucoLandmarks();

  ~ArucoLandmarks() {};

  bool getTransform(const std::string& refFrame, const std::string& childFrame, 
                    tf::StampedTransform& transform);

  void RGBDSemanticDetectionDataCallback(const rtabmap_ros::RGBDSemanticDetectionConstPtr& msg);
  

  void reconf_callback(aruco_ros::ArucoThresholdConfig &config, uint32_t level);

  // wait for one camerainfo, then shut down that subscriber
  void cam_info_callback(const sensor_msgs::CameraInfo &msg);
};