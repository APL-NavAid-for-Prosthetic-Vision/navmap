#include <aruco/aruco.h>
#include <aruco/cvdrawingutils.h>
#include <aruco_ros/aruco_ros_utils.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/PoseArray.h>
#include <image_transport/image_transport.h>

#include <ros/ros.h>
#include <dynamic_reconfigure/server.h>
#include <aruco_ros/ArucoThresholdConfig.h>

#include <navmap_landmark/navmap_landmarks.h>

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
  double marker_update_interval_sec;  // markers that already exist in landmark buffer will not be updated more frequently than this
  double marker_last_update_time_sec;

  std::string marker_frame;     // Marker frame
  std::string camera_frame;     // Camera frame
  std::string reference_frame;  // Reference frame

  double marker_size;           // Marker size
  std::vector<int> marker_ids;  // Marks IDs

  // a cache is used to store the landmarks for a specified amount of time
  // in order to delay landmark insertion into the map; a delayed insertion is
  // needed in order to give the map time to process and map the frame to which the
  // landmarks belong; otherwise the landmark will be associated to an earlier keyframe
  // which will be less accurate for the landmark positioning
  double landmark_mapping_delay;
  typedef std::pair<double, std::vector<rtabmap_ros::Landmark>> LandmarkFrameType;  // pair holds the frame processing time and the vector of landmarks for one frame
  std::queue<LandmarkFrameType> landmark_frame_queue;

  dynamic_reconfigure::Server<aruco_ros::ArucoThresholdConfig> dyn_rec_server;
  image_transport::ImageTransport it;
  image_transport::Publisher image_pub;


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