#include <navmap_landmark/navmap_landmarks.h>

NavmapLandmarks::NavmapLandmarks() :
    nh("~")
{

  // Parameters
  nh.param<bool>("auto_export_landmarks", auto_export_landmarks, false);

  // Subscribers
  image_sub = nh.subscribe("/rtabmap/rgbd_semantic_detection_msg", 1, 
                           &NavmapLandmarks::RGBDSemanticDetectionDataCallback, 
                           this);
  // image_sub = nh.subscribe("/rtabmap/registered_data", 1, 
  //                          &NavmapLandmarks::registeredDataCallback, 
  //                          this);

  // Clients
  insert_landmark_client = nh.serviceClient<rtabmap_ros::LandmarksInsert>("/rtabmap/landmarks_insert");

  // Servers
  landmark_export_server = nh.advertiseService("/navmap_landmark/landmark_export", 
                                               &NavmapLandmarks::LandmarkExportCallback, 
                                               this);
  landmarks_list_server = nh.advertiseService("/navmap_landmark/landmarks_list", 
                                              &NavmapLandmarks::landmarksListCallback, 
                                              this);

}

bool 
NavmapLandmarks::LandmarkExportCallback(navmap_landmark::LandmarkExport::Request  &req,
                                        navmap_landmark::LandmarkExport::Response &res)
{

  mutex_landmark_buffer.lock();
  if (landmark_buffer.find(req.landmarkId) == landmark_buffer.end())
  {
    res.success = false;
    mutex_landmark_buffer.unlock();
  }
  else
  {
    std::vector<rtabmap_ros::Landmark> landmarks;
    
    landmarks.push_back(landmark_buffer[req.landmarkId]);
    mutex_landmark_buffer.unlock();

    rtabmap_ros::LandmarksInsert srv;
    srv.request.landmarks = landmarks;
    if (!insert_landmark_client.call(srv))
      ROS_ERROR("Failed to call service LandmarksInsert");
    res.success = true;
  }
  return true;
}


bool 
NavmapLandmarks::landmarksListCallback(navmap_landmark::LandmarksList::Request  &req,
                                       navmap_landmark::LandmarksList::Response &res)
{
  std::vector<int> landmark_ids;

  mutex_landmark_buffer.lock();
  for(std::map<int,rtabmap_ros::Landmark>::iterator it = landmark_buffer.begin(); it != landmark_buffer.end(); ++it)
    landmark_ids.push_back(it->first);
  mutex_landmark_buffer.unlock();
  
  res.landmarkIds = landmark_ids;
  return true;
}