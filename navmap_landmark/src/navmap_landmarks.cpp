#include <navmap_landmark/navmap_landmarks.h>

NavmapLandmarks::NavmapLandmarks() :
    nh("~")
{

  // Parameters
  nh.param<bool>("auto_export_landmarks", auto_export_landmarks, false);

  // Subscribers
  image_sub = nh.subscribe("/rtabmap/registered_data", 1, 
                           &NavmapLandmarks::registeredDataCallback, 
                           this);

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


bool 
NavmapLandmarks::landmarksListCallback(navmap_landmark::LandmarksList::Request  &req,
                                       navmap_landmark::LandmarksList::Response &res)
{
  std::vector<int> landmark_ids;
  for(std::map<int,rtabmap_ros::Landmark>::iterator it = landmark_buffer.begin(); it != landmark_buffer.end(); ++it)
    landmark_ids.push_back(it->first);
  res.landmarkIds = landmark_ids;
  return true;
}