# NAVMAP_LANDMARK

## Description
Navmap interface for ARUCO AR Tag detection

## Nodes
* aruco_detect: Detects aruco tags, publishes data
* navmap_landmarks: General abstract class for detecting landmarks and adding those landmarks to rtabmap
* aruco_landmarks: Subclass of navmap_landmarks which implements ARUCO AR Tag detection

## Services
* LandmarkExport: Export landmarks
* LandmarksList: List detected landmarks