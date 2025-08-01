Johns Hopkins University Applied Physics Laboratory
©2025 The Johns Hopkins University Applied Physics Laboratory LLC

## NAVMAP - ROS package

### navmap_core

the main the package with the launch files and configuration to run NAVMAP.  

### navmap_sensors

Package for sensor configurations files and launch files.  

#### dependencies 

__ROS Package__  
- image_proc

```bash
# ROS package
sudo apt install ros-noetic-image-common

# packages need to be built from source since they need to link with custom OpenCV version.
# It will build once the navmap_sensors package is build.
$ <ros workspace>
$ cd src/dependencies
$ git clone https://github.com/ros-perception/image_pipeline.git
$ cd image_pipeline
$ git checkout noetic


```

### navmap_landmark



### navmap_control

TBD - not in use at this time.

# Acknowledgements

Research reported in this publication was supported by the National Eye Institute of the National Institutes of Health under Award Number R01EY029741. The content is solely the responsibility of the authors and does not necessarily represent the official views of the National Institutes of Health.