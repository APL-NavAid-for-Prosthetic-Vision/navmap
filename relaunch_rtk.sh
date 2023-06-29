# launch controller node in background
rosrun ugv_controller ugv_controller_node __name:=device_base_controller_node __ns:=device_base ugv_name:=device_base &
# wait for node to start
sleep 1
# set node logger level to WARN so it doesn't fill up the terminal with messages
rosservice call /device_base/device_base_controller_node/set_logger_level ros WARN
