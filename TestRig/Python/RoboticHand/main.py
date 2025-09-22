# PSEUDO CODE:
# -----------------------------------------------------------------------------------------------------------------------------------------
# -- START UP --
# * Initialize serial/bluetooth communication with robotic hand
# * Send command to calibrate sensors according to closed fist:
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |    
# * Take many samples and average to get calibration positions, store closed fist values as minimum position values
# * Send command to calibrate sensors according to closed fist:
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |    
# * Take many samples and average to get calibration positions, store closed fist values as minimum position values
# * Send command to start streaming sensor data
# * Initialize Madgwick filter for sensor fusion
# * Set up data structures to hold incoming sensor data and computed orientations
# 
# -- RUN CONTINUOUSLY --
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |           
# * Separate sensor data into individual finger data
# * Apply Madgwick filter to each finger's data to get orientation (quaternion)
# * Use palm as reference frame to calculate relative orientation of each finger
# * Convert quaternion to Euler angles (roll, pitch, yaw) for each finger
# -----------------------------------------------------------------------------------------------------------------------------------------


