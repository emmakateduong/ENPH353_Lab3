#!/usr/bin/env python3

from __future__ import print_function
import roslib
roslib.load_manifest('enph353_ros_lab')
import sys
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist

## a class to follow a line
# subscribes to robot camera feed '/rrbot/camera1/image_raw' and publishes to '/cmd_vel'
class line_follower:

  ## function to initialise node
  def __init__(self):
    self.velocity_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    self.bridge = CvBridge()
    self.image_sub = rospy.Subscriber('/rrbot/camera1/image_raw', Image, self.callback)
    self.last_error = 0 
    self.integral = 0
    self.Kp = 0.05 
    self.Ki = 0
    self.Kd = 0
    self.integral_decay = 0.9
    self.time = 0
    self.last_time = 0

  ## function finding the middle of the line
  # @param self - object pointer calling function
  # @param row - row taken from image to find line
  def find_middle(self, row):

    #print(row)

    blue_threshold = 200

    # mask the row to make binary (above or below threshold)
    binary_row = row < blue_threshold
    # print(binary_row) uncomment to debug threshold
    differences = np.diff(binary_row.astype(int))
    start = np.where(differences == 1)[0]
    end = np.where(differences == -1)[0]

    # if line is at left-hand edge, no "start"
    if len(start) < 1 and len(end) == 1:
      return end[-1] // 2

    # if line is at right-hand edge, no "end"
    elif len(end) < 1 and len(start) == 1:
      return (len(row) - start[0]) // 2

    # if line is not on screen
    elif len(start) < 1 and len(end) < 1:
      return -1

    # find middle pixel
    middle = (start[0] + end[-1]) // 2
    return middle

  ## function running image processing algorithm to find line center and publishing velocities
  # callback function on new images being published
  # contains commented out integral and derivative functionality
  def callback(self, data):
    
    # time = rospy.get_time
    # self.time = time
    
    try:
      cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
    except CvBridgeError as e:
      print(e)

    row = cv_image[-15,:,0]
    middle = self.find_middle(row)
    # print(middle) for debugging

    move = Twist()

    if middle == -1:
      move.linear.x = 0.0
      move.angular.z = 0.5

    else: 
      error = cv_image.shape[1] // 2 - middle
      # print(error) for debugging

      # self.integral += error*(self.time - self.last_time)
      # derivative = error - self.last_error / (self.time - self.last_time)
      # self.last_error = error

      angular_output = self.Kp*error
      # print(angular_output) for debugging

      # angular_output = self.Kp*error + self.Kd*derivative + self.Ki*self.integral

      move.linear.x = 0.5
      move.angular.z = angular_output

    # self.integral = self.integral*self.integral_decay    
    self.velocity_pub.publish(move)  
    # self.last_time = time

## main loop

def main(args):
  rospy.init_node('line_follower', anonymous=True)
  lf = line_follower()  
  try:
    rospy.spin()
  except KeyboardInterrupt:
    print("Shutting down")
  cv2.destroyAllWindows()

if __name__ == '__main__':
    main(sys.argv)



