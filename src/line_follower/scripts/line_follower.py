#!/usr/bin/env python
	
#Adapt from below:
#This Program is tested on Gazebo Simulator
#This script uses the cv_bridge package to convert images coming on the topic
#sensor_msgs/Image to OpenCV messages and then convert their colors from RGB to HSV
#then apply a threshold for hues near the color yellow to obtain the binary image 
#to be able to see only the yellow line and then follow that line
#It uses an approach called proportional and simply means 



import rospy, cv2, cv_bridge
import numpy as np
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from MovingController import *

#np.set_printoptions(threshold='nan')
class Follower:
	
	def __init__(self):		
		self.bridge = cv_bridge.CvBridge()
		cv2.namedWindow("window", 1)
		
		#self.image_sub = rospy.Subscriber('camera/rgb/image_raw',Image, self.image_callback)
		self.image_sub = rospy.Subscriber('usb_cam/image_raw',Image, self.image_callback)
		
		self.mc = MovingController(rate=None)

	def cropImage(self,image,descentre=160,rows_to_watch=20):
		height, width, channels = image.shape
		crop_image = image[height/2+descentre:height/2+descentre+rows_to_watch][1:width]
		return crop_image

	def findLine(self,hsv):
		'''find line(path) using masking'''
		lower_yellow = np.array([60, 10, 100])
		upper_yellow = np.array([110, 100, 200])
		mask         = cv2.inRange(hsv, lower_yellow, upper_yellow)
		return mask
		
	def applyFilter(self,mask):
		kernel = np.ones((3,3),np.uint8)
		mask   = cv2.erode(mask,kernel,iterations=1)
		mask   = cv2.dilate(mask,kernel,iterations=1)
		return mask
	
	def findLineWidth(self,mask):
		h, w       = mask.shape
		line_width = np.sum(mask>0)/h
		return line_width

	def findLineCentroid(self,mask):
		M     = cv2.moments(mask)
		h,w   = mask.shape 
		cx,cy = w/2,h/2
		if M['m00'] > 0:
			cx,cy = M['m10']/M['m00'], M['m01']/M['m00']
		return cx,cy

	def moveRobot(self,hsv,mask,cx,cy,speed_x=0.02,method='proportional'):
		'''The proportional controller is implemented in the following four lines which is reposible of linear scaling of an error to drive the control output.'''
		h,w,v = hsv.shape
		line_width = self.findLineWidth(mask)
		error = cx - w/2 #difference bettwen centroid and center of image
		self.turn = False
		if self.turn == False:
			angular_z = -float(error) / 200
			self.mc.move(speed_x,angular_z)
			
		if line_width > 100 and self.turn==False:
			self.turn = True
			self.mc.moveDistance(0.3,speed_x)
		
	def findMultipleCentroids(self,image,mask):
		contours, _ = cv2.findContours(mask,cv2.RETR_CCOMP, cv2.CHAIN_APPROX_TC89_L1)
		rospy.loginfo("# centroids: " + str(len(contours)))
		centers = []
		for i in range(len(contours)):
			moments = cv2.moments(contours[i])
			try:
				cx = moments['m10']/moments['m00']
				cy = moments['m01']/moments['m00']
				centers.append((int(cx),int(cy)))
				cv2.circle(image,centers[-1],10,(0,255,0),-1)
			except ZeroDivisionError:
				pass
		#cv2.imshow("window",image)
		return centers

	def image_callback(self, msg):
		image        = self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
		#crop image
		crop_image   = self.cropImage(image,0,20)		
		#convert image format from bgr8 to hsv
		hsv          = cv2.cvtColor(crop_image, cv2.COLOR_BGR2HSV)
		#find line
		mask         = self.findLine(hsv)	
		print 'line width: %.1f' % self.findLineWidth(mask)
		#find line centroid
		cx,cy        = self.findLineCentroid(mask)
		print 'centroid pos: %.2f,%.2f' % (cx,cy)
		print('centroid color: '+ str(hsv[cy,cx,:]))	
		self.findMultipleCentroids(crop_image,mask)
		cv2.circle(crop_image, (int(cx), int(cy)), 10, (0,0,255), -1)
		cv2.imshow("window", crop_image)
		#find multiple centroids
		#move robot
		self.moveRobot(hsv,mask,cx,cy,speed_x=0.1)
		cv2.waitKey(3)
		print("==========")

rospy.init_node('line_follower')
follower = Follower()
rospy.spin()
