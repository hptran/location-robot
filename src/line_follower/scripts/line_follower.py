#!/usr/bin/env python
	
#Adapt from below:
#This Program is tested on Gazebo Simulator
#This script uses the cv_bridge package to convert images coming on the topic
#sensor_msgs/Image to OpenCV messages and then convert their colors from RGB to HSV
#then apply a threshold for hues near the color yellow to obtain the binary image 
#to be able to see only the yellow line and then follow that line
#It uses an approach called proportional and simply means 



import rospy, cv2, cv_bridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist

import numpy as np
import sys

from MovingController import *
from TurnDetector import *
from CONFIG import *

#np.set_printoptions(threshold='nan')
class Follower:
	
	def __init__(self,rate=None,debug=False):		
		self.bridge = cv_bridge.CvBridge()
		cv2.namedWindow("window", 1)
		
		#self.image_sub = rospy.Subscriber('camera/rgb/image_raw',Image, self.image_callback)
		self.rate = rate
		self.path = False
		self.mc   = MovingController(rate,debug)
		self.td   = TurnDetector()
		self.turn = False
		self.is_handling_turn = False
		self.image_sub = rospy.Subscriber('usb_cam/image_raw',Image, self.image_callback,queue_size=1)
		rospy.on_shutdown(self.shutdown)

	def cropImage(self,image,descentre=160,rows_to_watch=20):
		height, width, channels = image.shape
		crop_image = image[height/2+descentre:height/2+descentre+rows_to_watch][1:width]
		return crop_image

	def findLine(self,hsv,color='red'):
		'''find line (path) using masking'''
		lower_bound = np.array(CONFIG.IMAGE.COLORS[color][0])
		upper_bound = np.array(CONFIG.IMAGE.COLORS[color][1])
		mask        = cv2.inRange(hsv,lower_bound,upper_bound)
		return mask
		
	def applyFilters(self,mask,kernel_shape=(5,5)):
		if kernel_shape is not None:
			kernel         = np.ones(kernel_shape,np.uint8)	
			#mask_filtered  = cv2.erode(mask,kernel,iterations=1)
			#mask_filtered = cv2.dilate(mask,kernel,iterations=1)
			mask_filtered  = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,kernel)
		else:
			mask_filtered = mask
		return mask_filtered
	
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

	def followPath(self,hsv,mask,cx,cy,speed_x=0.02,method='proportional'):
		'''The proportional controller is implemented in the following four lines which is reposible of linear scaling of an error to drive the control output.'''
		
		h,w,v = hsv.shape
		error = cx - w/2 #difference bettwen centroid and center of image
		angular_z = -float(error) / CONFIG.MOVEMENT.ROTATE_FACTOR
		self.mc.move(speed_x,angular_z)
		
	def findMultipleCentroids(self,image,mask):
		contours, _ = cv2.findContours(mask,cv2.RETR_CCOMP, cv2.CHAIN_APPROX_TC89_L1)
		print("# centroids: " + str(len(contours)))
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

	def detectPath(self,mask):
		line_width = self.findLineWidth(mask)
		if line_width > CONFIG.PATH.LINE_WIDTH:
			return True
		return False		
	
	def image_callback(self, msg):
		image         = self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
		#crop image
		crop_image    = self.cropImage(image,CONFIG.IMAGE.DESCENTRE,CONFIG.IMAGE.ROT)		
		#convert image format from bgr8 to hsv
		hsv           = cv2.cvtColor(crop_image, cv2.COLOR_BGR2HSV) 
		#find line
		mask          = self.findLine(hsv)
		#apply filter
		mask_filtered = self.applyFilters(mask,None)
		cv2.imshow("path",mask_filtered)	
		#find line centroid
		cx,cy        = self.findLineCentroid(mask_filtered)
		print 'centroid pos: %.2f,%.2f' % (cx,cy)
		print('centroid color: '+ str(hsv[cy,cx,:]))
		print 'line width: %.1f' % self.findLineWidth(mask_filtered)
			
		#find multiple centroid
		#self.findMultipleCentroids(crop_image,mask_filtered)
		draw_image   = crop_image.copy()
		cv2.circle(draw_image,(int(cx), int(cy)), 10, (0,0,255), -1)
		cv2.imshow("window", draw_image)		
		#--------if not approaching a turn
		self.path    = self.detectPath(mask_filtered)
		self.turn    = self.td.detectTurn(crop_image,mask_filtered,'TurnColor',[CONFIG.TURN.DENSITY])
		
		if self.turn == False and self.is_handling_turn==False: #if no turn detected, and not in handling turn
			if self.path == True: #if a path detected
				#move robot
				self.followPath(hsv,mask,cx,cy,speed_x=CONFIG.MOVEMENT.X_SPEED)
		else:
			if self.is_handling_turn == False:
				self.image_sub.unregister()
				self.mc.moveDistance(CONFIG.MOVEMENT.DISTANCE_TO_TURN,speed_x=CONFIG.MOVEMENT.X_SPEED)
				#self.mc.rotateAngle(np.pi/2,-np.pi/8)
				self.image_sub = rospy.Subscriber('usb_cam/image_raw',Image, self.image_callback,queue_size=1)
				self.is_handling_turn = True
			else:
				self.mc.move(0,-CONFIG.MOVEMENT.ROTATE_SPEED)
				if self.detectPath(mask) == True:
					self.turn = False
					self.is_handling_turn = False
		cv2.waitKey(3) #3
		print("==========")

	def shutdown(self):
		self.image_sub.unregister()
		sys.exit()		

if __name__ == '__main__':
	if len(sys.argv) > 1:
		debug = int(sys.argv[1])
		print("DEBUG =" + str(debug))	
	rospy.init_node('line_follower')
	rate = rospy.Rate(CONFIG.ROS.RATE)
	follower = Follower(rate,debug)
	rospy.spin()
