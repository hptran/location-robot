#!/usr/bin/env python

#Adapt from below:
#This Program is tested on Gazebo Simulator
#This script uses the cv_bridge package to convert images coming on the topic
#sensor_msgs/Image to OpenCV messages and then convert their colors from RGB to HSV
#then apply a threshold for hues near the color yellow to obtain the binary image
#to be able to see only the yellow line and then follow that line
#It uses an approach called proportional and simply means

import rospy, cv_bridge
import cv2
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from kobuki_msgs.msg import SensorState

import numpy as np
import sys
import datetime
import os
import argparse

from MovingController import *
from TurnDetector import *
from CommandReader import *
from DataCollector import *
from CONFIG import *

#np.set_printoptions(threshold='nan')
class Follower:

	def __init__(self,rate=None,debug=False,path_file_name=None,traj_file_name=None,alternation=None):
		self.bridge = cv_bridge.CvBridge()
		#if debug < 2:
		#	cv2.namedWindow("window", cv2.WINDOW_AUTOSIZE)
		#	cv2.namedWindow("path", cv2.WINDOW_AUTOSIZE)
		#	cv2.namedWindow("turn", cv2.WINDOW_AUTOSIZE)

		#self.image_sub = rospy.Subscriber('camera/rgb/image_raw',Image, self.image_callback)
		self.rate = rate
		self.path = False
		self.debug= debug
		self.speed_angle = CONFIG.MOVEMENT.ROTATE_SPEED
		self.current_speed = 0
		self.stationary_position = None
		self.follow_path_speed = CONFIG.MOVEMENT.X_SPEED
		self.alternation = alternation
		if self.alternation is not None:
			s = self.alternation.split(',')
			self.moving_distance     = float(s[0])
			self.stationary_interval = int(s[1])
		else:
			self.moving_distance     = CONFIG.MOVEMENT.MOVING_DISTANCE
			self.stationary_interval = CONFIG.MOVEMENT.STATIONARY_INTERVAL

		self.mc   = MovingController(rate,debug)
		self.td   = TurnDetector()
		self.cr   = CommandReader(path_file_name)
		self.dc   = DataCollector(1,traj_file_name,self.cr)

		self.cmd_turn = None
		self.cmd_dwell_time = None

		self.turn = False
		self.is_handling_turn = False
		self.image_sub = rospy.Subscriber('usb_cam/image_raw',Image, self.image_callback,queue_size=1)
		#monitoring kobuki power
		self.sensor_sub = rospy.Subscriber('/mobile_base/sensors/core',SensorState,self.SensorPowerEventCallback)
		self.battery_percentage = None
		#perform some task before shutting down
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
		self.current_speed = self.current_speed + 0.01
		self.mc.move(min(self.current_speed,speed_x),angular_z)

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

	def followLineandCommand(self,hsv,mask,cx,cy):
		'''follow path and turn, as well as following commands if it is defined'''
		print("************Next Command index: " + str(self.cr.command_index))
		print("************Current Command: " + str(self.cmd_turn))

		#------read the next user command at the beginning and at a turn-----
		if self.cr.command_index == None:
			self.cmd_turn = self.cmd_dwell_time = None

		print("***************"+str(self.turn)+','+ str(self.is_handling_turn))
		#if (self.turn == True and self.is_handling_turn == True) or self.cr.command_index == 0:
		#if self.cr.command_index == 0:#-1:
		#	self.cmd_turn, self.cmd_dwell_time = self.cr.next()
		#	self.dc.run()
			#print("****************************")
			#print(self.cmd_turn,self.cmd_dwell_time)

		print(self.cr.command_index)
		#-----follow path and handling turn------
		if self.turn == False and self.is_handling_turn==False: #if no turn detected, and not in handling turn
			if self.path == True: #if a path detected
				print(cx,cy)
				#move robot
				self.followPath(hsv,mask,cx,cy,speed_x=self.follow_path_speed)
		else:
			if self.is_handling_turn == False: #move robot the intersection
				#cv2.destroyAllWindows()
				self.image_sub.unregister()
				self.mc.slowDown(CONFIG.MOVEMENT.DISTANCE_TO_TURN,speed_x=CONFIG.MOVEMENT.X_SPEED)
				self.image_sub = rospy.Subscriber('usb_cam/image_raw',Image, self.image_callback,queue_size=1)
				self.is_handling_turn = True
				self.current_speed    = 0 #reset the speed for the next run
			else: #at intersection, dwell and turn based on user input
				if self.cr.command_index == 0:#-1:
					self.cmd_turn, self.cmd_dwell_time = self.cr.next()
					self.dc.run()
				#set approaching turn to False
				self.turn = False
				#dwell for cmd_dwell_time seconds
				if self.cmd_dwell_time is not None and self.mc.dwell(self.cmd_dwell_time*60) == False:
					return
				else:
					if self.cmd_dwell_time is not None:
						self.image_sub.unregister()
						#cv2.destroyAllWindows()
						self.speed_angle    = self.mc.turn(self.cmd_turn,np.pi/2,CONFIG.MOVEMENT.ROTATE_SPEED)
						self.image_sub = rospy.Subscriber('usb_cam/image_raw',Image, self.image_callback,queue_size=1)
					self.cmd_dwell_time = None #indicate that the robot already dwelled

				print('after dwelling')
				#rotate based on cmd_turn
				#continue rotate until finding a path and follow it
				print('******speed_angle: ' + str(self.speed_angle))
				self.mc.move(0,self.speed_angle)
				if self.detectPath(mask) == True:
					self.is_handling_turn = False
					self.cmd_turn, self.cmd_dwell_time = self.cr.next()

	def alternateMovingStationary(self):
		current_position = self.dc.position
		print('*********current_position: ' + str(current_position) + str(type(current_position)))
		if current_position is not None:
			if self.stationary_position is None:
				self.stationary_position = current_position
			else:
				distance = np.sqrt((self.stationary_position.x - current_position.x)**2 + (self.stationary_position.y - current_position.y)**2)
				print('Stationary to moving distance: ' + str(distance))
				if self.turn == False:
					if distance >= self.moving_distance: #and self.turn == false:
						#slow down and stop
						self.follow_path_speed = max(self.follow_path_speed-CONFIG.MOVEMENT.SLOWDOWN_FACTOR, 0.0)
						#when stop,wait for a predefined interval and set stationary to be the current position (new stationary location)
						if self.follow_path_speed == 0:
							if self.mc.dwell(self.stationary_interval) == False: #be careful, modify shared dwell_time
								return
							else:
								self.follow_path_speed   = CONFIG.MOVEMENT.X_SPEED
								self.stationary_position = current_position
								self.current_speed       = 0 # modify shared variablee
				else:
					self.follow_path_speed   =  CONFIG.MOVEMENT.X_SPEED #be careful, modify shared follow_path_speed
					self.stationary_position = current_position

	def image_callback(self, msg):
		#image         = self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
		image         = self.bridge.imgmsg_to_cv2(msg,'bgr8')		
		#crop image
		crop_image    = self.cropImage(image,CONFIG.IMAGE.DESCENTRE,CONFIG.IMAGE.ROT)
		#convert image format from bgr8 to hsv
		hsv           = cv2.cvtColor(crop_image, cv2.COLOR_BGR2HSV)
		#find line
		mask          = self.findLine(hsv)
		#apply filter
		mask_filtered = self.applyFilters(mask,None)
		if self.debug < 2:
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
		if self.debug < 2:
			cv2.imshow("window", draw_image)
		#--------detect line (path) and turn
		self.path    = self.detectPath(mask_filtered)
		print("DEBUG = "+str(self.debug))
		if self.turn == False:#only detect turn when it is not currently detected and being handled
			self.turn    = self.td.detectTurn(crop_image,mask_filtered,'TurnColor',[CONFIG.TURN.DENSITY],self.debug)

		#--------follow path and turn
		self.followLineandCommand(hsv,mask,cx,cy)

		#--------move and stop option
		if self.alternation is not None:
			self.alternateMovingStationary() #move 1 meter and then slowdown

		#-----wait for user input (optional)
		cv2.waitKey(3) #3 milliseconds
		print("Current speed: : "+ str(self.current_speed))
		print("Robot battery percentage: " +str(self.battery_percentage))
		os.system('acpi -b')
		print("==========")

	def SensorPowerEventCallback(self,data):
		kobuki_base_max_charge = 160
		self.battery_percentage =  round(float(data.battery)/kobuki_base_max_charge*100)

	def shutdown(self):
		self.image_sub.unregister()
		self.sensor_sub.unregister()
		self.dc.stop()
		sys.exit()

if __name__ == '__main__':
	path_file_name = None
	traj_file_name = None

 	parser = argparse.ArgumentParser()
	parser.add_argument("-f", "--floor_name", help="floor name", default="SJC11-2")
	parser.add_argument("-d", "--debug", help="debug (0: no debug, 1: debug with image, 2: no debug, no image)", default=0)
	parser.add_argument("-p", "--path", help="name of path", default='test')
	parser.add_argument("-a", "--alternation", help="alternating (moving, stationary = seconds)", default=None)

	args = parser.parse_args()
	debug = int(args.debug)
	path_file_name = args.path
	floor_name = args.floor_name
	alternation = args.alternation

	print("DEBUG =" + str(debug))
	print("Path file name = " + path_file_name)

	#adjust path of filename based on floor name and experiement time
	file_dir   = 'data/' + floor_name + '/paths/'
	if path_file_name is not None:
		start_time     = datetime.datetime.now().strftime('%Y-%m-%d-%H-%M-%S')
		traj_file_name = file_dir + path_file_name + '/' + floor_name + '-robot-' + start_time + '.csv'
		path_file_name = file_dir + path_file_name + '/' + path_file_name + '.csv'
	print(path_file_name)
	print(traj_file_name)

	#test labtop battery before running
	os.system('acpi -b')

	#start the line_follower node
	rospy.init_node('line_follower')
	rate = rospy.Rate(CONFIG.ROS.RATE)
	follower = Follower(rate,debug,path_file_name,traj_file_name,alternation)
	rospy.spin()
