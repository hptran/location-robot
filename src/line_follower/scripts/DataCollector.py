import rospy
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

import numpy as np
import time 
import csv 
import datetime

class DataCollector():
	def __init__(self,sampling_rate,file_name=None):
		self.sampling_rate = sampling_rate
		self.prev_time = 0
		self.file_name = file_name
		if self.file_name is not None:
			self.csvfile   = open(self.file_name,'wb')
			self.csvwriter = csv.writer(self.csvfile,delimiter=',')
			self.csvwriter.writerow(['Timestamp','X','Y','XSpeed','AngularSpeed'])			
	def getAngle(self,orientation):
		orientation_list = [orientation.x,orientation.y,orientation.z,orientation.w]
		(roll,pitch,yaw) = euler_from_quaternion(orientation_list)
		return yaw

	def updateData(self,msg_time,position,orientation,linear_speed,angular_speed):
		if self.file_name is not None:
			ts = datetime.datetime.fromtimestamp(msg_time).strftime('%Y-%m-%d %H:%M:%S-07:00') #todo: ajustable timezone
			float_format = "{0:.4f}"
			x       = float_format.format(position.x) #meter
			y       = float_format.format(position.y) #meter
			angle   = float_format.format(self.getAngle(orientation)) #radian [-pi,pi])
			x_speed = float_format.format(linear_speed.x) #meter/s
			angular_speed = float_format.format(angular_speed.z)  #radian/s (+ counter clockwise)
			self.csvwriter.writerow([ts,x,y,angle,x_speed,angular_speed])
			print(ts,x,y,angle,x_speed,angular_speed)

	def handleOdomMsg(self,msg):
		msg_time = msg.header.stamp.secs
		if msg_time >= self.prev_time + 1/self.sampling_rate:
			self.prev_time = msg_time
			position       = msg.pose.pose.position
			orientation    = msg.pose.pose.orientation
			linear_speed   = msg.twist.twist.linear
			angular_speed  = msg.twist.twist.angular
			self.updateData(msg_time,position,orientation,linear_speed,angular_speed)

	def run(self):	
		self.odom_sub = rospy.Subscriber('/odom',Odometry,self.handleOdomMsg,queue_size=1,buff_size=2**24) #use large buff_size to clear OS buffer -> avoid publisher accumulate msgs
		
	def stop(self):
		self.odom_sub.unregister()
		self.csvfile.close()

if __name__ == '__main__':
	rospy.init_node('data_collector')
	dc = DataCollector(1,'test.csv')
	dc.run()	
	rospy.spin()

















