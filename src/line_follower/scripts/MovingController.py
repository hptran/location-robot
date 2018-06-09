import rospy
from geometry_msgs.msg import Twist,Point,Quaternion
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
import tf
from transform_utils import quat_to_angle,normalize_angle
import numpy as np
import time
from math import radians


class MovingController:
	def __init__(self,rate=None,debug=False):
		self.rate       = rate
		self.debug      = debug
		self.twist      = Twist()
		self.vel_pub    = rospy.Publisher('cmd_vel_mux/input/teleop',Twist,queue_size=1) 
		#----odom
		self.base_frame = '/base_footprint' #for turtlebot (kobuki base)
		self.odom_frame = rospy.get_param('~odom_fame','/odom')
		self.tf_listener = tf.TransformListener()
		#wait for the first tf to be available in the tf queue	
		self.tf_listener.waitForTransform(self.odom_frame,'/base_footprint',rospy.Time(),rospy.Duration(1.0))
		#----handle when rospy is shutdown
		rospy.on_shutdown(self.shutdown)

	def getOdom(self):
		try:
			(trans,rot) = self.tf_listener.lookupTransform(self.odom_frame,self.base_frame,rospy.Time(0))
		except (tf.Exception, tf.ConnectivityException, tf.LookupException):
			rospy.loginfo('TF Exception: can not perform tf')
			return
		return (Point(*trans), quat_to_angle(Quaternion(*rot))) 

	def move(self,speed=0,angular=0):
	  	if self.debug == True:
			return
		self.twist.linear.x  = speed
		self.twist.angular.z = angular
		self.vel_pub.publish(self.twist)
	
	def computeDistance(self,loc1,loc2):
		return np.sqrt((loc2.x - loc1.x)**2 + (loc2.y - loc1.y)**2)	

	def moveDistance(self,distance,speed_x):
		if self.debug == True:
			return
		init_loc,_      = self.getOdom()
		print 'init loc: %.2f, %.2f, %.2f' % (init_loc.x,init_loc.y,init_loc.z)
		curr_distance   = 0.0
		while curr_distance < distance and not rospy.is_shutdown():
			if self.rate != None:
				self.rate.sleep()
			curr_loc,_    = self.getOdom()
			curr_distance = self.computeDistance(curr_loc,init_loc) 
			self.move(speed_x,0)	
		print 'moving distance: %.2f' % curr_distance
		self.move(0,0)
	
	def rotateAngle(self,angle,speed_angle):
		if self.debug == True:
			return
		angular_tolerance = radians(1) 
		_,last_angle  = self.getOdom()
		rotate_angle  = 0 #radian
		while abs(rotate_angle)+angular_tolerance < abs(angle) and not rospy.is_shutdown():	
			if self.rate != None:
				self.rate.sleep()
			_,curr_angle = self.getOdom()	
			angle_diff   = normalize_angle(curr_angle - last_angle)
			rotate_angle += angle_diff
			last_angle   = curr_angle
			self.move(0,speed_angle)
		print 'rotating angle: %.2f' % (rotate_angle/2/np.pi*360)
		self.move(0,0)
	
	def shutdown(self):
		rospy.loginfo("Stopping the robot...")
		self.move(0,0)
		rospy.sleep(1)
		
	
if __name__ == '__main__':
	rospy.init_node('line_follower')
	rate = rospy.Rate(10)
	mc   = MovingController(rate)
	#mc.moveDistance(0.3,0.1)	
	mc.rotateAngle(np.pi/2,np.pi/10)
	rospy.spin()
	
