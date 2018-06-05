import numpy as np
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import time

class MovingController:
	def __init__(self,rate=None):
		self.twist = Twist()
		self.vel_pub = rospy.Publisher('cmd_vel_mux/input/teleop',Twist,queue_size=1) 
		self.rate = rate

	def move(self,speed=0,angular=0):
		self.twist.linear.x  = speed
		self.twist.angular.z = angular
		self.vel_pub.publish(self.twist)
	
	def moveDistance(self,distance,speed):
		t0 = rospy.Time.now().to_sec()	
		current_distance = 0
		while (current_distance < distance):
			if self.rate != None:
				self.rate.sleep()
			
			t1 = rospy.Time.now().to_sec()
			current_distance = speed*float(t1-t0)
			self.move(speed,0)	
		print 'moving distance: %.2f' % current_distance
		self.move(0,0)
	
	def rotateAngle(self,angle,speed_angular):
		t0 = rospy.Time.now().to_sec()
		current_angle = 0 #radian
		while current_angle < angle:	
			t1 = rospy.Time.now().to_sec()
			current_angle =  speed_angular*(t1-t0)
			self.move(0,speed_angular)
			if self.rate != None:
				self.rate.sleep()
			print 'rotating angle: %.2f' % current_angle
		#self.move(0,0)
	
if __name__ == '__main__':
	rospy.init_node('line_follower')
	rate = rospy.Rate(10)
	mc   = MovingController(rate)
	#mc.moveDistance(1,0.2)	
	mc.rotateAngle(2*np.pi,0.5)
	rospy.spin()
	
