import cv2
import numpy as np
from matplotlib import pyplot as plt
from math import atan2

from CONFIG import *

class TurnDetector:
	#def __init__(self,image,mask):
	#	self.image = image
	#	self.mask  = mask
	
	def detectTurn(self,img,mask,method,params,debug):
		if method == 'TurnWidth':
			return self.detectTurnUsingPathWidth(mask,params[0])
		elif method == 'TurnColor':
			return self.detectTurnUsingColor(img,mask,params[0],debug)
		elif method == 'TurnIntersection':
			return self.detectTurnUsingPathIntersection(img,mask)
		else:
			print("Error: No such method!!!")
		
	def findPathWidth(self,mask):
		h,w  = mask.shape
		line_width = np.sum(mask>0)/h
		return line_width

	def detectTurnUsingPathWidth(self,mask,threshold=150):
		line_width = self.findPathWidth(mask)
		if line_width > threshold:
			return True
		else:
			return False

	def detectTurnUsingColor(self,img,mask,threshold=0.1,debug=0):
		hsv         = cv2.cvtColor(img,cv2.COLOR_BGR2HSV)
		lower_bound = np.array(CONFIG.IMAGE.COLORS[CONFIG.TURN.COLOR][0])
		upper_bound = np.array(CONFIG.IMAGE.COLORS[CONFIG.TURN.COLOR][1])
		mask        = cv2.inRange(hsv,lower_bound,upper_bound)
		density     = np.sum(mask>0)/float(np.prod(mask.shape))
		print 'turn size: %d, img size: (%d,%d), density: %.2f' % (np.sum(mask>0),mask.shape[0],mask.shape[1],density) 
		#if debug < 2:
		#	cv2.imshow('turn',mask)
		if density > threshold:
			return True
		return False

	def detectPaths(self,img,mask,debug=0):
		edges = cv2.Canny(mask,50,100)
		lines = cv2.HoughLinesP(edges,1, 2*np.pi/180, 50,10,maxLineGap=100)
		if lines is not None:
			print("Number of line: " + str(len(lines[0])))
			for line in lines:
				for x1,y1,x2,y2 in line:
					cv2.line(img,(x1,y1),(x2,y2),(0,255,0),5)
			if debug < 2:
				cv2.imshow("edges",edges)
				cv2.imshow("mask",img)
			return lines[0]
		else:
			print("No line******")
			return []
		#plt.imshow(edges,cmap='gray')
		#plt.show()
		
	def computeAngle(self,path):
		x1,y1,x2,y2 = path
		return atan2(y2-y1,x2-x1)*180/np.pi

	def detectTurnUsingPathIntersection(self,img,mask):
		#detect paths
		paths = self.detectPaths(img,mask)
		#detect if there is any path intersection
		if len(paths) < 2:
			return False
		angle_diffs = []
		for i in range(0,len(paths)-1):
			for j in range(i+1,len(paths)):
				angle_i = self.computeAngle(paths[i])
				angle_j = self.computeAngle(paths[j])
				angle_diff = abs(angle_i - angle_j)
				angle_diff = min(angle_diff,abs(180-angle_diff))
				angle_diffs.append(angle_diff)
		angle_diffs = np.array(angle_diffs)
	        t = angle_diffs > 30 #if there is any possible intersection (>30), then it indicates a turn
		if np.sum(t) > 0:
			return True
		else:
			return False	
