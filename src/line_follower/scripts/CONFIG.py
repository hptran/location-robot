import numpy as np

class CONFIG:
	class ROS:
		RATE = 10

	class MOVEMENT:
		X_SPEED       = 0.1
		ROTATE_SPEED  = np.pi/8
		DISTANCE_TO_TURN = 0.25
		ROTATE_FACTOR = 200 # used for converting error to angular speed
	
	class IMAGE:
		DESCENTRE = 0  #offset from the middle row of the image
		ROT       = 100 #row to watch
		COLORS    = {'red': [[0,100,100],[10,255,255]],
			     'light_blue': [[85,0,200],[105,255,255]]
			    }

	class PATH:
		LINE_WIDTH = 5
		COLOR      = 'red'

	class TURN:
		LINE_WIDTH = 150 #threshold for turn detection using line width
		DENSITY    = 0.05 #0.15 #threshold for turn detection using color
		COLOR      = 'light_blue' 
				
