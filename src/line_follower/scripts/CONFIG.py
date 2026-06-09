import numpy as np

class CONFIG:
	class ROS:
		RATE = 10

	class MOVEMENT:
		X_SPEED       = 0.3
		ROTATE_SPEED  = np.pi/8
		DISTANCE_TO_TURN = 0.25
		ROTATE_FACTOR = 200 # used for converting error to angular speed
		SLOWDOWN_FACTOR = 0.02
		MINIMAL_SPEED = 0.05
		STATIONARY_INTERVAL = 10 #in seconds
		MOVING_DISTANCE = 1

	class IMAGE:
		DESCENTRE = 0  #offset from the middle row of the image
		ROT       = 100 #row to watch
		COLORS    = {'red': [[0,80,80],[15,255,255]],
			     'light_blue': [[85,0,200],[105,255,255]],
			     'yellow': [[0,0,0],[0,255,255]],
			     'blue' : [[90,30,180],[120,200,255]]#[[100,120,180],[120,200,255]]
			    }

	class PATH:
		LINE_WIDTH = 5
		COLOR      = 'red'

	class TURN:
		LINE_WIDTH = 150 #threshold for turn detection using line width
		DENSITY    = 0.25 #0.15 #threshold for turn detection using color
		COLOR      = 'blue' #'light_blue' #'yellow'

	class DIRECTORY:
		PATH       = 'data/SJC11-2/paths/'
