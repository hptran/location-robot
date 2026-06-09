import numpy as np
import pandas as pd


class CommandReader:
	def __init__(self,file_name=None):	
		'''load all commands in file'''
		self.file_name = file_name
		if file_name is None:
			self.command_index = None
			self.num_commands = 0
			return
		self.df              = pd.read_csv(file_name,header=0)		
		self.turns           = self.df['Turn'].as_matrix()
		print(self.turns)		
		self.dwell_times     = self.df['DwellTime'].as_matrix()		
		self.stationary_locs = self.df[['X','Y']].as_matrix()		
		self.command_index   = 0 #-1
		self.command_current_index = self.command_index #command_index represents the next command
		self.num_commands    = len(self.turns)
		print(self.df)	

	def getCurrentLoc(self):
		print('command index:' + str(self.command_current_index))
		if self.command_current_index is not None:
			return self.stationary_locs[self.command_current_index]
		return None
	
	def next(self):
		'''read the next command'''		
		if self.num_commands > 0 and self.command_index < self.num_commands:
			#self.command_index += 1
			turn = self.turns[self.command_index]
			dwell_time = self.dwell_times[self.command_index]
			self.command_current_index = self.command_index
			self.command_index += 1
			if turn == 'Repeat':
				self.command_index = 0
				self.command_current_index = self.command_index 
				turn = self.turns[self.command_index]
				dwell_time = self.dwell_times[self.command_index]
				print('********repeat')
		else:
			turn = None
			dwell_time = None
		return turn,dwell_time
	
	def reset(self):
		self.command_index = 0	


if __name__ == '__main__':
	file_name = None #'path.csv'
	cr = CommandReader(file_name)
	while 1:
		turn,dwell_time = cr.next()
		print(turn,dwell_time)
		if dwell_time < 0:
			break
			

