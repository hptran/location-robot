import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import sys

class RobotDataPaser:
    '''get data from robot'''
    def __init__(self,fileName):
        self.fileName = fileName
        self.deviceName = 'robot'
        self.tsRawData = None
        self.tsMobilityData = None
        self.__parseTimeseriesData()
        self.__createMobilityData()

    def __parseTimeseriesData(self):
        self.tsRawData = pd.read_csv(self.fileName, delimiter=",", header=0)
        self.tsRawData.Timestamp = pd.to_datetime(self.tsRawData.Timestamp, format = "%Y-%m-%d-%H-%M-%S") #CONFIG.DATETIME_FORMAT

    def __createMobilityData(self):
        loc_interpolate = np.zeros((len(self.tsRawData),2))*np.nan
        loc_group_start_index = 0
        n = len(self.tsRawData)
        for i in range(1,n):
            if self.tsRawData.ActX[i] != self.tsRawData.ActX[i-1] or self.tsRawData.ActY[i] != self.tsRawData.ActY[i-1]:#change in destination
                #handle loc group
                if loc_group_start_index > 0: #initial group, robot is stationary, no need to do interpolation
                    result = self.__interpolateLocation(self.tsRawData.iloc[loc_group_start_index-1:i]) #-1, for the starting location
                else:
                    result = self.tsRawData[['ActX','ActY']].iloc[loc_group_start_index:i].as_matrix()
                # print(len(result),loc_group_start_index,i)
                loc_interpolate[loc_group_start_index:i,:] = result
                #update loc group
                loc_group_start_index = i

        #ignore the last move that have not reach the turns
        selected_samples = ~np.isnan(loc_interpolate[:,0])
        loc_interpolate  = loc_interpolate[selected_samples,:]
        # print(loc_interpolate)


        #create dataframe
        self.tsMobilityData = pd.DataFrame({'ExpName': str(self.fileName.split('/')[-1][:-4]), 'DeviceID': self.deviceName,
                                            'Timestamp': self.tsRawData.Timestamp[selected_samples], 'XAct': loc_interpolate[:, 0],'YAct': loc_interpolate[:, 1],
                                            'MobilityAct': self.tsRawData.XSpeed[selected_samples] > 0.01, 'XEst':np.nan,'YEst':np.nan,'AccuracyEst':np.nan
                                            },columns = ['ExpName','DeviceID','Timestamp','XAct','YAct','MobilityAct','XEst', 'YEst','AccuracyEst'])
        # plt.scatter(loc_interpolate[:,0],loc_interpolate[:,1])
        # plt.show()

    def __interpolateLocation(self,loc_group_df):
        loc_act       = loc_group_df[['ActX', 'ActY']].as_matrix()
        loc_act_start = loc_act[0]
        loc_act_end   = loc_act[1]
        distance_act  =  np.sqrt(np.sum((loc_act_end - loc_act_start)**2))

        loc_robot       = loc_group_df[['X', 'Y']].as_matrix()
        loc_robot_start = loc_robot[0]
        loc_robot_end   = loc_robot[-1]
        distance_robot  = np.sqrt(np.sum((loc_robot[1:,:] - loc_robot_start)**2,axis=1))
        print(distance_act, np.max(distance_robot))
        #if distance_act greater than distance_robot more than 0.5m, then it is incorrect (repeat experiment)
        if abs(np.max(distance_robot) - distance_act) >= 1:# 0.5:
            print('ERROR-----')
        else:
            ratio                   = np.repeat((distance_robot/distance_act).reshape(-1,1),2,axis=1)
            loc_robot_interpolated  = loc_act_start + ratio*(loc_act_end - loc_act_start)
            return loc_robot_interpolated

if __name__ == '__main__':
    file_name = '../data/logs/SJC11.2/732117612720291883/bldg11-2-huytra2-iphone7-0705/logs/SJC11-2-robot-2018-07-05-08-08-08.csv'
    if len(sys.argv) > 1:
        file_name = sys.argv[1]
    rdp = RobotDataPaser(file_name)
