import matplotlib.pyplot as plt
import matplotlib.image as mpimg
from matplotlib import collections  as mc
#from matplotlib.widgets import TextBox

import numpy as np
import pandas as pd
import sys
import pickle
import os


class PathGenerator:
    def __init__(self, floor_name, path_name):
        if floor_name == 'SJC11-1':
            self.floor_width = 177.02 * 0.3048
            self.floor_length = 81 * 0.3048
        elif floor_name == 'SJC11-2':
            self.floor_width = 86.9
            self.floor_length = 57.5

        self.path_directory = floor_name + '/paths/' + path_name
        if not os.path.exists(self.path_directory):
            os.makedirs(self.path_directory)
        self.path_name      = self.path_directory + '/' + path_name + '.csv'
        self.saved_img_name = self.path_directory + '/' + path_name + '.png'

        self.floor_name = floor_name
        self.floor_img_name = floor_name + '/' + floor_name + '.PNG'
        self.floor_img = mpimg.imread(self.floor_img_name)
        img_l, img_w, _ = self.floor_img.shape
        self.floor_ratio_x = self.floor_width / img_w
        self.floor_ratio_y = self.floor_length / img_l

        #load predefined locations
        self.predefined_locs = pd.read_csv(floor_name+ '/' + floor_name + '.csv').values
        self.paths  = []
        self.turns  = []

    def getUserInputForEachTurn(self):
        text = input("Turn input: ")
        self.turns.append(text.split(','))

    def onpick(self,event):
        thisline = event.artist
        xdata = thisline.get_xdata()
        ydata = thisline.get_ydata()
        ind = event.ind
        point = [xdata[ind][0], ydata[ind][0]]

        self.paths.append(point)
        # print(self.paths)
        if len(self.paths)>1:
            lines = [[tuple(self.paths[-2]), tuple(self.paths[-1])]]
            # print(lines)
            lc = mc.LineCollection(lines, colors='blue', linewidths=2)
            self.ax.add_collection(lc)
            # self.ax.plot(self.paths[-2], self.paths[-1], '-',linewidth=2,color='red')
            self.fig.canvas.draw()
        # print('onpick points:', points)
        self.getUserInputForEachTurn()
        self.ax.text(point[0],point[1]+100,str(len(self.turns))+str(self.turns[-1]),fontsize=6,bbox=dict(facecolor='white', alpha=0.8))
        self.fig.canvas.draw()
        plt.savefig(self.saved_img_name) #save every click, since onclose event does not work

    def onclose(self,event):
        if len(self.paths) > 0:
            #save path with turn input
            self.paths = np.around(np.array(self.paths) * np.array([self.floor_ratio_x,self.floor_ratio_y]),decimals=3)
            #save figure also
            df = pd.DataFrame(np.hstack((np.array(self.turns),self.paths)),columns=['Turn','DwellTime','X','Y'])
            print(df)
            df.to_csv(self.path_name,index=False)
        plt.close()


    def plotFloorMap(self):
        (self.fig, self.ax) = plt.subplots(1, 1)
        # plot floor image
        self.ax.imshow(self.floor_img)
        #add and display predefined locations as well as allowing interaction
        predfined_pixels = self.predefined_locs/np.array([self.floor_ratio_x,self.floor_ratio_y])
        self.ax.plot(predfined_pixels[:,0],predfined_pixels[:,1] , 'o', picker=5)
        self.fig.canvas.mpl_connect('pick_event', self.onpick)
        self.fig.canvas.mpl_connect('close_event', self.onclose)
        plt.show()

if __name__ == '__main__':
    if len(sys.argv) > 1:
        floor_name = sys.argv[1]
        path_name  = sys.argv[2]
    else:
        floor_name = 'SJC11-1'
        path_name  = 'test'
    pg = PathGenerator(floor_name,path_name)
    pg.plotFloorMap()




# import numpy as np
# import matplotlib.pyplot as plt
# from matplotlib.widgets import TextBox
#
# fig, ax = plt.subplots()
# plt.subplots_adjust(bottom=0.2)
# t = np.arange(-2.0, 2.0, 0.001)
# s = t ** 2
# initial_text = "t ** 2"
# l, = plt.plot(t, s, lw=2)
#
#
# def submit(text):
#     ydata = eval(text)
#     l.set_ydata(ydata)
#     ax.set_ylim(np.min(ydata), np.max(ydata))
#     plt.draw()
#
#
# axbox = plt.axes([0.1, 0.05, 0.8, 0.075])
# text_box = TextBox(axbox, 'Evaluate', initial=initial_text)
# text_box.on_submit(submit)
#
# plt.show()









# fig = plt.figure()
# ax = fig.add_subplot(111)
# ax.set_title('click on points')
#
# line, = ax.plot(np.random.rand(100), 'o', picker=5)  # 5 points tolerance
#
# def onpick(event):
#     thisline = event.artist
#     xdata = thisline.get_xdata()
#     ydata = thisline.get_ydata()
#     ind = event.ind
#     points = tuple(zip(xdata[ind], ydata[ind]))
#     print('onpick points:', points)
#
# fig.canvas.mpl_connect('pick_event', onpick)
#
# plt.show()
