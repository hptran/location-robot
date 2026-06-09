import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import pandas as pd
import sys
import pickle
import os

class FloorPlan:
    def __init__(self,floor_name,metric='m'):
        if floor_name == 'SJC11-1':
            self.floor_width  = 177.02 * 0.3048
            self.floor_length = 81 * 0.3048
        elif floor_name == 'SJC11-2':
            self.floor_width  = 86.9
            self.floor_length = 57.5

        # if metric=='ft':
        #     self.floor_width = self.floor_width * 3.28084
        #     self.floor_length = self.floor_length * 3.28084

        self.floor_name     = floor_name
        self.floor_img_name = floor_name + '/' + floor_name + '.png'
        self.floor_img      = mpimg.imread(self.floor_img_name)
        img_l, img_w,    _  = self.floor_img.shape
        self.floor_ratio_x  = self.floor_width/img_w
        self.floor_ratio_y  = self.floor_length/img_l

        self.metric         = metric

    def plotFloorMap(self):
        (self.fig, ax) = plt.subplots(1, 1)
        #plot floor image
        ax.imshow(self.floor_img)
        cid = self.fig.canvas.mpl_connect('button_press_event', fp.onclick)
        plt.show()

    def onclick(self,event):
        pixel_x,pixel_y = event.xdata, event.ydata
        loc_x = pixel_x * self.floor_ratio_x
        loc_y = pixel_y * self.floor_ratio_y

        plt.scatter(pixel_x,pixel_y,c='blue',s=20)
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()
        # plt.show()

        if metric == 'ft':
            loc_x = loc_x * 3.28084
            loc_y = loc_y * 3.28084

        float_format = "{0:.3f}"
        pixel_x = float_format.format(pixel_x)
        pixel_y = float_format.format(pixel_y)
        loc_x   = float_format.format(loc_x)
        loc_y   = float_format.format(loc_y)
        print ('%s,%s,%s,%s'%(pixel_x,pixel_y,loc_x,loc_y))

if __name__ == '__main__':
    floor_name = sys.argv[1]
    metric     = sys.argv[2]
    fp = FloorPlan(floor_name,metric)
    fp.plotFloorMap()
    # rfm = pickle.load(open(CONFIG.DIR.RADIO_MAPS + os.path.sep + bldg_name + os.path.sep + str(floor_id),"rb"))
