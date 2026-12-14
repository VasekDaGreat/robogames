import cv2 as cv 
import numpy as np
import math
from brick import Brick

MIN_AREA = 500
TARGET_WIDTH = 800
S_THRESHOLD = 75
V_THRESHOLD = 170
BLACK = (0, 0, 0)
RED = (0, 0, 255)
FOV = 90

def rescale_img(img):
    h, w = img.shape[:2]
    width = TARGET_WIDTH 
    scale = width / w
    height = int(h * scale)

    dimensions = (width, height)

    return cv.resize(img, dimensions, interpolation=cv.INTER_AREA)

def blur_img(img):
    return cv.GaussianBlur(img, (7,7), 0)

def convert_to_HSV(img):
    return cv.cvtColor(img, cv.COLOR_BGR2HSV)

def show_img(img):
    cv.imshow('Blocks', img)
    cv.waitKey(0)
    cv.destroyAllWindows()

def split_channels(img):
    h,s,v = cv.split(img)
    return s

def create_mask(s):
    _, maskColor = cv.threshold(s, S_THRESHOLD, 255, cv.THRESH_BINARY)
    return maskColor

def clear_contours(contours):
    clear_contours = []
    for c in contours:
        area = cv.contourArea(c)
        if (area > MIN_AREA):
            clear_contours.append(c)
    return clear_contours        

def angle_to_brick(x):
    f_x = (TARGET_WIDTH/2)/math.tan(math.radians(FOV)/2)
    alpha = math.atan((x-(TARGET_WIDTH/2))/f_x)
    degrees = math.degrees(alpha)
    return degrees

def detect_bricks(contours):
    bricks = []
    for c in contours:
        loc = cv.minAreaRect(c)
        box = cv.boxPoints(loc)
        box = np.int32(box)

        cx, cy = int(loc[0][0]), int(loc[0][1])

        bottom = tuple(c[c[:, :, 1].argmax()][0])
    
        area = cv.contourArea(c)

        angle = angle_to_brick(cx)

        bricks.append(Brick((cx, cy), bottom, area, [box], round(angle)))
        
    return bricks

def draw_bricks(img, bricks):
    for b in bricks:
        cv.drawContours(img, b.box, 0, BLACK, 2)
        cv.circle(img, b.center, 5, RED, -1)
        cv.putText(img, str(b.angle) , b.center , cv.FONT_HERSHEY_TRIPLEX, 1.0, (170,0,0), 1)
    return img    

def detect(frame):    
    small = rescale_img(frame)
    blur = blur_img(small)
    hsv = convert_to_HSV(blur)
    s = split_channels(hsv)
    mask = create_mask(s)
    contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    contours = clear_contours(contours)
    return detect_bricks(contours)

if __name__ == "__main__":
    '''
    img = cv.imread('./images/img3.jpg')
    bricks = detect(img)
    detected = draw_bricks(rescale_img(img), bricks)
    print(f'{len(bricks)} brick(s) found!')
    show_img(detected)
    '''
    capture = cv.VideoCapture('./videos/bricks_cropped.mp4')

    while True:
        ret, frame = capture.read()
        
        if ret:
            bricks = detect(frame)
            detected = draw_bricks(rescale_img(frame), bricks)    
            cv.imshow('Video', detected)
            if cv.waitKey(20) & 0xFF==ord('d'):
                break            
        else:
            break

    capture.release()
    cv.destroyAllWindows()     