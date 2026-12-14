import cv2 as cv 

from detect import detect, draw_bricks, rescale_img

capture = cv.VideoCapture(0)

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