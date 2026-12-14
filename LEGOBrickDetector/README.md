# LEGO Brick Detector

> currently in progress

Computer-vision module that detects LEGO bricks in a camera image and reports
where each brick is, its angle and distance relative to the robot, and its color.
It is the vision part of a cleaning robot for the Robogames competition
(category *Robot uklízeč*), built as a student project at MFF UK.
Target platform: Raspberry Pi.

The approach is classical computer vision with OpenCV, no machine learning:
the bricks are colorful and the arena floor is light, so color segmentation
is fast and explainable, aiming for real-time performance on the Pi.

## Usage

```bash
pip install -r requirements.txt
python detect.py
```