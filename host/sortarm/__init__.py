"""Host-side tools for the Robotic Object Sorting Arm.

The PC watches the pick station with a webcam, classifies the object's colour
with OpenCV and tells the Arduino which bin to use over UART. All motion is
planned and executed by the firmware; this package only decides *which* bin.

Modules
-------
colors   HSV colour classification (thresholds from the project report)
vision   Hough-circle detection + colour sampling (needs OpenCV)
link     ArmLink: the UART protocol client (see docs/protocol.md)
fake     A simulated arm for running everything without hardware
sorter   Debouncing and the detect -> sort -> wait loop
logger   CSV logging of every sorted object
cli      `python -m sortarm ...` command line
"""

__version__ = "1.0.0"
