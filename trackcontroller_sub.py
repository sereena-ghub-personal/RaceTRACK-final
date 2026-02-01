#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import time

class TrackController(Node):
    def __init__(self):
        super().__init__('track_controller_v2')

        # Parameters
        self.declare_parameter('base_speed', 0.20)
        self.declare_parameter('kp', 0.0006) 
        self.declare_parameter('kd', 0.0003)
        self.declare_parameter('deadband', 10)
        self.declare_parameter('threshold', 200)
        self.declare_parameter('lane_width', 320) # Assumed width in pixels

        # Read Parameters
        self.base_speed = self.get_parameter('base_speed').value
        self.kp = self.get_parameter('kp').value
        self.kd = self.get_parameter('kd').value
        self.deadband = self.get_parameter('deadband').value
        self.threshold_val = self.get_parameter('threshold').value
        self.lane_width = self.get_parameter('lane_width').value

        # ROS Setup
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, 'camera_image', self.image_callback, 10)
        self.debug_pub = self.create_publisher(Image, 'track_debug_image', 10)
        self.binary_pub = self.create_publisher(Image, 'track_binary_image', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.get_logger().info(f"Track 2.0 (Lane Centering) Started. Width={self.lane_width}")
        
        # State
        self.last_line_detected = True
        self.last_error = 0

    def send_command(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_vel_pub.publish(msg)

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"CV Bridge error: {e}")
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)

        # Use full frame (ROI is already applied in camera)
        h, w_img = gray.shape
        roi_gray = gray
        roi_h, roi_w = h, w_img

        _, binary = cv2.threshold(roi_gray, self.threshold_val, 255, cv2.THRESH_BINARY)
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        min_area = 100
        large_contours = sorted([c for c in contours if cv2.contourArea(c) > min_area], 
                              key=cv2.contourArea, reverse=True)

        center_x = roi_w // 2
        cx = -1
        cy = -1
        line_detected = False

        def get_centroid(c):
            M = cv2.moments(c)
            if M["m00"] > 0:
                return int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
            return None

        if len(large_contours) >= 2:
            # Case 1: Dual Lines
            pt1 = get_centroid(large_contours[0])
            pt2 = get_centroid(large_contours[1])
            
            if pt1 and pt2:
                cx1, cy1 = pt1
                cx2, cy2 = pt2
                
                # Target is the middle
                cx = (cx1 + cx2) // 2
                cy = (cy1 + cy2) // 2
                
                # Log width for tuning
                measured_width = abs(cx1 - cx2)
                cv2.putText(frame, f"W: {measured_width}", (10, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
                
                # Visualization
                cv2.circle(frame, (cx1, cy1), 5, (255, 0, 0), -1) 
                cv2.circle(frame, (cx2, cy2), 5, (255, 0, 0), -1)
                line_detected = True

        elif len(large_contours) == 1:
            # Case 2: Single Line (Offset logic)
            pt = get_centroid(large_contours[0])
            if pt:
                cx_raw, cy = pt
                
                # Determine if it is Left or Right line
                if cx_raw < center_x:
                    # It's the Left line -> target is to the right
                    cx = cx_raw + (self.lane_width // 2)
                    cv2.putText(frame, "L-ONLY OFFSET", (10, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
                else:
                    # It's the Right line -> target is to the left
                    cx = cx_raw - (self.lane_width // 2)
                    cv2.putText(frame, "R-ONLY OFFSET", (10, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
                
                cv2.circle(frame, (cx_raw, cy), 5, (255, 0, 0), -1)
                line_detected = True

        if line_detected:
            # PD Control
            cy_global = cy
            error = cx - center_x
            
            if abs(error) < self.deadband:
                error = 0
            
            derivative = error - self.last_error
            self.last_error = error
            
            angular_z = (self.kp * error) + (self.kd * derivative)
            
            # Adaptive Speed
            speed_reduction = 0.0002 * abs(error)
            linear_x = max(0.1, self.base_speed - speed_reduction)

            # Draw Target (Red Dot)
            cv2.circle(frame, (cx, cy_global), 10, (0, 0, 255), -1)
            cv2.line(frame, (center_x, 0), (center_x, h), (0, 255, 0), 2)
            self.last_line_detected = True
        else:
            linear_x = 0.0
            angular_z = 0.0
            self.last_error = 0
            if self.last_line_detected:
                self.get_logger().warn("LOST TRACK")
            self.last_line_detected = False

        self.send_command(linear_x, angular_z)

        # Build visual binary image with contours and centroids overlay for debugging
        try:
            binary_vis = cv2.cvtColor(binary, cv2.COLOR_GRAY2BGR)
            # draw filtered contours
            if len(large_contours) > 0:
                cv2.drawContours(binary_vis, large_contours, -1, (0, 255, 0), 2)
            # draw centroids
            centroids = []
            for c in large_contours:
                pt = get_centroid(c)
                if pt:
                    centroids.append(pt)
                    cv2.circle(binary_vis, pt, 4, (255, 0, 0), -1)
            # draw computed target if available
            if line_detected and cx >= 0 and cy >= 0:
                cv2.circle(binary_vis, (cx, cy), 6, (0, 0, 255), -1)
                cv2.line(binary_vis, (center_x, 0), (center_x, roi_h), (0, 255, 0), 1)
            binary_msg = self.bridge.cv2_to_imgmsg(binary_vis, "bgr8")
            self.binary_pub.publish(binary_msg)
        except Exception as e:
            self.get_logger().warn(f"Binary contour publish error: {e}")

        try:
            debug_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
            self.debug_pub.publish(debug_msg)
        except:
            pass

    def destroy_node(self):
        self.send_command(0, 0)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = TrackController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
