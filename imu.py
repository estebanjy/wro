#!/usr/bin/env python3
"""
RC Car Straight Driving and Precise Turning with MPU6050
Adapted from Arduino Instructables tutorial for Raspberry Pi + RC components

Hardware:
- Raspberry Pi
- PCA9685 PWM driver (via ServoKit)
- MPU6050 gyroscope/accelerometer
- RC ESC (Electronic Speed Controller)
- RC Steering Servo
"""

import time
import math
import threading
from adafruit_servokit import ServoKit
import smbus

class MPU6050:
    """MPU6050 Gyroscope/Accelerometer interface"""
    
    def __init__(self, bus=1, address=0x68):
        self.bus = smbus.SMBus(bus)
        self.address = address
        self.gyro_offset_x = 0
        self.gyro_offset_y = 0
        self.gyro_offset_z = 0
        self.accel_offset_x = 0
        self.accel_offset_y = 0
        self.accel_offset_z = 0
        
        # Initialize MPU6050
        self.bus.write_byte_data(self.address, 0x6B, 0)  # Wake up MPU6050
        time.sleep(0.1)
        
    def read_raw_data(self, addr):
        """Read raw 16-bit data from MPU6050"""
        high = self.bus.read_byte_data(self.address, addr)
        low = self.bus.read_byte_data(self.address, addr + 1)
        value = ((high << 8) | low)
        if value > 32768:
            value = value - 65536
        return value
    
    def get_gyro_data(self):
        """Get gyroscope data in degrees/second"""
        gyro_x = self.read_raw_data(0x43) / 131.0 - self.gyro_offset_x
        gyro_y = self.read_raw_data(0x45) / 131.0 - self.gyro_offset_y
        gyro_z = self.read_raw_data(0x47) / 131.0 - self.gyro_offset_z
        return gyro_x, gyro_y, gyro_z
    
    def get_accel_data(self):
        """Get accelerometer data in g"""
        accel_x = self.read_raw_data(0x3B) / 16384.0 - self.accel_offset_x
        accel_y = self.read_raw_data(0x3D) / 16384.0 - self.accel_offset_y
        accel_z = self.read_raw_data(0x3F) / 16384.0 - self.accel_offset_z
        return accel_x, accel_y, accel_z
    
    def calibrate(self, samples=1000):
        """Calibrate MPU6050 - call when car is stationary"""
        print("Calibrating MPU6050... Keep the car stationary!")
        
        gyro_x_sum = gyro_y_sum = gyro_z_sum = 0
        accel_x_sum = accel_y_sum = accel_z_sum = 0
        
        for i in range(samples):
            gyro_x, gyro_y, gyro_z = self.get_gyro_data()
            accel_x, accel_y, accel_z = self.get_accel_data()
            
            gyro_x_sum += gyro_x
            gyro_y_sum += gyro_y
            gyro_z_sum += gyro_z
            accel_x_sum += accel_x
            accel_y_sum += accel_y
            accel_z_sum += accel_z
            
            time.sleep(0.001)
            
            if i % 100 == 0:
                print(f"Calibration progress: {i}/{samples}")
        
        self.gyro_offset_x = gyro_x_sum / samples
        self.gyro_offset_y = gyro_y_sum / samples
        self.gyro_offset_z = gyro_z_sum / samples
        self.accel_offset_x = accel_x_sum / samples
        self.accel_offset_y = accel_y_sum / samples
        self.accel_offset_z = (accel_z_sum / samples) - 1.0  # Remove gravity
        
        print("Calibration complete!")
        print(f"Gyro offsets: X={self.gyro_offset_x:.3f}, Y={self.gyro_offset_y:.3f}, Z={self.gyro_offset_z:.3f}")


class RCCarController:
    """RC Car controller with gyroscope-based straight driving"""
    
    def __init__(self, esc_channel=0, servo_channel=1):
        # Initialize ServoKit for PCA9685
        self.kit = ServoKit(channels=16)
        
        # Channel assignments
        self.esc_channel = esc_channel
        self.servo_channel = servo_channel
        
        # ESC settings (adjust these for your ESC)
        self.esc_neutral = 90  # Neutral position (stopped)
        self.esc_min = 0       # Full reverse
        self.esc_max = 180     # Full forward
        
        # Steering servo settings
        self.steering_center = 90  # Center position
        self.steering_left_max = 60   # Maximum left turn
        self.steering_right_max = 120 # Maximum right turn
        
        # Control parameters
        self.target_angle = 0
        self.current_angle = 0
        self.max_speed = 110  # Adjust for your preference
        self.min_speed = 95   # Minimum speed to move
        
        # Proportional control parameters
        self.kp_steering = 2.0  # Proportional gain for steering correction
        self.kp_speed = 0.5     # Proportional gain for speed correction
        self.max_correction = 15  # Maximum steering correction in degrees
        
        # Initialize MPU6050
        self.mpu = MPU6050()
        
        # Control state
        self.running = False
        self.paused = True
        self.last_time = time.time()
        
        # Initialize servos to neutral
        self.set_speed(0)
        self.set_steering(0)
    
    def set_speed(self, speed_percent):
        """Set ESC speed (-100 to 100, 0 = stop)"""
        if speed_percent == 0:
            pulse = self.esc_neutral
        elif speed_percent > 0:
            # Forward: map 1-100 to neutral+1 to max
            pulse = int(self.esc_neutral + (speed_percent / 100.0) * (self.esc_max - self.esc_neutral))
        else:
            # Reverse: map -1 to -100 to neutral-1 to min
            pulse = int(self.esc_neutral + (speed_percent / 100.0) * (self.esc_neutral - self.esc_min))
        
        pulse = max(self.esc_min, min(self.esc_max, pulse))
        self.kit.servo[self.esc_channel].angle = pulse
    
    def set_steering(self, angle):
        """Set steering angle (-30 to +30 degrees, 0 = center)"""
        if angle > 0:  # Right turn
            pulse = self.steering_center + (angle / 30.0) * (self.steering_right_max - self.steering_center)
        else:  # Left turn
            pulse = self.steering_center + (angle / 30.0) * (self.steering_center - self.steering_left_max)
        
        pulse = max(self.steering_left_max, min(self.steering_right_max, pulse))
        self.kit.servo[self.servo_channel].angle = pulse
    
    def calibrate(self):
        """Calibrate the MPU6050"""
        self.mpu.calibrate()
        self.current_angle = 0
        self.target_angle = 0
    
    def update_angle(self):
        """Update current angle from gyroscope data"""
        current_time = time.time()
        dt = current_time - self.last_time
        self.last_time = current_time
        
        # Get gyroscope data
        gyro_x, gyro_y, gyro_z = self.mpu.get_gyro_data()
        
        # Get accelerometer data for angle correction
        accel_x, accel_y, accel_z = self.mpu.get_accel_data()
        
        # Calculate angle from accelerometer
        accel_angle = math.atan2(accel_y, accel_x) * 180 / math.pi
        
        # Integrate gyroscope data
        self.current_angle += gyro_z * dt
        
        # Complementary filter (weighted average)
        alpha = 0.98  # Weight for gyroscope data
        self.current_angle = alpha * self.current_angle + (1 - alpha) * accel_angle
    
    def proportional_control_steering(self, angle_error):
        """Calculate steering correction using proportional control"""
        # Proportional control: correction proportional to error
        correction = self.kp_steering * angle_error
        
        # Limit maximum correction
        correction = max(-self.max_correction, min(self.max_correction, correction))
        
        return correction
    
    def drive_straight(self, speed_percent=30):
        """Drive straight using gyroscope feedback"""
        if self.paused:
            return
        
        self.update_angle()
        
        # Calculate angle error
        angle_error = self.target_angle - self.current_angle
        
        # Calculate steering correction
        steering_correction = self.proportional_control_steering(angle_error)
        
        # Apply steering correction
        self.set_steering(steering_correction)
        
        # Set speed
        self.set_speed(speed_percent)
    
    def turn_to_angle(self, target_angle, max_angular_velocity=30):
        """Turn to a specific angle using proportional control"""
        self.target_angle = target_angle
        
        while abs(self.target_angle - self.current_angle) > 2:  # 2-degree tolerance
            if self.paused:
                break
                
            self.update_angle()
            angle_error = self.target_angle - self.current_angle
            
            # Proportional control for angular velocity
            target_angular_velocity = min(max_angular_velocity, abs(angle_error) * 0.5)
            
            # Determine turn direction
            if angle_error > 0:  # Turn right
                self.set_steering(25)
                self.set_speed(15)
            else:  # Turn left
                self.set_steering(-25)
                self.set_speed(15)
            
            time.sleep(0.02)  # 50Hz control loop
        
        # Stop turning
        self.set_steering(0)
        self.set_speed(0)
        time.sleep(0.1)
    
    def control_loop(self):
        """Main control loop running in separate thread"""
        while self.running:
            if not self.paused:
                self.drive_straight()
            time.sleep(0.02)  # 50Hz control loop
    
    def start(self):
        """Start the control system"""
        self.running = True
        self.control_thread = threading.Thread(target=self.control_loop)
        self.control_thread.daemon = True
        self.control_thread.start()
    
    def stop(self):
        """Stop the control system"""
        self.running = False
        self.set_speed(0)
        self.set_steering(0)
    
    def pause(self):
        """Pause/unpause the system"""
        self.paused = not self.paused
        if self.paused:
            self.set_speed(0)
            self.set_steering(0)
    
    def get_info(self):
        """Get current system information"""
        gyro_x, gyro_y, gyro_z = self.mpu.get_gyro_data()
        return {
            'current_angle': self.current_angle,
            'target_angle': self.target_angle,
            'angle_error': self.target_angle - self.current_angle,
            'gyro_z': gyro_z,
            'paused': self.paused
        }


def main():
    """Main function for testing"""
    print("RC Car with MPU6050 Gyroscope Control")
    print("Commands: w=forward, s=stop, a=turn left, d=turn right, c=calibrate, i=info, p=pause, q=quit")
    
    # Initialize car controller
    car = RCCarController(esc_channel=0, servo_channel=1)
    
    # Calibrate MPU6050
    print("\nCalibrating MPU6050...")
    car.calibrate()
    
    # Start control system
    car.start()
    
    try:
        while True:
            command = input("\nEnter command: ").lower().strip()
            
            if command == 'q':
                break
            elif command == 'w':
                print("Moving forward...")
                car.paused = False
            elif command == 's':
                print("Stopping...")
                car.pause()
            elif command == 'a':
                print("Turning left 90 degrees...")
                car.turn_to_angle(car.target_angle + 90)
            elif command == 'd':
                print("Turning right 90 degrees...")
                car.turn_to_angle(car.target_angle - 90)
            elif command == 'c':
                print("Calibrating...")
                car.calibrate()
            elif command == 'p':
                car.pause()
                status = "Paused" if car.paused else "Resumed"
                print(f"System {status}")
            elif command == 'i':
                info = car.get_info()
                print(f"Current Angle: {info['current_angle']:.2f}°")
                print(f"Target Angle: {info['target_angle']:.2f}°")
                print(f"Angle Error: {info['angle_error']:.2f}°")
                print(f"Gyro Z: {info['gyro_z']:.2f}°/s")
                print(f"Status: {'Paused' if info['paused'] else 'Running'}")
            else:
                print("Unknown command")
    
    except KeyboardInterrupt:
        print("\nShutting down...")
    
    finally:
        car.stop()
        print("System stopped")


if __name__ == "__main__":
    main()
