#!/usr/bin/env python3
# Copyright (c) 2023 José Miguel Guerrero Hernández
#
# Licensed under the Attribution-ShareAlike 4.0 International (CC BY-SA 4.0) License;
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://creativecommons.org/licenses/by-sa/4.0/
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import rclpy
from rclpy.node import Node
from mocap4r2_msgs.msg import RigidBodies
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import csv
import os


class PoseCollectorNode(Node):
    def __init__(self):
        super().__init__('pose_collector_node')
        
        # Declare parameters
        self.declare_parameter('save_to_csv', True)
        self.declare_parameter('csv_directory', os.path.expanduser('~/mocap_data'))
        self.declare_parameter('aria_rigid_body_name', 'aria_2.aria_2')
        self.declare_parameter('exo_rigid_body_name', 'exosense202410.exosense202410')
        
        self.save_to_csv = self.get_parameter('save_to_csv').value
        self.csv_directory = self.get_parameter('csv_directory').value
        self.aria_rb_name = self.get_parameter('aria_rigid_body_name').value
        self.exo_rb_name = self.get_parameter('exo_rigid_body_name').value
        
        self.subscription = self.create_subscription(
            RigidBodies,
            '/rigid_bodies',
            self.rigid_bodies_callback,
            10)
        
        # Dictionary to store paths for each rigid body
        self.paths = {}
        # Dictionary to store publishers for each rigid body
        self.path_publishers = {}
        # Dictionary to store CSV file handles
        self.csv_files = {}
        self.csv_writers = {}
        # Dictionary to store counters for each rigid body
        self.counters = {}
        # Track message count for logging
        self.message_count = 0
        
        # Create CSV directory if it doesn't exist
        if self.save_to_csv:
            os.makedirs(self.csv_directory, exist_ok=True)
            self.get_logger().info(f'Saving CSV files to: {self.csv_directory}')
            
            # Create the two CSV files
            self.create_csv_file(self.aria_rb_name, 'vicon_aria_gt.csv')
            self.create_csv_file(self.exo_rb_name, 'vicon_exo_gt.csv')
        
        self.get_logger().info('Pose Collector Node started')
        self.get_logger().info('Waiting for messages on /rigid_bodies...')
    
    def sanitize_name(self, name):
        """Replace invalid characters in topic names with underscores."""
        return name.replace('.', '_').replace('-', '_').replace(' ', '_')
    
    def create_csv_file(self, rb_name, filename):
        """Create a CSV file for a rigid body."""
        csv_path = os.path.join(self.csv_directory, filename)
        
        csv_file = open(csv_path, 'w', newline='')
        csv_writer = csv.writer(csv_file, delimiter=',')
        
        # Write header with # prefix as a single string
        csv_file.write('# counter,sec,nsec,x,y,z,qx,qy,qz,qw\n')
        
        self.csv_files[rb_name] = csv_file
        self.csv_writers[rb_name] = csv_writer
        self.counters[rb_name] = 0
        
        self.get_logger().info(f'Created CSV file: {csv_path}')
    
    def write_pose_to_csv(self, rb_name, header, pose):
        """Write a pose to the CSV file."""
        if rb_name not in self.csv_writers:
            return  # Only write to predefined files
        
        self.counters[rb_name] += 1
        
        self.csv_writers[rb_name].writerow([
            self.counters[rb_name],
            header.stamp.sec,
            header.stamp.nanosec,
            pose.position.x,
            pose.position.y,
            pose.position.z,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        ])
        
        # Flush periodically to ensure data is written
        if self.counters[rb_name] % 100 == 0:
            self.csv_files[rb_name].flush()
    
    def rigid_bodies_callback(self, msg):
        self.message_count += 1
        
        # Process each rigid body
        for rb in msg.rigidbodies:
            rb_name = rb.rigid_body_name
            rb_name_sanitized = self.sanitize_name(rb_name)
            
            # Create path and publisher for new rigid bodies
            if rb_name not in self.paths:
                self.paths[rb_name] = Path()
                # Use the frame_id from the message header
                self.paths[rb_name].header.frame_id = msg.header.frame_id
                
                topic_name = f'/collected_poses/{rb_name_sanitized}'
                self.path_publishers[rb_name] = self.create_publisher(
                    Path,
                    topic_name,
                    10)
                
                self.get_logger().info(f'Created new path publisher for "{rb_name}": {topic_name} in frame "{msg.header.frame_id}"')
            
            # Create a PoseStamped from the rigid body pose
            pose_stamped = PoseStamped()
            pose_stamped.header = msg.header
            pose_stamped.pose = rb.pose
            
            # Add to the specific rigid body's path (keeping all poses)
            self.paths[rb_name].poses.append(pose_stamped)
            
            # Save to CSV if enabled (only for aria and exo)
            if self.save_to_csv and rb_name in [self.aria_rb_name, self.exo_rb_name]:
                self.write_pose_to_csv(rb_name, msg.header, rb.pose)
            
            # Update path header to match the message header exactly
            self.paths[rb_name].header = msg.header
            
            # Publish immediately
            self.path_publishers[rb_name].publish(self.paths[rb_name])
        
        # Log summary periodically
        if self.message_count % 1000 == 0:
            total_poses = sum(len(path.poses) for path in self.paths.values())
            self.get_logger().info(f'Tracking {len(self.paths)} rigid bodies, Total poses: {total_poses}')
    
    def __del__(self):
        """Close all CSV files on cleanup."""
        for csv_file in self.csv_files.values():
            csv_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = PoseCollectorNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Close CSV files
        for csv_file in node.csv_files.values():
            csv_file.close()
        node.get_logger().info('CSV files closed')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()