'''
Created on 23.08.2024

@author: mrina
'''
from sklearn import preprocessing
from robodk import robolink    # RoboDK API
from robodk import robomath    # Robot toolbox
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# The following 2 lines keep your code compatible with older versions or RoboDK:
from robodk import *      # RoboDK API
from robolink import *    # Robot toolbox      
from decimal import Decimal     
import numpy as np
import psycopg2
import os
import sys
import re
import json
import socket
import threading
import time

def euclidean_distance(point1, point2):
    point1 = np.array(point1)
    point2 = np.array(point2)
    return np.linalg.norm(point2 - point1)
    '''
    point1 = np.array(point1)
    point2 = np.array(point2)
    #print(f"point1 shape: {point1.shape}, point2 shape: {point2.shape}")  # Debug print
    
    if point2.ndim == 2 and point2.shape[0] == point1.shape[0]:
        # Subtract point1 from each column of point2
        result = point2 - point1[:, np.newaxis]  # point1 needs to be reshaped for broadcasting
        
        # Calculate Euclidean distance for each column (axis=0)
        distances = np.linalg.norm(result, axis=0)
        return distances
    else:
        raise ValueError("Shape mismatch: point1 and point2 are not compatible for distance calculation")

    #return np.linalg.norm(point2 - point1)
    '''
try:
    connection = psycopg2.connect(
    dbname="trial",
    user="postgres",
    password="fks",
    host="localhost",
    port="5432"
    )
    cursor_robot = connection.cursor()
    cursor_sensor = connection.cursor()
    cursor_robot_1 = connection.cursor()
    cursor_sensor_1 = connection.cursor() # for the transformed values

    # Query the data and the second last element as the sensor is triggered twice.
    cursor_sensor.execute(f"""SELECT id, konkave0, konvex0, konkave1, konvex1 FROM Keyence_LJX_8200_3 defects ORDER BY id DESC OFFSET 1 LIMIT 1""")
    rows_sensor = cursor_sensor.fetchall()
    for row_sensor in rows_sensor:
        #print(row_sensor)
        
        id, konkave0_def, konvex0_def, konkave1_def, konvex1_def = row_sensor
    
        # Converting Decimal values to float
        konkave0_def = float(konkave0_def) if isinstance(konkave0_def, Decimal) else konkave0_def
        konvex0_def = float(konvex0_def) if isinstance(konvex0_def, Decimal) else konvex0_def
        konkave1_def = float(konkave1_def) if isinstance(konkave1_def, Decimal) else konkave1_def
        konvex1_def = float(konvex1_def) if isinstance(konvex1_def, Decimal) else konvex1_def

        # Printing individual values
        print(f"id: {id}")
        print(f"konkave0_def: {konkave0_def}")
        print(f"konvex0_def: {konvex0_def}")
        print(f"konkave1_def: {konkave1_def}")
        print(f"konvex1_def: {konvex1_def}")
        
    cursor_sensor_1.execute(f"""SELECT id, defect_1_x, defect_1_y, defect_2_x, defect_2_y, defect_1_z, defect_2_z FROM Keyence_LJX_8200_defects_2 ORDER BY id DESC LIMIT 1""")
    rows_sensor = cursor_sensor_1.fetchall()
    for row_sensor in rows_sensor:
        #print(row_sensor)
        id, x0_def, y0_def, x1_def, y1_def, z0_def, z1_def = row_sensor
    
        # Converting Decimal values to float
        x0_def = float(x0_def) if isinstance(x0_def, Decimal) else x0_def
        y0_def = float(y0_def) if isinstance(y0_def, Decimal) else y0_def
        x1_def = float(x1_def) if isinstance(x1_def, Decimal) else x1_def
        y1_def = float(y1_def) if isinstance(y1_def, Decimal) else y1_def
        z0_def = float(z0_def) if isinstance(z0_def, Decimal) else z0_def
        z1_def = float(z1_def) if isinstance(z1_def, Decimal) else z1_def   
        
    cursor_robot.execute(f"""SELECT x_act, y_act, z_act FROM kuka_kr_120_r_2700_2_9_7""")
    rows_robot = cursor_robot.fetchall()
    # Separate the data into x, y, and z lists
    # Convert Decimal to float and separate the data into x, y, and z lists
    x_act = []
    y_act = []
    z_act = []
    #print('len rows_robot', len(rows_robot))
    for row in rows_robot[0:1000]:
        x_val, y_val, z_val = row
        x_act.append(float(x_val))
        y_act.append(float(y_val))
        z_act.append(float(z_val))   
        
        
except Exception as error:
        print(f"Error: {error}")
finally:
    # Close the connection
    if cursor_sensor:
        cursor_sensor.close()
    if connection:
        connection.close()
       
points_defects =    [(x0_def, y0_def, z0_def),
        (x1_def, y1_def, z1_def)
        ]
# Step 2: Extract the coordinates
x_coords_defects = [point[0] for point in points_defects]
y_coords_defects = [point[1] for point in points_defects]
z_coords_defects = [point[2] for point in points_defects]


points_robot = [(x_act, y_act, z_act)]




for i in range(0,len(points_robot)):
    x_coords_robot = [point[0] for point in points_robot]
    y_coords_robot = [point[1] for point in points_robot]
    z_coords_robot = [point[2] for point in points_robot]
    
print('x1_def,x0_def,y1_def,y0_def,z0_def,z1_def',x1_def,' ',x0_def,' ',y1_def,' ',y0_def,' ',z0_def,' ',z1_def)
distance = math.sqrt((x1_def - x0_def)**2 + (y1_def - y0_def)**2 + (z1_def - z0_def)**2)
print('Distance: ', distance)    

# Find the smallest distance between points_def and points_act
min_distance = float('inf')
closest_defect_point = None
closest_robot_point = None

# Iterate over each defect point
for point_def in points_defects:
    # Iterate over each robot point
    for i in range(len(x_act)):
        point_rob = (x_act[i], y_act[i], z_act[i])  # Extract the current robot point

        # Calculate the Euclidean distance between the defect point and the current robot point
        distance = euclidean_distance(point_def, point_rob)

        # Check if this distance is the smallest encountered so far
        if distance < min_distance:
            min_distance = distance
            closest_defect_point = point_def
            closest_robot_point = point_rob

print('Smallest Distance: ', min_distance)
print('Closest Defect Point: ', closest_defect_point)
print('Closest Robot Point: ', closest_robot_point)   

min_distance_threshold = 0   # Minimum allowed distance
max_distance_threshold = 20.0  # Maximum allowed distance

# Check if the minimum distance is within the specified range
if min_distance_threshold <= min_distance <= max_distance_threshold:
    print(f"The smallest distance {min_distance:.2f} is within the range of {min_distance_threshold:.2f} to {max_distance_threshold:.2f}.")
    # Calculate the percentage
    scaled_percentage = ((min_distance - min_distance_threshold) / 
                         (max_distance_threshold - min_distance_threshold)) * 100
    # Now scale this percentage to the range [0, pi/2]
    scaled_angle = (scaled_percentage / 100) * (math.pi / 2)
    # Calculate the cosine of the scaled angle
    cosine_value = math.cos(scaled_angle)
    # Scale cosine values to percentage
    percentage_value = cosine_value * 100
    # Scale the percentage values to the range [0, 5]
    scaled_to_5 = (percentage_value / 100) * 30

    print(f"Scaled Distance: {scaled_percentage:.2f}%")
    print(f"Scaled Angle: {scaled_angle:.4f} radians")
    print(f"Cosine of Scaled Angle: {cosine_value:.4f}")
    print(f"Scaled cosine_values:  {percentage_value:.2f}%")
    print(f"Scaled speed difference:  {scaled_to_5:.2f}%")
    
else:
    print(f"The smallest distance {min_distance:.2f} is outside the range of {min_distance_threshold:.2f} to {max_distance_threshold:.2f}.")

   
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')


# Plot Dataset 1 points
ax.scatter(x_coords_defects, y_coords_defects, z_coords_defects, c='g', marker='o', label='Defects')
ax.plot(x_coords_defects, y_coords_defects, z_coords_defects, color='b')

# Plot Dataset 2 points
ax.scatter(x_coords_robot, y_coords_robot, z_coords_robot, c='r', marker='o', label='Robot Position')

# Plot the closest defect point
ax.scatter(closest_defect_point[0], closest_defect_point[1], closest_defect_point[2], c='blue', marker='x', s=100, label='Closest Defect Point')

# Plot the closest robot point
ax.scatter(closest_robot_point[0], closest_robot_point[1], closest_robot_point[2], c='purple', marker='^', s=100, label='Closest Robot Point')

# Draw a line connecting the closest defect and robot points
ax.plot([closest_defect_point[0], closest_robot_point[0]],
        [closest_defect_point[1], closest_robot_point[1]],
        [closest_defect_point[2], closest_robot_point[2]], color='black', linestyle='--', label='Distance Line')
# Set labels for the axes
ax.set_xlabel('X Label')
ax.set_ylabel('Y Label')
ax.set_zlabel('Z Label')
# Add a legend to distinguish between the datasets
ax.legend()

# Show the plot
plt.show()

