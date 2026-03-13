'''
Created on 05.08.2024

@author: mrina
'''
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

    # Query the data
    cursor_sensor.execute(f"""SELECT id, x0, y0, x1, y1, z0, z1 FROM Keyence_LJX_8200_3 defects ORDER BY id DESC LIMIT 1""")
    rows_sensor = cursor_sensor.fetchall()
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
        
        # Printing individual values
        #print(f"id: {id}")
        #print(f"x0_def: {x0_def}")
        #print(f"y0_def: {y0_def}")
        #print(f"x1_def: {x1_def}")
        #print(f"y1_def: {y1_def}")
        #print(f"z0_def: {z0_def}")
        #print(f"z1_def: {z1_def}")
    # Unpacking the tuple into individual variables
    cursor_robot.execute(f"""SELECT x_act, y_act, z_act FROM kuka_kr_120_r_2700_2_9_7""")
    rows_robot = cursor_robot.fetchall()
    # Separate the data into x, y, and z lists
    # Convert Decimal to float and separate the data into x, y, and z lists
    x_act = []
    y_act = []
    z_act = []
    print('len rows_robot', len(rows_robot))
    for row in rows_robot[0:1000]:
        x_val, y_val, z_val = row
        x_act.append(float(x_val))
        y_act.append(float(y_val))
        z_act.append(float(z_val))

    
    '''
    cursor_robot_1.execute(f"""SELECT x_act, y_act, z_act FROM kuka_kr_120_r_2700_2_9_7""")
    rows_robot_1 = cursor_robot_1.fetchall()
    
    for row in rows_robot_1:
        #print(row)
        x ,y ,z = rows_robot_1[0]
        x = float(x)
        y = float(y)
        z = float(z)
        #print(x)
        #print(y)
        #print(z)
    '''   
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

#print('len points_robot', len(points_robot[0][0]))


print('x1_def,x0_def,y1_def,y0_def,z0_def,z1_def',x1_def,' ',x0_def,' ',y1_def,' ',y0_def,' ',z0_def,' ',z1_def)
distance = math.sqrt((x1_def - x0_def)**2 + (y1_def - y0_def)**2 + (z1_def - z0_def)**2)
print('Distance: ', distance)

#distance_def_1_between_point =  math.sqrt((x0_def-x_act)**2 + (y0_def-y_act)**2 + (z0_def-z_act)**2)
#print('distance_def_1_between_point ', distance_def_1_between_point)


# Find the smallest distance between points_def and points_act
min_distance = float('inf')
closest_points = (None, None)

for point_def in points_defects:
    for point_rob in points_robot:
        distance = euclidean_distance(point_def, point_rob)
        if np.any(distance < min_distance):
            min_distance = distance
            closest_points = (point_def, point_rob)

print('Smallest Distance: ', min_distance)
print('Closest Points: ', closest_points)


points_closestP=    [   (x0_def, y0_def, z0_def),
                        (x1_def, y1_def, z1_def)
                    ]
    # Step 2: Extract the coordinates
x_coords_closestP = [point[0] for point in points_closestP]
y_coords_closestP = [point[1] for point in points_closestP]
z_coords_closestP = [point[2] for point in points_closestP]


# Create a 3D plot
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')


# Plot Dataset 1 points
ax.scatter(x_coords_defects, y_coords_defects, z_coords_defects, c='g', marker='o', label='Defects')
#ax.plot(x_coords_defects, y_coords_defects, z_coords_defects, color='b')

# Plot Dataset 2 points
ax.scatter(x_coords_robot, y_coords_robot, z_coords_robot, c='r', marker='o', label='Robot Position')

# Plot Dataset 2 points
ax.scatter(closest_points[0][0], closest_points[0][1], closest_points[0][2], c='b', marker='o', label='Closest Points')

# Set labels for the axes
ax.set_xlabel('X Label')
ax.set_ylabel('Y Label')
ax.set_zlabel('Z Label')

# Add a legend to distinguish between the datasets
ax.legend()

# Show the plot
plt.show()


#Function to calculate the Euclidean distance between two points























'''
# Step 3: Create a 3D plot
fig = plt.figure()
ax1 = fig.add_subplot(111, projection='3d')

# Step 4: Plot the points
ax1.scatter(x_coords, y_coords, z_coords, c='g', marker='o', label='Dataset 1')

# Step 5: Set labels for the axes
ax1.set_xlabel('X Label')
ax1.set_ylabel('Y Label')
ax1.set_zlabel('Z Label')

# Step 6: Optionally, connect the points with a line
ax1.plot(x_coords, y_coords, z_coords, color='b')

# Step 7: Show the plot
#plt.show()

distance = math.sqrt((x1_def - x0_def)**2 + (y1_def - y0_def)**2 + (z1_def - z0_def)**2)
print('Distance: ', distance)
#################################################################################################
# Plot the points in 3D
fig = plt.figure()
ax2 = fig.add_subplot(111, projection='3d')
ax2.scatter(x_act, y_act, z_act, c='r', marker='o', label='Dataset 2')

# Label the axes
ax2.set_xlabel('X Label')
ax2.set_ylabel('Y Label')
ax2.set_zlabel('Z Label')

# Show the plot
plt.show()
'''



'''
# Create grid of points
x = np.linspace(-1500, 1500, 100)
y = np.linspace(-500, 500, 100)
x, y = np.meshgrid(x, y)
z = np.cos(np.sqrt(x**2 + y**2))

# Create a 3D plot
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

# Plot the surface
ax.plot_surface(x, y, z, cmap='viridis')

# Add labels
ax.set_xlabel('X axis')
ax.set_ylabel('Y axis')
ax.set_zlabel('Z axis')

# Show plot
plt.show()
'''