'''
Created on 02.07.2024

@author: mrina
'''
from robodk import robolink    # RoboDK API
from robodk import robomath    # Robot toolbox

# The following 2 lines keep your code compatible with older versions or RoboDK:
from robodk import *      # RoboDK API
from robolink import *    # Robot toolbox

import numpy as np
import os
import sys
import re
import json

import socket
import threading
import time
# Initialize an empty list to store the transformation matrix
transform_matrix = []
file_path = 'C:/Users/mrina/OneDrive/Desktop/Transformation_vector.txt'
with open('C:/Users/mrina/OneDrive/Desktop/Transformation_vector.txt', 'r') as file:
    # Read the contents of the file
    contents = file.read()
    #print(contents)
####
    #temp_mat4x4 = KUKA_2_Pose(temp_CoordList)
    # Function to extract matrix from the given text content
def extract_matrix_from_text(text):
    # Extracting the matrix part using regular expressions
    match = re.search(r'\[\[(.*?)\]\]', text, re.DOTALL)
    if not match:
        raise ValueError("Matrix not found in the provided text.")
    
    matrix_str = match.group(1)
    
    # Splitting the matrix string into rows
    rows = matrix_str.strip().split('], [')
    
    # Converting rows into a list of lists of floats
    matrix = []
    for row in rows:
        # Remove any extraneous characters and split by comma
        matrix.append([float(num) for num in re.findall(r'-?\d+\.\d+', row)])
    
    return matrix

# Function to read the file and extract the matrix
def read_matrix_from_file(file_path):
    with open(file_path, 'r') as file:
        content = file.read()
    return extract_matrix_from_text(content)

# Read the matrix from the specified file
matrix = read_matrix_from_file(file_path)

# Optional: Convert to a NumPy array
#matrix_np = np.array(matrix)

# Printing the matrix to verify
#print("Extracted Matrix:")
#for row in matrix:
#   print(row)

# Printing the NumPy array (if used)
#print("\nNumPy Array:")
#print(matrix_np)
# Optional: Convert to a NumPy array and reshape to 4x4
'''
matrix_np = np.array(matrix).reshape(4, 4)
_Sensor = np.arrayT1([
    [0.000, 0.000, -1.000, -80],
    [1.00, 0.000, 0.000, 215],
    [0.000, 1.000, 0.000, -5],
    [0.000, 0.000, 0.000, 1.000]
])
'''
# Printing the matrix to verify
#print("Extracted Matrix:")
#for row in matrix:
# print(row)

# Printing the NumPy array (if used)
#print("\nNumPy Array:")
#print(matrix_np)

# Printing the matrix to verify with desired formatting
#print("Extracted Matrix:")
#for row in matrix:
    #formatted_row = ["{:.6f}".format(num) for num in row]
    #print(formatted_row)

# Printing the NumPy array with desired formatting
#print("\nNumPy Array:")
#print(np.array([[float("{:.6f}".format(num)) for num in row] for row in matrix_np]))
#Transformation_1    = np.matmul(matrix_np, T1_Sensor)
#Transformation_1    = T1_Sensor * matrix_np
file_path_1 = 'C:/Users/mrina/OneDrive/Desktop/Textdokument (neu) (3).txt'
with open('C:/Users/mrina/OneDrive/Desktop/Textdokument (neu) (3).txt', 'r') as file:
    json_data = file.read()
    print(json_data)    
# Parse the JSON data
parsed_data = json.loads(json_data)
# Print the parsed data (optional)
print(parsed_data)
# Extract the rows part
rows = parsed_data['rows']
# Print the extracted rows
print(rows)
if rows:
    x0 = rows[0]['x0']
    y0 = rows[0]['y0']
    x1 = rows[0]['x1']
    y1 = rows[0]['y1']
    z0 = rows[0]['z0']
    z1 = rows[0]['z1']
x0_def = float(x0)
y0_def = float(y0)
x1_def = float(x1)
y1_def = float(y1)
z0_def = float(z0)
z1_def = float(z1)    
print(f"x0: {x0_def}")
print(f"y0: {y0_def}")
print(f"x1: {x1_def}")
print(f"y1: {y1_def}")
print(f"z0: {z0_def}")
print(f"z1: {z1_def}")
Sensor_transformation_1 = np.array([
    [1, 0, 0, x0_def-40,],
    [0, 1, 0, y0_def,   ],
    [0, 0, 1, z0_def,   ],
    [0, 0, 0, 1,        ]
    ])
print(Sensor_transformation_1)
Sensor_transformation_2 = np.array([
    [1, 0, 0, x1_def-40,],
    [0, 1, 0, y1_def,   ],
    [0, 0, 1, z1_def,   ],
    [0, 0, 0, 1,        ]
    ])
print(Sensor_transformation_2)

