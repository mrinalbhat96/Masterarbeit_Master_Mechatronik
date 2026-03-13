import math
import psycopg2
from decimal import Decimal

# Function to calculate Euclidean distance between two points
def euclidean_distance(point1, point2):
    return math.sqrt(
        (point1[0] - point2[0])**2 +
        (point1[1] - point2[1])**2 +
        (point1[2] - point2[2])**2
    )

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

    # Query the last row from the sensor table
    cursor_sensor.execute("SELECT id, defect_1_x, defect_1_y, defect_1_z FROM Keyence_LJX_8200_defects ORDER BY id DESC LIMIT 1")
    rows_sensor = cursor_sensor.fetchall()
    formatted_sensor_rows = [(int(row[0]), float(row[1]), float(row[2]), float(row[3])) for row in rows_sensor]
    #print("Last row from Sensor:", formatted_sensor_rows)
    cursor_sensor.execute("SELECT id, defect_2_x, defect_2_y, defect_2_z FROM Keyence_LJX_8200_defects ORDER BY id DESC LIMIT 1")
    rows_sensor_1 = cursor_sensor.fetchall()
    formatted_sensor_rows_1 = [(int(row[0]), float(row[1]), float(row[2]), float(row[3])) for row in rows_sensor_1]
    # Extract the sensor id and point
    sensor_id, sensor_point = formatted_sensor_rows[0][0], formatted_sensor_rows[0][1:]
    sensor_id_1, sensor_point_1 = formatted_sensor_rows_1[0][0], formatted_sensor_rows_1[0][1:]

    # Query the data from the robot tablee
    cursor_robot.execute("SELECT id, x_act, y_act, z_act FROM kuka_kr_120_r_2700_2_9_1")
    rows_robot = cursor_robot.fetchall()
    formatted_robot_rows = [(int(row[0]), float(row[1]), float(row[2]), float(row[3])) for row in rows_robot]
    #print("Data from robot:", formatted_robot_rows)
    #print("Data from robot:", formatted_robot_rows)

    # Find the closest row in the robot table to the sensor point
    closest_row = None
    min_distance = float('inf')
    print('min_distance ', min_distance)

    for robot_row in formatted_robot_rows:
        robot_id, robot_point = robot_row[0], robot_row[1:]
        distance = euclidean_distance(sensor_point, robot_point)
        if distance < min_distance:
            min_distance = distance
            closest_row = robot_row

    # Print out the closest row and its distance
    if closest_row:
        closest_id, closest_coords = closest_row[0], closest_row[1:]
        print("Closest row in the robot table to the last row in the sensor table:")
        print(f"ID: {closest_id}")
        print(f"Coordinates: {closest_coords}")
        print(f"Distance: {min_distance}")
    else:
        print("No rows found in the robot table")

except Exception as error:
    print(f"Error: {error}")
finally:
    # Close the connections
    if cursor_sensor:
        cursor_sensor.close()
    if cursor_robot:
        cursor_robot.close()
    if connection:
        connection.close()
