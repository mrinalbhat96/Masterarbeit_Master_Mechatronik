'''
Created on 31.05.2024

@author: mrina
'''

# Type help("robodk.robolink") or help("robodk.robomath") for more information
# Press F5 to run the script
# Documentation: https://robodk.com/doc/en/RoboDK-API.html
# Reference:     https://robodk.com/doc/en/PythonAPI/robodk.html
# Note: It is not required to keep a copy of this file, your Python script is saved with your RDK project
from robodk import robolink    # RoboDK API
from robodk import robomath    # Robot toolbox

# The following 2 lines keep your code compatible with older versions or RoboDK:
from robodk import *      # RoboDK API
from robolink import *    # Robot toolbox      
from decimal import Decimal  
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D   
import numpy as np
import psycopg2
import os
import sys
import re
import json
import socket
import threading
import time
from pickle import TRUE


g_data              = None
g_POS_ACT           = None
g_POS_ACT_MES       = None
g_TORQUE_AXIS_ACT   = None
g_OV_PRO            = None
prev_g_OV_PRO       = None
g_AllData           = None

temp_POS_ACT            = None
temp_POS_ACT_MES        = None
temp_TORQUE_AXIS_ACT    = None
temp_OV_PRO             = None
temp_AllData            = None
temp_CoordList          = []
temp_KUKACoord          = []
temp_matrix_transfer    = []
temp_cnt                = 0
Defect_Matrix_1         = np.eye(4,4)
Defect_Matrix_2         = np.eye(4,4)

global g_TriggerFlag
global g_TriggerFlagUp    
global g_TriggerFlagDown  
#global g_Correction

def tcp_server():
    host = '171.31.1.123'
    port = 3000

    server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server_socket.bind((host, port))
    server_socket.listen(5)     #1

    print("TCP server is listening on port", port)

    global g_data
    while True:
        client_socket, client_address = server_socket.accept()
        print("Connected by", client_address)

        while True:
            g_data     = client_socket.recv(1024)
            #g_data         = readdata
            #data = data.decode('utf-8')
            #data = float(data[0:6])
            if not g_data:
                break
            #print("Received number:", g_data)
             

        print("Connection closed by", client_address)
        client_socket.close()
        
def SetRobotSpeed(m_SpeedDiffProz,m_CommSpeedProz):
    str_temp        = str(abs(int(m_SpeedDiffProz + m_CommSpeedProz)))
    str_temp_OV_PRO = "SET $OV_PRO " + str_temp
    robot.setParam("Driver", str_temp_OV_PRO)
    
    print('str_temp_OV_PRO=',str_temp_OV_PRO)
    
def get_ALL_DATA():  #POS_ACT_MES
    print("Info get all Data")
    InpData1 = None
    InpData2 = None
    InpData3 = None

    #global g_AllData
    global g_OV_PRO
    global g_POS_ACT
    global g_POS_ACT_All
    global gstr_POS_ACT_All
    global g_POS_ACT_MES
    global g_TORQUE_AXIS_ACT
    while True:
        g_OV_PRO    = robot.setParam("Driver", "GET $FLAG[1]")
        InpData1    = robot.setParam("Driver", "GET $POS_ACT")        # $POS_ACT.X
        InpData2    = robot.setParam("Driver", "GET $POS_ACT_MES")        # $POS_ACT.X
        InpData3    = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[]")
        if len(InpData1) > 0:
            [POS_ACT_X,POS_ACT_Y,POS_ACT_Z] = [InpData1.split(" ")[2][:-1], InpData1.split(" ")[4][:-1], InpData1.split(" ")[6][:-1]]
            g_POS_ACT                       = [float(POS_ACT_X),float(POS_ACT_Y),float(POS_ACT_Z)]
        if len(InpData2) > 0:
            [POS_ACT_MES_X,POS_ACT_MES_Y,POS_ACT_MES_Z] = [InpData2.split(" ")[2][:-1], InpData2.split(" ")[4][:-1], InpData2.split(" ")[6][:-1]]
            g_POS_ACT_MES                               = [float(POS_ACT_MES_X),float(POS_ACT_MES_Y),float(POS_ACT_MES_Z)]

        
        [TORQUE_AXIS_ACT1,TORQUE_AXIS_ACT2,TORQUE_AXIS_ACT3,TORQUE_AXIS_ACT4,TORQUE_AXIS_ACT5,TORQUE_AXIS_ACT6] = InpData3.split(" ")[:6]
        g_TORQUE_AXIS_ACT = [float(TORQUE_AXIS_ACT1),float(TORQUE_AXIS_ACT2),float(TORQUE_AXIS_ACT3),float(TORQUE_AXIS_ACT4),float(TORQUE_AXIS_ACT5),float(TORQUE_AXIS_ACT6)]

 
def get_POS_ACT():  #POS_ACT_MES
    print("Info get for $POS_ACT")
    InpData = None

    global g_POS_ACT
    while True:
        InpData                         = robot.setParam("Driver", "GET $POS_ACT")        # $POS_ACT.X
        if len(InpData) > 0:
            [POS_ACT_X,POS_ACT_Y,POS_ACT_Z] = [InpData.split(" ")[2][:-1], InpData.split(" ")[4][:-1], InpData.split(" ")[6][:-1]]
            g_POS_ACT                       = [float(POS_ACT_X),float(POS_ACT_Y),float(POS_ACT_Z)]
            time.sleep(0.05)  # Add delay here to slow down the loop iteration

def get_POS_ACT_MES():  #POS_ACT_MES
    print("Info get for $POS_ACT_MES")
    InpData = None

    global g_POS_ACT_MES
    while True:
        InpData                                     = robot.setParam("Driver", "GET $POS_ACT_MES")
        if len(InpData) > 0:
            [POS_ACT_MES_X,POS_ACT_MES_Y,POS_ACT_MES_Z] = [InpData.split(" ")[2][:-1], InpData.split(" ")[4][:-1], InpData.split(" ")[6][:-1]]
            g_POS_ACT_MES                               = [float(POS_ACT_MES_X),float(POS_ACT_MES_Y),float(POS_ACT_MES_Z)]

            time.sleep(0.3)  # Add delay here to slow down the loop iteration

def get_TORQUE_AXIS_ACT():
    print("Info get for $TORQUE_AXIS_ACT")
    InpData = None

    global g_TORQUE_AXIS_ACT
    while True:
        InpData = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[]")
        [TORQUE_AXIS_ACT1,TORQUE_AXIS_ACT2,TORQUE_AXIS_ACT3,TORQUE_AXIS_ACT4,TORQUE_AXIS_ACT5,TORQUE_AXIS_ACT6] = InpData.split(" ")[:6]
        g_TORQUE_AXIS_ACT = [float(TORQUE_AXIS_ACT1),float(TORQUE_AXIS_ACT2),float(TORQUE_AXIS_ACT3),float(TORQUE_AXIS_ACT4),float(TORQUE_AXIS_ACT5),float(TORQUE_AXIS_ACT6)]

        time.sleep(0.3)  # Add delay here to slow down the loop iteration
def get_OV_PRO():
    print("Info get for $OV_PRO")

    global g_OV_PRO
    while True:
        #g_OV_PRO        = robot.setParam("Driver", "GET $OV_PRO")
        g_OV_PRO        = robot.setParam("Driver", "GET $FLAG[1]")
        
        time.sleep(0.1)  # Add delay here to slow down the loop iterat
def write_in_txt_file(str_Data, m_path):
    f = open(m_path, 'w')
    f.write(str(str_Data) + "\n")
    f.close
def read_from_txt_file(m_path):
    f = open(m_path, 'r')
    try:
        #Read martrix from file
        a1 = float(f.readline())
        a2 = float(f.readline())
        a3 = float(f.readline())
        a4 = float(f.readline())
        b1 = float(f.readline())
        b2 = float(f.readline())
        b3 = float(f.readline())
        b4 = float(f.readline())
        c1 = float(f.readline())
        c2 = float(f.readline())
        c3 = float(f.readline())
        c4 = float(f.readline())
        d1 = float(f.readline())
        d2 = float(f.readline())
        d3 = float(f.readline())
        d4 = float(f.readline())
        #Create cam pose matrix
        mat = Mat([[a1],[a2],[a3],[a4],[b1],[b2],[b3],[b4]])
    except Exception as e:
        mat = Mat([[0],[0],[0],[0],[0],[0],[0],[0]])
    f.close()
    return mat
def RobotSectionMove(m_PosName, m_OVPRO, m_MovementType):
        m_target    = RDK.Item( m_PosName )
        m_target.Pose()
        m_target.setParam("Recalculate")
        m_approach  = m_target.Pose()
        robot.setParam("Driver", m_OVPRO)
        if m_MovementType == 'MoveJ':
            robot.MoveJ(m_approach)               # joint move to the approach posi mmtion
        if m_MovementType == 'MoveL':
            robot.MoveL(m_approach)               # linear move to the approach posi mmtion
        else:
            robot.MoveJ(m_approach)               # joint move to the approach posi mmtion

# Function definition to create a list of points (line)
def MakePoints(xStart, xEnd, numPoints):
    """Generates a list of points"""
    if len(xStart) != 3 or len(xEnd) != 3:
        raise Exception("Start and end point must be 3-dimensional vectors")
    if numPoints < 2:
        raise Exception("At least two points are required")

    # Starting Points
    pt_list = []
    x = xStart[0]
    y = xStart[1]
    z = xStart[2]

    # How much we add/subtract between each interpolated point
    x_steps = (xEnd[0] - xStart[0]) / (numPoints - 1)
    y_steps = (xEnd[1] - xStart[1]) / (numPoints - 1)
    z_steps = (xEnd[2] - xStart[2]) / (numPoints - 1)

    # Incrementally add to each point until the end point is reached
    for i in range(numPoints):
        point_i = [x, y, z]  # create a point
        #append the point to the list
        pt_list.append(point_i)
        x = x + x_steps
        y = y + y_steps
        z = z + z_steps
    return pt_list

# Link to RoboDK

RDK = robolink.Robolink()

# Retrieving the robot in Station
ITEM_TYPE_ROBOT = 2
robot = RDK.Item('',ITEM_TYPE_ROBOT)

robottest = RDK.Item('', 2)# robolink.ITEM_TYPE_ROBOT)
robottest.Connect()

######### Online Verbindung konfigurieren !!!!!!!!!!!AUSKOMMENTIERT!!!!!!!!!!!!!!!

### Connect to the robot using default connetion parameters
##
##success = robot.Connect()
##
##status, status_msg = robot.ConnectedState()
##
##if status != ROBOTCOM_READY:
##
##    # Stop if the connection did not succeed
##
##    raise Exception("Failed to connect: " + status_msg)


##################### Run mode definieren
#RDK.setRunMode(RUNMODE_RUN_ROBOT)
#RDK.setRunMode(RUNMODE_SIMULATE)

##### Variablen definieren

zurück = 1  #Variable für Farbwechsel 0=> Grüne Farbe behalten
            #                         1=> Zurücksetzen der Farbe 

var = 'ja'  # Definieren der Variable um wiederholfen Durchlauf des Programms zu steuern 

OVPRO_100   = "SET $OV_PRO 100"
OVPRO_90    = "SET $OV_PRO 90"
OVPRO_80    = "SET $OV_PRO 80"
OVPRO_70    = "SET $OV_PRO 70"
OVPRO_60    = "SET $OV_PRO 60"
OVPRO_50    = "SET $OV_PRO 50"
OVPRO_40    = "SET $OV_PRO 40"
OVPRO_30    = "SET $OV_PRO 30"
OVPRO_20    = "SET $OV_PRO 20"
OVPRO_10    = "SET $OV_PRO 10"
OVPRO_5    = "SET $OV_PRO 5"

START       = '1'
CLEAR       = '0'

# PathToScanner   = 'Y:/FKS-Archiv/Archiv_Projekte - Layouts/FKS/7230158_AddGleis/7230158_AddGleis_Entwicklung/Simulation/RoboDK/ScannerInput.txt'
# PathFromScanner = 'Y:/FKS-Archiv/Archiv_Projekte - Layouts/FKS/7230158_AddGleis/7230158_AddGleis_Entwicklung/Simulation/RoboDK/ScannerOutput.txt'


Path_Transformation_1       = "C:/Users/mrina/OneDrive/Desktop/Textdokument (neu) (5).txt"
Path_transfereFile          = 'C:/Users/mrina/OneDrive/Desktop/TransfereFile10.txt'
Path_transfereFile2         = 'C:/Users/mrina/OneDrive/Desktop/TransfereFile2.txt'
Path_Defect_1_in_refernce_to_robot = 'C:/Users/mrina/OneDrive/Desktop/Defect_1_in_refernce_to_robot_base.txt'
Path_Defect_2_in_refernce_to_robot = 'C:/Users/mrina/OneDrive/Desktop/Defect_2_in_reference_to_robot_base.txt'
#server_thread = threading.Thread(target=tcp_server)
#server_thread.start()


# Get_OV_PRO_thread      = threading.Thread(target=get_OV_PRO)
# Get_POS_ACT_thread      = threading.Thread(target=get_POS_ACT)
# Get_POS_ACT_MES_thread  = threading.Thread(target=get_POS_ACT_MES)
#Get_TORQUE_AXIS_ACT_thread  = threading.Thread(target=get_TORQUE_AXIS_ACT)
Get_ALL_DATA_thread  = threading.Thread(target=get_ALL_DATA)

# Get_OV_PRO_thread.start()
# Get_POS_ACT_thread.start()
# Get_POS_ACT_MES_thread.start()
# Get_TORQUE_AXIS_ACT_thread.start()

#Get_ALL_DATA_thread.start()


def InputDataConversion(m_InpData):
    m_data    = m_InpData
    m_data     = m_data.decode('utf-8')
    m_value = float(m_data[0:6])
    #print("m_data:", m_data)
    return m_value

def Logic(m_InpList):
    m_ProzList        = [0,0,0,0]
    
    
    m_mean                 = (m_InpList[0] + m_InpList[1] + m_InpList[2] + m_InpList[3])/4
    m_SymMinMaxRange    = abs(max(m_InpList)-min(m_InpList))/2
    print('m_mean',m_mean)
    print('m_SymMinMaxRange',m_SymMinMaxRange)
    
    print('min=',min(m_InpList))
    print('max=',max(m_InpList))
    for i in range(0,4):
        m_tempdiff     = abs(m_mean - m_InpList[i])
        print('m_tempdiff',m_tempdiff)
        m_proz            = abs(m_tempdiff/m_SymMinMaxRange)*0.7
        print('m_proz',m_proz)
        
        if m_proz > 1:
            m_ProzList[i]     = "SET $OV_PRO 100"
        else:
            m_ProzList[i]     = "SET $OV_PRO " + str(int(m_proz*100))
        print('m_ProzList',m_ProzList)
    return m_ProzList

def ConvKUKA2NP4x4mat(mParameters):
        KUKA_X,KUKA_Y,KUKA_Z,KUKA_A,KUKA_B,KUKA_C = mParameters
        
        m_KUKACoord = [ float(KUKA_X),
                        float(KUKA_Y),
                        float(KUKA_Z),
                        float(KUKA_A),
                        float(KUKA_B),
                        float(KUKA_C)]
        m_tempKUKACoord = []
        for idx in range(0,len(m_KUKACoord)): m_tempKUKACoord.append(m_KUKACoord[idx])
        m_temp_KUKA_mat4x4 = KUKA_2_Pose(m_tempKUKACoord)
        m_tempKUKACoord.clear()
        
        # Convert to a NumPy array and reshape to 4x4
        m_np_mat4x4       = np.eye(4,4)
        m_np_mat4x4[0,:]  = np.array(m_temp_KUKA_mat4x4[0]).reshape(1, 4)
        m_np_mat4x4[1,:]  = np.array(m_temp_KUKA_mat4x4[1]).reshape(1, 4)
        m_np_mat4x4[2,:]  = np.array(m_temp_KUKA_mat4x4[2]).reshape(1, 4)
        m_np_mat4x4[3,:]  = np.array(m_temp_KUKA_mat4x4[3]).reshape(1, 4)
        
        return m_np_mat4x4

def GetValuesAndStore(m_Path_Transformation_1,m_Path_transfereFile,m_TriggerFlagUp,m_TriggerFlagDown,m_Correction):
    m_POS_ACT       = None#g_POS_ACT
    m_POS_ACT_MES   = None
    m_T_RobotTCPinCSBase = np.eye(4,4)
    m_OV_PRO        = robot.setParam("Driver", "GET $OV_PRO")
    m_TriggerFlag   = robot.setParam("Driver", "GET $FLAG[1]")      #triggerflag for Scanning with Keyence 
    m_TriggerFlag2  = robot.setParam("Driver", "GET $FLAG[2]")      #triggerflag for recording process data to PostgreSQL
    InpData1        = robot.setParam("Driver", "GET $POS_ACT")        # $POS_ACT.X
    InpData2        = robot.setParam("Driver", "GET $POS_ACT_MES")        # $POS_ACT.X
    InpData3        = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[]")
    
    if len(InpData1) > 0:
        [POS_ACT_X,POS_ACT_Y,POS_ACT_Z,POS_ACT_A,POS_ACT_B,POS_ACT_C,POS_ACT_S,POS_ACT_T] = [InpData1.split(" ")[2][:-1], InpData1.split(" ")[4][:-1], InpData1.split(" ")[6][:-1], InpData1.split(" ")[8][:-1], InpData1.split(" ")[10][:-1], InpData1.split(" ")[12][:-1], InpData1.split(" ")[14][:-1], InpData1.split(" ")[16][:-1]]
        m_POS_ACT                       = [float(POS_ACT_X),float(POS_ACT_Y),float(POS_ACT_Z),float(POS_ACT_A),float(POS_ACT_B),float(POS_ACT_C),float(POS_ACT_S),float(POS_ACT_T)]
    if len(InpData2) > 0:
        [POS_ACT_MES_X,POS_ACT_MES_Y,POS_ACT_MES_Z] = [InpData2.split(" ")[2][:-1], InpData2.split(" ")[4][:-1], InpData2.split(" ")[6][:-1]]
        m_POS_ACT_MES                               = [float(POS_ACT_MES_X),float(POS_ACT_MES_Y),float(POS_ACT_MES_Z)]

    
    [TORQUE_AXIS_ACT1,TORQUE_AXIS_ACT2,TORQUE_AXIS_ACT3,TORQUE_AXIS_ACT4,TORQUE_AXIS_ACT5,TORQUE_AXIS_ACT6] = InpData3.split(" ")[:6]
    m_TORQUE_AXIS_ACT = [float(TORQUE_AXIS_ACT1),float(TORQUE_AXIS_ACT2),float(TORQUE_AXIS_ACT3),float(TORQUE_AXIS_ACT4),float(TORQUE_AXIS_ACT5),float(TORQUE_AXIS_ACT6)]
    
    if m_POS_ACT is not None:
        T_RobotTCPinCSPartBase          = ConvKUKA2NP4x4mat(m_POS_ACT[0:6])

        m_T_RobotTCPinCSBase              = np.matmul(T_FlangeBaseDKP, T_RobotTCPinCSPartBase)
        
            ################## not used ###############################
        #T_RobotflangeinCSBaseByTool2    = np.matmul(T_RobotTCPinCSBase, Tinv_ToolBrenner_30grad)
        #T_RobotflangeinCSBaseByTool7    = np.matmul(T_RobotTCPinCSBase, Tinv_KeyenceTCPinCSFlange)
            ################## not used ###############################
    
        write_in_txt_file(m_T_RobotTCPinCSBase, m_Path_Transformation_1)
    
   
    #str_g_POS_ACT           = str(g_POS_ACT)
    #str_g_POS_ACT_MES       = str(g_POS_ACT_MES)
    #str_g_TORQUE_AXIS_ACT   = str(m_TORQUE_AXIS_ACT)
    
    if m_OV_PRO is not None and m_POS_ACT is not None and m_POS_ACT_MES is not None and m_TORQUE_AXIS_ACT is not None:
        #print('g_TriggerFlag 1: ',m_TriggerFlag)
        #print('                                                        m_TriggerFlag2',m_TriggerFlag2)
        
        # if m_Correction is None:
        #     print('########################################################################## m_Correction is None #######')
        #     print('m_Correction=',m_Correction)
        #     m_Correction = 0
        
        
        m_temp_Data = [m_TriggerFlag,str(m_POS_ACT[0]),str(m_POS_ACT[1]),str(m_POS_ACT[2]),str(m_POS_ACT[3]),str(m_POS_ACT[4]),str(m_POS_ACT[5]),str(m_POS_ACT[6]),str(m_POS_ACT[7]),str(m_POS_ACT_MES[0]),str(m_POS_ACT_MES[1]),str(m_POS_ACT_MES[2]),str(m_TORQUE_AXIS_ACT[0]),str(m_TORQUE_AXIS_ACT[1]),str(m_TORQUE_AXIS_ACT[2]),str(m_TORQUE_AXIS_ACT[3]),str(m_TORQUE_AXIS_ACT[4]),str(m_TORQUE_AXIS_ACT[5]),str(m_Correction),m_TriggerFlag2]
        #str_Data = m_TriggerFlag+','+str(m_POS_ACT[0])+','+str(m_POS_ACT[1])+','+str(m_POS_ACT[2])+','+str(m_POS_ACT[3])+','+str(m_POS_ACT[4])+','+str(m_POS_ACT[5])+','+str(m_POS_ACT[6])+','+str(m_POS_ACT[7])+','+str(m_POS_ACT_MES[0])+','+str(m_POS_ACT_MES[1])+','+str(m_POS_ACT_MES[2])+','+str(m_TORQUE_AXIS_ACT[0])+','+str(m_TORQUE_AXIS_ACT[1])+','+str(m_TORQUE_AXIS_ACT[2])+','+str(m_TORQUE_AXIS_ACT[3])+','+str(m_TORQUE_AXIS_ACT[4])+','+str(m_TORQUE_AXIS_ACT[5])+','+str(m_Correction)+','+m_TriggerFlag2 #+','+gstr_POS_ACT_All

        
        ####### detection of rising signal ##########
        if  m_TriggerFlag == 'TRUE': 
            m_TriggerFlagUp       = True
            m_TriggerFlagDown     = False
        ####### detection of falling signal ##########
        if m_TriggerFlagUp == True and  m_TriggerFlag == 'FALSE':
            m_TriggerFlagDown = True
            m_TriggerFlagUp   = False
        #print('                    m_TriggerFlagDown = ', m_TriggerFlagDown)
        #print(str_Data)
        #write_in_txt_file(str_Data, m_Path_transfereFile)
    else:
        m_temp_Data = []
        
    
    return m_T_RobotTCPinCSBase,m_TriggerFlagDown,m_TriggerFlagUp, m_TriggerFlag2, float(m_OV_PRO), m_temp_Data
   
def CalcDefectsanStore(m_T_RobotTCPinCSBase,m_Defect_1_in_refernce_to_robot,m_Defect_2_in_refernce_to_robot):
    T_RobotTCPinCSBaseScanRef = m_T_RobotTCPinCSBase
    
    try:
        connection = psycopg2.connect(
        dbname="trial",
        user="postgres",
        password="fks",
        host="localhost",
        port="5432"
        )
        cursor = connection.cursor()

        # Query the data
        cursor.execute(f"""SELECT * FROM Keyence_LJX_8200_3 ORDER BY id DESC LIMIT 1""")
        rows = cursor.fetchall()
        for row in rows:
            print(row)
    #   Extracting float values from the tuple
        # Unpacking the tuple into individual variables
        id, x0_def, y0_def, x1_def, y1_def, z0_def, z1_def, konkave0_def, konvex0_def, konkave1_def, konvex1_def = row
    
        # Converting Decimal values to float
        x0_def = float(x0_def) if isinstance(x0_def, Decimal) else x0_def
        y0_def = float(y0_def) if isinstance(y0_def, Decimal) else y0_def
        x1_def = float(x1_def) if isinstance(x1_def, Decimal) else x1_def
        y1_def = float(y1_def) if isinstance(y1_def, Decimal) else y1_def
        z0_def = float(z0_def) if isinstance(z0_def, Decimal) else z0_def
        z1_def = float(z1_def) if isinstance(z1_def, Decimal) else z1_def
        konkave0_def = float(konkave0_def) if isinstance(konkave0_def, Decimal) else konkave0_def
        konvex0_def = float(konvex0_def) if isinstance(konvex0_def, Decimal) else konvex0_def
        konkave1_def = float(konkave1_def) if isinstance(konkave1_def, Decimal) else konkave1_def
        konvex1_def = float(konvex1_def) if isinstance(konvex1_def, Decimal) else konvex1_def
        #Printing individual values
        print(f"id: {id}")
        print(f"x0_def: {x0_def}")
        print(f"y0_def: {y0_def}")
        print(f"x1_def: {x1_def}")
        print(f"y1_def: {y1_def}")
        print(f"z0_def: {z0_def}")
        print(f"z1_def: {z1_def}")
        
        distance_Raw = math.sqrt((x1_def - x0_def)**2 + (y1_def - y0_def)**2 + (z1_def - z0_def)**2)
        print('                                                        Distance RAW: ', distance_Raw)
        
        # Sensor_transformation_1 = np.array([
        #     [1, 0, 0, 40-x0_def],
        #     [0, 1, 0, y0_def   ],
        #     [0, 0, 1, z0_def   ],
        #     [0, 0, 0, 1        ]
        #     ])
        # #print('Defect_1 Matrix' , Sensor_transformation_1)
        # Sensor_transformation_2 = np.array([
        #     [1, 0, 0, 40-x1_def],
        #     [0, 1, 0, y1_def   ],
        #     [0, 0, 1, z1_def   ],
        #     [0, 0, 0, 1        ]
        #     ])
        Sensor_transformation_1 = np.eye(4,4)
        Sensor_transformation_2 = np.eye(4,4)
        
        Sensor_transformation_1[0][3] = 36-x0_def
        Sensor_transformation_1[1][3] = y0_def
        Sensor_transformation_1[2][3] = z0_def
        
        Sensor_transformation_2[0][3] = 36-x1_def
        Sensor_transformation_2[1][3] = y1_def
        Sensor_transformation_2[2][3] = z1_def
        
        #print('Defect_2 Matrix ',Sensor_transformation_2)
        m_Defect_Matrix_1 = np.matmul(T_RobotTCPinCSBaseScanRef, Sensor_transformation_1)
        m_Defect_Matrix_2 = np.matmul(T_RobotTCPinCSBaseScanRef, Sensor_transformation_2)
        
        
        distance_transf = math.sqrt((m_Defect_Matrix_1[0][3] - m_Defect_Matrix_2[0][3])**2 + (m_Defect_Matrix_1[1][3] - m_Defect_Matrix_2[1][3])**2 + (m_Defect_Matrix_1[2][3] - m_Defect_Matrix_2[2][3])**2)
        print('                                                        Distance Transf: ', distance_transf)
        
        #print('m_Defect_Matrix_1',m_Defect_Matrix_1)
        #print('m_Defect_Matrix_2',m_Defect_Matrix_2)
        write_in_txt_file(m_Defect_Matrix_1, m_Defect_1_in_refernce_to_robot)
        write_in_txt_file(m_Defect_Matrix_2, m_Defect_2_in_refernce_to_robot)

    except Exception as error:
        print(f"Error: {error}")
    finally:
    # Close the connection
        if cursor:
            cursor.close()
        if connection:
            connection.close()
    
    
    T_RobotTCPinCSBaseScanRef = np.eye(4,4)
    return m_Defect_Matrix_1,m_Defect_Matrix_2

def euclidean_distance(point1, point2):
    point1 = np.array(point1)
    point2 = np.array(point2)
    return np.linalg.norm(point2 - point1)

def SpeedCorrEstimation(min_distance,m_konkave,m_konvex):
    min_distance_threshold  = 0   # Minimum allowed distance
    max_distance_threshold  = 30  # Maximum allowed distance
    MaxCorrProz             = 9
    # Check if the minimum distance is within the specified range
    if min_distance_threshold <= min_distance <= max_distance_threshold:
        #print(f"The smallest distance {min_distance:.2f} is within the range of {min_distance_threshold:.2f} to {max_distance_threshold:.2f}.")
        # Calculate the percentage
        scaled_percentage = ((min_distance - min_distance_threshold) / 
                             (max_distance_threshold - min_distance_threshold)) * 100
        # Now scale this percentage to the range [0, pi/2]
        scaled_angle = (scaled_percentage / 100) * (math.pi)
        # Calculate the cosine of the scaled angle
        cosine_value = math.cos(scaled_angle) + 1
        # Scale cosine values to percentage
        percentage_value = cosine_value * 100
        # Scale the percentage values to the range [0, 5]
        scaled_to_5 = (percentage_value / 100) * MaxCorrProz
    
        print(f"Scaled Distance: {scaled_percentage:.2f}%")
        #print(f"Scaled Angle: {scaled_angle:.4f} radians")
        #print(f"Cosine of Scaled Angle: {cosine_value:.4f}")
        print(f"Scaled cosine_values:  {percentage_value:.2f}%")
        print(f"Scaled speed difference:  {scaled_to_5:.2f}%")
        
        
        ################ sign determination ###############
        if m_konkave > m_konvex: scaled_to_5 = -scaled_to_5
        
    else:
        print('#################################### scaled_to_5 = 0 ######################################')
        scaled_to_5 = 0
        
    return scaled_to_5
        
def CalcSetRobotSpeed(m_T_RobotTCPinCSBase, m_Defect_Matrix_1, m_Defect_Matrix_2, OV_PRO_Planned,m_defects):
    distance1 = None
    distance2 = None
    
    point_rob   = [(m_T_RobotTCPinCSBase[0][3], m_T_RobotTCPinCSBase[1][3], m_T_RobotTCPinCSBase[2][3])]
    point_def1  = [(m_Defect_Matrix_1[0][3], m_Defect_Matrix_1[1][3], m_Defect_Matrix_1[2][3])]
    point_def2  = [(m_Defect_Matrix_2[0][3], m_Defect_Matrix_2[1][3], m_Defect_Matrix_2[2][3])]
    
    [m_konkave0_def,m_konvex0_def,m_konkave1_def,m_konvex1_def] = m_defects
    print('point_def1: ',point_def1)
    print('point_def2: ',point_def2)
    
    distance1 = euclidean_distance(point_def1, point_rob)
    distance2 = euclidean_distance(point_def2, point_rob)

    OV_Pro_Corr1 = SpeedCorrEstimation(distance1,m_konkave0_def,m_konvex0_def)
    OV_Pro_Corr2 = SpeedCorrEstimation(distance2,m_konkave1_def,m_konvex1_def)
    
    print('                                            distance1 = ',distance1)
    print('                                            distance2 = ',distance2)
    print('                                         OV_Pro_Corr1 = ',OV_Pro_Corr1)
    print('                                         OV_Pro_Corr2 = ',OV_Pro_Corr2)
    
    OV_Pro_OutP = OV_Pro_Corr2 #np.mean([OV_Pro_Corr1,OV_Pro_Corr2])OV_Pro_Corr1
    
    #OV_Pro_OutP = OV_Pro_Corr1
    #print('OV_Pro_OutP',OV_Pro_Corr1)
    # if OV_Pro_Corr1 is None:
    #     print('########################################################################## m_Correction is None #######')
    #     #print('OV_Pro_Corr1=',OV_Pro_Corr1)
    #     OV_Pro_Corr1 = 0
    SetRobotSpeed(OV_Pro_OutP,OV_PRO_Planned)
    OV_Pro_OutP = abs(OV_Pro_OutP + OV_PRO_Planned)
    return OV_Pro_OutP
    
    #print('                                                  OV_Pro_Corr1=',OV_Pro_Corr1,'OV_Pro_Corr2=',OV_Pro_Corr2)
    '''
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
        
        SetRobotSpeed(scaled_to_5,m_OV_Pro_Robot)
        #OV_PRO_Corrected = m_OV_Pro_Robot + scaled_to_5
        '''

def GetDefectsfromDatabase():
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
        cursor_sensor.execute(f"""SELECT id, konkave0, konvex0, konkave1, konvex1 FROM Keyence_LJX_8200_3 ORDER BY id DESC LIMIT 1""")
        rows_sensor = cursor_sensor.fetchall()
        for row_sensor in rows_sensor:
            #print(row_sensor)
            
            id, m_konkave0_def, m_konvex0_def, m_konkave1_def, m_konvex1_def = row_sensor
        
            # Converting Decimal values to float
            m_konkave0_def = float(m_konkave0_def) if isinstance(m_konkave0_def, Decimal) else m_konkave0_def
            m_konvex0_def  = float(m_konvex0_def)  if isinstance(m_konvex0_def, Decimal)  else m_konvex0_def
            m_konkave1_def = float(m_konkave1_def) if isinstance(m_konkave1_def, Decimal) else m_konkave1_def
            m_konvex1_def  = float(m_konvex1_def)  if isinstance(m_konvex1_def, Decimal)  else m_konvex1_def
    
            # Printing individual values
            #print(f"id: {id}")
            #print(f"konkave0_def: {konkave0_def}")
            #print(f"konvex0_def: {konvex0_def}")
            #print(f"konkave1_def: {konkave1_def}"#)
            #print(f"konvex1_def: {konvex1_def}")
            return([m_konkave0_def,m_konvex0_def,m_konkave1_def,m_konvex1_def])
        
    except Exception as error:
        print(f"Error: {error}")
    finally:
        # Close the connection
        if cursor_sensor:
            cursor_sensor.close()
        if connection:
            connection.close()
        
AreaList = ['0','0','0','0']

bo_POS_ACT_MES_Changed      = False
bo_TORQUE_AXIS_ACT_Changed  = False
temp_curr_Time              = 1
Startup_Flag                = False

cntr = 0
cntr1= 0

########################## TOOL 2 ########################################################
ToolBrenner_30grad_X = 471.11
ToolBrenner_30grad_Y = 131.70
ToolBrenner_30grad_Z = 139.21
ToolBrenner_30grad_A = 230
ToolBrenner_30grad_B = 90
ToolBrenner_30grad_C = 170
ToolBrenner_30grad_KUKA = [ToolBrenner_30grad_X,ToolBrenner_30grad_Y,ToolBrenner_30grad_Z,ToolBrenner_30grad_A,ToolBrenner_30grad_B,ToolBrenner_30grad_C]
T_ToolBrenner_30grad    = ConvKUKA2NP4x4mat(ToolBrenner_30grad_KUKA)
Tinv_ToolBrenner_30grad = np.linalg.inv(T_ToolBrenner_30grad)



FlangeBaseDKP_X = 1000
FlangeBaseDKP_Y = 50
FlangeBaseDKP_Z = 1023#1145
FlangeBaseDKP_A = 90
FlangeBaseDKP_B = 0
FlangeBaseDKP_C = -0.03#-14.05

FlangeBaseDKP_KUKA  = [FlangeBaseDKP_X,FlangeBaseDKP_Y,FlangeBaseDKP_Z,FlangeBaseDKP_A,FlangeBaseDKP_B,FlangeBaseDKP_C]
T_FlangeBaseDKP     = ConvKUKA2NP4x4mat(FlangeBaseDKP_KUKA)


########################## TOOL 7 ########################################################
KeyenceTCP_X = 299.15#292.32
KeyenceTCP_Y = 141.41#216.69
KeyenceTCP_Z = 138.68#138.40
KeyenceTCP_A = -90
KeyenceTCP_B = 0
KeyenceTCP_C = 90#-14.05

KeyenceTCP_KUKA             = [KeyenceTCP_X,KeyenceTCP_Y,KeyenceTCP_Z,KeyenceTCP_A,KeyenceTCP_B,KeyenceTCP_C]
T_KeyenceTCPinCSFlange      = ConvKUKA2NP4x4mat(KeyenceTCP_KUKA)
Tinv_KeyenceTCPinCSFlange   = np.linalg.inv(T_KeyenceTCPinCSFlange)
########################## TOOL 7 ########################################################


g_TriggerFlag           = 'FALSE'
g_TriggerFlagUp         = None
g_TriggerFlagDown       = None
g_TriggerFlag2          = None
T_RobotTCPinCSBaseScanRef = np.eye(4,4)

g_OV_PRO_Planned        = 10

g_Correction            = None
WaitCntr                = 0
MaxCntr                 = 20
while True :
    g_temp_Data = None
    ################################## read robots internal System variables #########################################################
    T_RobotTCPinCSBase, g_TriggerFlagDown, g_TriggerFlagUp, g_TriggerFlag2 ,g_OV_PRO,g_temp_Data = GetValuesAndStore(Path_Transformation_1,Path_transfereFile,g_TriggerFlagUp,g_TriggerFlagDown,g_Correction)
    #print('                                                g_OV_PRO= ',g_OV_PRO)
    ##################################################################################################################


    ##################################################################################################################
    ################################### calculation/storing of defects ###############################################
    ##################################################################################################################
    #print('g_TriggerFlagDown',g_TriggerFlagDown)
    if g_TriggerFlagUp == True and Defect_Matrix_1[0][3] == 0 and Defect_Matrix_2[0][3] == 0 and T_RobotTCPinCSBaseScanRef[0][0] == 1:
        T_RobotTCPinCSBaseScanRef = T_RobotTCPinCSBase
        print('T_RobotTCPinCSBaseScanRef',T_RobotTCPinCSBaseScanRef)
    
    print('g_TriggerFlagDown',g_TriggerFlagDown)
    if g_TriggerFlagDown == True and Defect_Matrix_1[0][3] == 0 and Defect_Matrix_2[0][3] == 0 :
        WaitCntr += 1
        
        if WaitCntr == MaxCntr:
            g_TriggerFlagDown  = False
            
            Defect_Matrix_1,Defect_Matrix_2 = CalcDefectsanStore(   T_RobotTCPinCSBaseScanRef,
                                                                    Path_Defect_1_in_refernce_to_robot,
                                                                    Path_Defect_2_in_refernce_to_robot)
            
            #######################PostgreSQL access for defects ###########################
            defects = GetDefectsfromDatabase()
            [konkave0_def,konvex0_def,konkave1_def,konvex1_def] = defects
            ################################################################################
            
            print('Defect_1_Matrix_Robot_base  ', Defect_Matrix_1)
            print('Defect_2_Matrix_Robot_base  ', Defect_Matrix_2)
            ###### plotting the pointclouds ##############

##################################################################################################################
################################### calculation/storing of defects ###############################################
##################################################################################################################
##################################################################################################################
################################### correction of robots speed ###################################################
##################################################################################################################
    if Defect_Matrix_1[0][3] != 0 and Defect_Matrix_2[0][3] != 0 and (g_TriggerFlag2 == 'TRUE'):
        g_OV_PRO_Planned  = 50
        g_Correction = CalcSetRobotSpeed(T_RobotTCPinCSBase, Defect_Matrix_1, Defect_Matrix_2, g_OV_PRO_Planned,defects)
        #print('defects',defects)
        #print('Correction: ',g_Correction)
    else:
        g_Correction = 0
        


################## reset all temp matrices ########################################################################
    if len(g_temp_Data) > 0:
        #g_temp_Data[len(g_temp_Data)-2] = str(g_Correction)
        print('str(g_Correction)',str(g_Correction))
        str_Data = ''
        for i in range(len(g_temp_Data)):
            if i == 0:
                str_Data = str_Data + g_temp_Data[i]
            else:
                str_Data = str_Data + ',' + g_temp_Data[i]
        
        #print('str_Data',str_Data)
        write_in_txt_file(str_Data, Path_transfereFile)
        write_in_txt_file(str(g_Correction), Path_transfereFile2)
    
    
    T_RobotTCPinCSBase          = np.eye(4,4)
    T_RobotflangeinCSPartBase   = np.eye(4,4)
    T_RobotflangeinCSBase       = np.eye(4,4)
    T_KeyenceTCPinCSBase        = np.eye(4,4)
    
            
            
        

    
    
    ####################################### Grunglagen für zu erstellendes Programm einstellen############################################

    #######################################################################################
    ############################ Test routine #############################################
    #######################################################################################
'''
    # Set Frame (Bezugsrahmen aktivieren)
    TableFrame  = RDK.Item('TableFrame',ITEM_TYPE_FRAME) #REFERENCE_NAME,ITEM_TYPE_FRAME
    robot.setPoseFrame(TableFrame)
    # Set Tool
    tool = RDK.Item('Tool 7', ITEM_TYPE_TOOL)
    robot.setPoseTool(tool)

    #Zu Homeposition fahren
    #Target = RDK.Item('Home', ITEM_TYPE_TARGET)  # Target Vorposition Definieren
    #robot.MoveJ(Target)
    RobotSectionMove('Home', OVPRO_100, 'MoveJ')

    RobotSectionMove('Modul_1', OVPRO_100, 'MoveJ')
    if g_data is not None:
        tempInpData = g_data
        floatdata    = InputDataConversion(tempInpData)
        AreaList[0] = floatdata
        floatdata   = None
        g_data      = None

    RobotSectionMove('Modul_2', OVPRO_100, 'MoveJ')
    if g_data is not None:
        tempInpData = g_data
        floatdata    = InputDataConversion(tempInpData)
        AreaList[1] = floatdata
        #RDK.ShowMessage(str(floatdata))
        floatdata   = None
        g_data      = None

    RobotSectionMove('Modul_3', OVPRO_100, 'MoveJ')
    if g_data is not None:
        tempInpData = g_data
        floatdata    = InputDataConversion(tempInpData)
        AreaList[2] = floatdata
        #RDK.ShowMessage(str(floatdata))
        floatdata   = None
        g_data      = None

    RobotSectionMove('Modul_4', OVPRO_100, 'MoveJ')
    if g_data is not None and floatdata is None:
        tempInpData = g_data
        floatdata    = InputDataConversion(tempInpData)
        AreaList[3] = floatdata
        #RDK.ShowMessage(str(floatdata))
        floatdata   = None
        g_data      = None

    InfoStr = 'Module#1 = ' + str(AreaList[0]) + ' Module#2 = ' + str(AreaList[1]) + ' Module#3 = ' + str(AreaList[2]) + ' Module#4 = ' + str(AreaList[3])
    write_in_txt_file(InfoStr, PathToScanner)             # write all scanresults to file
    RDK.ShowMessage(InfoStr)

    #Logic for speeds
    ProzList = Logic(AreaList)
    
    InfoStr = 'Speed#1 = ' + str(ProzList[0]) + ' Speed#2 = ' + str(ProzList[1]) + ' Speed#3 = ' + str(ProzList[2]) + ' Speed#4 = ' + str(ProzList[3])
    RDK.ShowMessage(InfoStr)

    RobotSectionMove('Modul_1_Start', OVPRO_100, 'MoveJ')
    RobotSectionMove('Modul_2_Start', ProzList[0], 'MoveJ')
    RobotSectionMove('Modul_3_Start', ProzList[1], 'MoveJ')
    RobotSectionMove('Modul_4_Start', ProzList[2], 'MoveJ')
    RobotSectionMove('Modul_4_End', ProzList[3], 'MoveJ')
    RobotSectionMove('Home', OVPRO_100, 'MoveJ')


    break               # Schleife verlassen wenn "var" == nein
    '''
                    
        
