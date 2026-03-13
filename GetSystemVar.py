
# Type help("robodk.robolink") or help("robodk.robomath") for more information
# Press F5 to run the script
# Documentation: https://robodk.com/doc/en/RoboDK-API.html
# Reference:     https://robodk.com/doc/en/PythonAPI/robodk.html
# Note: It is not required to keep a copy of this file, your Python script is saved with your RDK project
from robodk import robolink    #RoboDK API
from robodk import robomath    # Robot toolbox

# The following 2 lines keep your code compatible with older versions or RoboDK:
from robodk import *      # RoboDK API
from robolink import *    # Robot toolbox
from psycopg2 import *

import time
import numpy as np
import os
#os.environ['PYDEVD_DISABLE_FILE_VALIDATION'] = '1'
import sys

import socket
import threading
import time

g_data = None
def tcp_server():
    host = '192.168.1.147'  #192.168.1.135
    port = 139             #3000

    server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server_socket.bind((host, port))
    server_socket.listen(1)

    #print("TCP server is listening on port", port)

    global g_data
    while True:
        client_socket, client_address = server_socket.accept()
        #print("Connected by", client_address)

        while True:
            g_data 	= client_socket.recv(1024)
            #g_data 		= readdata
            #data = data.decode('utf-8')
            #data = float(data[0:6])
            if not g_data:
                break
            #print("Received number:", g_data)
        #print("Connection closed by", client_address)
        client_socket.close()
def write_in_txt_file(boValue, m_path):
    f = open(m_path, 'w')
    f.write(str(boValue) + "\n")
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
        print("Script is running", file=sys.stdout)#check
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
#RDK = robolink()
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
RDK.setRunMode(RUNMODE_RUN_ROBOT)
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

#PathToScanner   = 'Y:/FKS-Archiv/Archiv_Projekte - Layouts/FKS/7230158_AddGleis/7230158_AddGleis_Entwicklung/Simulation/RoboDK/ScannerInput.txt'
#PathFromScanner = 'Y:/FKS-Archiv/Archiv_Projekte - Layouts/FKS/7230158_AddGleis/7230158_AddGleis_Entwicklung/Simulation/RoboDK/ScannerOutput.txt'

#server_thread = threading.Thread(target=tcp_server)
#server_thread.start()

def InputDataConversion(m_InpData):
   #print("Script is running", file=sys.stdout)#check
	m_data	= m_InpData
	m_data 	= m_data.decode('utf-8')
	m_value = float(m_data[0:6])
	#print("m_data:", m_data)
	return m_value

def Logic(m_InpList):
	m_ProzList		= [0,0,0,0]
	
	
	m_mean 				= (m_InpList[0] + m_InpList[1] + m_InpList[2] + m_InpList[3])/4
	m_SymMinMaxRange	= abs(max(m_InpList)-min(m_InpList))/2
    #print("Script is running", file=sys.stdout)#check
	#print('m_mean',m_mean)
	#print('m_SymMinMaxRange',m_SymMinMaxRange)
	
	#print('min=',min(m_InpList))
	#print('max=',max(m_InpList))
	for i in range(0,4):
		m_tempdiff 	= abs(m_mean - m_InpList[i])
		#print('m_tempdiff',m_tempdiff)
		m_proz			= abs(m_tempdiff/m_SymMinMaxRange)*0.7
		#print('m_proz',m_proz)
		
		if m_proz > 1:
			m_ProzList[i] 	= "SET $OV_PRO 100"
		else:
			m_ProzList[i] 	= "SET $OV_PRO " + str(int(m_proz*100))
		#print('m_ProzList',m_ProzList)
	return m_ProzList

AreaList = ['0','0','0','0']
while True :
    #for i in range(0,4):
    ################################## read robots internal System variables #########################################################
    
    ov_pro              = robot.setParam("Driver", "GET $OV_PRO")         # $OV_PRO
    POS_ACT_MES_X       = robot.setParam("Driver", "GET $POS_ACT_MES.X")    # $POS_ACT_MES.X
    POS_ACT_X           = robot.setParam("Driver", "GET $POS_ACT.X")        # $POS_ACT.X
    
    TORQUE_AXIS_ACT1    = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[1]")# $TORQUE_AXIS_ACT[1]
    TORQUE_AXIS_ACT2    = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[2]")# $TORQUE_AXIS_ACT[1]
    TORQUE_AXIS_ACT3    = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[3]")# $TORQUE_AXIS_ACT[1]
    TORQUE_AXIS_ACT4    = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[4]")# $TORQUE_AXIS_ACT[1]
    TORQUE_AXIS_ACT5    = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[5]")# $TORQUE_AXIS_ACT[1]
    TORQUE_AXIS_ACT6    = robot.setParam("Driver", "GET $TORQUE_AXIS_ACT[6]")# $TORQUE_AXIS_ACT[1]
    TORQUE_AXIS_ACT = [TORQUE_AXIS_ACT1,TORQUE_AXIS_ACT2,TORQUE_AXIS_ACT3,TORQUE_AXIS_ACT4,TORQUE_AXIS_ACT5,TORQUE_AXIS_ACT6]
	
	
	
	
	
    InfoStr1 =' POS_ACT_MES_X = '       + str(POS_ACT_MES_X)
    InfoStr2 =' POS_ACT_X = '           + str(POS_ACT_X)
    InfoStr3 =' TORQUE_AXIS_ACT = '    + str(TORQUE_AXIS_ACT)
    #print("Script is running", file=sys.stdout)#check
    InfoStr = InfoStr1 + InfoStr2 + InfoStr3 
    print('InfoStr = ', InfoStr)
    
    #RDK.ShowMessage(InfoStr)
    #RDK.ShowMessage('ov_pro= ' + ov_pro + '; POS_ACT_MES= ' + POS_ACT_MES + '; POS_ACT= ' + POS_ACT + '; TORQUE_AXIS_ACT[1]= ' + TORQUE_AXIS_ACT1)
    
    ####################################### Grunglagen für zu erstellendes Programm einstellen############################################

    #######################################################################################
    ############################ Test routine #############################################
    #######################################################################################
   # '''
    # Set Frame (Bezugsrahmen aktivieren)
    #TableFrame  = RDK.Item('TableFrame',ITEM_TYPE_FRAME) #REFERENCE_NAME,ITEM_TYPE_FRAME
    #robot.setPoseFrame(TableFrame)
    # Set Tool
    #tool = RDK.Item('Tool 7', ITEM_TYPE_TOOL)
    #robot.setPoseTool(tool)

    #Zu Homeposition fahren
    #Target = RDK.Item('Home', ITEM_TYPE_TARGET)  # Target Vorposition Definieren
    #robot.MoveJ(Target)
    #RobotSectionMove('Home', OVPRO_100, 'MoveJ')

    #RobotSectionMove('Modul_1', OVPRO_100, 'MoveJ')
    #if g_data is not None:
        #tempInpData = g_data
        #floatdata	= InputDataConversion(tempInpData)
        #AreaList[0] = floatdata
        #floatdata   = None
        #g_data      = None

    #RobotSectionMove('Modul_2', OVPRO_100, 'MoveJ')
    #if g_data is not None:
        #tempInpData = g_data
        #floatdata	= InputDataConversion(tempInpData)
        #AreaList[1] = floatdata
        #RDK.ShowMessage(str(floatdata))
        #floatdata   = None
        #g_data      = None
        
    #RobotSectionMove('Modul_3', OVPRO_100, 'MoveJ')
    #    if g_data is not None:
        #tempInpData = g_data
        #floatdata	= InputDataConversion(tempInpData)
        #AreaList[2] = floatdata
        #RDK.ShowMessage(str(floatdata))
        #floatdata   = None
        #g_data      = None

    #RobotSectionMove('Modul_4', OVPRO_100, 'MoveJ')
    #if g_data is not None and floatdata is None:
        #tempInpData = g_data
        #floatdata	= InputDataConversion(tempInpData)
        #AreaList[3] = floatdata
        #RDK.ShowMessage(str(floatdata))
        #floatdata   = None
        #g_data      = None

    #InfoStr = 'Module#1 = ' + str(AreaList[0]) + ' Module#2 = ' + str(AreaList[1]) + ' Module#3 = ' + str(AreaList[2]) + ' Module#4 = ' + str(AreaList[3])
    #write_in_txt_file(InfoStr, PathToScanner)             # write all scanresults to file
    #RDK.ShowMessage(InfoStr)

    #Logic for speeds
    #ProzList = Logic(AreaList)
    
    #InfoStr = 'Speed#1 = ' + str(ProzList[0]) + ' Speed#2 = ' + str(ProzList[1]) + ' Speed#3 = ' + str(ProzList[2]) + ' Speed#4 = ' + str(ProzList[3])
    #RDK.ShowMessage(InfoStr)

    #RobotSectionMove('Modul_1_Start', OVPRO_100, 'MoveJ')
    #RobotSectionMove('Modul_2_Start', ProzList[0], 'MoveJ')
    #RobotSectionMove('Modul_3_Start', ProzList[1], 'MoveJ')
    #RobotSectionMove('Modul_4_Start', ProzList[2], 'MoveJ')
    #RobotSectionMove('Modul_4_End', ProzList[3], 'MoveJ')
    #RobotSectionMove('Home', OVPRO_100, 'MoveJ')


    #break               # Schleife verlassen wenn "var" == nein
    #'''
        
