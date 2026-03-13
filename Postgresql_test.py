'''
Created on 31.07.2024

@author: mrina
'''
from decimal import Decimal
import psycopg2
import os
print(os.environ.get('PYTHONPATH'))
import sys
print(sys.path)
import psycopg2
print(psycopg2.__version__)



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
    cursor.execute(f"""SELECT * FROM Keyence_LJX_8200_2 ORDER BY id DESC LIMIT 1""")
    rows = cursor.fetchall()
    for row in rows:
        print(row)
# Extracting float values from the tuple
    # Unpacking the tuple into individual variables
    id, x0_def, y0_def, x1_def, y1_def, z0_def, z1_def = row

    # Converting Decimal values to float
    value1 = float(x0_def) if isinstance(x0_def, Decimal) else x0_def
    value2 = float(y0_def) if isinstance(y0_def, Decimal) else y0_def
    value3 = float(x1_def) if isinstance(x1_def, Decimal) else x1_def
    value4 = float(y1_def) if isinstance(y1_def, Decimal) else y1_def
    value5 = float(z0_def) if isinstance(z0_def, Decimal) else z0_def
    value6 = float(z1_def) if isinstance(z1_def, Decimal) else z1_def
    
    # Printing individual values
    print(f"id: {id}")
    print(f"x0_def: {x0_def}")
    print(f"y0_def: {y0_def}")
    print(f"x1_def: {x1_def}")
    print(f"y1_def: {y1_def}")
    print(f"z0_def: {z0_def}")
    print(f"z1_def: {z1_def}")

except Exception as error:
    print(f"Error: {error}")
finally:
    # Close the connection
    if cursor:
        cursor.close()
    if connection:
        connection.close()   

