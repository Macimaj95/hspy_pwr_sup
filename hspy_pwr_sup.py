import time, re

import serial
import modbus_tk
import modbus_tk.defines as cst
from modbus_tk import modbus_rtu

HSPY_CURRENT_DECIMATOR = 10

logger = modbus_tk.utils.create_logger("console")

HSPY_HOLDINGS_REG_MAP = {
    'SET-U': { 
        "ADDRES" : 0,
        "DESCRIPTION" : "Output voltage setting",
    },

    'SET-I': { 
        "ADDRES" : 1,
        "DESCRIPTION" : "Output current setting",
    },

    'READ-U': { 
        "ADDRES" : 2,
        "DESCRIPTION" : "Measured voltage",
    },

    'READ-I': { 
        "ADDRES" : 3,
        "DESCRIPTION" : "Measured current",
    },

    'RUN-STOP': { 
        "ADDRES" : 4,
        "DESCRIPTION" : " Power output  start/stop setting",
    },

    'RS-ADDRESS': { 
        "ADDRES" : 5,
        "DESCRIPTION" : " Communication address setting",
    },

    'KEY_LOCK': { 
        "ADDRES" : 6,
        "DESCRIPTION" : "Lock key on front panel function",
    },

    'SET-P': { 
        "ADDRES" : 7,
        "DESCRIPTION" : "Power setpoint, depends on the position of the dot in a given version",
    },

    'READ-P': { 
        "ADDRES" : 8,
        "DESCRIPTION" : "Measured current, depends on the position of the dot in a given version!",
    },

    'MODE': { 
        "ADDRES" : 9,
        "DESCRIPTION" : "Set working mode of pwr supply: Working mode: N - Normal, setpoint in Voltage/Current; W - Power, setpoint in Watts/Voltage/Current; AN - Ampere-hours, setpoint in Voltage/Current",
    },

    'UP_START': { 
        "ADDRES" : 10,
        "DESCRIPTION" : "Enable output stage after startup",
    },

    'AUTO_ERR': { 
        "ADDRES" : 11,
        "DESCRIPTION" : "Enable output stage after startup",
    },
    
    'RS_BT': { 
        "ADDRES" : 12,
        "DESCRIPTION" : "RS communication boudrate: 0-1200; 1-2400; 2-4800; 3-9600; 4-19200; 5-38400; 6-57600",
    },

    'STOP_BIT': { 
        "ADDRES" : 13,
        "DESCRIPTION" : "RS communication stop bit",
    },
    
    'U_STAB': { 
        "ADDRES" : 14,
        "DESCRIPTION" : "Voltage stabilized",
    },
        
    'I_STAB': { 
        "ADDRES" : 15,
        "DESCRIPTION" : "Current stabilized",
    },

    'U_ERR': { 
        "ADDRES" : 14,
        "DESCRIPTION" : "Voltage error compensation in mV(60-05)",
    },
        
    'I_ERR': { 
        "ADDRES" : 15,
        "DESCRIPTION" : "Current error compensation in mA(60-05)",
    },
}

HSPY_BOUDRATE = {
    1200 : 0,
    2400 : 1,
    4800 : 2,
    9600 : 3,
    19200 : 4,
    38400 : 5,
    57600 : 6
}

HSPY_MODE = {
    "N" : 0,
    "W" : 1,
    'AH' : 2,
}

# ******************************************************************************************************
# **************************************** HSPY LAB POWER SUPPLY ***************************************
# ******************************************************************************************************
class HSPY:
    def __init__(self, name = "HSPY-400-025", com = "COM5", boudrate = 9600, id = 1, idle=0.15, open=False):
        """ HSPY class constructor

        Arguments: 
            - (str) name - model of power supply - must be written according to a pattern "HSPY-VVV-CCC" or "HSPY-VVV-CC" where VVV is volatge in Volts, CC is curent in Amps, CCC is current in 0.1Amps
            - (str) com - communication port of power supply e.g. "COM5"
            - (int)(str) boudrate - boudrate of RS communication form range [ 1200, 2400, 4800, 9600, 19200, 38400, 57600 ], default is 9600
            - (int)(str) id - ID of power supply in Modbus network, value from 1 to 247, or 0 for brodcast function, default is 1 ( default on power supply is 0!!! )
            - (float)(str) idle - idle of RS communication, value from 0.1s to 5s ( default is 0.15s on 9600 bods)
            - (Bool) - True if open port now / False if not

        Returns: 
            - (Bool) True if connection is OK, and idle time is finish / False when not
        """

        pattern = re.compile(r"HSPY-(\d+)-(\d+)")
        matches = pattern.findall(name)[0]
        if matches:
            self.rated_voltage = int( matches[0] )
            self.rated_current = float( int(matches[1] ) / ( 10 ** (len(matches[1]) - 2) ) )
        else:
            raise Exception(f'''Name {name} is invalid. 
Correct name must be written according to a pattern "HSPY-VVV-CCC" or "HSPY-VVV-CC" where VVV is volatge in Volts, CC is curent in Amps, CCC is current in 0.1Amps
e.g. HPSY-400-025 for 400V and 2.5A version''')
        
        # select voltage decimal point posiion based on rated voltage
        if ( self.rated_voltage >= 1000 ):
            self.voltage_decy = 1
        elif ( self.rated_voltage >= 100 ):
            self.voltage_decy = 10
        else:
            self.voltage_decy = 100

        # select current decimal point posiion based on rated current
        if ( self.rated_current >= 10 ):
            self.current_decy = 100
        elif ( self.rated_current >= 1 ):
            self.current_decy = 1000

        #boudrate
        ret_bd = self.check_boudrate(boudrate)
        if ret_bd:
            self.boudrate = ret_bd
        else:
            raise Exception (f"Boudrate value {boudrate} is incorrect, should be a value from range [ 1200, 2400, 4800, 9600, 19200, 38400, 57600 ]")
            
        #id
        ret_id = self.check_id(id)
        if ret_id:
            self.id = ret_id
        else:
            raise Exception (f"Modbus ID value {id} is incorrect, ID of power supply in Modbus network shoul be value from 1 to 247, 0 is brodcast function!!!")
            
        #idle
        ret_idle = self.check_idle(idle)
        if ret_idle:
            self.idle = ret_idle
        else:
            raise Exception (f"idle value {idle} is incorrect, should be a number from the 0.1s to 5s")

        self.com = com
        self.com_open = False

        self.last_tick = time.time()

        if open:
            self.open_com()

    # **************************************** idle ****************************************
    def check_port(self):
        """ Check if port is open, and wait for idle time

        Arguments: 
            - None

        Returns: 
            - (Bool) True if connection is OK, and idle time is finish / False when not
        """
        if not self.com_open:
            print("Open COM port first with hspy.open_com() method")
            return False
        
        # raise Exception error if idle time is bigger than 10s
        if  ( ( self.last_tick + self.idle ) - time.time() ) > 10:
            raise Exception ("Idle time setting error")
        
        while self.last_tick + self.idle > time.time():
            pass

        self.last_tick = time.time()
        return True

    # **************************************** open com ****************************************
    def open_com(self):
        """ Open COM port conection with power supply

        Arguments: 
            - None

        Returns: 
            - (Bool) True if connection is establish OK / False when not
        """
        try:
            #open generator port
            self.master = modbus_rtu.RtuMaster(
            serial.Serial(port=self.com, baudrate=self.boudrate, bytesize=8, parity='N', stopbits=1, xonxoff=0)
            )
            self.master.set_timeout(0.5)
            self.com_open = True
            return True

        except modbus_tk.modbus.ModbusError as exc:
            logger.error("%s- Code=%d", exc, exc.get_exception_code())
            return False

    # ****************** parameters SET functions ******************  
    def set_volate(self, voltage = 0.0):
        """ Set voltage limit to power supply output

        Arguments: 
            - (float) voltage - value to set

        Returns: 
            - (Bool) True if writing was OK / False when NOK
        """
        if isinstance(voltage, float) or isinstance(voltage, int):
            pass
        elif isinstance(voltage, str):
            voltage = float(voltage)
        else:
            print(f"Set voltage value {voltage} is incorrect")
            return False
    
        self.check_port()
        val = int( voltage * self.voltage_decy )
        try:
            self.master.execute(self.id, cst.WRITE_SINGLE_REGISTER, HSPY_HOLDINGS_REG_MAP['SET-U']["ADDRES"], output_value = val)
            return True
        
        except modbus_tk.modbus.ModbusError as exc:
            logger.error("%s- Code=%d", exc, exc.get_exception_code())
            return False

    # *** Set current limit to power supply ***  
    def set_current(self, current = 0.0):
        """ Set current limit to power supply output

        Arguments: 
            - (float) current - value to set

        Returns: 
            - (Bool) True if writing was OK / False when NOK
        """
        if isinstance(current, float) or isinstance(current, int):
            pass
        elif isinstance(current, str):
            current = float(current)
        else:
            print(f"Set current value {current} is incorrect")
            return False
        
        self.check_port()
        val = int( current * self.current_decy )
        try:
            self.master.execute(self.id, cst.WRITE_SINGLE_REGISTER, HSPY_HOLDINGS_REG_MAP['SET-I']["ADDRES"], output_value = val)
            return True
        
        except modbus_tk.modbus.ModbusError as exc:
            logger.error("%s- Code=%d", exc, exc.get_exception_code())
            return False
        
    # *** Set RUN command to power supply output ***  
    def run(self):
        """ Set RUN command to power supply output

        Arguments: 
            None

        Returns: 
            - (Bool) True if writing was OK / False when NOK
        """
        self.check_port()
        try:
            self.master.execute(self.id, cst.WRITE_SINGLE_REGISTER, HSPY_HOLDINGS_REG_MAP['RUN-STOP']["ADDRES"], output_value = 1)
            return True
        
        except modbus_tk.modbus.ModbusError as exc:
            logger.error("%s- Code=%d", exc, exc.get_exception_code())
            return False
        
    # *** Set STOP command to power supply output ***
    def stop(self):
        """ Set STOP command to power supply output

        Arguments: 
            None

        Returns: 
            - (Bool) True if writing was OK / False when NOK
        """
        self.check_port()
        try:
            self.master.execute(self.id, cst.WRITE_SINGLE_REGISTER, HSPY_HOLDINGS_REG_MAP['RUN-STOP']["ADDRES"], output_value = 0)
            return True
        
        except modbus_tk.modbus.ModbusError as exc:
            logger.error("%s- Code=%d", exc, exc.get_exception_code())
            return False
        
    # *** Set given True/False state to supply power output ***
    def set_state(self, state):
        """ Set given True/False state to supply power output

        Arguments: 
            - (Bool) state 

        Returns: 
            - (Bool) True if writing was OK / False when NOK
        """
        if state == True:
            self.run()
        else:
            self.stop()

    # *** Set given RS communication boudrate to power supply  ***
    def set_boudrate(self, boudrate = 9600 ):
        """ Set given RS communication boudrate to power supply 

        Arguments:
            - (int)(str) boudrate - value from range [ 1200, 2400, 4800, 9600, 19200, 38400, 57600 ]

        Returns: 
            - (Bool) True if writing was OK / False when NOK
        """

        self.check_port()
        boudrate = self.check_boudrate(9600)
        if boudrate:
            boud_enum = HSPY_BOUDRATE[boudrate]

        try:
            self.master.execute(self.id, cst.WRITE_SINGLE_REGISTER, HSPY_HOLDINGS_REG_MAP['RS_BT']["ADDRES"], output_value = boud_enum)
            return True
        
        except modbus_tk.modbus.ModbusError as exc:
            logger.error("%s- Code=%d", exc, exc.get_exception_code())
            return False
        
# ****************** parameters GET functions ******************
# *** Get measured current and voltage values from power supply ***
    def get_readings(self):
        """ Get measured current and voltage values from power supply 

        Arguments:
            None

        Returns:
            - (int) volatage - measured voltage 
            - (int) current - measured current 
        """

        self.check_port()
        read  = self.master.execute(self.id, cst.READ_HOLDING_REGISTERS, HSPY_HOLDINGS_REG_MAP['READ-U']["ADDRES"], 2)
        volatage = read[0] / self.voltage_decy
        current = read[1]  / self.current_decy

        return volatage, current
        
# ****************** Check if given boudrate can be set on power supply ******************
# *** Check if given boudrate is correct ***
    def check_boudrate(self, boudrate):
        """ Check if given boudrate is correct

        Arguments: 
            - (int)(str) boudrate - value from range [ 1200, 2400, 4800, 9600, 19200, 38400, 57600 ]

        Returns:
            - (int) boudrate - boudrate value if is correct, or None if isn't
        """
        bd = 0

        if isinstance(boudrate, int) or isinstance(boudrate, float):
            bd = int(boudrate)
        elif isinstance(boudrate, str):
            if boudrate.isdigit():
                bd = int(boudrate)

        if bd in HSPY_BOUDRATE:
            return bd
        else:
            print (f"Boudrate value {boudrate} is incorrect, should be a value from range [ 1200, 2400, 4800, 9600, 19200, 38400, 57600 ]")
            return None

# *** Check if given ID is correct ***
    def check_id(self, modbus_id):
        """ Check if given ID is correct

        Arguments: 
            - (int)(str) id - number from the 1 to 247" 

        Returns:
            - (int) id - if value is correct, or None if isn't
        """
        id = 0
        
        if isinstance(modbus_id, int) or isinstance(modbus_id, float):
            id = int(modbus_id)
        elif isinstance(modbus_id, str):
            if modbus_id.isdigit():
                id = int(modbus_id)

        if id >= 1 and id <= 247:
            self.id = id
            return id
        else:
            print(f"ID value {id} is incorrect, should be a number from the 1 to 247")
            return None

# *** Check if given ID is correct ***
    def check_idle(self, com_idle):
        """ Check if given idle time is correct

        Arguments: 
            - (float)(str) idle - number from the 0.1s to 5s" 

        Returns:
            - (float) idle - if value is correct, or None if isn't
        """
        idle = 0

        if isinstance(com_idle, int) or isinstance(com_idle, float):
            idle = com_idle
        elif isinstance(com_idle, str):
            if com_idle.isdigit():
                idle = float(com_idle)

        if  idle >= 0.1 and idle <= 5.0 :
            return idle
        else:
            print( f"idle value {idle} is incorrect, should be a number from the 0.1s to 5s" )
            return None

# ******************************************************************************************************
# ********************************************* MAIN DEBUG *********************************************
# ******************************************************************************************************

if __name__ == "__main__":
    from winsound import *

    hspy = HSPY("HSPY-400-025","COM6", id = 1, open=True)
    hspy.set_current(1.5)
    hspy.set_volate(252.0)
    hspy.run()

    for i in range(0, 10):
        hspy.set_volate(i*10)
        time.sleep(1.0)
        print(hspy.get_readings())

    hspy.stop()

    ## addresses to guess the application
    for address in reversed(range(20480, 20483)):
        try:
            reading = hspy.master.execute(hspy.id, cst.READ_HOLDING_REGISTERS, address, 1)
            print( f"Rejestr {address} = {reading[0]}" )
            MessageBeep(SND_NOSTOP)
            time.sleep(0.02)
        except:
            pass

    for address in range (0, 20):
        hspy.master.execute(hspy.id, cst.WRITE_SINGLE_REGISTER, 16, output_value = 1)
        MessageBeep(SND_NOSTOP)
        time.sleep(2)
        hspy.master.execute(hspy.id, cst.WRITE_SINGLE_REGISTER, 16, output_value = 0)
        MessageBeep(SND_MEMORY)
        time.sleep(2)

    pass
    