import logging 
import time 


#part 1 and so on
import cflib.crtp # scans for Crazyflie instances
from cflib.crazyflie import Crazyflie # class to connect, send, and receive data from the Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie # asynchronous nature of crazyflie api turns into blocking function
from cflib.utils import uri_helper

#part 2
from cflib.crazyflie.log import LogConfig #representation of a log config
from cflib.crazyflie.syncLogger import SyncLogger #synchronous access to log data

uri = uri_helper.uri_from_env(default='radio://0/80/2M/E7E7E7E705') # path to connect to the drone form cflib mine is 0xE7E7E7E705

#Only outputs errors from the logging framework
logging.basicConfig(level=logging.ERROR)

#part 3 

def param_stab_est_callback(name, value):
    print("The crazyflie has a parameter " + name + " set a number: " + value)

def simple_param_async(sfc:SyncCrazyflie, groupstr:str, namestr:str):
    cf = sfc.cf
    full_name:str = groupstr + "." + namestr

    cf.param.add_update_callback(group=groupstr, name=namestr, cb=param_stab_est_callback)
    time.sleep(1)
    cf.param.set_value(full_name, 2)
    time.sleep(1) # wait for response and do not lose connection
    cf.param.set_value(full_name, 1)
    time.sleep(1)

def log_stab_callback(timestamp:time, data, logconfog:LogConfig):
    print('[%d],[%s]: %s'% (timestamp, logconfog.name, data))

'''
Asynchronous function 
The code runs and doesn't stop; it gets on the package, and the code is free to do something else in the meantime
Kind of concurrency
'''
def simple_log_async(scf: SyncCrazyflie, logconf:LogConfig):
    cf = scf.cf 
    cf.log.add_config(logconf)
    logconf.data_received_cb.add_callback(log_stab_callback) #add logconf to framework

    #manually start and stop the conf
    logconf.start()
    time.sleep(5) #possibility to interact with the Crazyflie
    logconf.stop ()


'''
Synchronous function
The code runs and then waits for each one of the packets to arrive
waits for all packets then executes; code is limited to this for loop until done
'''
def simple_log(scf:SyncCrazyflie, logconf:LogConfig):
    '''
    pre: gets SyncCrazyflie object and the logconfig
    post: prints the described request by logconfig and sends the request with Synclogger
    '''
    with SyncLogger(scf, logconf) as logger: #Sends the request for the log

        for log_entry in logger:

            timestamp = log_entry[0]
            data = log_entry[1]
            logconf_name = log_entry[2]

            print("[%d][%s]:%s"%(timestamp,logconf_name, data))

            break # get one message, remove to continuously get information
    

def simple_connect():
    print("yes im connected :)\n")
    time.sleep(3)
    print("now i will disconnect :(\n")


if __name__ == '__main__': 
    cflib.crtp.init_drivers()

    #part2 
    lg_stab = LogConfig(name='Stabilizer', period_in_ms=10) #Describes the Request IMPORTANT for project describe request send request and read request
    lg_stab.add_variable("stabilizer.roll", 'float') #request var1
    lg_stab.add_variable('stabilizer.pitch', 'float') #request var2
    lg_stab.add_variable('stabilizer.yaw','float') #request var 3

    #part 3
    group = "stabilizer"
    name = "estimator"

    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        simple_param_async(scf, group, name)
