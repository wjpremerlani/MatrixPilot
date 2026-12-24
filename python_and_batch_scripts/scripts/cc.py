import numpy as np
from math import sin, cos, atan2, sqrt, radians, degrees
from datetime import datetime
import argparse
import io

NUM_COLS  = 11

XA_COL = 0
YA_COL = 1
ZA_COL = 2
YAW_COL = 3
PITCH_COL = 4
ROLL_COL = 5
SEQ_COL = 9

global mark_state, mark_number
global roll_max , roll_ratio , peak_threshold , start_threshold
global heading_start , yaw_threshold


start_threshold = 15.0 # roll angle to detect the start of a curve
peak_threshold = 20.0 # roll angle to confirm a curve
yaw_threshold = 7.5
roll_ratio = 0.1 # value of roll/roll_max needed to detect end of curve
#roll_ratio = 0.17 # value of roll/roll_max needed to detect end of curve

mark_number = 0
mark_state = 0

seq_num_start = None
seq_num_end = None

global line_numbers , yaws , rolls , pitches , x_forces
line_numbers = []
yaws = []
rolls = []
pitches = []
x_forces = []

global filter_size
filter_size = 10

global yaws_filtered , rolls_filtered , pitches_filtered , x_forces_filtered
roll_rates_filtered = [ 0.0 ]

global distance , velocity
distance = 0.0
velocity = 0.0

def count_curves () :
    global yaws_filtered , rolls_filtered , roll_rates_filtered , pitches_filtered , x_forces_filtered 
    for sample_number in range( len (rolls_filtered )) :
        if sample_number > 1000 :
            two_phase_roll_update_timing_marks(roll_rates_filtered[sample_number] , rolls_filtered[sample_number] , yaws_filtered[sample_number] ,  pitches_filtered[sample_number] , x_forces_filtered[sample_number] )
        

def compute_roll_rates() :
    global rolls_filtered , roll_rates_filtered
    for line_index in range ( 1 , len(rolls_filtered)) :
        roll_rate = ( rolls_filtered[line_index] - rolls_filtered[line_index-1] ) * 100.0
        roll_rates_filtered.append(roll_rate)
    

def filter_data () :
    global yaws_filtered , rolls_filtered , pitches_filtered , x_forces_filtered
    global yaws , rolls , pitches , x_forces
    yaw_filt_once = mav_filter( yaws , indices(filter_size ))
    pitch_filt_once = mav_filter( pitches , indices(filter_size ))
    roll_filt_once = mav_filter( rolls , indices(filter_size ))
    x_force_filt_once = mav_filter( x_forces , indices(filter_size ))
    yaws_filtered = mav_filter( yaw_filt_once , indices(filter_size ))
    pitches_filtered = mav_filter( pitch_filt_once , indices(filter_size ))
    rolls_filtered = mav_filter( roll_filt_once , indices(filter_size ))
    x_forces_filtered = mav_filter( x_force_filt_once , indices(filter_size ))

def indices (size):
    table = []
    tab_index = 0
    offset = - size
    num_offsets = int(1+2*size)
    while tab_index < num_offsets:
        table.append(offset)
        offset = offset + 1
        tab_index = tab_index + 1
    return table

def mav_filter(raw_list,index_table):
    filter_table = []
    line = 0
    for dummy in raw_list:
        N = 0
        total = 0
        for index in index_table:
            try:
                total = total + raw_list[line+index]
                N = N + 1
            except:
                pass
        if N > 0:
            filter_table.append(total/N)
        else:
            filter_table.append(0)
        line = line + 1
    return filter_table

def read_data(run_file) :
    global line_numbers , yaws , rolls, seq_num_start, seq_num_end
    dataStr = run_file.read()
    lines = dataStr.splitlines(keepends=False)
    line_number = 0
    if dataStr:
        for line in lines:
            columns = line.split(',')
            if (len(columns) == NUM_COLS) or (len(columns) == NUM_COLS+1):
                try:
                    if seq_num_start is None:
                        seq_num_start = int(columns[SEQ_COL])
                    seq_num_end = int(columns[SEQ_COL])
                    yaw_in = float(columns[YAW_COL])
                    pitch_in = float(columns[PITCH_COL])
                    roll_in = float(columns[ROLL_COL])
                    x_force_in = float(columns[XA_COL])
                    line_numbers.append(line_number)
                    yaws.append(yaw_in)
                    pitches.append(pitch_in)
                    rolls.append(roll_in)
                    x_forces.append(x_force_in)
                    line_number = line_number+1
                except ValueError:
                    pass

def run_steps() :
    read_data(input_file)
    filter_data()
    compute_roll_rates()
    count_curves()

global debug_header_pending
debug_header_pending = True

global heading_start
global distance_at_efc
global efd_recorded
efd_recorded = False
distance_at_efc = 50.0 #insurance against bugs

global cfcd  # cleared first curve based on distance
cfcd = False

global debug_file
global minimum_distance
global roll_flag , roll_sign_flag , roll_max_flag , yaw_flag
global first_update
first_update = True
def two_phase_roll_update_timing_marks(roll_rate , roll_out , heading , pitch , x_force ):
    global mark_state, mark_number
    global roll_max , roll_ratio , peak_threshold , start_threshold
    global heading_start , yaw_threshold
    global debug_header_pending
    global debug_file
    global roll_flag , roll_sign_flag , roll_max_flag , yaw_flag
    global first_update
    global velocity , distance
    global minimum_distance
    global distance_at_efc , efd_recorded
    global cfcd
    
    acceleration = x_force - 32.174*sin(radians(pitch))
    velocity = velocity + 0.01*acceleration
    distance = distance + 0.01*velocity
    if first_update:
        heading_start = heading
        roll_max = start_threshold
        first_update = False

    if (args.debug):
        if debug_header_pending :
            debug_file = open(file_base_name+".debug.csv",'w')
            debug_file.write(f"mark_number+10,roll_is_small,opposite_roll_n_rate,valid_roll_peak,has_minimum_yaw,cfcd_flag,roll/10,yaw/50,distance,,,minimum yaw = {yaw_threshold}\n")
            debug_header_pending = False
            roll_flag = -.7
            roll_sign_flag = -1.2
            roll_max_flag = -1.7
            yaw_flag = -2.2
            
    if mark_state == 0:
        if abs(roll_out) > start_threshold:
            if ( efd_recorded == False ) :
                distance_at_efc = distance
                efd_recorded = True
            heading_start = heading
            mark_state = np.sign(roll_out)
            mark_number = mark_number + 1
            roll_max = abs(roll_out)
        roll_flag = -.7
        roll_sign_flag = -1.2
        roll_max_flag = -1.7
        yaw_flag = -2.2
        distance_flag = -2.7
        if (args.debug) :
            debug_file.write(f"{mark_number+10},{roll_flag-20},{roll_sign_flag-20},{roll_max_flag-20},{yaw_flag-20},{distance_flag-20},{round(roll_out/10.0,2)},{round(heading/50.0,2)},{round(distance,2)}\n")     

         
    else:
        roll_max = max(abs(roll_out),roll_max)

        if (abs(roll_out) < roll_ratio*roll_max ):
            roll_flag = 10.7
        else:
            roll_flag = -.7

        if ( np.sign(roll_out) != np.sign(roll_rate)):
            roll_sign_flag = 11.2
        else:
            roll_sign_flag = -1.2

        if ( roll_max > peak_threshold ):
            roll_max_flag = 11.7
        else:
            roll_max_flag = -1.7

        if (abs(heading - heading_start) > yaw_threshold ):
            yaw_flag = 12.2
        else:
            yaw_flag = -2.2

        if ( distance - distance_at_efc > minimum_distance ) :
            cfcd = True
        if ( cfcd ) :
            distance_flag = 12.7
        else:
            distance_flag = -2.7

        if args.debug :
            debug_file.write(f"{mark_number+10},{roll_flag-20},{roll_sign_flag-20},{roll_max_flag-20},{yaw_flag-20},{distance_flag-20},{round(roll_out/10.0,2)},{round(heading/50.0,2)},{round(distance,2)}\n")     

        if (abs(roll_out) < roll_ratio*roll_max ) and ( np.sign(roll_out) != np.sign(roll_rate)) and ( roll_max > peak_threshold ) and ((abs(heading - heading_start) > yaw_threshold )) and ( cfcd == True ):
            mark_state = 0
            mark_number = mark_number+1
            roll_max = start_threshold

def build_arg_parser():
    parser = argparse.ArgumentParser(
        prog='cc.py',
        description='computes the approximate number of curves in a run')
    parser.add_argument('-f', '--filename', help="file to be processed")
    parser.add_argument('-log', '--log' , action = 'store_true' , help="append result to a log file")
    parser.add_argument('-debug', '--debug' , action = 'store_true' , help="print debuggng output")
    parser.add_argument('-fcl','--fcl', help="first curve length in feet")
    parser.add_argument('-rr','--rr', help="roll_ratio default override, end curve only if roll<roll_max*roll_ratio")
    
    
    return parser


global minimum_distance
if __name__ == "__main__":
    parser = build_arg_parser()
    args = parser.parse_args()

    if args.rr :
        roll_ratio = float(args.rr)
    if args.fcl :
        minimum_distance = float(args.fcl)
    else :
        minimum_distance = 25.0
    if args.filename:
        file_name = args.filename
        file_base_name = file_name.split('.')[0]
    else:
        print("you need to supply a file name")
        exit()
    if args.log :
        cc_log = open("fc_log.txt", "a")
    try :
        input_file = open(file_name)
    except :
        exit

    run_steps()

    if seq_num_start is None:
        seq_num_start = 0
    if seq_num_end is None:
        seq_num_end = 0
    print(f"{int(mark_number / 2)},{seq_num_start},{seq_num_end}")

    if args.log :
        cc_log.write(f"{int(mark_number/2)} , {file_name}\n")

