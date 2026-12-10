// This file is part of the MatrixPilotQuad firmware.
//
//    http://code.google.com/p/gentlenav/
//
// Copyright 2009-2011 MatrixPilot Team
// See the AUTHORS.TXT file for a list of authors of MatrixPilot.
//
// MatrixPilot is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// MatrixPilot is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with MatrixPilot.  If not, see <http://www.gnu.org/licenses/>.


#include "../libDCM/libDCM.h"
#include "../libDCM/libDCM_defines.h"
#include "../libDCM/mathlibNAV.h"
#include "../libDCM/gpsData.h"
#include "../libDCM/gpsParseCommon.h"
#include "../libDCM/rmat.h"
#include "../libUDB/heartbeat.h"
#include "../libUDB/serialIO.h"
#include "../libUDB/servoOut.h"
#include "../libUDB/ADchannel.h"
#include <math.h>

// Used for serial debug output
#include <stdio.h>

extern boolean differential_gps(void) ;
extern boolean hasWrittenHeader ;
extern boolean start_log;
extern boolean logging_on;

boolean didCalibrate = 0 ;

void send_debug_line( int8_t differential_flag , uint16_t sats , int32_t lat , int32_t lon , int32_t alt , int16_t sog , int16_t  cog , int16_t climb ) ;
void send_imu_data(void);
void motorCntrl( void ) ;
void offsets_init(void) ;

void send_rms_and_lpf(void) ;

const int max_tilt = 0 ;  // maximum tilt in byte cicular
int commanded_tilt_gain ;

//#define BLINK_PERIOD 100
//#define FAST_BLINK_PERIOD 160
#define FAST_BLINK_PERIOD 100
#define SLOW_BLINK_PERIOD 400
#define BLINK_ON_TIME 20 
boolean led_red_run = 0 ;
boolean led_green_standby = 0 ;
extern boolean signal_jostle ;
extern uint8_t pending_uploads ;
void udb_blink_red(void)
{
    if (pending_uploads > 0)
    {
        
        if ((udb_heartbeat_counter % (SLOW_BLINK_PERIOD)) <= BLINK_ON_TIME)
        {
            LED_RED = LED_ON ;
        }
        else
        {
            LED_RED = LED_OFF ;
        }
    }
    else
    {
        if ((udb_heartbeat_counter % FAST_BLINK_PERIOD) <= BLINK_ON_TIME)
        {
            LED_RED = LED_ON ;
        }
        else
        {
            LED_RED = LED_OFF ;
        }
    }
}

void udb_blink_green(void)
{
    if (pending_uploads > 0 )
    {
        
        if ((udb_heartbeat_counter % (SLOW_BLINK_PERIOD)) <= BLINK_ON_TIME)
        {
            LED_GREEN = LED_ON ;
        }
        else
        {
            LED_GREEN = LED_OFF ;
        }
    }
    else
    {
        if ((udb_heartbeat_counter % FAST_BLINK_PERIOD) <= BLINK_ON_TIME)
        {
            LED_GREEN = LED_ON ;
        }
        else
        {
            LED_GREEN = LED_OFF ;
        }
    }
}

int main (void)
{
	// Set up the libraries
	if ( GPS_TYPE != GPS_NONE)
	{
		gps_init() ;
	}
	offsets_init() ;
	mcu_init() ;
	udb_init() ;
	dcm_init() ;

#ifdef VOLTAGE_HIBERNATE 
    // The RD8 pin has no internal weak pull up available. An external pull up 
    // on RD8 is instead powered from RF2 (U1RX), which is repurposed as a 3.3V
    // output.  This section must stay after mcu_init(), because that function
    // overwrites TRISF.

#if (GPS_TYPE != GPS_NONE) || (CONSOLE_UART == 1)
#error "RF2/U1RX is the battery pull up supply: UART1 must remain disabled"
#endif
        
    _TRISD8 = 0;            // configure the battery protection output pin
    _LATD8 = 1 ;            // energize

    U1MODEbits.UARTEN = 0 ; // make sure the UART is not in control of RF2
    _LATF2 = 1 ;            // set the latch first, so there is no low glitch
    _TRISF2 = 0 ;           // RF2 = output, drives the pull up supply high

#endif

#ifdef USE_PACKETIZED_TELEMERTY
//	udb_serial_set_rate(460800) ;
    udb_serial_set_rate(473933) ;
    start_log = 0;
    hasWrittenHeader = 1;
    logging_on = 0 ;
#else
#ifndef UDB7LUGE
	udb_serial_set_rate(57600) ;
#else
//    udb_serial_set_rate(460800) ;
    udb_serial_set_rate(473933) ;   
#endif // UDB7LUGE
#endif // USE_PACKETIZED_TELEMERTY
    
	LED_GREEN = LED_OFF ;
	LED_RED = LED_OFF ;

#if (CONSOLE_UART != 2)
	udb_init_USART(&udb_serial_callback_get_byte_to_send, &udb_serial_callback_received_byte);
#endif
	commanded_tilt_gain = sine ( max_tilt ) / 1000 ;
	
#ifdef ENABLE_ESP32
    // Pull ESP32 Enable pin high
    _TRISD15 = 0;
    _LATD15 = 1;
#endif
    
    
	// Start it up!
	while(1)
	{
		udb_run() ; 
	}
	
	return 0 ;
}
extern int16_t xaccel_no_scull , yaccel_no_scull , zaccel_no_scull ;
void align_rmat_to_mag(void);
// Called every 1/2 second at high priority
void udb_background_callback_periodic(void)
{
	int gplane[3];
	if (!didCalibrate)
	{
		if (udb_flags._.radio_on && dcm_flags._.calib_finished)
		{
			dcm_calibrate() ;	
			// record vertical
			gplane[0] = XACCEL_VALUE;
			gplane[1] = YACCEL_VALUE;
			gplane[2] = ZACCEL_VALUE;
			vector3_normalize(&rmat[6],gplane);
			didCalibrate = 1 ;	
		}
	}
}

void udb_heartbeat_40hz_callback(void)
{
	static int count = 0;
	if (++count > 20)
	{
		count = 0;
		udb_background_callback_periodic();	
	}
}

// Called every time we get gps data (1, 2, or 4 Hz, depending on GPS config)
void dcm_callback_gps_location_updated(void)
{
	return ;
}

extern boolean origin_recorded ;
extern uint16_t number_pulses ;
extern uint16_t altitude ;

#define DEG_PER_RAD 57.296
float tilt_angle ;
#if (EULER_GUI==1)
boolean start_log = 1 , stop_log = 0 , slide_in_progress = 1 ;
#else
boolean start_log = 1 , stop_log = 0 , slide_in_progress = 0 ;
#endif // EULER_GUI
uint16_t stop_count = 0 ;
int16_t is_level = 0 ;
extern int16_t clipping_counter ;
void update_slide_detection(void)
{
#ifdef BUILD_OFFSET_TABLE
    return ;
#endif // BUILD_OFFSET_TABLE
#if (EULER_GUI==1)
    slide_in_progress = 1 ;
    LED_RED = LED_OFF ;
    led_red_run = 0 ;
    udb_blink_green();
    return ;
#endif // EULER_GUI
	int16_t tilt_angle_int ;
	tilt_angle = DEG_PER_RAD*atan2f(sqrtf(((float)aero_force_filtered[0]._.W1)*((float)aero_force_filtered[0]._.W1)+((float)aero_force_filtered[1]._.W1)*((float)aero_force_filtered[1]._.W1)),-(float)aero_force_filtered[2]._.W1);
	tilt_angle_int = (int16_t)tilt_angle ;
	if ( slide_in_progress == 1)
		{
#ifndef SIMULATE_TILT
		if ( tilt_angle_int > TILT_STOP )
#else
        if (is_level == 0 )
#endif // SIMULATE_TILT
			if (( stop_count == SLIDE_DET_HZ*TILT_STOP_DELAY) && ( clipping_counter == 0 ))
			{
				stop_log = 1 ;
				slide_in_progress = 0 ;
				LED_RED = LED_OFF ;
                led_red_run = 0 ;
                udb_blink_green();
			}
			else
			{
				stop_count ++ ;
                udb_blink_red();             
				LED_GREEN = LED_OFF ;
                led_green_standby = 0 ;
			}
		else
			{
				stop_count = 0 ;
                udb_blink_red();
				LED_GREEN = LED_OFF ;
                led_green_standby = 0 ;
			}
		}
	else
		{
#ifndef SIMULATE_TILT
		if (( tilt_angle_int < TILT_START )&&(CENTRIFUGAL_TESTING==0)&&(TURTLE_TESTING==0))
#else
            if (is_level == 1 )
#endif // SIMULATE_TILT
			{
				stop_count = 0 ;
				start_log = 1 ;
				slide_in_progress = 1 ;
                udb_blink_red();
				LED_GREEN = LED_OFF ;
                led_green_standby = 0 ;
			}
		else
			{
				LED_RED = LED_OFF ;
                led_red_run = 0 ;
                udb_blink_green();
			}
		}
}

// Called at heartbeat Hz, before sending servo pulses
extern boolean log_residuals ;
extern void send_residual_data(void) ;
extern void send_spectral_data(void) ;
boolean stop_residuals = 1 ;
boolean start_residuals = 1 ;
extern float yaw_previous , yaw_angle , heading_previous ;
extern void compute_euler(void);
extern void send_euler_angles(void);
uint16_t residual_log_counter = 0 ;
#ifndef SCULLING
void dcm_heartbeat_callback(void)
{
	if ( didCalibrate )
	{
#ifndef BUILD_OFFSET_TABLE
		update_slide_detection();
#endif // BUILD_OFFSET_TABLE
		if (!hasWrittenHeader)
		{
			if ((udb_heartbeat_counter % (HEARTBEAT_HZ/HEADER_HZ)) == 0)
			{
				send_imu_data();
			}
		}
		else
		{
			if ((udb_heartbeat_counter % (HEARTBEAT_HZ/SLIDE_DET_HZ)) == 0)
			{
#ifndef BUILD_OFFSET_TABLE
				if (start_log ==1) 
				{
					compute_euler();
					yaw_previous = yaw_angle ;
					heading_previous = 0.0 ;
					log_residuals = 0 ;
				}
				if (stop_log ==1 ) 
				{ 
					start_residuals = 1 ;
					log_residuals = 1 ;
				}
#endif
			}
			
			{
#ifdef BUILD_OFFSET_TABLE
                if ((udb_heartbeat_counter % (HEARTBEAT_HZ/BUILD_OFFSET_HZ)) == 0)
#else
				if ((udb_heartbeat_counter % (HEARTBEAT_HZ/LOGGER_HZ)) == 0)
#endif //
				{
					send_imu_data();
				}
			}
		}
	//
#if (RMS_AND_LPF_GUI == 1 )
        if ((udb_heartbeat_counter % (HEARTBEAT_HZ/LOGGER_HZ) )== 0)
        {
            send_rms_and_lpf();
        }
#endif // RMS_AND_LPF_GUI
        
        
#ifdef LOG_RESIDUALS
#ifndef RESIDUAL_HZ
		if (log_residuals == 1)
		{
			if ((udb_heartbeat_counter % HEARTBEAT_HZ )== 0) residual_log_counter ++ ;
			if ( residual_log_counter == RESIDUAL_LOG_PERIOD ) 
			{
				residual_log_counter = 0 ;
				send_residual_data();
			}
		}
#else
        if (log_residuals == 1)
		{
			if ((udb_heartbeat_counter % HEARTBEAT_HZ/RESIDUAL_HZ )== 0)
			{
				send_residual_data();
			}
		}      
#endif // RESIDUAL_HZ
#endif // LOG_RESIDUALS
	}
	return ;
}
#else
int16_t scull_labels = 1 ;
extern union longww theta_32[], sculling_32[] , s_force_total_32[] , sculling_base_32[] ; 
extern int16_t xaccel_no_scull , yaccel_no_scull, zaccel_no_scull ;
extern void serial_output(const char* format, ...);
void dcm_heartbeat_callback(void)
{
    if ( didCalibrate )
	{
		update_slide_detection();
        if ((udb_heartbeat_counter % (HEARTBEAT_HZ/LOGGER_HZ) )== 0)
        {
            if ( scull_labels == 1 )
            {
                serial_output("\r\nax,ay,az,ax_adj,ay_adj,az_adj,thetax,thetay,thetaz,scx,scy,scz,scbx,scby,scbz\r\n") ;
                //serial_output("\r\n\r\ncpu,ax,ay,az,thetax,thetay,thetaz,scullx,scully,scullz,sbasex,sbasey,sbasez\r\n") ;
            
                scull_labels = 0 ;
            }
            else
            {
                serial_output("%i,%i,%i,%i,%i,%i,%li,%li,%li,%li,%li,%li,%li,%li,%li\r\n",
                        xaccel_no_scull - udb_xaccel.offset ,
                        yaccel_no_scull - udb_yaccel.offset,
                        zaccel_no_scull - udb_zaccel.offset ,
                        udb_xaccel.value - udb_xaccel.offset ,
                        udb_yaccel.value - udb_yaccel.offset ,
                        udb_zaccel.value - udb_zaccel.offset ,
                        theta_32[0].WW , theta_32[1].WW , theta_32[2].WW ,
                        ((((sculling_32[0].WW)>>10))/40) ,
                        ((((sculling_32[1].WW)>>10))/40) ,
                        ((((sculling_32[2].WW)>>10))/40) ,
                        ((((sculling_base_32[0].WW)>>11))/40) ,
                        ((((sculling_base_32[1].WW)>>11))/40) ,
                        ((((sculling_base_32[2].WW)>>11))/40)                                                
                        );
                //serial_output("%u,%li,%li,%li,%li,%li,%li,%li,%li,%li,%li,%li,%li\r\n",udb_cpu_load(),
                    //(s_force_total_32[0].WW)>>10 , (s_force_total_32[1].WW)>>10  , (s_force_total_32[2].WW)>>10  , 
                    //theta_32[0].WW , theta_32[1].WW , theta_32[2].WW , 
                    //(sculling_32[0].WW)>>10 , (sculling_32[1].WW)>>10 , (sculling_32[2].WW)>>10  ,
                    //(sculling_base_32[0].WW)>>11 , (sculling_base_32[1].WW)>>11 , (sculling_base_32[2].WW)>>11 
                   // );
            }
        }
    }
}
#endif // SCULLING

void udb_callback_radio_did_turn_off( void ) {}
