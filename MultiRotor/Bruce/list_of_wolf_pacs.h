// hibernation triggering options and values
// specify values in seconds, note that an = sign is not needed
// to turn on an option, simply change //#define to #define

// no-jostle based hibernation
// hibernation is triggered if there is not any jostling for the specified time period
//#define JOSTLE_HIBERNATE_DELAY 5400 // 1.5 hours

// forced hibernation
// hibernation is triggered no matter what, after the specified delay
//#define AUTO_HIBERNATE_DELAY 28800 // 8 hours

// hibernation is triggered based on battery voltage
// no delay specification is needed
//#define VOLTAGE_HIBERNATE

// turn on normal run or kufen 1 options
//#define NORMAL_RUN // normal production
#define KUFEN 1 // 1,000 samples per second kufen option

// for kufen option, additional options to override two of the kufen default features
#define KUFEN_TILT_OVERRIDE // don't use 25/90, use normal production angles
#define KUFEN_ALL_DATA 1  // set to 1 for all force data, no "gear shifting" otherwise set to 0

#define UNFILTER 0 // set to 1 to filter, unfilter the data, otherwise set to 0

// options for on-chip accelerometer digital low pass filtering for clipping mitigation
// uncomment exactly one choice

#ifndef MPU6000H
#include "../libUDB/mpu6000.h"
#define MPU6000H
#endif // mpu6000
//#define ACC_FILTERING BITS_DLPF_CFG_256HZ_NOLPF2  
//#define ACC_FILTERING BITS_DLPF_CFG_188HZ         
//#define ACC_FILTERING BITS_DLPF_CFG_98HZ          
//#define ACC_FILTERING BITS_DLPF_CFG_42HZ          
//#define ACC_FILTERING BITS_DLPF_CFG_20HZ          
//#define ACC_FILTERING BITS_DLPF_CFG_10HZ          
//#define ACC_FILTERING BITS_DLPF_CFG_5HZ           
#define ACC_FILTERING BITS_DLPF_CFG_2100HZ_NOLPF

#if ( UNFILTER == 1 )
#define UF_SHIFT 2
//#define UF_SHIFT 3
//#define UF_SHIFT 4
//#define UF_SHIFT 5
#undef ACC_FILTERING
#define ACC_FILTERING BITS_DLPF_CFG_42HZ
#define DLPF "42 HZ DLPF"
//#define ACC_FILTERING BITS_DLPF_CFG_20HZ
//#define DLPF "20 HZ DLPF"
//#define ACC_FILTERING BITS_DLPF_CFG_10HZ
//#define DLPF "10 HZ DLPF"
//#define ACC_FILTERING BITS_DLPF_CFG_5HZ
//#define DLPF "5 HZ DLPF"
#else
#undef ACC_FILTERING
#define ACC_FILTERING BITS_DLPF_CFG_2100HZ_NOLPF
#endif

// list of wolf_pacs, select one for programming by uncommenting its line
//
//#define LUGE7_SN050
//#define LUGE7_SN051
//#define LUGE7_SN052
//#define LUGE7_SN053
//#define LUGE7_SN054

//#define LUGE7_SN080
//#define LUGE7_SN081
//#define LUGE7_SN082
//#define LUGE7_SN083

//#define LUGE7_SN084
//#define LUGE7_SN085

//#define LUGE7_SN086
//#define LUGE7_SN087
//#define LUGE7_SN088
//#define LUGE7_SN089

#define LUGE7_SN101
//#define LUGE7_SN102
//#define LUGE7_SN103
//#define LUGE7_SN104
//#define LUGE7_SN105
//#define LUGE7_SN106
//#define LUGE7_SN107
//#define LUGE7_SN108 
//#define LUGE7_SN109

//#define LUGE7_SN110
//#define LUGE7_SN111
//#define LUGE7_SN112
//#define LUGE7_SN113
//#define LUGE7_SN114
//#define LUGE7_SN115
//#define LUGE7_SN116
//#define LUGE7_SN117
//#define LUGE7_SN118
//#define LUGE7_SN119

//#define LUGE7_SN120
//#define LUGE7_SN121
//#define LUGE7_SN122
//#define LUGE7_SN123
//#define LUGE7_SN124
//#define LUGE7_SN125
//#define LUGE7_SN126
//#define LUGE7_SN127
//#define LUGE7_SN128
//#define LUGE7_SN129

//#define LUGE7_SN130
//#define LUGE7_SN131
//#define LUGE7_SN132
//#define LUGE7_SN133
//#define LUGE7_SN134
//#define LUGE7_SN135
//#define LUGE7_SN136
//#define LUGE7_SN137
//#define LUGE7_SN138
//#define LUGE7_SN139

//#define LUGE7_SN140
//#define LUGE7_SN141
//#define LUGE7_SN142
//#define LUGE7_SN143
//#define LUGE7_SN144
//#define LUGE7_SN145
//#define LUGE7_SN146
//#define LUGE7_SN147
//#define LUGE7_SN148
//#define LUGE7_SN149

//#define LUGE7_SN150
//#define LUGE7_SN151
//#define LUGE7_SN152
//#define LUGE7_SN153
//#define LUGE7_SN154
//#define LUGE7_SN155
//#define LUGE7_SN156
//#define LUGE7_SN157
//#define LUGE7_SN158
//#define LUGE7_SN159

//#define LUGE7_SN160
//#define LUGE7_SN161
//#define LUGE7_SN162
//#define LUGE7_SN163
//#define LUGE7_SN164
//#define LUGE7_SN165
//#define LUGE7_SN166
//#define LUGE7_SN167
//#define LUGE7_SN168
//#define LUGE7_SN169

//#define LUGE7_SN170
//#define LUGE7_SN171
//#define LUGE7_SN172
//#define LUGE7_SN173
//#define LUGE7_SN174
//#define LUGE7_SN175
//#define LUGE7_SN176
//#define LUGE7_SN177
//#define LUGE7_SN178
//#define LUGE7_SN179

//#define LUGE7_SN180
//#define LUGE7_SN181
//#define LUGE7_SN182
//#define LUGE7_SN183
//#define LUGE7_SN184
//#define LUGE7_SN185
//#define LUGE7_SN186
//#define LUGE7_SN187
//#define LUGE7_SN188
//#define LUGE7_SN189

//#define LUGE7_SN190
//#define LUGE7_SN191
//#define LUGE7_SN192
//#define LUGE7_SN193
//#define LUGE7_SN194
//#define LUGE7_SN195
//#define LUGE7_SN196
//#define LUGE7_SN197
//#define LUGE7_SN198
//#define LUGE7_SN199
//#define LUGE7_SN200

