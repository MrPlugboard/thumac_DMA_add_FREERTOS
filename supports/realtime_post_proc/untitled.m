clear all;
clc;
close all;

delete( instrfindall );
SerialName = 'COM34';
BaudRate = 115200;
ReadLen = 1560;

serial_inst = serial( SerialName );
set( serial_inst, 'BaudRate', BaudRate );
set( serial_inst, 'InputBufferSize', 2048 );
fopen( serial_inst );

fprintf( serial_inst, "%s", "$CFG OTA\r\n" );

ret_msg = fscanf( serial_inst );

disp( ret_msg )